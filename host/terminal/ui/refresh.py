"""The screen's refresh, a frame's period laid on it: whole refreshes, never fewer than asked.

A terminal shows a frame at its screen's next refresh (xterm.js draws on the browser's animation frame), so a
period no whole number of refreshes is shown unevenly however evenly it is written: 30 frames a second on a
144 Hz screen are 4.8 refreshes each - shown 5, 5, 5, 5 and 4 refreshes, a judder at an even rate. Laid on the
refresh (`laid`), a frame is the same number of refreshes every time: 5 there, 34.7 ms, the screen's grid kept.
The refresh is the compositor's own on Windows (DWM's composition timing: the rate it states, else its refresh
period on the host's performance counter, the one time.perf_counter reads - `stated`), the display's mode where
that answers nothing, COAXIAL_REFRESH_HZ where told (0: none); elsewhere unknown, and a period is left as asked.
"""
import functools
import math
import os
import sys

#: The environment variable telling the screen's refresh, Hz; 0 lays no period on any.
ENV = 'COAXIAL_REFRESH_HZ'
#: A period within this share of a whole number of refreshes is that number: the float's own error, not a frame.
EXACT = 1e-6


@functools.lru_cache(maxsize=1)
def interval():
    """The screen's refresh interval, s; None where it is not known."""
    told = os.environ.get(ENV)
    if told is not None:
        hz = float(told)
        return 1.0 / hz if hz > 0 else None
    if sys.platform != 'win32':
        return None
    return _composed() or _moded()


def stated(numerator, denominator, ticks, frequency):
    """The refresh interval DWM states, s: its rate's (`numerator` over `denominator`, Hz), exact, where its period
    in the counter's `ticks` (of `frequency` a second) is that rate's cut to whole ticks; else the ticks' own; None
    where it states neither. The ticks alone lose their fraction: 60 Hz is 166 666 of a 10 MHz counter's, 16.6666 ms,
    a thirtieth of a second 2.000008 of them and laid as 3 refreshes - 20 frames a second where 30 were asked."""
    if numerator and denominator and frequency and ticks <= frequency * denominator / numerator < ticks + 1:
        return denominator / numerator
    return ticks / frequency if ticks and frequency else None


def _composed():
    """DWM's refresh interval (DwmGetCompositionTimingInfo, `stated`), s; None where the compositor says none."""
    import ctypes
    u32, u64 = ctypes.c_uint32, ctypes.c_uint64

    class Ratio(ctypes.Structure):
        _pack_, _fields_ = 1, [('numerator', u32), ('denominator', u32)]

    # DWM_TIMING_INFO as dwmapi.h lays it (pshpack1): its counts 64-bit, six of them 32
    counts = ('cRefresh', 'cDXRefresh', 'qpcCompose', 'cFrame', 'cDXPresent', 'cRefreshFrame', 'cFrameSubmitted',
              'cDXPresentSubmitted', 'cFrameConfirmed', 'cDXPresentConfirmed', 'cRefreshConfirmed',
              'cDXRefreshConfirmed', 'cFramesLate', 'cFramesOutstanding', 'cFrameDisplayed', 'qpcFrameDisplayed',
              'cRefreshFrameDisplayed', 'cFrameComplete', 'qpcFrameComplete', 'cFramePending', 'qpcFramePending',
              'cFramesDisplayed', 'cFramesComplete', 'cFramesPending', 'cFramesAvailable', 'cFramesDropped',
              'cFramesMissed', 'cRefreshNextDisplayed', 'cRefreshNextPresented', 'cRefreshesDisplayed',
              'cRefreshesPresented', 'cRefreshStarted', 'cPixelsReceived', 'cPixelsDrawn', 'cBuffersEmpty')
    narrow = {'cDXRefresh', 'cDXPresent', 'cDXPresentSubmitted', 'cDXPresentConfirmed', 'cDXRefreshConfirmed',
              'cFramesOutstanding'}

    class Timing(ctypes.Structure):
        _pack_ = 1
        _fields_ = [('cbSize', u32), ('rateRefresh', Ratio), ('qpcRefreshPeriod', u64), ('rateCompose', Ratio),
                    ('qpcVBlank', u64)] + [(name, u32 if name in narrow else u64) for name in counts]

    timing, frequency = Timing(), ctypes.c_int64()
    timing.cbSize = ctypes.sizeof(Timing)
    try:
        if ctypes.windll.dwmapi.DwmGetCompositionTimingInfo(None, ctypes.byref(timing)) != 0:
            return None
    except OSError:
        return None
    ctypes.windll.kernel32.QueryPerformanceFrequency(ctypes.byref(frequency))
    return stated(timing.rateRefresh.numerator, timing.rateRefresh.denominator, timing.qpcRefreshPeriod,
                  frequency.value)


def _moded():
    """The primary display's mode's refresh (EnumDisplaySettingsW), s; None where it says none."""
    import ctypes
    from ctypes import wintypes

    class Mode(ctypes.Structure):
        _fields_ = [('dmDeviceName', wintypes.WCHAR * 32), ('dmSpecVersion', wintypes.WORD),
                    ('dmDriverVersion', wintypes.WORD), ('dmSize', wintypes.WORD), ('dmDriverExtra', wintypes.WORD),
                    ('dmFields', wintypes.DWORD), ('dmPositionX', ctypes.c_long), ('dmPositionY', ctypes.c_long),
                    ('dmDisplayOrientation', wintypes.DWORD), ('dmDisplayFixedOutput', wintypes.DWORD),
                    ('dmColor', ctypes.c_short), ('dmDuplex', ctypes.c_short), ('dmYResolution', ctypes.c_short),
                    ('dmTTOption', ctypes.c_short), ('dmCollate', ctypes.c_short), ('dmFormName', wintypes.WCHAR * 32),
                    ('dmLogPixels', wintypes.WORD), ('dmBitsPerPel', wintypes.DWORD), ('dmPelsWidth', wintypes.DWORD),
                    ('dmPelsHeight', wintypes.DWORD), ('dmDisplayFlags', wintypes.DWORD),
                    ('dmDisplayFrequency', wintypes.DWORD)]

    mode = Mode()
    mode.dmSize = ctypes.sizeof(Mode)
    current = -1                                     # ENUM_CURRENT_SETTINGS
    if not ctypes.windll.user32.EnumDisplaySettingsW(None, current, ctypes.byref(mode)):
        return None
    return 1.0 / mode.dmDisplayFrequency if mode.dmDisplayFrequency > 1 else None   # 0 and 1: the hardware's own


def laid(period):
    """`period` laid on the screen's refresh: the fewest whole refreshes no shorter than it, s; as asked where the
    refresh is not known."""
    step = interval()
    if step is None or period <= 0:
        return period
    return math.ceil(period / step - EXACT) * step
