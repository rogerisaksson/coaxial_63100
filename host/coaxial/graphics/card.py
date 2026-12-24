"""The card a process draws on: its adapter and the one device every crew and lit raster shares.

Asked once a process: a device a crew re-ran wgpu's start - its C types parsed, the shader
compiled -, 1.9 s of a cold attitude page's 5.2 s to its first frame, the bench measured.
COAXIAL_GPU=0 keeps every frame on the CPU.
"""
import logging
import os
import threading

from machine.process.placed import GPU

#: The switch: 0 keeps the pages on the CPU crew.
ENV = GPU

#: The adapter, and by its id the device on it.
_CARD: dict = {}
_LOCK = threading.RLock()


def adapter():
    """The card's adapter, or None: wgpu absent, no GPU but a software one, or
    COAXIAL_GPU=0. Asked once a process."""
    if os.environ.get(ENV, '1') == '0':
        return None
    with _LOCK:
        if 'adapter' not in _CARD:
            _CARD['adapter'] = _asked()
        return _CARD['adapter']


def _asked():
    """wgpu's high-performance adapter, or None."""
    try:
        import wgpu
    except ImportError:
        return None
    # The adapters it passes over on the way are no news of a page's: with no handler laid, `Returned GL context is
    # 1.1, when 3.3+ is needed` went to stderr, across the front page, on every machine whose OpenGL is that old.
    logging.getLogger('wgpu').setLevel(logging.ERROR)
    try:
        found = wgpu.gpu.request_adapter_sync(power_preference='high-performance')
    except (RuntimeError, OSError, wgpu.GPUError):
        return None
    if found.info.get('adapter_type') == 'CPU':
        return None
    return found


def held():
    """This process's device where one was asked for - the card's start paid here, as the front
    page's stand pays it - else None."""
    with _LOCK:
        return next((pair[1] for key, pair in _CARD.items() if key != 'adapter'), None)


def device_of(found):
    """`found`'s one device in this process, requested on first ask."""
    with _LOCK:
        got = _CARD.get(id(found))
        if got is None or got[0] is not found:
            got = _CARD[id(found)] = (found, found.request_device_sync())
        return got[1]
