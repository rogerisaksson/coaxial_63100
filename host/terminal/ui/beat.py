"""The beat a page's frames are shown on: a frame's slot, its lead, when it is seen.

    beat = Beat(period)                          # a view's, its period s (`screen.run_view`)
    at = aim(beat, began)                        # the frame begun then: its slot, what `drawn_at` tells meanwhile
    beat.took(work_s); beat.wrote(at)            # its work measured, its slot kept; settled() between frames
    drawn_at(), drawn_next()                     # a page's draw: when this frame is seen, and the next
"""
import math
import time

from terminal.ui import refresh

#: UI refresh rate between data draws so CRT/clock elements stay live, Hz.
UI_HZ = 15.0

#: A frame reaches the terminal its lead after its start: the LEAD_SHARE-th of the work - its draw
#: and rich's update - of the last LEAD_FRAMES frames, LEAD_MARGIN_S over it, s.
LEAD_FRAMES, LEAD_SHARE, LEAD_MARGIN_S, LEAD_MAX_S = 24, 0.9, 0.004, 0.25

#: When the frame being drawn reaches the terminal and when the next will, on time.perf_counter's
#: clock; None between frames.
_DRAWN_AT: list = [None, None]


def drawn_at():
    """When the frame being drawn reaches the terminal, s (time.perf_counter): a page playing a
    world back shows it at that instant - its motion in step with the frames as they are seen.
    Now, outside a frame."""
    return time.perf_counter() if _DRAWN_AT[0] is None else _DRAWN_AT[0]


def drawn_next():
    """When the frame after this one reaches the terminal, on the beat as it stands: what a page
    drawing a frame ahead (`terminal.ui.ahead`) asks to be drawn for."""
    return time.perf_counter() if _DRAWN_AT[1] is None else _DRAWN_AT[1]


class Beat:

    """A view's frames on an even beat: a frame's slot the last one's and the interval - the view's
    `period` or the frames' `lead`, the longer -, no sooner than its own start and lead; the work
    of the frames before measured (`took`), each frame's slot kept (`wrote`): its own, or when its
    work ended where that was later."""

    def __init__(self, period):
        self.period, self.works, self.last = period, [], None

    def lead(self):
        if not self.works:
            return 0.0
        ordered = sorted(self.works)
        idx = min(len(ordered) - 1, math.ceil(LEAD_SHARE * (len(ordered) - 1)))
        raw = ordered[idx] + LEAD_MARGIN_S
        if len(ordered) >= 4:
            raw = min(raw, max(self.period, 2.0 * ordered[len(ordered) // 2] + LEAD_MARGIN_S))
        return min(LEAD_MAX_S, raw)

    def slot(self, began):
        """When the frame begun at `began` is to be written."""
        lead = self.lead()
        due = began + lead
        return due if self.last is None else max(due, self.last + refresh.laid(max(self.period, lead)))

    def after(self, slot):
        """When the frame after the one at `slot` is to be written, the beat as it stands."""
        return slot + refresh.laid(max(self.period, self.lead()))

    def wait(self, now):
        """Seconds to idle after a frame before starting the next so the draw meets its beat."""
        if self.last is None or (not self.works and self.period <= 1.0 / UI_HZ):
            return 0.0
        lead = self.lead()
        target = self.after(self.last) - lead - 2.0 * LEAD_MARGIN_S
        return max(0.0, target - now)

    def took(self, seconds):
        self.works = (self.works + [min(seconds, LEAD_MAX_S)])[-LEAD_FRAMES:]

    def wrote(self, at):
        self.last = at


def aim(beat, began):
    """The slot of the frame begun at `began` on `beat`: what `drawn_at` and `drawn_next` tell till `settled`."""
    _DRAWN_AT[0] = beat.slot(began)
    _DRAWN_AT[1] = beat.after(_DRAWN_AT[0])
    return _DRAWN_AT[0]


def settled():
    """No frame being drawn: `drawn_at` and `drawn_next` tell now."""
    _DRAWN_AT[:] = [None, None]
