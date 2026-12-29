"""A floor told the robot: where each swing lands on its treads, height under a place and between two.

    s_new, top, land, run, cell = treads.footholds(along, rise, told, s_meet, s_fore, s_now, s_com, reach, hold, gap, step)
    hold, risen = treads.brinks(along, rise, told, s_now, s_new)   # where a swing is held till it clears a riser on its way
    treads.floor_at(along, rise, told, s)            # a told floor's height under each s
    treads.floor_mean(along, rise, told, s0, s1)     # its mean height from s0 to s1

Arrays in, arrays out and no branch (tests/test_ortho.py); `machine.law.impedance` lands with it, the robot's
frame's map (`modal.MAP_ALONG`, `MAP_RISE`) the floor told.
"""
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body.figure import TOE_M
from machine.law.poise import BIG, HALF_M, MARGIN_M, TINY, clip


def _last_of(arr, told):
    """`arr[max(int(told), 2) - 1]` by fixed-shape selection so `treads` traces statically."""
    idx = np.arange(len(arr), dtype=float)
    return np.where(idx == np.maximum(told, 2.0) - 1.0, arr, 0.0).sum()


def _interp(x, along, rise, told):
    """Piecewise-linear interpolation over the first `max(told, 2)` breakpoints, clamped at the ends."""
    n = np.maximum(told, 2.0)
    cells = np.arange(len(along) - 1, dtype=float)
    a_end, r_end = _last_of(along, told), _last_of(rise, told)
    seg = (cells[None, :] < n - 1.0) & (along[None, :-1] <= x[:, None]) & (x[:, None] < along[None, 1:])
    span = np.maximum(along[1:] - along[:-1], TINY)
    frac = (x[:, None] - along[None, :-1]) / span[None, :]
    mid = np.where(seg, rise[None, :-1] + frac * (rise[None, 1:] - rise[None, :-1]), 0.0).sum(axis=1)
    return np.where(x <= along[0], rise[0], np.where(x >= a_end, r_end, np.where(seg.any(axis=1), mid, r_end)))


def _pick(along, rise, told, s_fore, s_com, reach, hold):
    """Select each swing's flat tread within reach, keeping `hold` while it still fits."""
    cells = np.arange(len(along) - 1, dtype=float)
    # the last cell runs on past the map's end, as its height does (`floor_at`): drawn back to its
    # band at the top landing's told end the robot stumbled, 37 cm short
    a, b = along[:-1], np.where(cells == told - 2.0, BIG, along[1:])
    on = cells < told - 1.0
    # the heel may hang over the tread's edge behind, the toes stay MARGIN_M short of the riser ahead; a tread
    # come down to (`under` a riser down) takes the sole half its length further on, its heel clear of the
    # nosing as a human's - laid a margin past the edge, the heel lay 6 to 20 mm on the tread above; a tread
    # before a riser down (`brink`) takes it to its ball a margin short of that edge, its toes over it - the
    # brink's sole 6 cm nearer the edge, the next landing that much sooner under the centre;
    # the landing the band's point nearest its natural one (at the band's middle instead, a swing
    # bound 4 mm past the flat's end was pulled 21 cm back behind its own sole), drawn on to the
    # band's end as that comes within a step: landed 6-9 cm ahead of the robot's centre where the takes'
    # feet land 14-25, the pull-up pushed it past the stance toe at 1.0 m/s (findings/stairs.md)
    flat = on & (np.abs(rise[1:] - rise[:-1]) < TINY) & (b - a > HALF_M + TOE_M + 2.0 * MARGIN_M)
    drop = on & (b - a < TINY) & (rise[:-1] - rise[1:] > TINY)
    under = (drop[None, :] & (cells[:, None] == cells[None, :] + 1.0)).any(axis=1)
    brink = (drop[None, :] & (cells[:, None] == cells[None, :] - 1.0)).any(axis=1)
    lo, hi = np.maximum(a + MARGIN_M + HALF_M * under, s_com - reach), np.minimum(b - HALF_M - TOE_M * (1.0 - brink) - MARGIN_M, s_com + reach)
    fits = flat & (lo <= hi)
    cost = np.abs(clip(s_fore[:, None], lo[None, :], hi[None, :]) - s_fore[:, None]) + BIG * (1.0 - fits)
    is_best = cost == cost.min(axis=1, keepdims=True)
    first = np.min(np.where(is_best, cells[None, :], BIG), axis=1, keepdims=True)
    pick_new = cells[None, :] == first
    pick_hold = cells[None, :] == np.maximum(hold, 0.0)[:, None]
    held = (hold >= 0.0) & (pick_hold & fits[None, :]).any(axis=1)
    return cells, a, b, on, lo, hi, np.where(held[:, None], pick_hold, pick_new), 1.0 * fits.any()


def runs(along, rise, told, s_fore, s_com, reach, hold):
    """Each chosen tread's run (m) without computing sweep heights or landings."""
    _cells, a, b, _on, _lo, _hi, pick, any_ = _pick(along, rise, told, s_fore, s_com, reach, hold)
    return any_ * np.where(pick, (b - a)[None, :], 0.0).sum(axis=1) + BIG * (1.0 - any_)


def footholds(along, rise, told, s_meet, s_fore, s_now, s_com, *, reach, hold, gap, step):
    """Each swing's landing along a floor told the robot (`along`, `rise`, `told` breakpoints) moved onto
    the flat tread nearest where it will touch down (`s_fore`) that its whole sole fits within the robot's
    reach (`s_com` +- `reach`), the tread chosen as it left kept (`hold`, -1 none), the landing
    that tread's point nearest its natural one (`s_meet`) drawn to the tread's own end by how near
    that end lies within a `step` (m, the robot's centre's travel a step) - its own: where the robot's reach ends
    the band, a long tread or a level floor, the landing is its natural one (drawn toward the reach's end, every
    landing over 0.10 m ahead of the centre went 3 to 5 cm on and a shorter one not: the told walk limped, a sole
    0.32 to 0.39 m ahead of the other and that one 0.14 to 0.25 in turn, and went 0.83 m/s asked 1.17 where the
    untold walk goes 1.2); the highest floor between each sole
    (`s_now`) and its landing; the landing's height over the floor felt (`gap` the told floor's
    over it); each tread's run; the tread landed on (-1 none). Nothing told, or no tread in reach,
    the landings as they are and the floor level."""
    cells, a, b, on, lo, hi, pick, any_ = _pick(along, rise, told, s_fore, s_com, reach, hold)
    lo_k = np.where(pick, lo[None, :], 0.0).sum(axis=1)
    hi_k = np.where(pick, hi[None, :], 0.0).sum(axis=1)
    drawn = clip(s_meet, lo_k, hi_k)
    pull = (hi_k < s_com + reach) * clip(1.0 - (hi_k - drawn) / np.maximum(step, TINY), 0.0, 1.0)
    s_new = s_meet + any_ * (drawn + (hi_k - drawn) * pull - s_meet)
    span_lo, span_hi = np.minimum(s_now, s_new) - HALF_M, np.maximum(s_now, s_new) + HALF_M + TOE_M
    over = on[None, :] & (b[None, :] >= span_lo[:, None]) & (a[None, :] <= span_hi[:, None])
    ends = np.maximum(_interp(span_lo, along, rise, told), _interp(span_hi, along, rise, told))
    top = any_ * (np.maximum(np.max(np.where(over, rise[:-1][None, :], -BIG), axis=1), ends) + gap) - BIG * (1.0 - any_)
    land = any_ * (np.where(pick, rise[None, :-1], 0.0).sum(axis=1) + gap)
    run = any_ * np.where(pick, (b - a)[None, :], 0.0).sum(axis=1) + BIG * (1.0 - any_)
    cell = any_ * np.where(pick, cells[None, :], 0.0).sum(axis=1) - (1.0 - any_)
    return s_new, top, land, run, cell


def brinks(along, rise, told, s_now, s_new):
    """(where each swing's sole is held till it clears the floor on its way, m along a floor told: its toes
    MARGIN_M short of the first riser up between where it is (`s_now`) and its landing (`s_new`); its own place with
    none - nothing told, a level way, or its toes at the riser already -, whether there is one). Held where it was (`landings.guarded`), a sole
    that trailed the hips rose there by its knee folding back: its ankle stood at its stop with the sole 0.117 m up,
    under a 0.15 m tread's clearance, and it was never let go (findings/stairs.md)."""
    cells = np.arange(len(along) - 1, dtype=float)
    riser = (cells < told - 1.0) & (along[1:] - along[:-1] < TINY) & (rise[1:] - rise[:-1] > TINY)
    ahead = riser[None, :] & (along[None, :-1] > s_now[:, None]) & (along[None, :-1] <= s_new[:, None] + HALF_M + TOE_M)
    first = np.min(np.where(ahead, along[None, :-1], BIG), axis=1)
    return np.where(first < BIG, clip(first - HALF_M - TOE_M - MARGIN_M, s_now, np.maximum(s_now, s_new)), s_now), 1.0 * (first < BIG)


def risers(along, rise, told):
    """Which of a told floor's breakpoints are risers up."""
    cells = np.arange(len(along) - 1, dtype=float)
    return (cells < told - 1.0) & (along[1:] - along[:-1] < TINY) & (rise[1:] - rise[:-1] > TINY)


def highest(along, rise, told, lo, hi):
    """The highest tread told that lies from `lo` to `hi`, m along the floor told, the last run on past its end; 0 with nothing told."""
    cells = np.arange(len(along) - 1, dtype=float)
    ends = np.where(cells == told - 2.0, BIG, along[1:])
    on = (cells < told - 1.0) & (ends > lo) & (along[:-1] < hi) & (ends - along[:-1] > TINY)
    return (told > 0.0) * np.maximum(np.max(np.where(on, rise[:-1], -BIG)), -BIG * (1.0 - 1.0 * on.any()))


def floor_at(along, rise, told, s):
    """A told floor's height under each `s` (m along it): the tread's it lies on, its ends' past them,
    0 with nothing told."""
    a_end, r_end = _last_of(along, told), _last_of(rise, told)
    x = clip(s, along[0], a_end)[:, None]
    on = (np.arange(len(along) - 1, dtype=float) < told - 1.0)[None, :] & (along[None, :-1] <= x) & (x < along[None, 1:])
    return (told > 0.0) * (np.sum(np.where(on, rise[None, :-1], 0.0), axis=1) + (1.0 - on.any(axis=1)) * r_end)


def floor_mean(along, rise, told, s0, s1):
    """A told floor's mean height from `s0` to `s1` (m along it): its cells' integral, its ends'
    heights past them; 0 with nothing told."""
    a_end, r_end = _last_of(along, told), _last_of(rise, told)
    on = np.arange(len(along) - 1, dtype=float) < told - 1.0
    s = np.array([s0, s1])
    x = clip(s, along[0], a_end)[:, None]
    area = (rise[0] * np.minimum(s - along[0], 0.0) + r_end * np.maximum(s - a_end, 0.0)
            + np.sum(on[None, :] * rise[None, :-1] * (clip(x, along[None, :-1], along[None, 1:]) - along[None, :-1]), axis=1))
    return (told > 0.0) * (area[1] - area[0]) / (s1 - s0)
