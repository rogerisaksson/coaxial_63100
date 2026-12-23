"""A leg's drives' rows on its sole alone: the floor's push read off the pelvis's own rows.

    laid = stance.of(lay)                                # which drives, soles and limbs: laid once a layout
    stance.under(lay, got, frames, out, only)            # (n, driven, P) what the floor's push turns each drive by
    stood = stance.stood(lay, ys, stop_deg, every, pad)  # (N, driven) where a leg's sole alone bears the robot

A drive's row (`sysid.rows`) holds while nothing but its motor turns its joint: a leg in swing. On one sole the
floor pushes too, and the robot's six pelvis rows (`regressor.in_c`'s last) say that push whole - the one
thing outside the robot there is -, a force and its moment about the pelvis's origin, world. The push's moment
about a hinge's anchor along the hinge's axis is what the floor turns that hinge by: a stance leg's drive's
torque is its row less that, in the same columns. On both soles the pelvis's rows say only their sum, on a
hand or a seat besides nothing of a sole's: neither is read here, nor an ankle's pair (`laid`). Such a row
tells the loads and its own drive's torque an amp, no friction (`wear.windowing`). The arithmetic is
identify_stance.c's (`tools.cores.identify`), `under_py` and `stood_py` its twins where this host builds none.
"""
import math

from machine import blas
from machine.body import peripherals
from machine.identify import campaign
from machine.moves import leap
from machine.senses import edge

#: The soles' segments by side, `edge.LOAD`'s order; the layouts' own, by where each stands, the latest KEPT.
SOLES = (('left_foot', 'left_toes'), ('right_foot', 'right_toes'))
LAID: dict = {}
KEPT = 8


def laid(lay):
    """{side (driven,) the sole a drive is read on, -1 none; sole (skin,) the side a segment is the sole of, -1
    none; hinge (driven,) a read drive's hinge, -1 none; limb (driven, joints); lo, hi (joints,)} of a layout:
    a leg's drives - those whose limb's skin has a foot -, but a parallel pair's, an ankle and its roll, their
    two boards' currents the first's share plus or less the second's: on the sole the roll read a tenth off
    as built. The ankle read three quarters of a torque lost past its gearbox - its rotor's inertia and friction,
    a third of its torque there, are whole then, where a torque an amp lost scales them too -, and what
    that left unsaid the filter laid on the hands' loads."""
    import numpy as np
    skin = np.asarray(lay['skin'], bool)
    paired = [joint for pair in peripherals.mujoco()['pairs'] for joint in pair]
    side, sole = np.full(len(lay['driven']), -1, np.int8), np.full(len(edge.SKIN), -1, np.int8)
    for k, names in enumerate(SOLES):
        side[skin[:, edge.SKIN.index(names[0])] & ~np.isin(lay['joint'], paired)] = k
        sole[[edge.SKIN.index(name) for name in names]] = k
    return {'side': side, 'sole': sole, 'hinge': np.where(side >= 0, lay['driven'], -1).astype(np.int32),
            'limb': np.ascontiguousarray(lay['limb'], dtype=np.uint8),
            'lo': np.ascontiguousarray(lay['lo'], dtype=np.float64),
            'hi': np.ascontiguousarray(lay['hi'], dtype=np.float64)}


def of(lay):
    """`laid` of the layout `lay`, laid once: kept while the layout stands, the latest KEPT."""
    kept = LAID.get(id(lay))
    if kept is None or kept[0] is not lay:
        while len(LAID) >= KEPT:
            del LAID[next(iter(LAID))]
        kept = LAID[id(lay)] = (lay, laid(lay))
    return kept[1]


def under_py(lay, got, frames, out, only):
    """`under` in numpy, identify_stance.c's twin: `out` (n, driven, P) what the floor's push turns each read
    drive by, in `got`'s columns - the pelvis's rows' moment about the drive's hinge's anchor along its
    axis; a drive not read, or not of `only` (driven,), is left as it stands."""
    import numpy as np
    xpos, xmat, axis, anchor = frames
    n_h = len(lay['hinge'])
    force = got[:, n_h:n_h + 3]
    turn = blas.einsum('nij,njc->nic', xmat[:, 0], got[:, n_h + 3:n_h + 6])
    hinge = of(lay)['hinge']
    for i in np.flatnonzero((hinge >= 0) & np.asarray(only, bool)):
        h = hinge[i]
        arm = xpos[:, 0] - anchor[:, h]
        out[:, i] = blas.einsum('ni,nic->nc', axis[:, h], turn + np.cross(arm[:, :, None], force, axis=1))
    return out


def under(lay, got, frames, out, only):
    """`out` (n, driven, P) what the floor's push turns each read drive of `only` (driven,) by, in the columns of
    `got` (`regressor.in_c`'s rows at `frames`, `regressor.posed`'s): identify_stance.c's, else `under_py`."""
    from tools.cores import identify
    done = identify.under(of(lay)['hinge'], got, frames, out, only)
    return out if done else under_py(lay, got, frames, out, only)


def stood_py(lay, ys_arr, hit, margin, every, span):
    """`stood` in numpy, identify_stance.c's twin."""
    import numpy as np
    laid_ = of(lay)
    at = np.arange(0, len(ys_arr) - 1, every)
    touch = np.any(ys_arr[:, edge.TOUCH].reshape(len(ys_arr), -1, 3) != 0.0, axis=2)
    off = np.zeros((len(ys_arr), len(laid_['side'])), bool)
    for k in range(len(SOLES)):
        other = touch[:, laid_['sole'] != k].any(axis=1) | (ys_arr[:, edge.LOAD][:, k] < leap.TOUCH_N)
        off[:, laid_['side'] == k] = other[:, None]
    off |= np.asarray(hit, bool) | (laid_['side'] < 0)
    cs = np.vstack([np.zeros((1, off.shape[1]), int), np.cumsum(off, axis=0)])
    clear = (cs[np.minimum(at + span + 1, len(off))] - cs[np.maximum(at - span, 0)]) == 0
    q = ys_arr[at, edge.Q]
    near = (q < laid_['lo'] + margin) | (q > laid_['hi'] - margin)
    return clear & ~(blas.mm(near.astype(int), laid_['limb'].T.astype(int)) > 0)


def stood(lay, ys, stop_deg, every=1, pad=None):
    """(N, driven) where a leg's drives' rows of `ys` (`sysid.rows`' arrays, every `every`th) hold on its sole:
    within `pad` steps (`every` by default) that sole bears a touch's load (`leap.TOUCH_N`) and nothing else
    of the robot's skin is touched, none of the leg's joints within `stop_deg` of a stop, no self-overlap
    (`sysid.free`'s): identify_stance.c's, else `stood_py`."""
    from tools.cores import identify
    span, margin = every if pad is None else max(every, int(pad)), math.radians(stop_deg)
    hit = campaign.self_hit(lay, ys)
    got = identify.stood(of(lay), ys, hit, (margin, leap.TOUCH_N), (every, span),
                         (edge.TOUCH.start, edge.LOAD.start, edge.Q.start))
    return stood_py(lay, ys, hit, margin, every, span) if got is None else got
