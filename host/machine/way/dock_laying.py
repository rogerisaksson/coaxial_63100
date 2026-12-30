"""Dock stage layout (`Laying`) and locked-ajar channel (`ajar_door`) for `machine.way.dock`."""
import math

from machine import libm
from machine.body import footprint
from machine.eyes import voxels
from machine.law import modal, se2
from machine.way import wayfinder

#: Doorway jamb detection bounds (m) and ajar gap multiple of `NOMINAL` for `ajar_door`.
_JAMB_TOP_M, _JAMB_THIN_M, _DOOR_SHUT_M, _DOOR_SPAN_TOL_M = 1.5, 0.25, 0.15, 0.25
_AJAR_GAP_MAX_X, _AJAR_GAP_SLACK_M = 1.2, 0.10


def _ajar_strike_post(hinge_pt, free_pt, span: float, jambs):
    """Find the far strike jamb on `free_pt`'s side of `hinge_pt` matching doorway width `2 * span`."""
    hx, hz = float(hinge_pt[0]), float(hinge_pt[1])
    fx, fz = float(free_pt[0]) - hx, float(free_pt[1]) - hz
    best = None
    for t in jambs:
        cx, _cy, cz = t[1]
        wx, wz = float(cx) - hx, float(cz) - hz
        if wx * fx + wz * fz <= 0.0:
            continue
        wn = math.hypot(wx, wz)
        err_w = abs(wn - 2.0 * span)
        if err_w <= _DOOR_SPAN_TOL_M and (best is None or err_w < best[0]):
            best = (err_w, t, wx, wz, wn)
    return None if (best is None or best[4] < 1e-6) else best[1:]


def _ajar_ends(box, jambs):
    """`(hinge_pt, free_pt, span)` of locked-ajar door `box` relative to `jambs`, else `None` when shut."""
    from machine.way import affordance
    c_d, ax_d, h_d = affordance.footprint(box)
    long_i = 0 if float(h_d[0]) >= float(h_d[1]) else 1
    ux, uz, span = float(ax_d[long_i][0]), float(ax_d[long_i][1]), float(h_d[long_i])
    e0 = (float(c_d[0]) - span * ux, float(c_d[1]) - span * uz)
    e1 = (float(c_d[0]) + span * ux, float(c_d[1]) + span * uz)
    d0 = min(affordance.distance(t, e0) for t in jambs)
    d1 = min(affordance.distance(t, e1) for t in jambs)
    if max(d0, d1) <= _DOOR_SHUT_M:
        return None
    return (e0, e1, span) if d0 <= d1 else (e1, e0, span)


def ajar_door(box, things):
    """`(hn, e_in, n_in, chan_len, ajar_sgn)` straight squeeze channel for a locked-ajar door `box`, else `None`."""
    from machine.way import affordance
    jambs = [t for t in things if t is not box and len(t) >= 4
             and affordance.top(t) > _JAMB_TOP_M and min(float(t[2][0]), float(t[2][2])) < _JAMB_THIN_M]
    ends = _ajar_ends(box, jambs) if jambs else None
    if ends is None:
        return None
    hinge_pt, free_pt, span = ends
    found = _ajar_strike_post(hinge_pt, free_pt, span, jambs)
    if found is None:
        return None
    post, wx, wz, wn = found
    twx, twz = wx / wn, wz / wn
    p_s = affordance.support(post, libm.arctan2(-twx, -twz))
    px_in, pz_in = float(post[1][0]) - twx * p_s, float(post[1][2]) - twz * p_s
    u_free = (free_pt[0] - hinge_pt[0]) * twx + (free_pt[1] - hinge_pt[1]) * twz
    u_post = (px_in - hinge_pt[0]) * twx + (pz_in - hinge_pt[1]) * twz
    if not (wayfinder.CONTORTED - _AJAR_GAP_SLACK_M <= u_post - u_free <= _AJAR_GAP_MAX_X * wayfinder.NOMINAL):
        return None
    r_half = 0.5 * wayfinder.NOMINAL + wayfinder.MARGIN
    e_in = (px_in - r_half * twx, pz_in - r_half * twz)
    e_out = (free_pt[0] + r_half * twx, free_pt[1] + r_half * twz)
    cx, cz = e_out[0] - e_in[0], e_out[1] - e_in[1]
    cn = math.hypot(cx, cz)
    if cn < 1e-6:
        return None
    ninx, ninz = -cx / cn, -cz / cn
    ajar_sgn = 1.0 if ((-ninz) * twx + ninx * twz) >= 0.0 else -1.0
    return libm.arctan2(ninx, ninz), e_in, (ninx, ninz), cn, ajar_sgn


def ways(heading, to):
    """[(way, deg)]: the robot's turns in place from `heading` onto `to` a half turn at most, +1 left, -1 right."""
    return [(w, d) for w in (1.0, -1.0) for d in (math.degrees((w * (to - heading)) % math.tau),) if d <= 180.0 + 1e-6]


class Laying:

    """A dock's laying: the robot's `things` over `floor`, its free `cells`, its walk `far` (m) over them, the stages `outs`
    (m out of a face) it tries, its soles' place `s_dock` (m) on the dock and its `run_in` (m) through a door, else None,
    from `at` (x, z), the robot's place, where told."""

    def __init__(self, things, floor, cells, far, outs, *, s_dock, run_in, arrivals, at=None):
        self.things, self.floor, self.cells, self.far, self.outs = things, floor, cells, far, outs
        self.s_dock, self.run_in, self.arrivals, self.at = s_dock, run_in, arrivals, at

    def gaps(self, poses, h):
        return footprint.gaps(poses, h, self.things, self.floor).min(axis=1, initial=math.inf)

    def turned(self, edge, hn, n, a):
        """(len(outs),) whether the robot's turn onto the dock from arrival `a` at each stage, and a stop's spread nearer the
        face, clears its things: a stop along the face misses toward it as one head on does."""
        import numpy as np
        outs, gaps = self.outs, self.gaps
        heading = hn + math.pi + a
        poses = np.column_stack([edge + outs[:, None] * n, np.full(len(outs), heading)])
        near = np.column_stack([edge + (outs - se2.STOP_SPREAD_M)[:, None] * n, np.full(len(outs), heading)])
        return np.any([np.minimum(gaps(poses, footprint.swept(d, w)), gaps(near, footprint.swept(d, w)))
                       >= wayfinder.MARGIN + footprint.spread(d, w) for w, d in ways(heading, hn)], axis=0)

    def backed(self, edge, hn, n):
        """(len(outs),) whether the robot's walk back from each stage onto the dock leaves its things its skin."""
        import numpy as np
        b = np.arange(self.s_dock, self.outs[-1] + 1e-9, 0.5 * voxels.CELL_M)
        ok = self.gaps(np.column_stack([edge + b[:, None] * n, np.full(len(b), hn)]), footprint.reach('back')) >= wayfinder.MARGIN
        return np.array([bool(ok[b <= s + 1e-9].all()) for s in self.outs])

    def own(self, at, edge, hn, n):
        """The robot's own arrival off facing the face (rad): its bearing from `at` onto the middle stage, head on where
        it stands there."""
        stage = edge + float(self.outs[len(self.outs) // 2]) * n
        dx, dz = float(stage[0]) - float(at[0]), float(stage[1]) - float(at[1])
        heading = libm.arctan2(dx, dz) if math.hypot(dx, dz) > voxels.CELL_M else hn + math.pi
        return se2.wrap_angle(heading - (hn + math.pi))

    def fitting(self, free, edge, hn, n):
        """((len(outs),) the `free` stages the robot backs from and turns at from an arrival on either side, whether
        they are of its own arrival alone): where none clears every arrival, those its turn clears from its own (`own`)
        and `modal.LIST_RAD` either side - its way's own arrival then stages it or none (`dock.staged`)."""
        if self.run_in is not None:
            return free, False
        backed = free & self.backed(edge, hn, n)
        fits, arr, emptied = backed, self.arrivals, False
        for a0, a1 in ((arr[0], None), (arr[1], arr[2]), (arr[3], arr[4])):
            ok = self.turned(edge, hn, n, a0)
            if a1 is not None and (fits & ~ok).any():
                ok = ok | self.turned(edge, hn, n, a1)
            fits = fits & ok
            emptied = not fits.any()
            if emptied:
                break
        if not emptied or self.at is None:
            return fits, False
        own = self.own(self.at, edge, hn, n)
        for a in (own - modal.LIST_RAD, own, own + modal.LIST_RAD):
            backed = backed & self.turned(edge, hn, n, a)
        return backed, True

    def laid(self, row):
        """A dock at `row` (`_places`): {'hn', 'face', 'edge', 'off', 'lat_tol', 'd_stage', 'stage', 'key'}."""
        import numpy as np
        from machine.way import route
        (off, hn, edge, n, lat, rank), cells, far, outs = row, self.cells, self.far, self.outs
        free = np.array([route.cell_free(cells, c) and far[c] < math.inf
                         for c in (route.cell(*(edge + s * n)) for s in outs)], bool)
        if not free.any():
            return {'hn': hn, 'face': tuple(n), 'edge': tuple(edge), 'off': off, 'lat_tol': lat, 'd_stage': None,
                    'stage': tuple(edge), 'key': (True, rank, abs(off), math.inf), 'own': False}
        fits, own = self.fitting(free, edge, hn, n)
        s = float(outs[np.argmax(fits)]) if fits.any() else None
        stage = edge + (s or 0.0) * n
        cell = route.cell(*stage)
        walk = far[cell] if s is not None and route.cell_free(cells, cell) else math.inf
        return {'hn': hn, 'face': tuple(n), 'edge': tuple(edge), 'off': off, 'lat_tol': lat, 'd_stage': s,
                'stage': tuple(stage), 'key': (walk == math.inf, rank, abs(off), walk), 'own': own and s is not None}
