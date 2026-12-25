"""Dock stage-fitting layout class (`_Laying`) extracted from `machine.way.dock`."""
import math

from machine import libm
from machine.body import footprint
from machine.eyes import voxels
from machine.law import modal, se2
from machine.way import wayfinder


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
