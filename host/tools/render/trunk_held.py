"""The pelvis's frame read whole by the FE: plates, keel and sides on the hips' carbon rings.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_bought python -X utf8 tools/render/trunk_held.py [--lattice]
    trunk_held.read()       # {'trunk frame plate a': margin, ..., 'ring': (p99 MPa, most MPa, carbon's allowable)}
    trunk_held.cased()      # [{piece: (margin, where mm, margin up its layers, where)}], a row a load case
    trunk_held.graded()     # {'trunk frame plate a': (its share filled, grams, its room's), ..., 'margin', 'rounds'}

The frame as drawn (`trunk_clamped.links`' pelvis, both sides) and the yaw drives' keepers and carbon rings
(`hip_clamped`) are voxelled together at H_M, each side's carbon web (`trunk_room.WEB_M`) by the share of a voxel
its sheet fills; the frame is held where the keepers are - the drives' still sides -,
the ring mounted in it at the carbon's modulus by the share of each voxel its 2 mm wall fills, and the trunk's
loads laid on it: each of the trunk's cases (`trunk_laid.cases`) its rods' pulls (`trunk_laid.pulled`) on the one
carbon rod through the frame, whose ends are their pins - the frame round it one patch -, and their sum and twist
back on the yoke's eyes, and the spine's axial and torsion on the eyes. A piece's margin is
the printed polymer's allowable over its own principal stress, and ACROSS of it over the stress up its own layers
- the plates lie flat up y, the keel and sides stand up x -, the patches and the keepers not read. `graded` makes
the same frame shells round lattices graded by those loads (`lattice.graded`), each piece's walls stood up its own
layers' way: what each then weighs of its room all solid is what the build states it printed at (`[frame] lattice`).
"""
import functools
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The voxel, m; the box the pelvis is read in (the pelvis's frame), m.
H_M, LO, HI = 0.003, (-0.176, 0.055, -0.113), (0.176, 0.217, 0.083)
#: Each piece's label, and which way its layers lie up (an axis of the box: the plates up y, the frame up x).
LABELS = {'trunk frame plate a': (1, 1), 'trunk frame plate b': (2, 1), 'trunk frame plate c': (3, 1),
          'trunk frame keel': (4, 0), 'trunk frame side': (7, 0)}
KEEPER, RING, WEB = 5, 6, 8
#: The percentile a carbon's stress is told at beside its most - the rings', the webs' -: what their drawn corners
#: do not set.
TOLD_AT = 99


@functools.lru_cache(maxsize=1)
def _voxels():
    """(label [shape], the grid, the joint (3,), the hip (3,), the share of each voxel the sides' carbon webs fill
    [shape]): every piece's voxels, the ring's claiming first; a web's where no print stands WEB, its share of a
    printed voxel that voxel's own."""
    import numpy as np
    from tools.render import elbow_mount as em, hip_clamped as hc, knee_mount as km, roomed
    from tools.render import trunk_clamped as tc, trunk_laid as tl
    j, hip = (np.asarray(v, float) for v in tl.joint())
    mirror = np.array((-1.0, 1.0, 1.0))
    pelvis, hips = tc.links()['pelvis'], hc.links()['pelvis']
    parts = [(RING, [(t + hip, c) for t, c in hips['yaw band']]),
             (KEEPER, [(t + hip, c) for t, c in hips['yaw still'] if tuple(c) == em.FRAME])]
    parts += [(LABELS[('trunk ' + n).replace(' right', '')][0], [(t + (0.0, j[1], j[2]), c) for t, c in tris])
              for n, tris in pelvis.items() if n.startswith('frame ') and ('trunk ' + n).replace(' right', '') in LABELS]
    grid = roomed.Grid(np.array(LO), np.array(HI), H_M)
    label = np.zeros(grid.shape, np.int8)
    for k, tris in parts:
        for side in ((tris,) if k not in (RING, KEEPER) else (tris, [((t * mirror)[::-1], c) for t, c in tris])):
            g = roomed.Grid(np.array(LO), np.array(HI), H_M)
            g.mark(km.points(side, 0.001))
            label[g.closed() & (label == 0)] = k
    plate = _webbed(grid, [(t + (0.0, j[1], j[2]), c) for n in ('eye web', 'eye web right') for t, c in pelvis[n]])
    label[(label == 0) & (plate > 0.0)] = WEB
    return label, grid, j, hip, plate


def _webbed(grid: Any, sheet: list[Any]) -> Any:
    """[shape]: the share of each voxel of `grid` the sides' carbon webs `sheet` [(tri, colour)] fill - a voxel
    the sheet's outline holds, by how much of its width across x the sheet's thickness takes."""
    import numpy as np
    from tools.render import knee_mount as km, roomed
    g = roomed.Grid(np.array(LO), np.array(HI), H_M)
    g.mark(km.points(sheet, 0.001))
    across = np.abs(np.array([t for t, _c in sheet], float)[..., 0])
    x = np.abs(grid.centres()[0])
    return g.closed() * np.clip(np.minimum(x + 0.5 * H_M, across.max()) - np.maximum(x - 0.5 * H_M, across.min()),
                                0.0, H_M) / H_M


def case() -> tuple[dict[str, Any], Any]:
    """(the `topo` case of the frame on its keepers, the label of each of its voxels [bed]): the bed's axes
    (across, up, deep) are the box's (z, x, y)."""
    import numpy as np
    from scipy import ndimage
    from machine.body import structural
    from tools.render import hip_clamped as hc, knee_loads as kl, trunk_clamped as tc, trunk_laid as tl
    from tools.render import trunk_rods as tr, trunk_shaped as ts
    label, grid, j, hip, plate = _voxels()
    x, y, z = grid.centres()
    union = label > 0
    labelled: Any = ndimage.label(union)
    joined = labelled[0]
    keep = np.isin(joined, np.unique(joined[(label == KEEPER) & (joined > 0)]))
    frame = np.isin(label, (4, 7, WEB)) & keep
    xx, yy, zz = 1e3 * (x - j[0]), 1e3 * (y - j[1]), 1e3 * (z - j[2])
    ball = 1e3 * np.array(tl.BALL)
    eyes = (np.hypot(yy, zz) <= 1e3 * tc.PIN_R + ts.ROUND_MM) & (np.abs(xx) >= 1e3 * tc.ARM_X) & frame
    boss = (np.hypot(yy - ball[1], zz - ball[2]) <= 1e3 * tr.PIN_R[0] + ts.ROUND_MM) & frame   # round the one rod
    turn = np.array(((0.0, 0.0, 1.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)))
    bed = lambda a: np.transpose(a, (2, 0, 1))
    load = ts.loader(turn, turn @ (1e3 * (np.array(LO) - j)))
    pins, none, mid = (ball, ball * (-1.0, 1.0, 1.0)), np.zeros(3), ball * (0.0, 1.0, 1.0)

    def holding(pose, moment):                           # the rods' pulls on their bosses, back on the eyes
        pulls = tl.pulled(pose[0], pose[1], moment)
        if pulls is None:                                # a pose its rods cannot hold: no case of it
            return []
        way = tl.turn(*pose)[0] @ np.array((0.0, 1.0, 0.0))
        twist = sum(np.cross(pin, f) for pin, f in zip(pins, pulls)) @ way * way
        borne = sum(np.cross(pin - mid, f) for pin, f in zip(pins, pulls))     # the rod stiff: one patch, both pulls
        return [load(bed(boss), sum(pulls), borne, mid), load(bed(eyes), -sum(pulls), -twist, none)]
    spine = kl.loads('spine')
    loads = [got for got in (holding(pose, mo) for pose, mo in tl.cases()) if got]
    loads.append([load(bed(eyes), (0.0, -spine['axial'], 0.0), (0.0, spine['torsion'], 0.0), none)])
    ring = (label == RING) & keep                        # the carbon wall's share of each ring voxel, 4^3 samples
    band = np.array([t for t, _c in hc.links()['pelvis']['yaw band']], float).reshape(-1, 3)
    r_in, r_out = (f(np.hypot(band[:, 0], band[:, 2])) for f in (np.min, np.max))
    y_lo, y_hi = hip[1] + band[:, 1].min(), hip[1] + band[:, 1].max()
    share, sub = np.zeros(int(ring.sum())), (np.arange(4) + 0.5) / 4.0 - 0.5
    for dx in sub:
        for dy in sub:
            for dz in sub:
                px, py, pz = x[ring] + dx * H_M, y[ring] + dy * H_M, z[ring] + dz * H_M
                rr = np.hypot(np.abs(px) - hip[0], pz - hip[2])
                share += ((rr >= r_in) & (rr <= r_out) & (py >= y_lo) & (py <= y_hi)) / 64.0
    mounted = np.zeros(grid.shape)
    mounted[ring] = 1e3 * structural.CARBON[0] * share
    mounted[label == WEB] = 1e3 * structural.CARBON[0] * plate[label == WEB]
    own = union & keep & ~np.isin(label, (RING, WEB))
    c: dict[str, Any] = {
        'name': 'pelvis frame', 'room': bed(own), 'kept': bed((label == KEEPER) | eyes | boss) & bed(own),
        'held': bed((label == KEEPER) & own), 'loads': loads, 'h': 1e3 * H_M, 'share': 1.0, 'extruded': False,
        'plated': bed(np.where(np.isin(label, (4, 7)), 1e3 * structural.CARBON[0] * plate, 0.0)),
        'mounted': bed(mounted),                        # a plate's layers lie up the bed's deep, the rest's up its up
        'ways': bed(np.where(np.isin(label, [k for k, up in LABELS.values() if up == 1]), 2, 1).astype(np.int8))}
    return c, bed(label)


@functools.lru_cache(maxsize=1)
def _solved() -> dict[str, Any]:
    """The frame's case meshed and solved once, each of its loads' displacements kept: what `read` and `cased`
    read their stresses off."""
    import numpy as np
    from machine.body import structural
    from tools.render import knee_topo as kt, topo, topo_solve
    c, label = case()
    mesh, basis, cells, fixed, loads = topo.meshed(c)
    e0 = 1e3 * structural.PAHT_CF[0]
    own, stiff = topo.own_voxels(c, cells)
    free, k0 = np.setdiff1d(np.arange(basis.N), fixed), kt.unit(c['h'])
    young = np.where(own, e0 + c['plated'][tuple(cells.T)], stiff)       # a printed voxel a web shares is both
    moved = topo_solve.moved(basis, k0, young, loads, free, [None] * len(loads))
    return {'case': c, 'mesh': mesh, 'basis': basis, 'cells': cells, 'fixed': fixed, 'loads': loads, 'own': own,
            'k0': k0, 'young': young, 'e0': e0, 'moved': moved, 'pid': label[tuple(cells.T)],
            'kept': c['kept'][tuple(cells.T)]}


def _margins(w, got, where=False):
    """{piece: its margin} of stresses `w` on the solved frame `got` - the printed polymer's allowable over its
    principal stress, ACROSS of it over the stress up its own layers -, or, with `where`, {piece: (margin, the
    voxel it is read at (x, y, z) mm in the pelvis's frame, the margin up its layers, that one's voxel)}."""
    import numpy as np
    from machine.body import structural
    from tools.render import knee_topo as kt
    allow, out = structural.PAHT_CF[2], {}

    def at(k):                                           # the bed's (across, up, deep) are the box's (z, x, y)
        z, x, y = got['cells'][k]
        return tuple(round(1e3 * (lo + (q + 0.5) * H_M), 1) for lo, q in zip(LO, (x, y, z)))
    for name, (k, up) in LABELS.items():
        sel = np.flatnonzero(got['own'] & ~got['kept'] & (got['pid'] == k))
        if len(sel):
            column = {0: 3, 1: 2}[up]
            a, b = sel[np.argmax(w[sel, 0])], sel[np.argmax(w[sel, column])]
            along, across = float(allow / w[a, 0]), float(kt.ACROSS_SHARE * allow / w[b, column])
            out[name] = (round(along, 2), at(a), round(across, 2), at(b)) if where else round(min(along, across), 2)
    return out


@functools.lru_cache(maxsize=1)
def read():
    """{piece: its margin}, and 'ring', 'web': (p99, most, allowable) MPa of the carbon rings' and the sides'
    carbon webs' principal stress."""
    import numpy as np
    from machine.body import structural
    from tools.render import knee_topo as kt
    got = _solved()
    moved = got['moved']
    w = kt.stresses(got['basis'], got['mesh'], got['k0'], got['young'], got['loads'], got['fixed'], got['case']['h'],
                    e0=got['e0'], moved=moved + [-u for u in moved])
    out = _margins(w, got)
    ring = got['pid'] == RING
    if ring.any():
        mpa = w[ring, 0] * structural.CARBON[0] / structural.PAHT_CF[0]
        out['ring'] = (round(float(np.percentile(mpa, TOLD_AT)), 1), round(float(mpa.max()), 1), structural.CARBON[2])
    web = (got['pid'] == WEB) | (got['case']['plated'][tuple(got['cells'].T)] > 0.0)
    if web.any():                                        # the sheet strains as the print it is bonded on
        mpa = w[web, 0] * structural.CARBON[0] / structural.PAHT_CF[0]
        out['web'] = (round(float(np.percentile(mpa, TOLD_AT)), 1), round(float(mpa.max()), 1), structural.CARBON[2])
    return out


def cased():
    """[{piece: (margin, where, the margin up its layers, where)}], a row each load of the frame's case in turn
    (`case`: the trunk's cases as `trunk_laid.cases` has them, then the spine's), either way round: which case
    stresses which piece the most, and at which voxel - what a redraw of the frame is aimed at."""
    from tools.render import knee_topo as kt
    got = _solved()
    return [_margins(kt.stresses(got['basis'], got['mesh'], got['k0'], got['young'], [load], got['fixed'],
                                 got['case']['h'], e0=got['e0'], moved=[u, -u]), got, True)
            for load, u in zip(got['loads'], got['moved'])]


@functools.lru_cache(maxsize=1)
def graded(log=None):
    """{piece: (the share of its room it fills, its grams, its room's all solid - both sides'), 'margin': what the
    frame then carries, 'rounds'}: the frame a shell round a lattice graded by the trunk's loads, each piece's
    walls up its own layers' way, each column till it carries them the build's reserve over (`[frame] reserve`)."""
    from machine.body import mechatronics
    from tools.render import knee_topo as kt, lattice
    c, label = case()
    got = lattice.graded(c, log=log, reserve=float(mechatronics.robot().get('frame', {}).get('reserve', 1.0)))
    gram = c['h'] ** 3 * 1e-9 * kt.DENSITY * 1e3
    out: dict[str, Any] = {'margin': round(float(got['margin']), 3), 'rounds': int(got['rounds'])}
    for name, (k, _up) in LABELS.items():
        own = (label == k) & c['room']
        if own.any():
            filled, room = float(got['fill'][own].sum()) * gram, float(own.sum()) * gram
            out[name] = (round(filled / room, 3), round(filled, 1), round(room, 1))
    return out


if __name__ == '__main__':
    from tools.dev import background
    background.guarded(10.0, alone=True)
    print(graded(log=print) if '--lattice' in sys.argv[1:] else read())
