"""The pelvis's room for the trunk's yoke, and the yoke framed in it over the hips' plates.

    got = trunk_room.room()        # {'room': bool [x, y, z], 'lo': (3,) m, 'h': m}, the pelvis's frame
    lay = trunk_room.plates()      # {'keel': [(x0, x1, loops)], 'side': [...]}: each slab's x's, its sketches (y, z)
    parts = trunk_room.parts()     # {'frame <name>': [(tri, colour)]} the trunk's joint's frame, both sides

What stands round the pelvis's yoke: the hips' yaw drives - band, guard, lid, a drum at each slice of its height
as wide as its parts there - and their leads and pipes; what the hips' links sweep through the poses the
scenarios ask (`hip_laid.POSED`, a cell more each way) and each yaw drive's hose over its yaw; the chest - its
drives, yokes, cranks and rods, the cross but its pitch pin, which the yoke's eyes hold - over the trunk's travel.
The room keeps AIR_M off all of it and no farther back than the rods' pins' seats; worked out once a build and
kept (`roomed.kept`), as every source it reads stands.
The yoke stands on the pelvis's plates round the yaw drives' housings (`trunk_plates`), over their top: a stack
of flat slabs printed on their faces - no overhang -, each as thick as its x's: the keel across the middle under
the chest's rings, then a side's slabs out to the rods' forks. The room measures, sketches shape: a slab is
convex polygons drawn inside the room over the plates through all its x's (`roomed.cover`) - round the eye on the
pitch pin and round the rod's pin's seat with what room they stand in -, each stood up the slab's x's a
prism, the prisms one CAD solid (`cad`); no outline is traced off the voxels.
"""
import functools
import itertools
from typing import Any

from tools.render import roomed

#: The room's voxel, m; the air the yoke keeps off what moves and what stands, m; the poses the chest is swept
#: through, across its roll and its pitch; how much wider each pose's parts are filled on, m; the yoke's
#: prints, the middle's and a side's.
H_M, AIR_M, ROLLS, PITCHES, PAD_M = 0.003, 0.002, 7, 12, 0.12
#: The yaw the hips' links are swept through round their bands, deg: the scenarios' with a cell more.
YAWED = (-40.0, 35.1)
NAMES = ('keel', 'side')
#: The box's floor under the yaw drives' bands' foot; how densely a part is sampled; a slice of the yaw drive's height
#: and what of it is looked at from a millimetre under it, m.
UNDER_M, STEP_M, SLICE_M, SEEN_M = 0.006, 0.002, 0.002, 0.003
#: A sketch's corners' round, m; a box larger than the yoke each way - a slab's run out past the others, the plates'
#: top cut off under -, mm.
CORNER_M, CUT_MM = 0.003, 400.0
#: A side's slab's thickness, m; the least share of a slab's room a sketch more must add, and a slab's sketches
#: at the most.
SLAB_M, MARGINAL, SKETCHES = 0.006, 0.0, 80
#: The carbon sheet a side's web is cut of, m thick: bonded between the keel's end and the side's bed, cut to
#: the side's inner slab's sketches. Behind the eye the chest's rear yoke sweeps a notch into the side (rolled
#: and bowed back): the neck left under it carries the trunk's twist to the keel, and all printed it read 0.76
#: of that - a relief at the notch's root 0.55, the neck's section is what it lacks -, 0.97 on a 2 mm sheet.
WEB_M = 0.003


def stated():
    """Whether the build's pelvis's yoke is a frame of plates out of its room (`[trunk] yoke`)."""
    from machine.body import mechatronics
    return mechatronics.robot().get('trunk', {}).get('yoke') == 'frame'


def drawn(parts):
    """`parts` [(name, its triangles)] as a key holds them: each one's name and its triangles to the micrometre."""
    import numpy as np
    return [part for name, tris in sorted(parts, key=lambda row: row[0]) if tris
            for part in (name, np.round(np.array([t for t, _c in tris], float), 6).tobytes())]


def hips():
    """[(link and name, triangles)] of the hips' links as they are drawn (`hip_clamped.links`)."""
    from tools.render import hip_clamped
    return [('%s %s' % (link, name), tris) for link, got in hip_clamped.links().items() for name, tris in got.items()]


def _sources():
    """The text of every module the room is worked out of, a fingerprint of the build's spec beside, and what
    they draw - the hips' links and the chest at rest, each part's triangles to the micrometre: a part another
    module draws for them moves the room as well, and its text is not among these."""
    import inspect
    import pathlib
    from machine.body import mechatronics
    from tools.render import chest_plate, hip_clamped, hip_crossed, hip_frame, hip_laid, hip_thigh, hung, knee_clamped
    from tools.render import trunk_clamped, trunk_laid, trunk_rods, trunk_yokes
    mods = (hip_clamped, hip_crossed, hip_frame, hip_laid, hip_thigh, hung, knee_clamped, chest_plate, trunk_clamped, trunk_laid,
            trunk_rods, trunk_yokes, roomed)
    own = (box, _drummed, _posed, _filling, _work)
    return [pathlib.Path(inspect.getfile(m)).read_bytes() for m in mods] + [inspect.getsource(f) for f in own] + [
        H_M, AIR_M, ROLLS, PITCHES, PAD_M, UNDER_M, STEP_M, SLICE_M, SEEN_M, mechatronics.cache_id(), repr(mechatronics.robot())] + drawn(
            hips() + [('%s %s' % key, tris) for key, tris in trunk_clamped.moved().items()])


def box():
    """(lo, hi) of the room's box, the pelvis's frame, m: the rods' pins across, the yaw drives' bands' foot to the
    eyes' top, the pins' seats behind to the web's face ahead."""
    from tools.render import hip_laid as hl, trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    (j, hip), ball = tl.joint(), tl.BALL
    foot = hip[1] + hl.stacks()['yaw']['motor'][0]
    back = ball[2] - 2.0 * tc.PIN_EYE
    across = ball[0] - tr.LEAN_M + 0.010
    return (-across, foot - UNDER_M, back), (across, j[1] + tc.EYE_R + 2.0 * H_M, tc.WEB_Z[1])


def _drummed(grid, body, hip):
    """[x, y, z]: the voxels of the yaw drives' drums, either side: at each SLICE_M of their height as wide about their
    axis through `hip` as the drive's points `body` (n, 3) reach there."""
    import numpy as np
    x, y, z = grid.centres()
    out = np.zeros(grid.shape, bool)
    for y0 in np.arange(body[:, 1].min(), body[:, 1].max(), SLICE_M):
        at = body[(body[:, 1] >= y0 - 0.001) & (body[:, 1] < y0 + SEEN_M)]
        if len(at):
            reach = float(np.hypot(at[:, 0] - hip[0], at[:, 2] - hip[2]).max())
            out |= ((np.hypot(np.abs(x) - hip[0], z - hip[2]) <= reach) & (y >= y0) & (y < y0 + SLICE_M))
    return out


def _posed():
    """[(yaw, roll, pitch)] deg, sorted: the poses the scenarios ask of a hip (`hip_laid.POSED`), every second cell and the
    last, each at its roll's and its yaw's ends, a cell more each way, and their middles."""
    from tools.render import hip_laid as hl
    cells, around, poses = sorted(hl.POSED), 5, set()
    for cell in cells[::2] + [cells[-1]]:
        r0, r1, y0, y1 = hl.POSED[cell]
        poses |= {(float(w), float(r), float(cell)) for r in (r0 - around, 0.5 * (r0 + r1), r1 + around)
                  for w in (y0 - around, 0.5 * (y0 + y1), y1 + around)}
    return sorted(poses)


def _filling(lo, hi, pad, shape):
    """(occupied [x, y, z], what fills a pose's `parts` [(n, 3)] into it, a side's and its mirror's unless not `mirrored`):
    on a box `pad` wider than `lo` to `hi` each way, so a part that crosses the room's faces still closes."""
    import numpy as np
    occupied, mirror = np.zeros(shape, bool), np.array((-1.0, 1.0, 1.0))
    cut = tuple(slice(int(round(pad / H_M)), int(round(pad / H_M)) + n) for n in shape)

    def fill(parts, mirrored=True):
        big = roomed.Grid(lo - pad, hi + pad, H_M)
        for part in parts:                                      # a part at a time: no pose-wide array
            big.mark(part)
            if mirrored:
                big.mark(part * mirror)
        occupied[...] |= big.closed()[cut]
    return occupied, fill


def _work():
    """{'room', 'lo', 'h'}: the room worked out (minutes). Each pose's parts are filled apart (`_filling`): filled
    together, a part's sweep would close round room no pose of it takes."""
    import numpy as np
    from tools.render import hip_clamped as hc, knee_mount as km, trunk_clamped as tc, trunk_laid as tl
    lo, hi = (np.asarray(v, float) for v in box())
    grid = roomed.Grid(lo, hi, H_M)
    pad = H_M * round(PAD_M / H_M)
    j, hip = (np.asarray(v, float) for v in tl.joint())
    near = float(np.linalg.norm(np.clip(hip, lo - pad, hi + pad) - hip)) - 0.010   # turns about the hip, never in
    occupied, fill = _filling(lo, hi, pad, grid.shape)
    pelvis = hc.links()['pelvis']
    fill([np.concatenate([km.points(tris, STEP_M) for tris in pelvis.values() if tris]) + hip])
    body = np.concatenate([np.array([t for t, _c in pelvis[n]], float).reshape(-1, 3)
                           for n in ('yaw still', 'yaw band', 'yaw guard', 'yaw lid')]) + hip
    occupied |= _drummed(grid, body, hip)

    def reaching(name):                                         # a link's points that come as near as the box
        pts = km.points([t for part in hc.links()[name].values() for t in part], STEP_M)
        return pts[np.linalg.norm(pts, axis=1) >= near]
    (yaw, roll, thigh), poses = map(reaching, ('yaw', 'roll', 'thigh')), _posed()
    for w in np.arange(poses[0][0], poses[-1][0] + 0.1, 2.5):   # the yaw's link and hose through the yaw
        fill([np.concatenate([yaw @ hc.turn(float(w), 0.0, 0.0)[0].T,
                              km.points(hc.slung(float(w), 0.0, 0.0), STEP_M)]) + hip])
    for w, r, p in poses:                                       # the roll's link and the thigh at the poses asked
        turn = hc.turn(w, r, p)
        fill([np.concatenate([roll @ turn[1].T, thigh @ turn[2].T]) + hip])
    (r0, r1), (p0, p1) = tl.travel()
    for r, p in itertools.product(np.linspace(r0, r1, ROLLS), np.linspace(p0, p1, PITCHES)):
        fill([km.points(tris, STEP_M) + j for (_link, name), tris in tc.moved(float(r), float(p)).items()
              if name != 'pitch pin' and tris], mirrored=False)     # the chest over the trunk's travel
    return {'room': roomed.free(occupied, H_M, AIR_M), 'lo': grid.lo, 'h': np.array(H_M)}


@functools.lru_cache(maxsize=None)
def room():
    """{'room': bool [x, y, z] the voxels free, 'lo': the box's low corner, 'h': a voxel}, the pelvis's frame, m."""
    return roomed.kept('pelvis', roomed.digest(*_sources()), _work)


def _run():
    """(eye, fork) m, the left side's slabs' run across: from where the room first holds the eye round the pitch
    pin - the keel's half width - out to the rods' forks' inner faces."""
    import numpy as np
    from tools.render import trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    got = room()
    free, lo, h = got['room'], got['lo'], float(got['h'])
    j = tl.joint()[0]
    xs = lo[0] + (np.arange(free.shape[0]) + 0.5) * h
    iy, iz = int((j[1] - lo[1]) / h), int((j[2] - lo[2]) / h)
    return float(min(x for x, col in zip(xs, free) if x >= tc.ARM_X and col[iy, iz])), tl.BALL[0] - tr.LEAN_M


@functools.lru_cache(maxsize=None)
def plates():
    """{'keel': [(x0, x1, loops)], 'side': [(x0, x1, loops), ...]}: the yoke's two prints, their slabs - x's m
    and [(k, 2)] convex sketches (y, z) m (`roomed.cover`) -: the keel across the middle (x from -x1 to x1), in
    the room over the pelvis's plates through all of it below the chest; the left side's (the right its mirror)
    slabs SLAB_M thick from the eyes out to the rods' forks, each in the room through its x's and no wider than
    the slab inside it - it only narrows outward and prints as one on its inner face, an island held by that -, a sketch round
    the rod's pin's seat and one round the eye on the pitch pin with them, as far out as each joins the rest."""
    import numpy as np
    from tools.render import trunk_laid as tl, trunk_plates as tp
    got = room()
    lo, h = got['lo'], float(got['h'])
    j, ball = tl.joint()[0], tl.BALL
    xs, ys = (lo[k] + (np.arange(got['room'].shape[k]) + 0.5) * h for k in (0, 1))
    free = got['room'] & (ys >= tp.stack()[1] - 2.0 * h)[None, :, None]   # down past the plates: cut flush at `solid`
    eye, fork = _run()
    seeds, at = [(ball[1] + j[1], ball[2]), (j[1], j[2])], (lo[1], lo[2])
    out = {'keel': [(0.0, eye, roomed.cover(free[(xs >= 0.0) & (xs <= eye)].all(axis=0), at, h, [], MARGINAL, SKETCHES)[0])],
           'side': []}
    inside, own, wide = np.ones(free.shape[1:], bool), np.flatnonzero((xs >= eye - 1e-9) & (xs - 0.5 * h < fork)), int(round(SLAB_M / h))
    for cells in (own[k:k + wide] for k in range(0, len(own), wide)):       # a slab the voxels it is thick
        loops, inside = roomed.cover(free[cells].all(axis=0) & inside, at, h, seeds, MARGINAL, SKETCHES, not out['side'])
        if not loops:
            break
        out['side'].append((max(float(xs[cells[0]] - 0.5 * h), eye + WEB_M), min(float(xs[cells[-1]] + 0.5 * h), fork), loops))
    return out


def solid(name):
    """The keel, the left side or its web as a CAD solid, mm, the pelvis's frame: each slab's sketches - their corners
    rounded - stood up x from the slab's inner face to the print's far one, prisms fused; the print what every
    slab's prisms hold from that slab outward - a slab stands wholly on the one inside it, to the sketch's own
    lines: the side grows off its inner face on the bed and nothing of it overhangs; cut flush on the pelvis's
    plates' top."""
    import cadquery
    from tools.render import csg_flat, trunk_plates as tp
    cq: Any = cadquery
    eye = _run()[0]                                       # the web: the side's inner slab's sketches, a sheet thick
    slabs = [(eye, eye + WEB_M, plates()['side'][0][2])] if name == 'web' else plates()[name]
    far, near = 1e3 * slabs[-1][1], 0.0
    body: Any = None
    prisms: list[Any]
    for x0, x1, loops in slabs:
        lo = -1e3 * x1 if name == 'keel' else 1e3 * x0
        prisms = [cq.Workplane('YZ', origin=(lo, 0.0, 0.0)).polyline(
            [(1e3 * v, 1e3 * w) for v, w in csg_flat.filleted2d(loop, r=CORNER_M)]).close().extrude(far - lo).val() for loop in loops]
        held = prisms[0].fuse(*prisms[1:]) if len(prisms) > 1 else prisms[0]
        if body is None:
            body, near = held, lo
        else:                                            # inside it the print stays what the slabs before left
            body = body.intersect(held.fuse(cq.Solid.makeBox(lo - near, CUT_MM, CUT_MM, cq.Vector(near, 0.0, -0.5 * CUT_MM))))
    floor = 1e3 * tp.stack()[1]
    body = body.cut(cq.Solid.makeBox(CUT_MM, CUT_MM, CUT_MM, cq.Vector(-0.5 * CUT_MM, floor - CUT_MM, -0.5 * CUT_MM)))
    assert len(body.Solids()) == 1, 'the %s in %d pieces' % (name, len(body.Solids()))
    return cq.Workplane('XY').add(body)


def parts():
    """{'frame keel', 'frame side', 'eye web', 'frame plate a' ... : [(tri, colour)]}: the yoke's prints over the
    pelvis's plates, each side's carbon web (WEB_M) and the plates (`trunk_plates`), the trunk's joint's frame - the
    keel across the middle, each other the left side's and its mirror ('... right')."""
    import inspect
    import numpy as np
    from tools.render import cad, elbow_mount as em, trunk_laid as tl, trunk_plates as tp
    j = tl.joint()[0]
    shift = np.array((0.0, -j[1], -j[2]))
    out = {}
    for name in NAMES:
        tris = cad.drawn('trunk frame ' + name, lambda name=name: solid(name), repr(plates()[name]),
                         inspect.getsource(solid), CORNER_M, CUT_MM, tp.stack())
        out['frame ' + name] = [(t + shift, em.FRAME) for t in tris]
    web = cad.drawn('trunk eye web', lambda: solid('web'), repr(plates()['side'][0]), inspect.getsource(solid), CORNER_M, CUT_MM, tp.stack(), WEB_M)
    out['eye web'] = [(t + shift, em.CARBON) for t in web]
    for name in ('frame side', 'eye web'):
        out[name + ' right'] = [((t * (-1.0, 1.0, 1.0))[::-1], c) for t, c in out[name]]
    return {**out, **tp.parts()}
