"""The pelvis's room for the trunk's yoke, and the yoke framed in it over the hips' plates.

    got = trunk_room.room()        # {'room': bool [x, y, z], 'lo': (3,) m, 'h': m}, the pelvis's frame
    lay = trunk_room.plates()      # {'keel': [(x0, x1, loops)], 'side': [...]}: each slab's x's, its outlines (y, z)
    parts = trunk_room.parts()     # {'frame <name>': [(tri, colour)]} the trunk's joint's frame, both sides

What stands round the pelvis's yoke: the hips' yaw drives - band, guard, lid, a drum at each slice of its height
as wide as its parts there - and their leads and pipes; what the hips' links sweep through the poses the
scenarios ask (`hip_laid.POSED`, a cell more each way) and each yaw drive's hose over its yaw; the chest - its
drives, yokes, cranks and rods, the cross but its pitch pin, which the yoke's eyes hold - over the trunk's travel.
The room keeps AIR_M off all of it and no farther back than the rods' pins' seats; worked out once a build and
kept (`roomed.kept`), as every source it reads stands.
The yoke stands on the pelvis's plates round the yaw drives' housings (`trunk_plates`), over their top: a stack
of flat slabs printed on their faces - no overhang -, each as thick as its x's: the keel across the middle under
the chest's rings, then a side's slabs out to the rods' forks. A slab's outline is the room over the plates
through all its x's (`roomed.outline`) round what it reaches - the keel under the joint, the side the eyes round
the pitch pin and the pins' line -; each print a CAD solid, its slabs stood up their x's (`cad`).
"""
import functools
import itertools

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
#: A slab's corners' round and its holes', m; a box larger than the yoke each way, cut off under the plates' top, mm,
#: and its half.
CORNER_M, HOLE_CORNER_M, CUT_MM, CUT_HALF_MM = 0.003, 0.002, 400.0, 200.0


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
    from tools.render import hip_clamped, hip_frame, hip_laid, knee_clamped, shoulder_shaped, trunk_clamped
    from tools.render import trunk_laid, trunk_rods, trunk_yokes
    mods = (hip_clamped, hip_frame, hip_laid, knee_clamped, shoulder_shaped, trunk_clamped, trunk_laid, trunk_rods,
            trunk_yokes, roomed)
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
    fill([np.concatenate([km._points(tris, STEP_M) for tris in pelvis.values() if tris]) + hip])
    body = np.concatenate([np.array([t for t, _c in pelvis[n]], float).reshape(-1, 3)
                           for n in ('yaw still', 'yaw band', 'yaw guard', 'yaw lid')]) + hip
    occupied |= _drummed(grid, body, hip)

    def reaching(name):                                         # a link's points that come as near as the box
        pts = km._points([t for part in hc.links()[name].values() for t in part], STEP_M)
        return pts[np.linalg.norm(pts, axis=1) >= near]
    (yaw, roll, thigh), poses = map(reaching, ('yaw', 'roll', 'thigh')), _posed()
    for w in np.arange(poses[0][0], poses[-1][0] + 0.1, 2.5):   # the yaw's link and hose through the yaw
        fill([np.concatenate([yaw @ hc.turn(float(w), 0.0, 0.0)[0].T,
                              km._points(hc.slung(float(w), 0.0, 0.0), STEP_M)]) + hip])
    for w, r, p in poses:                                       # the roll's link and the thigh at the poses asked
        turn = hc.turn(w, r, p)
        fill([np.concatenate([roll @ turn[1].T, thigh @ turn[2].T]) + hip])
    (r0, r1), (p0, p1) = tl.travel()
    for r, p in itertools.product(np.linspace(r0, r1, ROLLS), np.linspace(p0, p1, PITCHES)):
        fill([km._points(tris, STEP_M) + j for (_link, name), tris in tc.moved(float(r), float(p)).items()
              if name != 'pitch pin' and tris], mirrored=False)     # the chest over the trunk's travel
    return {'room': roomed.free(occupied, H_M, AIR_M), 'lo': grid.lo, 'h': np.array(H_M)}


@functools.lru_cache(maxsize=None)
def room():
    """{'room': bool [x, y, z] the voxels free, 'lo': the box's low corner, 'h': a voxel}, the pelvis's frame, m."""
    return roomed.kept('pelvis', roomed.digest(*_sources()), _work)


def _x(name):
    """(x0, x1) m of a slab run, the left side's: the keel's from the middle to where the room first holds the eyes
    round the pitch pin, the side's on to the rods' forks' inner faces - the outer half and the arm, which seat
    the rods' pins, the side's outer half."""
    import numpy as np
    from tools.render import trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    got = room()
    free, lo, h = got['room'], got['lo'], float(got['h'])
    j = tl.joint()[0]
    xs = lo[0] + (np.arange(free.shape[0]) + 0.5) * h
    iy, iz = int((j[1] - lo[1]) / h), int((j[2] - lo[2]) / h)
    eye = float(min(x for x, col in zip(xs, free) if x >= tc.ARM_X and col[iy, iz]))
    fork = tl.BALL[0] - tr.LEAN_M                                                    # the rods' forks' inner faces
    middle = 0.5 * (eye + fork)
    return {'keel': (0.0, eye), 'side': (eye, fork), 'outer': (middle, 0.5 * (middle + fork)),
            'arm': (0.5 * (middle + fork), fork)}[name]


def reach():
    """(from, to) m across of the slabs that seat a rod's pin: the outer's and the arm's, the left side's."""
    return _x('outer')[0], _x('arm')[1]


@functools.lru_cache(maxsize=None)
def plates():
    """{'keel': [(x0, x1, loops)], 'side': [(x0, x1, loops), ...]}: the yoke's two prints, their slabs - x's m
    and [(outer (k, 2), [hole])] (y, z) m -: the keel across the middle (x from -x1 to x1), the room's over the
    pelvis's plates through all of it below the chest; the left side's (the right its mirror) a slab a voxel of
    the room, from the eyes out to the rods' forks, each the room's there and no wider than the slab inside it -
    it only narrows outward and prints as one on its inner face."""
    import numpy as np
    from tools.render import trunk_laid as tl, trunk_plates as tp
    got = room()
    lo, h = got['lo'], float(got['h'])
    j, ball = tl.joint()[0], tl.BALL
    xs, ys = (lo[k] + (np.arange(got['room'].shape[k]) + 0.5) * h for k in (0, 1))
    floor = tp.stack()[1]
    free = got['room'] & (ys >= floor - 2.0 * h)[None, :, None]      # down past the plates: cut flush at `solid`
    eye, fork = _x('keel')[1], _x('arm')[1]
    ys_, zs_ = (lo[k] + (np.arange(got['room'].shape[k]) + 0.5) * h for k in (1, 2))

    def deepest(section):                                # the middle of a section's widest free region
        from scipy import ndimage
        far = np.asarray(ndimage.distance_transform_edt(section), float)
        k = np.unravel_index(int(np.argmax(far)), far.shape)
        return float(ys_[k[0]]), float(zs_[k[1]])
    seeds = [(j[1], j[2]), (ball[1] + j[1], ball[2])]

    def traced(section, among):
        loops = []
        for seed in among:
            got_ = roomed.outline(section, (lo[1], lo[2]), h, seed)
            if got_ is not None and not any(roomed.inside(outer, got_[0].mean(axis=0)) for outer, _h in loops):
                loops.append(got_)
        return loops
    keel = free[(xs >= 0.0) & (xs <= eye)].all(axis=0)
    out = {'keel': [(0.0, eye, traced(keel, [deepest(keel)]))], 'side': []}
    inside, slabs = None, []
    for x in xs[(xs >= eye) & (xs <= fork)]:
        section = free[int(round((x - lo[0]) / h - 0.5))]
        section = section if inside is None else section & inside
        if inside is not None and np.array_equal(section, inside):
            slabs[-1][1] = x + 0.5 * h
        else:
            slabs.append([max(x - 0.5 * h, eye), x + 0.5 * h, section])
        inside = section
    slabs[-1][1] = min(slabs[-1][1], fork)
    out['side'] = [(a, b, traced(section, seeds + [deepest(section)])) for a, b, section in slabs]
    return out


def solid(name):
    """The keel or the left side as a CAD solid, mm, the pelvis's frame: each slab's outlines - their corners
    rounded - stood up its x's, the slabs one solid (`cad`), cut flush on the pelvis's plates' top."""
    import cadquery as cq
    from tools.render import csg, trunk_plates as tp
    slabs = []
    for x0, x1, loops in plates()[name]:
        lo, hi = (-x1, x1) if name == 'keel' else (x0, x1)
        for outer, holes in loops:
            ring = [csg.filleted2d(outer, r=CORNER_M)] + [csg.filleted2d(hole, r=HOLE_CORNER_M) for hole in holes]
            work = cq.Workplane('YZ', origin=(1e3 * lo, 0.0, 0.0))
            for loop in ring:
                work = work.polyline([(1e3 * v, 1e3 * w) for v, w in loop]).close()
            slabs.append(work.extrude(1e3 * (hi - lo)).val())
    assert slabs, 'no slab of the ' + name
    floor = 1e3 * tp.stack()[1]
    below = cq.Solid.makeBox(CUT_MM, CUT_MM, CUT_MM, cq.Vector(-CUT_HALF_MM, floor - CUT_MM, -CUT_HALF_MM))
    body = (slabs[0].fuse(*slabs[1:]) if len(slabs) > 1 else slabs[0]).cut(below)     # fused once, cut once
    return cq.Workplane('XY').add(body)


def parts():
    """{'frame keel', 'frame side', 'frame plate a' ... : [(tri, colour)]}: the yoke's prints over the pelvis's
    plates and the plates (`trunk_plates`), the trunk's joint's frame - the keel across the middle, each other the
    left side's and its mirror ('... right')."""
    import inspect
    import numpy as np
    from tools.render import cad, elbow_mount as em, trunk_laid as tl, trunk_plates as tp
    j = tl.joint()[0]
    shift = np.array((0.0, -j[1], -j[2]))
    out = {}
    for name in NAMES:
        tris = cad.drawn('trunk frame ' + name, lambda name=name: solid(name), repr(plates()[name]),
                         inspect.getsource(solid), CORNER_M, HOLE_CORNER_M, CUT_MM, tp.stack())
        out['frame ' + name] = [(t + shift, em.FRAME) for t in tris]
    out['frame side right'] = [((t * (-1.0, 1.0, 1.0))[::-1], c) for t, c in out['frame side']]
    return {**out, **tp.parts()}
