"""The pelvis's free room for the trunk's yoke, and the yoke framed in it as a stack of flat plates.

    got = trunk_room.room()        # {'room': bool [x, y, z], 'lo': (3,) m, 'h': m}, the pelvis's frame
    lay = trunk_room.plates()      # [(name, x0, x1, outer, [hole])]: each plate's x's, its outline (y, z) m
    parts = trunk_room.parts()     # {'frame <name>': [(tri, colour)]} the trunk's joint's frame, both sides

What stands round the pelvis's yoke: the hips' yaw drives - band, guard, lid, a drum at each slice of its height
as wide as its parts there - and their leads and pipes; what the hips' links sweep through the poses the
scenarios ask (`hip_laid.POSED`, a cell more each way) and each yaw drive's hose over its yaw; the chest - its
drives, yokes, cranks and rods, the cross but its pitch pin, which the yoke's eyes hold - over the trunk's travel.
The room keeps AIR_M off all of it and no farther back than the rods' pins' seats; worked out once a build and
kept (`roomed.kept`), as every source it reads stands.
The yoke is a stack of flat plates printed on their faces - no overhang -, each as thick as its x's: the keel
across the middle under the chest's rings, then a side's plate out to where the yaw drives' guards begin, its web
plate into the band's wall, and two arms out to the rods' forks. A plate's outline is the room through all its
x's (`roomed.outline`) round what it reaches - the keel below the joint, the plates the eyes round the pitch pin,
the arms the pins' line -, the web plate's with the band's height out to its wall besides.
"""
import functools

from tools.render import roomed

#: The room's voxel, m; the air the yoke keeps off what moves and what stands, m; the poses the chest is swept
#: through, across its roll and its pitch; how much wider each pose's parts are filled on, m; the yoke's
#: prints, the middle's and a side's.
H_M, AIR_M, ROLLS, PITCHES, PAD_M = 0.003, 0.002, 7, 12, 0.12
#: The yaw the hips' links are swept through round their bands, deg: the scenarios' with a cell more.
YAWED = (-40.0, 35.1)
NAMES = ('keel', 'side')


def stated():
    """Whether the build's pelvis's yoke is a frame of plates out of its room (`[trunk] yoke`)."""
    from machine.body import mechatronics
    return mechatronics.robot().get('trunk', {}).get('yoke') == 'frame'


def _sources():
    """The text of every module the room is worked out of, a fingerprint of the build's spec beside."""
    import inspect
    from machine.body import mechatronics
    from tools.render import hip_clamped, hip_frame, hip_laid, knee_clamped, shoulder_shaped, trunk_clamped
    from tools.render import trunk_laid, trunk_rods, trunk_yokes
    mods = (hip_clamped, hip_frame, hip_laid, knee_clamped, shoulder_shaped, trunk_clamped, trunk_laid, trunk_rods,
            trunk_yokes, roomed)
    return [open(inspect.getfile(m), 'rb').read() for m in mods] + [inspect.getsource(f) for f in (_box, _work)] + [
        H_M, AIR_M, ROLLS, PITCHES, PAD_M, mechatronics.cache_id(), repr(mechatronics.robot())]


def _box():
    """(lo, hi) of the room's box, the pelvis's frame, m: the rods' pins across, the yaw drives' bands' foot to the
    eyes' top, the pins' seats behind to the web's face ahead."""
    from tools.render import hip_laid as hl, trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    (j, hip), ball = tl.joint(), tl.BALL
    foot = hip[1] + hl.stacks()['yaw']['motor'][0]
    back = ball[2] - 2.0 * tc.PIN_EYE
    across = ball[0] - tr.LEAN_M + 0.010
    return (-across, foot - 0.006, back), (across, j[1] + tc.EYE_R + 2.0 * H_M, tc.WEB_Z[1])


def _work():
    """{'room', 'lo', 'h'}: the room worked out (minutes). Each pose's parts are filled apart, on a box PAD_M wider
    than the room's each way so a part that crosses the room's faces still closes: filled together, a part's
    sweep would close round room no pose of it takes."""
    import numpy as np
    from tools.render import hip_clamped as hc, hip_laid as hl, knee_mount as km, trunk_clamped as tc
    from tools.render import trunk_laid as tl
    lo, hi = (np.asarray(v, float) for v in _box())
    grid = roomed.Grid(lo, hi, H_M)
    pad = H_M * round(PAD_M / H_M)
    j, hip = (np.asarray(v, float) for v in tl.joint())
    step, mirror = 0.002, np.array((-1.0, 1.0, 1.0))
    near = float(np.linalg.norm(np.clip(hip, lo - pad, hi + pad) - hip)) - 0.010   # turns about the hip, never in
    occupied = np.zeros(grid.shape, bool)
    cut = tuple(slice(int(round(pad / H_M)), int(round(pad / H_M)) + n) for n in grid.shape)

    def fill(points, mirrored=True):                            # one pose's parts, filled, onto what is occupied
        big = roomed.Grid(lo - pad, hi + pad, H_M)
        big.mark(points)
        if mirrored:
            big.mark(points * mirror)
        occupied[...] |= big.closed()[cut]
    pelvis = hc.links()['pelvis']
    fill(np.concatenate([km._points(tris, step) for tris in pelvis.values() if tris]) + hip)
    x, y, z = grid.centres()
    body = np.concatenate([np.array([t for t, _c in pelvis[n]], float).reshape(-1, 3)
                           for n in ('yaw still', 'yaw band', 'yaw guard', 'yaw lid')]) + hip
    for y0 in np.arange(body[:, 1].min(), body[:, 1].max(), 0.002):
        at = body[(body[:, 1] >= y0 - 0.001) & (body[:, 1] < y0 + 0.003)]
        if len(at):
            reach = float(np.hypot(at[:, 0] - hip[0], at[:, 2] - hip[2]).max())
            occupied |= ((np.hypot(np.abs(x) - hip[0], z - hip[2]) <= reach) & (y >= y0) & (y < y0 + 0.002))
    links = {}
    for name in ('yaw', 'roll', 'thigh'):
        pts = km._points([t for part in hc.links()[name].values() for t in part], step)
        links[name] = pts[np.linalg.norm(pts, axis=1) >= near]
    cells, around = sorted(hl.POSED), 5
    poses = set()
    for cell in cells[::2] + [cells[-1]]:
        r0, r1, y0, y1 = hl.POSED[cell]
        poses |= {(float(w), float(r), float(cell)) for r in (r0 - around, 0.5 * (r0 + r1), r1 + around)
                  for w in (y0 - around, 0.5 * (y0 + y1), y1 + around)}
    yaws = sorted({w for w, _r, _p in poses})
    for w in np.arange(yaws[0], yaws[-1] + 0.1, 2.5):           # the yaw's link and hose through the yaw
        fill(np.concatenate([links['yaw'] @ hc.turn(float(w), 0.0, 0.0)[0].T,
                             km._points(hc.slung(float(w), 0.0, 0.0), step)]) + hip)
    for w, r, p in sorted(poses):                               # the roll's link and the thigh at the poses asked
        turn = hc.turn(w, r, p)
        fill(np.concatenate([links['roll'] @ turn[1].T, links['thigh'] @ turn[2].T]) + hip)
    (r0, r1), (p0, p1) = tl.travel()
    for r in np.linspace(r0, r1, ROLLS):                        # the chest over the trunk's travel
        for p in np.linspace(p0, p1, PITCHES):
            fill(np.concatenate([km._points(tris, step) for (_link, name), tris in tc.moved(float(r), float(p)).items()
                                 if name != 'pitch pin' and tris]) + j, mirrored=False)
    return {'room': roomed.free(occupied, H_M, AIR_M), 'lo': grid.lo, 'h': np.array(H_M)}


@functools.lru_cache(maxsize=None)
def room():
    """{'room': bool [x, y, z] the voxels free, 'lo': the box's low corner, 'h': a voxel}, the pelvis's frame, m."""
    return roomed.kept('pelvis', roomed.digest(*_sources()), _work)


def _x(name):
    """(x0, x1) m of a plate, the left side's: the keel's from the middle to where the room first holds the eyes
    round the pitch pin, the side's on to where the yaw drives' guards begin, the web's into the band's wall, two
    arms on out to the rods' forks' inner faces."""
    import numpy as np
    from tools.render import hip_clamped as hc, hip_laid as hl, trunk_clamped as tc, trunk_laid as tl, trunk_rods as tr
    got = room()
    free, lo, h = got['room'], got['lo'], float(got['h'])
    j, hip = tl.joint()
    xs = lo[0] + (np.arange(free.shape[0]) + 0.5) * h
    iy, iz = int((j[1] - lo[1]) / h), int((j[2] - lo[2]) / h)
    eye = float(min(x for x, col in zip(xs, free) if x >= tc.ARM_X and col[iy, iz]))
    guard = np.array([t for t, _c in hc.links()['pelvis']['yaw guard']], float).reshape(-1, 3)
    edge = hip[0] - float(np.hypot(guard[:, 0], guard[:, 2]).max()) - AIR_M - h       # where the guards begin
    wall = hip[0] - hl.stacks()['yaw']['motor'][2] - tc.WEB_IN                       # into the band's wall
    fork = tl.BALL[0] - tr.LEAN_M                                                    # the rods' forks' inner faces
    middle = 0.5 * (wall + fork)
    return {'keel': (0.0, eye), 'side': (eye, edge), 'web': (edge, wall), 'outer': (wall, middle),
            'arm': (middle, fork)}[name]


def reach():
    """(from, to) m across of the plates that seat a rod's pin: the outer's and the arm's, the left side's."""
    return _x('outer')[0], _x('arm')[1]


def collar():
    """(y0, y1, inner radius, outer radius) m: the collar round each yaw drive's band that the frame's side
    stands on - from the band's foot to under its drive's leads, its bore the band's outside, out to AIR_M short
    of the least the hip's yaw link sweeps round the band there -, the pelvis's frame."""
    import numpy as np
    from tools.render import hip_clamped as hc, knee_mount as km, trunk_laid as tl
    hip, pelvis = tl.joint()[1], hc.links()['pelvis']
    leads = np.array([t for t, _c in pelvis['yaw leads']], float).reshape(-1, 3)
    still = np.array([t for t, _c in pelvis['yaw still']], float).reshape(-1, 3)
    band = np.array([t for t, _c in pelvis['yaw band']], float).reshape(-1, 3)
    y0, y1 = hip[1] + float(band[:, 1].min()) + 0.001, hip[1] + float(leads[:, 1].min()) - AIR_M
    swept = np.concatenate([km._points([t for part in hc.links()['yaw'].values() for t in part], 0.002)
                            @ hc.turn(float(w), 0.0, 0.0)[0].T for w in np.arange(*YAWED, 2.5)])
    swept = swept[(swept[:, 1] >= y0 - hip[1]) & (swept[:, 1] <= y1 - hip[1])]
    reach = float(np.hypot(swept[:, 0], swept[:, 2]).min()) if len(swept) else float(np.hypot(still[:, 0], still[:, 2]).max())
    return y0, y1, float(np.hypot(band[:, 0], band[:, 2]).max()), reach - AIR_M


@functools.lru_cache(maxsize=None)
def plates():
    """{'keel': [(x0, x1, loops)], 'side': [(x0, x1, loops), ...]}: the yoke's two prints, their slabs - x's m
    and [(outer (k, 2), [hole])] (y, z) m -: the keel across the middle (x from -x1 to x1), the room's through
    all of it below the chest; the left side's (the right its mirror) a slab a voxel of the room, from the eyes
    out to the rods' forks, each the room's there and no wider than the slab inside it - it only narrows outward
    and prints as one on its inner face -, those over the guards' gap down onto the band's collar besides."""
    import numpy as np
    from tools.render import trunk_laid as tl
    got = room()
    free, lo, h = got['room'], got['lo'], float(got['h'])
    j, ball = tl.joint()[0], tl.BALL
    y0, y1, _r0, _r1 = collar()
    xs, ys = (lo[k] + (np.arange(free.shape[k]) + 0.5) * h for k in (0, 1))
    rows = ((ys >= y0) & (ys <= y1))[:, None]
    eye, edge, wall, fork = _x('keel')[1], _x('web')[0], _x('web')[1], _x('arm')[1]
    seeds = [(j[1], j[2]), (j[1] - 0.060, -0.040), (0.5 * (y0 + y1), -0.010), (ball[1] + j[1], ball[2])]

    def traced(section, among):
        loops = []
        for seed in among:
            got_ = roomed.outline(section, (lo[1], lo[2]), h, seed)
            if got_ is not None and not any(roomed._inside(outer, got_[0].mean(axis=0)) for outer, _h in loops):
                loops.append(got_)
        return loops
    keel = free[(xs >= 0.0) & (xs <= eye)].all(axis=0)
    out = {'keel': [(0.0, eye, traced(keel, seeds[1:2]))], 'side': []}
    inside, slabs = None, []
    for x in xs[(xs >= eye) & (xs <= fork)]:
        section = free[int(round((x - lo[0]) / h - 0.5))]
        if edge <= x <= wall + 0.5 * h and inside is not None:   # down onto the collar where the slab inside is
            section = section | (inside & rows)
        section = section if inside is None else section & inside
        if inside is not None and np.array_equal(section, inside):
            slabs[-1][1] = x + 0.5 * h
        else:
            slabs.append([max(x - 0.5 * h, eye), x + 0.5 * h, section])
        inside = section
    slabs[-1][1] = min(slabs[-1][1], fork)
    out['side'] = [(a, b, traced(section, seeds)) for a, b, section in slabs]
    return out


def parts():
    """{'frame keel', 'frame side', 'frame collar' ... : [(tri, colour)]}: the yoke's prints and the bands' collars,
    the trunk's joint's frame - the keel across the middle, each other part the left side's and its mirror ('...
    right') -, the faces they print on and away from chamfered."""
    from tools.render import csg, elbow_mount as em, trunk_laid as tl
    j, hip = tl.joint()
    shift = (0.0, -j[1], -j[2])
    out = {}
    for name, slabs in plates().items():
        tris = []
        for k, (x0, x1, loops) in enumerate(slabs):
            lo, hi = (-x1, x1) if name == 'keel' else (x0, x1)
            ends = (0.0008 if k == 0 else 0.0, 0.0008 if k == len(slabs) - 1 else 0.0)
            for outer, holes in loops:
                node = csg.extrude(csg.filleted2d(outer, r=0.003), tuple(csg.filleted2d(hole, r=0.002) for hole in holes),
                                   a=lo, b=hi, axis=0, colour=em.FRAME, chamfer_lo=ends[0], chamfer_hi=ends[1])
                tris += [(t + shift, c) for t, c in node.tris()]
        out['frame ' + name] = tris
    y0, y1, r0, r1 = collar()
    ring = csg.extrude(csg.circle2d(r1, 64, (hip[2], hip[0])), (csg.circle2d(r0, 64, (hip[2], hip[0])),),
                       a=y0, b=y1, axis=1, colour=em.FRAME, chamfer_lo=0.0006, chamfer_hi=0.0006)
    out['frame collar'] = [(t + shift, c) for t, c in ring.tris()]
    for name in [n for n in out if n != 'frame keel']:
        out[name + ' right'] = [((t * (-1.0, 1.0, 1.0))[::-1], c) for t, c in out[name]]
    return out
