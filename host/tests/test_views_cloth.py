"""The robot's own tee and jeans: cut to it, hung on it in MuJoCo, sewn, kept on, fast enough."""
import collections
import math
import sys
import time
from typing import Any

from tools.dev.focus import chosen
from views_kit import Report

#: Frames a second the moves are told in; how fast a joint is turned in them at the most, deg/s.
HZ, TURNED_DEG_S = 60.0, 120.0
#: How long a thread may stand over what it was cut to, a share of its length, of all but the worst hundredth of a garment's: at
#: rest, and in MOST of the moves' frames. The clothes are to be loose, none of them stretched round the drives. A cloth is
#: chaotic: over 24 starts a nanometre apart 95 frames of 100 stood within 4 to 7 %, the worst one of each run 7 to 27 %.
AT_REST, MOVED, MOST = 0.05, 0.10, 95
#: How much shorter than it was cut the middle one of a garment's cells may stand its shortest way as it hangs, and how much longer
#: its longest: threads held and nothing across them left half of a tee's 22 % short one way and 17 % long the other.
PRESSED, DRAWN_OUT = 0.07, 0.07
#: How far in the small of a tee's back falls from the line between its blades and its seat, m; its heights over the pelvis.
SWAY_M, BLADES_M, SMALL_M, SEAT_M = 0.010, 0.36, 0.18, 0.02
#: The robot's pace as it goes, m/s, and the time it takes it up in, s: thrown at it at once, a hem stood 35 % long.
WALKED_M_S, TAKEN_UP_S = 0.7, 0.5
#: A kick: a hip turned so far, deg, in so long, s, from a stand. How far behind its shin the trouser leg may hang through it, m, and
#: the share of the jeans' rows still round their limbs: dragged against the pelvis it hung 142 to 158 mm behind, 0.7 of them.
KICKED_DEG, KICKED_S, BEHIND_M, KICKED_ROUND = 60.0, 0.25, 0.08, 0.85
#: How fast the clothes run, times real time, the two garments side by side. The sheet they are timed beside - 20 by 20 corners,
#: its edges held, touching nothing -, how fast that runs on one idle core of a Ryzen 1950X, and how many steps are timed, how often.
PACE, REFERENCE_PACE, STEPS, ROUNDS = 3.0, 6.1, 12, 40
REFERENCE = (
    '<mujoco><option timestep="%g" integrator="discrete" solver="PGS" tolerance="0" iterations="%d"><flag island="disable"/>'
    '</option><worldbody><flexcomp name="sheet" type="grid" count="20 20 1" spacing="0.05 0.05 0.05" dim="2" mass="0.2" '
    'radius="0.002"><edge equality="true"/><contact contype="0" conaffinity="0" selfcollide="none" internal="false"/>'
    '</flexcomp></worldbody></mujoco>')


def _body():
    from coaxial.graphics import gynoid
    return gynoid.body(dressed=True, like=None, own_head=True, built=True)


def _root(height=0.9, turn=0.0):
    """A robot's root `height` m over the floor, turned `turn` rad on the spot."""
    import math
    import numpy as np
    c, s = math.cos(turn), math.sin(turn)
    return (0.0, height, 0.0), np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _stretch(garment):
    """How much longer each thread is than it was cut, a share of its length, but for the worst hundredth."""
    import numpy as np
    ends = garment.corners()[garment.cut.threads]
    return float(np.percentile(np.linalg.norm(ends[:, 0] - ends[:, 1], axis=1) / garment.cut.lengths - 1.0, 99))


def _cells(garment, drawn):
    """How long each of a garment's cells stands its shortest and its longest way, shares of what it was cut to (2, n)."""
    import numpy as np
    from tools.cores import raster_cloth
    a, b, c = raster_cloth.strained(drawn.skins.cells, drawn.skins.flats, garment.corners()).T
    half, apart = 0.5 * (a + c), np.sqrt(0.25 * (a - c) ** 2 + b * b)
    return np.sqrt(np.stack([half - apart, half + apart]))


def _moves(names):
    """[(angles, root, time, travel)]: the robot moved from pose to pose of `names` (`tools.sim.shown`), HZ frames a second, walking
    at WALKED_M_S and turning as it goes."""
    import math
    from tools.sim import shown
    poses, out, t = dict(shown.tried()), [], 0.0
    at = dict(poses['stand'])
    for name in names:
        to = poses[name]
        furthest = max(abs(to.get(joint, 0.0) - at.get(joint, 0.0)) for joint in {*at, *to})
        count = max(int(0.4 * HZ), int(math.ceil(1.5 * furthest / TURNED_DEG_S * HZ)))
        for k in range(count):
            share = (k + 1.0) / count
            share *= share * (3.0 - 2.0 * share)
            angles = {joint: (1.0 - share) * at.get(joint, 0.0) + share * to.get(joint, 0.0) for joint in {*at, *to}}
            gone = WALKED_M_S * (t - TAKEN_UP_S * (1.0 - math.exp(-t / TAKEN_UP_S)))
            out.append((angles, _root(turn=0.4 * math.sin(t)), t, (0.0, gone)))
            t += 1.0 / HZ
        at = to
    return out


def test_the_clothes_are_sewn_whole_and_hang_loose(report):
    """The sheets are closed at every seam - a side of one triangle is a rim, a tee's four and a pair of jeans' three - and turned
    one way out. Hung on the robot no thread is stretched, every row goes round its limb, and what the robot is built of
    stands inside."""
    import numpy as np
    from coaxial.graphics import cloth_worn
    sewn = _body().sewn
    for cut, rims in zip(sewn.cuts, (4, 3)):
        sides = collections.defaultdict(list)
        for triangle in cut.triangles.tolist():
            for a, b in zip(triangle, triangle[1:] + triangle[:1]):
                sides[min(a, b), max(a, b)].append(a < b)
        after = {(a if way[0] else b): (b if way[0] else a) for (a, b), way in sides.items() if len(way) == 1}
        loops = 0
        while after:
            corner, loops = next(iter(after)), loops + 1
            while corner in after:
                corner = after.pop(corner)
        turned = sum(len(way) > 2 or len(way) == 2 and way[0] == way[1] for way in sides.values())
        report.check('the %s is one sheet: %d openings, every seam closed and one way out' % (cut.name, rims),
                     loops == rims and not turned, '%d openings, %d seams wrong' % (loops, turned))
    worn = cloth_worn.Worn(_body())
    worn.hung({}, None)
    for garment in worn.garments:
        long = _stretch(garment)
        report.check('the %s hangs loose: no thread stretched, every row round its limb' % garment.cut.name,
                     long < AT_REST and garment.round_all() == 1.0, '%.1f %% long, %.2f of its rows round' % (100.0 * long, garment.round_all()))
    for garment, drawn in zip(worn.garments, sewn.drawn):
        short, wide = np.median(_cells(garment, drawn), axis=1)
        report.check('the %s keeps the shape it was cut to: its cells neither pressed nor drawn out' % garment.cut.name,
                     short > 1.0 - PRESSED and wide < 1.0 + DRAWN_OUT, 'the middle one %.2f and %.2f of its cut' % (short, wide))
    tee = worn.garments[0].corners()
    back = [float(tee[np.abs(tee[:, 1] - height) < 0.03, 2].min()) for height in (BLADES_M, SMALL_M, SEAT_M)]
    share = (BLADES_M - SMALL_M) / (BLADES_M - SEAT_M)
    falls = back[1] - ((1.0 - share) * back[0] + share * back[2])
    report.check('and the tee falls in at the small of the back', falls > SWAY_M, '%.0f mm in from its blades to its seat' % (1000.0 * falls))


def test_the_clothes_are_drawn_as_they_are_sewn(report):
    """Two panels are drawn to the one line along their seam, in a pose that strains them, so no seam stands open; flat cloth pressed
    together lies in folds that give some of its length back and no more; and of a shin no more is drawn than a hem bares."""
    import numpy as np
    from coaxial.graphics import cloth_cut, cloth_skin, cloth_worn
    from tools.sim import shown
    body = _body()
    worn, places = cloth_worn.Worn(body), collections.defaultdict(list)
    worn.hung(dict(shown.tried())['raise'], None)
    for garment, drawn in zip(worn.garments, body.sewn.drawn):
        at, _facing = drawn.laid(garment.corners())                      # its cloth's corners are its skins', in their order
        for panel, skin in zip(garment.cut.panels, drawn.skins.panels):
            own = at[skin.first:skin.first + skin.flat.shape[0] * skin.flat.shape[1]].reshape(*skin.flat.shape[:2], 3)
            for corners, line in ((panel.numbers[0], own[0]), (panel.numbers[-1], own[-1]),
                                  (panel.numbers[:, 0], own[:, 0]), (panel.numbers[:, -1], own[:, -1])):
                for k, (a, b) in enumerate(zip(corners.tolist(), corners[1:].tolist())):
                    cell = line[k * cloth_skin.EACH:(k + 1) * cloth_skin.EACH + 1]
                    places[garment.cut.name, min(a, b), max(a, b)].append(cell if a < b else cell[::-1])
    seams = [each for each in places.values() if len(each) > 1]
    apart = max(float(np.abs(each[0] - other).max()) for each in seams for other in each[1:])
    report.check('no seam stands open', len(seams) > 100 and apart < 1e-9, '%d cells of seams, %.1e m the widest' % (len(seams), apart))
    # A sheet ten cells a side pressed together aslant by a twelfth, as a trouser's cloth is behind a knee.
    sheet, side = cloth_cut.Sewn(), 11
    flat = np.stack(np.meshgrid(np.arange(side), np.arange(side)), 2) * cloth_cut.PITCH_M
    numbers = [[sheet.corner((x, y, 0.0)) for x, y in row] for row in flat]
    sheet.panel('front', numbers, flat, lambda _row: 'pelvis')
    cut, way = sheet.cut_out('jeans', [0], 'pelvis'), np.array((1.0, 1.0, 0.0)) / math.sqrt(2.0)
    skins = cloth_skin.Skins(cut)
    lengths = []
    for share in (0.0, 1.0 / 12.0):
        at, _facing, _out = skins.laid(cut.corners - share * np.outer(cut.corners @ way, way))
        slant = at.reshape(*skins.panels[0].flat.shape[:2], 3)[np.arange(8, 33), np.arange(8, 33)]
        lengths.append(float(np.linalg.norm(np.diff(slant, axis=0), axis=1).sum()))
    back = (lengths[1] / lengths[0] - (1.0 - 1.0 / 12.0)) * 12.0
    report.check('cloth pressed together lies in folds', 0.2 < back < 1.1, 'folded it has %.0f %% of what was pressed back' % (100.0 * back))
    sewn, limb = body.sewn, 'left_shank'
    spot = sewn.rest[limb][1]
    hem = min(float(sewn.hung[1][row][:, 1].max()) for row, seg in sewn.cuts[1].hoops if seg == limb)
    index, frames = [part[0] for part in body.parts].index('coax_' + limb), body.frames_at({})
    turn, at = frames[index]
    top = float((body.parts[index][5][0] @ turn.T + at)[:, 1].max() - frames[worn.index[limb]][1][1] + spot[1])
    report.check('of a shin no more is drawn than its hem bares', top < hem + cloth_worn.SEEN_M['_shank'] + 0.005,
                 'it ends %.0f mm over the hem' % (1000.0 * (top - hem)))


def test_the_clothes_stay_on_through_the_robots_moves(report):
    """Walked, sat down, bowed, its arms raised, the robot keeps its clothes on: they are never hung anew, no thread is torn
    and the rows go round their limbs; told the same frames twice they hang the same to the bit."""
    import numpy as np
    from coaxial.graphics import cloth_worn
    body = _body()
    moves = _moves(('stride', 'swing', 'stand', 'sit', 'stand', 'bow', 'stand', 'raise', 'reach', 'stand'))
    seen = []
    for _time in range(2):
        worn, hung, long, least = cloth_worn.Worn(body), 0, [[], []], 1.0
        hang = worn.hang

        def counted(*pose, hang=hang):
            nonlocal hung
            hung += 1
            hang(*pose)
        setattr(worn, 'hang', counted)
        for angles, root, t, travel in moves:
            worn.moved(angles, root, body.frames_at(angles, root), t, travel)
            for garment, each in zip(worn.garments, long):
                each.append(_stretch(garment))
                least = min(least, garment.round_all())
        seen.append([garment.corners() for garment in worn.garments])
        if _time == 0:
            report.check('through %.0f s of moves the clothes are hung once, put on' % moves[-1][2], hung == 1, '%d times' % hung)
            most = [float(np.percentile(each, MOST)) for each in long]
            report.check('and not stretched', max(most) < MOVED, 'in %d frames of 100 the tee under %.1f %%, the jeans %.1f %%'
                         % (MOST, *(100.0 * each for each in most)))
            report.check('and round their limbs', least > 0.8, '%.2f of the rows at the least' % least)
    same = all(np.array_equal(a, b) for a, b in zip(*seen))
    report.check('told the same again they hang the same, to the bit', same)


def test_the_clothes_run_faster_than_three_times_real_time(report):
    """A step of each garment on the robot in a stride beside one of a plain sheet (REFERENCE), turn about: a loaded host slows
    both. The sheet alone is REFERENCE_PACE times real time on one core of a 2017 desktop, and the two garments are stepped side
    by side, so the slower one's pace is the clothes'."""
    from coaxial.graphics import cloth_world, cloth_worn
    from machine import libm_bound
    from tools.sim import shown
    mujoco, body, took = libm_bound.mujoco(), _body(), {}
    model = mujoco.MjModel.from_xml_string(REFERENCE % (cloth_world.STEP_S, cloth_world.PASSES))
    data, worn = mujoco.MjData(model), cloth_worn.Worn(body)
    stride = dict(shown.poses())['stride']
    worn.hung(stride, _root())
    ends, _spot = worn.about(body.frames_at(stride, _root()))
    steps = {'sheet': lambda: mujoco.mj_step(model, data, STEPS)}
    for garment, end in zip(worn.garments, ends):
        steps[garment.cut.name] = lambda garment=garment, end=end: garment.stepped(end, end, STEPS * cloth_world.STEP_S, (1.0,) * STEPS)
    for _round in range(ROUNDS):
        for name, step in steps.items():
            begun = time.perf_counter()
            step()
            took.setdefault(name, []).append(time.perf_counter() - begun)
    pace = {name: REFERENCE_PACE * min(took['sheet']) / min(each) for name, each in took.items()}
    report.check('the clothes run faster than %.0f times real time' % PACE, min(pace['tee'], pace['jeans']) > PACE,
                 'the tee %.1f, the jeans %.1f times' % (pace['tee'], pace['jeans']))


def test_the_clothes_wait_for_the_robots_time(report):
    """A frame told again moves nothing; past a gap in the world's time the clothes are hung anew; a still is hung once."""
    import numpy as np
    from coaxial.graphics import cloth_worn
    from tools.sim import shown
    body, stand, root = _body(), dict(shown.poses())['stand'], _root()
    worn, frames = cloth_worn.Worn(body), body.frames_at(stand, root)
    worn.moved(stand, root, frames, 1.0, (0.0, 0.0))
    was = worn.garments[1].corners()
    worn.moved(stand, root, frames, 1.0, (0.0, 0.0))
    report.check('a frame told again moves no cloth', np.array_equal(was, worn.garments[1].corners()))
    worn.moved(stand, root, frames, 1.1, (0.0, 0.0))
    report.check('a frame on does', not np.array_equal(was, worn.garments[1].corners()))
    worn.moved(stand, root, frames, 9.0, (0.0, 0.0))
    report.check('and past a gap they are hung anew', np.array_equal(was, worn.garments[1].corners()))
    laid, drawn, hung = body.pose(stand, root=root), cloth_worn.on(body), []
    first = cloth_worn.worn(body, tuple(each.copy() for each in laid), (stand, root, frames), None, (0.0, 0.0))
    setattr(drawn, 'hang', lambda *pose: hung.append(pose))
    try:
        again = cloth_worn.worn(body, tuple(each.copy() for each in laid), (stand, root, frames), None, (0.0, 0.0))
    finally:
        delattr(drawn, 'hang')
    report.check('a still drawn again is not hung again', np.array_equal(first[0], again[0]) and not hung)


def test_a_trouser_leg_goes_with_the_leg_that_kicks(report):
    """A leg kicked ahead keeps its trouser about it (`raster_cloth.carried`): the cloth round a limb has the limb's own speed, and its
    air goes with it."""
    import numpy as np
    from coaxial.graphics import cloth_worn
    from tools.cores import raster_cloth
    body, root = _body(), _root()
    worn, behind, least = cloth_worn.Worn(body), [], 1.0
    jeans = worn.garments[1]
    shin = jeans.segments.index('left_shank')
    rows = [row for row, seg in jeans.cut.hoops if seg == 'left_shank']
    for k in range(int(0.7 * HZ)):
        share = min(1.0, max(0.0, (k / HZ - 0.2) / KICKED_S))
        angles = {'left_hip': -KICKED_DEG * share * share * (3.0 - 2.0 * share)}
        worn.moved(angles, root, body.frames_at(angles, root), k / HZ, (0.0, 0.0))
        at, ahead = jeans.corners(), raster_cloth._turns(jeans.data.mocap_quat)[shin][:, 2]
        behind.append(np.mean([((at[row] - jeans.data.mocap_pos[shin]) @ ahead).mean() for row in rows]))
        least = min(least, jeans.round_all())
    furthest = behind[0] - min(behind)
    report.check('a leg kicked %.0f deg in %.2f s keeps its trouser about it' % (KICKED_DEG, KICKED_S),
                 furthest < BEHIND_M and least > KICKED_ROUND, '%.0f mm behind its shin at the furthest, %.2f of its rows round their limbs'
                 % (1e3 * furthest, least))


def test_the_clothes_c_and_its_numpy_twin_are_one(report):
    """A host with no C compiler draws the same clothes: each entry of `raster_cloth` answers as its numpy twin on the same limbs and
    corners, to 1e-12."""
    import numpy as np
    from tools.cores import raster_cloth
    rng, built, off = np.random.default_rng(1), raster_cloth.library, {}
    if built() is None:
        return report.skip('the clothes in C and in numpy', 'no C compiler')
    turns, at, four = np.linalg.qr(rng.normal(size=(40, 3, 3)))[0], rng.normal(size=(300, 3)), rng.integers(0, 300, (300, 4), np.int32)
    turns *= np.linalg.det(turns)[:, None, None]
    limb, corner, starts = (np.asarray(each, np.int32) for each in (rng.integers(0, 40, 300), range(300), range(0, 301, 10)))
    quats, places, share = raster_cloth.quaternions(turns), 0.1 * rng.normal(size=(40, 3)), rng.random(300)
    of = tuple(np.asarray(each, np.int32) for each in (range(0, 1201, 4), rng.integers(0, 300, 1200)))
    # Each entry, which of its arguments it writes, and those.
    calls: list[tuple[Any, ...]] = [
        ('quaternions', (), turns), ('held', (4,), corner, at, places[0], quats[0], at),
        ('framed', (3, 4), (places, quats), (places[::-1].copy(), quats[::-1].copy()), 0.3, places, quats),
        ('drawn_back', (3,), (corner, limb, share, share), (places, quats), at, at),
        ('carried', (3, 4, 5), (corner, limb, share), ((places, quats), (places[::-1].copy(), quats[::-1].copy()), 0.02), at, at, at, at),
        ('rounds', (), (starts, corner, limb[:30].copy()), (places, quats), at), ('torn', (), share, share[::-1].copy()),
        ('woven', (), (*of, rng.random(1200)), at), ('faced', (), four, at), ('strained', (), four, rng.normal(size=(300, 4)), at),
        ('folded', (4,), (rng.random((4, 3)), rng.normal(size=(300, 4))), 0.4 * rng.random((300, 3)), np.array((0.03, 0.1)), at[::-1].copy(), at),
        ('drawn', (4, 5), (four, rng.random((300, 4))), share, (at, at[::-1].copy(), rng.normal(size=(300, 3))), places[0], at, at),
        ('under', (5,), (corner, corner[::-1].copy()), 0.1 * share, 2.0, at, at / np.linalg.norm(at, axis=1)[:, None], at)]
    for name, inside, *given in calls:
        got = []
        for library in (built, lambda: None):
            raster_cloth.library = library
            own = [each.copy() if k in inside else each for k, each in enumerate(given)]
            try:
                got.append([np.asarray(each) for each in (getattr(raster_cloth, name)(*own), *(own[k] for k in inside)) if each is not None])
            finally:
                raster_cloth.library = built
        off[name] = max(float(np.abs(a - b).max()) for a, b in zip(*got))
    report.check('the clothes in C and in numpy are one', max(off.values()) < 1e-12 and len(off) == len(raster_cloth.ENTRIES),
                 '%s the furthest, %.0e off' % max(off.items(), key=lambda row: row[1]))


def test_a_worn_cloths_tone_is_one_in_every_raster(report):
    """A worn cloth (`lit.WORN`) is as pale or as dark as its uv's second tells, smooth between its corners, in the dots' C and in the
    triangles' as in numpy."""
    import numpy as np
    from coaxial.graphics import fsaa, lit
    from tools.cores import raster, raster_draw
    side = 9
    x, y = (each.ravel() for each in np.meshgrid(np.linspace(-0.5, 0.5, side), np.linspace(-0.5, 0.5, side)))
    places, facing = np.stack([x, y, 0.1 * x * y], 1), np.stack([0.3 * x, 0.2 * y, np.ones(side * side)], 1)
    uv = np.stack([0.0 * x, 0.8 * x], 1)
    inks = np.full(side * side, lit.paint((60, 90, 130), True) | lit.WORN, np.uint32)
    a = (np.arange(side - 1) + side * np.arange(side - 1)[:, None]).ravel()
    index = np.stack([a, a + 1, a + side + 1, a, a + side + 1, a + side], 1).reshape(-1, 3).astype(np.uint32)
    cam = {'width': 48, 'height': 40, 'distance': 3.0, 'scale': 110.0, 'cx': 24.0, 'cy': 20.0, 'aspect': 1.0}
    if raster_draw.splat_lit((places, facing, inks, uv), np.eye(3), cam, np.zeros(3), lit.UNDER, lit.LAYER_M) is None:
        return report.skip('a worn cloth in C and in numpy', 'no C compiler')
    dots = [lit.splat((places, facing, inks, uv), np.eye(3), cam, np.zeros(3))[1]]
    kept = raster_draw.splat_lit, raster.splat_bins
    raster_draw.splat_lit = raster.splat_bins = lambda *_given: None
    try:
        dots.append(lit.splat((places, facing, inks, uv), np.eye(3), cam, np.zeros(3))[1])
    finally:
        raster_draw.splat_lit, raster.splat_bins = kept
    drawn = [call(places, facing, uv, inks, index, np.eye(3), cam, centre=np.zeros(3))[1] for call in (fsaa.raster_mesh, fsaa.raster_mesh_py)]
    for name, (one, other) in (('dots', dots), ('triangles', drawn)):
        lit_, off = np.asarray(one)[..., :3].astype(int), np.abs(np.asarray(one)[..., :3].astype(int) - np.asarray(other)[..., :3])
        row = lit_[lit_.shape[0] // 2, :, 0]
        row = row[row > 0]
        report.check('a worn cloth\'s %s in C are numpy\'s' % name, off.max() <= 1 and len(row) > 8 and int(row[-2]) - int(row[1]) > 60,
                     '%d of 255 off at the most, from %d to %d across it' % (off.max(), row[1], row[-2]))


#: The suite, in this order.
ROSTER = [
    test_the_clothes_c_and_its_numpy_twin_are_one, test_a_worn_cloths_tone_is_one_in_every_raster,
    test_the_clothes_are_sewn_whole_and_hang_loose, test_the_clothes_are_drawn_as_they_are_sewn,
    test_the_clothes_wait_for_the_robots_time, test_a_trouser_leg_goes_with_the_leg_that_kicks,
    test_the_clothes_stay_on_through_the_robots_moves, test_the_clothes_run_faster_than_three_times_real_time,
]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
