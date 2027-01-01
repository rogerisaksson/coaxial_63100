"""The robot's leg round the knee's clamps: the thigh's bone up to the hip, the foot on its rods.

    python -X utf8 tools/render/leg_clamped.py OUT.png

The knee's clamps as knee_clamped lays them. Up the thigh: the hip as hip_clamped sketches it, at rest - the thigh's
head on the pitch drive's hub, its arm down the hip's outer side, its knuckle in under the cradle and one
straight tube on from it, radial at the hip and `ahead` of the knee's axis at the knee (`knee_clamped.tilt`, the
line the build states); above it the cradle with the pitch drive, the block with the roll drive and the yaw drive,
their boards under their guards and the bus between them (`hip`). With the knee at its travel's end the thigh's
neck stays clear of the shank's side - its arm's back cut away for the ankle's leaf (`folded`); the foot folded up
behind a straight hip meets the hip's back before that (`heel`).
Down the shank: its tube to a printed fork on the ankle's cross, bonded in a socket of it (`socketed`), the foot printed in profile, its plate and
soles (`foot`); each ankle drive's tight clamp on its output ring, its lug out to its rod's pin, the rod - a
printed cartridge of leaves between a head and an eye (`leaves`) - down to the heel's shaft on its steel horn, as
`skeleton.rod` lays its ends, a printed cover on each drive's gable (`ankle_covered`); all of it turned with the ankle
by `linked` (`foot_swung` holds its air through the ankle's travel). The cables (`knee_hose`): the knee's into its
board's cover, the foot's to the soles' box. Drawn from ahead, from the side, from behind and with the knee bent.
"""
import argparse
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import ankle_forked  # noqa: E402
from tools.render import bored, clamped as cl  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import foot  # noqa: E402
from tools.render import hip_clamped as hc  # noqa: E402
from tools.render import knee_clamped as kc  # noqa: E402
from tools.render import knee_hose  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import knee_stop  # noqa: E402
from tools.render import leaves  # noqa: E402
from tools.render import sized as ks  # noqa: E402
from tools.render import mounting as m, primitives, tees  # noqa: E402
from tools.render import socketed as so  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render.knee_loads import stated  # noqa: E402

#: The fork on the ankle's cross: its arms' inner face off the leg's middle, the bosses round the cross's pins, the air its yoke keeps over the rods' eyes, and the least half depth of that yoke, m: as wide at an arm's root as its bending
#: across the print's layers asks - with a yoke no deeper than the socket the arms bore x0.86.
ARM_X, BOSS_M, AIR, YOKE_M = 0.022, 0.012, 0.002, 0.030
#: What this leg's links turn in, off the shelf (`materials.toml`); how long the bushing is each arm of the fork turns on the cross's pin in, and the arm there with it, and that one's wall, m.
ARM_M = 1e-3 * kl.PLAIN['cross'][3]
BUSH_M = 0.5e-3 * (kl.PLAIN['cross'][2] - kl.PLAIN['cross'][1])
#: The heel's horn, a steel plate between the foot's two halves: its half thickness and its radius round the shaft,
#: m - 8 mm of steel twists 80 MPa under the roll's two rods (23 N m about its length), a printed lug 61 and across
#: its layers.
HORN_X, HORN_M = 0.004, 0.009
#: What folds up toward the hip.
HEEL = ('foot', 'plate', 'soles', 'heel bar', 'leaf ankle', 'leaf ankle_roll')
STEEL = leaves.STEEL
#: The heel's shaft's radius beside the balls it carries and where it leaves the horn, and how far past a ball it goes for its clip, m.
SHOULDER_R, CLIP_M = (0.005, 0.0085), 0.003
#: How many corners a tube is drawn with; how densely a surface is sampled, m.
TUBE_N, STEP_M = em.TUBE_N, 0.002


def lifted(parts, word=''):
    """{word + name: tris}: parts of the hip's sketch (`hip_clamped`, the hip's frame) in the knee's - the hip THIGH
    up the knee's frame, where the thigh's lean lays it."""
    from machine.body.figure import THIGH
    return {word + name: [(tri + (0.0, THIGH, 0.0), c) for tri, c in tris] for name, tris in parts.items() if tris}


@functools.lru_cache(maxsize=8)
def _thigh_cached(robot):
    """Cached `{name: tuple(tris)}` of the thigh above the knee's clamp."""
    _ = robot
    return {k: tuple(v) for k, v in lifted(hc.links()['thigh']).items()}


def thigh(ahead):
    """{name: tris} of the thigh above the knee's clamp, the knee's frame, as the hip's sketch lays it
    (`hip_clamped`): its head on the hip's pitch drive's hub, its arm down the hip's outer side and its knuckle
    in under the cradle, the tube on from that - radial at the hip, leant to pass `ahead` of the knee's axis
    (`kc.tilt`) - and the hose's riser. The hip is sketched for the line the build states (`stated`): no other."""
    from machine.body import mechatronics
    from machine.errors import MachineError
    if abs(ahead - stated()) > 1e-9:
        raise MachineError('the hip is sketched %.4f m ahead of the knee, not %.4f' % (stated(), ahead))
    return {k: list(v) for k, v in _thigh_cached(mechatronics.ROBOT).items()}


@functools.lru_cache(maxsize=8)
def _hip_cached(robot):
    """Cached `{name: tuple(tris)}` of the hip above the thigh."""
    _ = robot
    links, out = hc.links(), {}
    for link, word in (('roll', 'cradle '), ('yaw', 'yaw '), ('pelvis', 'pelvis ')):
        out.update(lifted(links[link], word))
    out.update(lifted({'hip hoses': hc.slung()}))
    return {k: tuple(v) for k, v in out.items()}


def hip():
    """{name: tris} of the hip above the thigh, the knee's frame, every joint of it at rest (`hip_clamped`): the
    cradle with the pitch drive ('cradle ...'), the yaw's block with the roll drive ('yaw ...'), the pelvis's yaw
    drive ('pelvis ...') - their boards under their guards, the bus between them - and its two hoses hung ('hip
    hoses')."""
    from machine.body import mechatronics
    return {k: list(v) for k, v in _hip_cached(mechatronics.ROBOT).items()}


@functools.lru_cache(maxsize=None)
def foot_socket():
    """(the wall of the socket the shank's tube's low end stands in on the fork, printed standing, half the yoke's depth under it) m: the least wall
    that bears what the foot asks where the tube ends (`_foot_loads`); the yoke as deep as the socket, YOKE_M at the least."""
    from machine.body.figure import SHANK
    r_s = kc.stack()[4]
    thick = 1e-3 * ks.yoke(2e3 * ARM_X, 2e3 * (so.bore_r(r_s) + 1e-3 * kl.WALL))    # known(a span and a width, both sides, m to mm)
    wall = so.ringed(r_s, _foot_loads(under() + thick + so.coned(r_s) + SHANK))
    return wall, max(so.bore_r(r_s) + wall, YOKE_M)


def sized_yoke():
    """The fork's yoke's least thickness under the tube's axial load, mm (`sized.yoke`)."""
    return ks.yoke(2e3 * ARM_X, 2e3 * foot_socket()[1])      # known(both sides, m to mm)


def _foot_loads(lever):
    """The shank's foot's mouth's loads at the margin (`knee_loads.loads`' keys, N mm and N): the leg's forces as the
    ankle's cross passes them - its row's, the knee's measured push where a build has none -, their moments about the
    mouth `lever` m over the cross's axis, and the shank's own twist (the knee's torsion)."""
    import numpy as np
    from machine.body import mechatronics, structural
    row = mechatronics.load_table().get('knee')
    across, up, ahead = structural.MARGIN * np.array(row['force'] if row else (0.0, kl.measured('knee')['axial'], 0.0),
                                                     float)
    return {'swing': abs(ahead) * 1e3 * lever, 'lateral': abs(across) * 1e3 * lever,
            'torsion': kl.loads('knee')['torsion'], 'axial': abs(up)}


def under():
    """The fork's yoke's underside, m up the knee's frame: AIR over the rods' eyes where the toes are farthest down
    (`leaves.reach`)."""
    from machine.body.figure import SHANK
    return -SHANK + leaves.reach()[0] + AIR


@functools.lru_cache(maxsize=8)
def _shank_cached(robot):
    """Cached `{name: tuple(tris)}` of the shank's side below the multi-clamp."""
    from tools.render import ankle_covered, ankle_levered as al
    from machine.body import skeleton
    from machine.body.figure import SHANK
    _ = robot
    (_m0, _m1, _can), _gear, _ankles, _r_t, r_s = kc.stack()
    lay = kc.laid()
    bone = lay['bone']
    out = {}
    wall = foot_socket()[0]
    ahead = kc.shank_line()                  # the shank's own line, nearly through the drives' axis
    y_b, (_stage, pin_r, half) = under() + 1e-3 * sized_yoke(), skeleton.CROSS
    mm: Any = lambda *row: tuple(1e3 * float(v) for v in row)
    at = ankle_forked.Sizes(-1e3 * SHANK, 1e3 * (pin_r + BUSH_M) + kl.BOND, mm(ARM_X, ARM_X + ARM_M), 1e3 * under(), 1e3 * y_b, mm(bone, ahead), 1e3 * so.bore_r(r_s), 1e3 * wall, 1e3 * so.deep(r_s),
                             mm(*knee_hose.out(under())[[0, 2]], tees.PIPE[1] + bored.PLAY_M, bored.ROOT_M, tees.PIPE[1] - bored.THROUGH_M))
    out['fork'] = [(tri, em.FRAME) for tri in ankle_forked.drawn(at)]
    out['shank tube'] = m.prism(m.circle(r_s, TUBE_N, (bone, ahead)), y_b + so.coned(r_s), kc.seats(ahead)[1], em.CARBON)
    out['cross'] = (em.drum(pin_r, -ARM_X - ARM_M, ARM_X + ARM_M, STEEL, at=(-SHANK, 0.0))
                    + km.rod((0.0, -SHANK, -half), (0.0, -SHANK, half), pin_r, STEEL))
    out.update(foot.parts())                             # the printed foot, its plate and soles
    out.update(al.linked(), **{'crank covers': ankle_covered.covers()})
    balls = [skeleton.rod('left_', k)[4] for k in leaves.KINDS]
    (x_h, y_h, z_h), clip = balls[0], leaves.EYE_X + CLIP_M           # the heel's shaft through both balls, a clip past either
    far = abs(x_h) + clip
    horn = leaves.hull(leaves.ring((y_h, z_h), HORN_M) + [(-SHANK + s * BOSS_M, z) for s in (1.0, -1.0)
                                                         for z in (-half, foot.PILLAR_M - half)])
    heel = em.rounded(cl.filleted(horn), -HORN_X, HORN_X, STEEL, axis=0, r=0.001, steps=1)
    heel += km.rod((-far, y_h, z_h), (far, y_h, z_h), leaves.SHAFT_M, STEEL)
    slim, root = SHOULDER_R                                 # a cone from the horn to each ball, and a clip past it: slim beside them, for the foot's roll is their tilt
    for b in balls:
        way, inner = math.copysign(1.0, b[0]), abs(b[0]) - leaves.EYE_X
        cone = [(0.0, way * HORN_X), (root, way * HORN_X), (slim, way * inner), (0.0, way * inner)]
        heel += [(tri, STEEL) for tri in primitives.revolved(cone, axis=0, at=(y_h, z_h))]
        heel += km.rod((b[0] + way * leaves.EYE_X, y_h, z_h), (way * far, y_h, z_h), slim, STEEL)
    out['heel bar'] = heel
    return {k: tuple(v) for k, v in out.items()}


def shank():
    """{name: tris} of the shank's side below the multi-clamp, the knee's frame straight: the tube to the fork on the
    ankle's cross - its yoke over the rods' eyes however far the toes go down (`under`) -, the foot, the heel's horn
    and shaft, each ankle drive's clamp and lug and its rod or leaf (`linked`)."""
    from machine.body import mechatronics
    return {k: list(v) for k, v in _shank_cached(mechatronics.ROBOT).items()}


def stop(ahead, step=2.5, coarse=4):
    """(the leg's stop, deg, (still part, turning part, m) that set it or None): the last turn of the knee from
    straight at which nothing of the shank's side - its clamp, drives, rods, leaf, foot - comes within CLEAR_M of the
    thigh's - its clamps, tube, drives and inverters - up to the end of the knee's travel."""
    import numpy as np
    from machine.body import drives
    _p, _c, still, turning = kc.bodies(ahead=ahead)
    still = dict(still, **thigh(ahead))
    moving = dict({k: v for k, v in turning.items() if k != 'output ring'}, **shank())
    h = km.NEAR_M
    a = km.points([t for v in still.values() for t in v])
    near = km.tree(a)
    pts = km.points([t for v in moving.values() for t in v])
    turns = np.arange(0.0, drives.TRAVEL['knee'][1] + 0.1, step)

    def hit(i):
        return km.least(near, pts @ km.rx(float(turns[i])).T, h) < em.CLEAR_M
    looks = list(range(0, len(turns), coarse)) + ([len(turns) - 1] if (len(turns) - 1) % coarse else [])
    first = next((i for i in looks if hit(i)), None)
    if first is None:
        return float(turns[-1]), None
    for i in range(max(first - coarse + 1, 0), first + 1):
        if i == first or hit(i):
            return (float(turns[i - 1]) if i else 0.0), knee_stop.culprits(still, moving, float(turns[i]), h)
    return float(turns[first - 1]), None


def _air(still, low, deg):
    """(m, name): the least air between `still` {name: tris} and the shank's side's points `low` (k, 3), the knee
    turned `deg`, and the part of `still` nearest them - each part told only where it stands by them."""
    import numpy as np
    from scipy.spatial import KDTree
    at = low @ km.rx(float(deg)).T
    tree, lo, hi, gaps = KDTree(at), at.min(axis=0) - km.NEAR_M, at.max(axis=0) + km.NEAR_M, []
    for name, part in still.items():
        tris = np.array([tri for tri, _c in part])
        by = tris[np.all((tris.max(axis=1) > lo) & (tris.min(axis=1) < hi), axis=1)]
        if len(by):
            gaps.append((float(tree.query(km.points([(tri, 0) for tri in by], STEP_M))[0].min()), name))
    return min(gaps, default=(1.0, None))


def folded():
    """(m, the thigh's part): the least air between the thigh above the knee's clamp (`thigh`) and the shank's side -
    its clamp, drives, rods, leaf, foot - with the knee at the end of its travel: what its last degrees ask of the
    thigh's neck (`hip_laid.ARM_CUT`)."""
    from machine.body import drives
    _p, _c, _still, turning = kc.bodies(ahead=stated())
    moving = dict({k: v for k, v in turning.items() if k != 'output ring'}, **shank())
    return _air(thigh(stated()), km.points([t for v in moving.values() for t in v], STEP_M), drives.TRAVEL['knee'][1])


def heel(step=2.5):
    """(deg, (the hip's part, m) or None): the last turn of the knee from straight at which the foot - its keel,
    plate, soles and heel bar - and the rods on its shaft (HEEL) stay CLEAR_M off the hip at rest (`hip`), up to the
    end of the knee's travel, and what of the hip stood nearest one step on: the hip's back, short of the leg's own
    stop (`stop`)."""
    import numpy as np
    from machine.body import drives
    still, met = hip(), None
    low = km.points([t for k, v in shank().items() if k in HEEL for t in v], STEP_M)
    for deg in np.arange(drives.TRAVEL['knee'][1], 0.0, -step):     # back from the fold's end: the first that clears
        gap, name = _air(still, low, deg)
        if gap >= em.CLEAR_M:
            return float(deg), met
        met = (name, round(gap, 5))
    return 0.0, met


def bodies(ahead, flex=0.0):
    """The leg's triangles, the knee bent `flex` degrees: the hip at rest above it (`hip`), its cables across its
    joints (`knee_hose`)."""
    parts, _cables, _still, _turning = kc.bodies(flex=flex, ahead=ahead)
    up = [t for v in dict(thigh(ahead), **hip(), **knee_hose.knee(flex)).values() for t in v]
    lower = shank()
    down = [t for v in dict(lower, **knee_hose.ankle(under(), lower['fork'])).values() for t in v]
    return parts + up + km.turn(down, flex)


def main(argv=None):
    """The leg's sheet: known(form: its tiles, px, its views, deg, and its inks)."""
    from PIL import Image, ImageDraw
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    lead = stated()
    px, views = 900, []
    parts = bodies(lead)
    centre, half = m.framed(parts)
    for name, yaw, pitch in (('from ahead', 35.0, 15.0), ('from the side', 90.0, 8.0), ('from behind', -145.0, 15.0)):
        views.append((name, m.draw(parts, yaw=yaw, pitch=pitch, px=px, half=half, centre=centre)))
    parts = bodies(lead, flex=90.0)
    centre, half = m.framed(parts)
    views.append(('the knee bent 90 deg', m.draw(parts, yaw=70.0, pitch=15.0, px=px, half=half, centre=centre)))
    sheet = Image.new('RGB', (2 * px, 2 * (px + 30) + 30), m.PAPER)
    pen = ImageDraw.Draw(sheet)
    pen.text((12, 8), "leg: the hip as sketched, its thigh's neck and bone %.0f mm ahead of the knee's axis, the knee's"
             " clamps, the shank's bone to the ankle's fork, the arched foot on its soft soles and two leaf springs"
             % (1e3 * lead),
             fill=m.INK)
    for i, (name, img) in enumerate(views):
        x, y = px * (i % 2), 30 + (px + 30) * (i // 2)
        sheet.paste(img, (x, y + 30))
        pen.text((x + 12, y + 10), name, fill=m.FAINT)
    sheet.save(args.out)
    (limit, why), (reach, what) = stop(lead), heel()
    print(args.out, 'the leg folds to %.1f deg, set by %s; the hip straight, its foot clears the hip to %.1f deg, set '
          'by %s' % (limit, why, reach, what))
    return 0


if __name__ == '__main__':
    sys.exit(main())
