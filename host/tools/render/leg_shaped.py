"""The leg's prints shaped by their loads, the heaviest first: the hip's, and the knee's stator clamp.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/leg_shaped.py [OUT.png]

A print's strength means nothing unless the drives sit clamped in it: each case here has its drives' housings mounted in its bands, and the
hip's yoke and block stand screwed together.

As `trunk_shaped` does the trunk's: a print of the hip's sketch (`hip_clamped.links`) is the optimiser's room as
drawn - its drawing filled to voxels on its bed, grown the way it is printed (`prints.piece`, `topo.filled`),
nothing added to it -, held where it is screwed on and loaded where the next part bears on it with the hip's loads
at the margin (`hip_laid.loads`), a case a load: each force and each moment alone about the hip's middle, and all
of them at once - the scenarios' worst need not come together, and the hand checks take them so. The thigh's arm
hangs from the pitch drive's hub: held by its head's face on the hub, what the hub's screws clamp and the bosses round the
knuckle's four screws kept, the thigh's loads on those bosses. The knuckle is held by the same four screws on the
arm's pad and bears the thigh's tube in its collar and spigot. The yoke and the block are read as they stand screwed together,
held by the crown under the yaw drive's hub (`_crossed`): the pin turns in the block's needles' bore, and the roll's moment
comes through the sector into the pinion. The
knee's stator clamp is held by the thigh's tube bonded in its socket and bears the knee's loads in its band
round the knee's motor (`knee_loads.loads`). The stator clamp, a slab up the way it prints, is
shaped extruded - each column through one density, the pockets through, the outline drawn smooth
(`topo.outlined`) -, the rest grown standing (`topo.printed`). `topo.shaped`
runs a case once (.cache/topo keeps it), `drawn` gives its solid's faces in the hip's frame - None until it carries
its loads with nothing told to stay lost -, `told` what each kept.
"""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import elbow_mount as em  # noqa: E402
from tools.render import hip_frame as hf  # noqa: E402
from tools.render import hip_laid as hl  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import topo  # noqa: E402
from tools.render import sockets  # noqa: E402

#: The prints shaped: {name: (its voxel, mm, the share of what is the optimiser's to shape that it may keep)};
#: how far round a screw's axis its boss is kept and loaded, and past a seat's face its voxels are, mm. Every room
#: as drawn carries all solid (`topo.whole`, 3 mm voxels): the knuckle x1.55, the yoke x1.37, the arm x1.23, the
#: stator clamp x1.60 and the block x1.24 - those two with their drives' housings mounted in their bands
#: (`topo.housed`), alone x1.32 and x1.11.
SHAPED = {'thigh arm': (3.0, 0.7), 'thigh knuckle': (3.0, 0.4), 'yoke': (3.0, 0.5), 'block': (3.0, 0.65),
          'stator clamp': (3.0, 0.6)}
BOSS_MM, SEAT_MM = 9.0, 4.0
#: How deep a bonded bore's skin is held, voxels.
SKIN_H = 1.5
#: How deep past an ear its screws' boss is kept, and how
#: far past the needles' housing's wall their bore is loaded, m.
EAR_PAST_M, BORE_PAST_M = 0.004, 0.006
#: A print's picture, px.
TILE_PX = 640


#: The hip's two prints that stand screwed together, each read with the other on it.
JOINED = {'yoke': 'block', 'block': 'yoke'}


@functools.lru_cache(maxsize=None)
def _room(name, h, place=topo.PLACES[0]):
    """(room [across, up, deep], turn, corner, (x, y, z) mm in the hip's frame, (y, z) mm upright): a print's one
    solid (`bodied.faces`) filled to `h`-mm voxels on its bed, and its voxels' middles - upright as well: a thigh's print with the
    thigh's lean turned back about the hub, the rest as they stand."""
    from tools.render import knee_clamped as kc
    from tools.render import bodied, prints
    around = [[(t, None) for t in bodied.faces(JOINED[name])]] if name in JOINED else []
    room, turn, corner, (x, y, z) = topo.filled([(t, None) for t in bodied.faces(name)], prints.piece(name)[1], h, place=place, around=around)
    lean = kc.tilt(kl.stated()) if name.startswith('thigh ') else 0.0
    c, s = math.cos(lean), math.sin(lean)
    return room, turn, corner, (x, y, z), (c * y - s * z, s * y + c * z)


def _loads(patch, turn, corner, below=None):
    """The hip's loads at the margin on `patch`, in the bed's frame: each force and each moment alone, and all at
    once - about the hip's middle (a piece held at the hip's own height, its root then bears the hip's moment), or
    for a piece held and loaded down the thigh (`below` its voxel, mm) where the force acts on it, the patch's
    middle: the thigh's moment falls from the hip toward the foot, so a force's lever from the hip's middle is no
    load of such a piece, its moment no more than the hip's."""
    import numpy as np
    ld = hl.loads()
    force, moment, none = np.array(ld['force'], float), np.array(ld['moment'], float), np.zeros(3)
    about = (np.argwhere(patch) + 0.5).mean(axis=0) * below if below else -corner   # mm on the bed

    def load(f, m):
        return [(patch, turn @ f, turn @ m, about)]
    single = [load(np.where(np.arange(3) == k, force, 0.0), none) for k in range(3)]
    single += [load(none, np.where(np.arange(3) == k, moment, 0.0)) for k in range(3)]
    return single + [load(force, moment)]


def _flange(r):
    """The voxels under a hub's screws' heads: within BOSS_MM of their circle, `r` mm off its axis. What stands inside them, and out to the
    wall round the output ring, bears nothing by itself: it is the optimiser's."""
    import numpy as np
    return np.abs(r - kl.HUB[1]) <= BOSS_MM


def _screws(x, yu, zu, x0, x1):
    """The voxels within BOSS_MM of the knuckle's four screws' axes (along x, from x0 to x1, mm), upright."""
    import numpy as np
    near = np.zeros(x.shape, bool)
    for r, w in hl.KNUCKLE_AT:
        near |= np.hypot(yu + 1e3 * r, zu - 1e3 * w) <= BOSS_MM
    return near & (x >= x0) & (x <= x1)


def _arm(name, h, share, place=topo.PLACES[0]):
    """The thigh's arm's case: held by its head's face under the hub's screws, what they clamp and the knuckle's
    screws' bosses kept, the hip's loads on those bosses."""
    import numpy as np
    room, turn, corner, (x, y, z), (yu, zu) = _room(name, h, place)
    (_q0, q1, _r_q), r = hl.stacks()['pitch']['gear'], np.hypot(y, z)
    face, x0 = 1e3 * (q1 + hf.HEAD_AIR_M), 1e3 * (q1 + hl.ARM_X)
    x1, pad = x0 + 1e3 * hl.ARM_M, x0 - 1e3 * hl.PAD_M
    held = (x >= face) & (x <= face + 1.5 * h) & _flange(r)
    kept = (x >= face) & (x <= x1) & _flange(r)
    bosses = _screws(x, yu, zu, pad, x1)
    return topo.case(name, room, kept | bosses, held, _loads(bosses & room, turn, corner), h, share, extruded=True)


def _knuckle(name, h, share, place=topo.PLACES[0]):
    """The thigh's knuckle's case: held by the four screws through it into the arm's pad, its collar and spigot
    kept, the hip's loads on them where the thigh's tube bears."""
    import numpy as np
    from tools.render import knee_clamped as kc
    room, turn, corner, (x, _y, _z), (yu, zu) = _room(name, h, place)
    x0 = 1e3 * (hl.stacks()['pitch']['gear'][1] + hl.ARM_X)
    bone, tube = 1e3 * kc.laid()['bone'], 1e3 * (kc.stack()[3] + sockets.knuckle_collar() + hf.BOND_M)
    held = _screws(x, yu, zu, -1e9, x0 - 1e3 * hl.PAD_M)
    low = -1e3 * hl.JOG[1]                                # the collar's top, the tube's way down from it
    seat = (np.hypot(x - bone, zu) <= tube + SEAT_MM) & (yu <= low + SEAT_MM)
    return topo.case(name, room, held | seat, held, _loads(seat & room, turn, corner, h), h, share,
                     extruded=True)


def _block_screws(x, y, z, z0, z1):
    """The voxels within BOSS_MM of the block's four screws' axes (along z, from z0 to z1, mm): two up each ear."""
    import numpy as np
    near = np.zeros(x.shape, bool)
    for way in (1.0, -1.0):
        for bx, by in hl.BLOCK_AT:
            near |= np.hypot(x - 1e3 * way * bx, y - 1e3 * by) <= BOSS_MM
    return near & (z >= z0) & (z <= z1)


def _crossed(name, h, share, place=topo.PLACES[0]):
    """The hip's yoke's case or its block's (JOINED): the two as they stand screwed together by the block's ears, the one read, the other on it
    as stiff as it is printed, the roll drive's housing - its motor's, its gearbox's - mounted in the block's band (`topo.housed`). Held by
    the crown's face under the yaw drive's hub's screws. The hip's forces and its moments across the pin act on the pin's bore, about the hip's
    middle - the pin turns in it about the roll's axis -, and the roll's moment comes through the sector into the pinion: its tooth's push
    on the bore, and back on the drive's housing where the pinion meets the sector. Read alone, held where the other is screwed on, the
    yoke was a fork with nothing across its ends."""
    import numpy as np
    from scipy import ndimage
    from machine.body import structural
    from tools.render import bodied
    room, turn, corner, (x, y, z), _up = _room(name, h, place)
    other = topo.standing([(t, None) for t in bodied.faces(JOINED[name])], turn, corner, h, room.shape) & ~room
    st, (small, big, _tip) = hl.stacks(), hl.teeth()
    (m0, m1, can), (_g0, g1, r_g) = st['roll']['motor'], st['roll']['gear']
    (_f0, _f1), (b0, _b1) = hl.needles()
    low, roll = 1e3 * min(a for a, _b, _r in st['yaw'].values()), np.hypot(x - 1e3 * hl.ROLL_AT[0], y - 1e3 * hl.ROLL_AT[1])
    under, block = np.hypot(x, z), other if name == 'yoke' else room
    held = (room | other) & _flange(under) & (y >= low - 1.5 * h) & (y <= low + 1.0)
    seat = _flange(under) & (y <= low + 1.0)
    bosses = _block_screws(x, y, z, 1e3 * (g1 - hl.EAR_M - EAR_PAST_M), 1e3 * (g1 + hl.EAR_M) + 2.0 * BOSS_MM)
    band = (roll <= 1e3 * (can + hl.walls()['roll']) + SEAT_MM) & (roll >= 1e3 * r_g) & (z >= 1e3 * m0) & (z <= 1e3 * g1) & block
    bore = (np.hypot(x, y) <= 1e3 * (hl.NEEDLE[0] + hl.HOUSED_M + BORE_PAST_M)) & (z >= 1e3 * b0) & (z <= 1e3 * g1) & block
    ld = hl.loads()
    force, moment = np.array(ld['force'], float), np.array(ld['moment'], float)
    push = np.array([moment[2] / (1e3 * big), 0.0, 0.0])                 # the sector's tooth's, N: the roll's moment
    # known(the plate's middle, half of its two faces' sum, m to mm)
    mesh = turn @ np.array([1e3 * hl.ROLL_AT[0], 1e3 * (hl.ROLL_AT[1] - small), 500.0 * sum(hl.plate())]) - corner
    both, across = room | other, np.array([moment[0], moment[1], 0.0])
    cans = (topo.housed(roll, 1e3 * can, (z >= 1e3 * m0) & (z <= 1e3 * m1), both, h)
            + topo.housed(roll, 1e3 * r_g + 1.0, (z > 1e3 * m1) & (z <= 1e3 * g1), both, h))

    def rolled(f, m):                                     # the pin's load and the roll's through the pinion
        return [(bore, turn @ (f + push), turn @ m, -corner),
                (cans > 0.0 if cans.any() else band, -(turn @ push), np.zeros(3), mesh)]
    loads = _loads(bore, turn, corner)[:5] + [rolled(np.zeros(3), np.zeros(3)), rolled(force, across)]
    # Where the two bear on each other the elements glue two edges into one corner; there are screws there, and the stress is read off it.
    met: Any = ndimage.binary_dilation(other, iterations=math.ceil(topo.READ_OFF_MM / h))
    kept = (seat if name == 'yoke' else band | bore) | met
    return topo.case(name, room, kept | bosses, held, loads, h, share, extruded=True,
                     mounted=np.where(other, 1e3 * structural.PAHT_CF[0], cans))


def _knee_loads(patch, turn, corner):
    """The knee's loads at the margin (`knee_loads.loads`) on `patch`, about the knee's middle, in the bed's frame,
    the leg straight - its swing about the knee's axis x, its lateral bending about z, its twist about the shank's
    line y, its push along it -: each alone, and all at once."""
    import numpy as np
    ld, none = kl.loads('knee'), np.zeros(3)
    each: list[tuple[Any, Any]] = [(none, np.array([ld['swing'], 0.0, 0.0])), (none, np.array([0.0, 0.0, ld['lateral']])),
            (none, np.array([0.0, ld['torsion'], 0.0])), (np.array([0.0, ld['axial'], 0.0]), none)]
    each.append((sum(f for f, _m in each), sum(m for _f, m in each)))
    return [[(patch, turn @ f, turn @ m, -corner)] for f, m in each]


def _stator(name, h, share, place=topo.PLACES[0]):
    """The knee's stator clamp's case: held by the thigh's tube bonded in its socket, its band round the knee's motor and
    on round the gearbox's housing kept, the motor's housing mounted in it (`topo.housed`), the knee's loads on that
    housing - its stator's, the drive's torque and what the shank hands up through the drive's bearings."""
    import numpy as np
    from tools.render import knee_clamped as kc, leg_clamped as lc, socketed as so
    room, turn, corner, (x, y, z), _up = _room(name, h, place)
    ahead, lay, (m0, m1, can), thigh = lc.stated(), kc.laid(), kc.stack()[0], kc.stack()[3]
    (x0, _r0, _o0), (x1, _r1, out) = lay['stator'][0], lay['stator'][-1]
    c, s = math.cos(kc.tilt(ahead)), math.sin(kc.tilt(ahead))
    up, fore = c * y - s * z, s * y + c * z              # the socket upright, as it is drawn before the thigh's lean
    round_ = np.hypot(x - 1e3 * lay['bone'], fore - 1e3 * ahead)
    held = room & (up >= 1e3 * kc.seats(ahead)[0]) & (round_ <= 1e3 * so.bore_r(thigh) + SKIN_H * h)
    band = room & (np.hypot(y, z) <= 1e3 * out + SEAT_MM) & (x >= 1e3 * x0) & (x <= 1e3 * x1)
    motor = topo.housed(np.hypot(y, z), 1e3 * can, (x >= 1e3 * m0) & (x <= 1e3 * m1), room, h)
    grip = motor > 0.0 if motor.any() else band & (x >= 1e3 * m0) & (x <= 1e3 * (m1 - kc.IN_M))    # none stated: its band
    return topo.case(name, room, held | band, held, _knee_loads(grip, turn, corner), h, share, extruded=True,
                     mounted=motor)


@functools.lru_cache(maxsize=None)
def one(name, place=topo.PLACES[0], voxel=None):
    """The case of the one print `name`, as `cases` holds it - or on voxels of `voxel` mm -: no other is drawn or filled for it."""
    made, (h, share) = {'thigh arm': _arm, 'thigh knuckle': _knuckle, 'yoke': _crossed, 'block': _crossed, 'stator clamp': _stator}, SHAPED[name]
    h = voxel or h
    return dict(made[name](name, h, share, place), stands=_room(name, h, place)[1:3])


def cases(place=topo.PLACES[0]):
    """{name: its case for `topo`}: the room, what must stay, what holds it and its loads - in its bed's frame, its grid
    laid at `place` (`topo.PLACES`), and where that stands in the drawing (`stands`: its turn, its low corner mm)."""
    return {name: one(name, place) for name in SHAPED}


def drawn(name):
    """[(tri, colour)] of a shaped print's CAD solid (`topo.faced`), its sketch's frame, m - None where it is not
    shaped yet, or its solid does not carry its loads or lost a voxel told to stay."""
    case = cases()[name]
    if not topo.ready(case):
        return None
    _room_, turn, corner, _at, _up = _room(name, SHAPED[name][0])
    got: dict[str, Any] = topo.shaped(case)
    if got['margin'] < 1.0 or got['lost']:
        return None
    return [(1e-3 * (tri + corner) @ turn, em.FRAME) for tri in topo.faced(got, case)]


def posed(ahead=None, flex=0.0):
    """`leg_clamped.bodies` with every shaped print that carries its loads drawn in place of its sketch."""
    from tools.render import hip_clamped as hc, knee_clamped as kc, knee_hose, knee_mount as km, leg_clamped as lc
    from machine.body.figure import THIGH
    lead = lc.stated() if ahead is None else ahead
    _parts, _cables, still, turning = kc.bodies(flex=flex, ahead=lead)
    links = {k: dict(v) for k, v in hc.links().items()}
    def lifted(parts, word=''):
        return {word + n: [(t + (0.0, THIGH, 0.0), c) for t, c in ts] for n, ts in parts.items() if ts}
    hip = dict(lifted(links['roll'], 'cradle '), **lifted(links['yaw'], 'yaw '),
               **lifted(links['pelvis'], 'pelvis '), **lifted({'hip hoses': hc.slung()}))
    up = [t for v in dict(lifted(links['thigh']), **hip, **knee_hose.knee(flex)).values() for t in v]
    lower = lc.shank()
    down = [t for v in dict(lower, **knee_hose.ankle(lc.under(), lower['fork'])).values() for t in v]
    all_still = [t for v in still.values() for t in v]
    all_turn = km.turn([t for v in turning.values() for t in v], flex)
    return all_still + all_turn + up + km.turn(down, flex)


def told(log=None):
    """{name: {'room', 'grams': g before and after, 'margin', 'level', 'lost', 'hung'}} of each print shaped."""
    out = {}
    for name in SHAPED:
        got: dict[str, Any] = topo.shaped(cases()[name], log)
        layers = got['solid'].transpose(1, 0, 2)
        out[name] = {'room': round(float(got['room']), 1), 'grams': round(float(got['grams']), 1),
                     'margin': round(float(got['margin']), 2), 'level': float(got['level']), 'lost': int(got['lost']),
                     'hung': int((layers & ~topo.stood(layers)).sum())}
    return out


def main(argv=None):
    """The prints told and drawn: known(form: its tiles, px, its views, deg and m, and its inks)."""
    import numpy as np
    from PIL import Image, ImageDraw
    from tools.render import mounting as m, prints
    out = (sys.argv[1:] if argv is None else argv)[:1]
    told_ = told(log=print)
    for name, got in told_.items():
        print('%-14s %6.1f g of %6.1f g at %.1f, margin x%.2f, %d hung, %d kept voxels lost' % (
            name, got['grams'], got['room'], got['level'], got['margin'], got['hung'], got['lost']))
    if out:                                               # each print shaped - or as drawn, where it does not carry
        px = TILE_PX
        sheet = Image.new('RGB', (px * len(SHAPED), px + 60), m.PAPER)
        for i, (name, got) in enumerate(told_.items()):
            tris = drawn(name) or prints.piece(name)[0]
            centre = tuple(float(v) for v in np.concatenate([t for t, _c in tris]).mean(axis=0))
            sheet.paste(m.draw(tris, yaw=35.0, pitch=25.0, px=px, half=0.075, centre=centre), (px * i, 60))
            ImageDraw.Draw(sheet).text((px * i + 10, 10), '%s: %.0f g of %.0f, x%.2f%s' % (
                name, got['grams'], got['room'], got['margin'], '' if drawn(name) else ' (as drawn)'),
                fill=m.INK)
        sheet.save(out[0])
        print(out[0])
    return 0


if __name__ == '__main__':
    sys.exit(main())
