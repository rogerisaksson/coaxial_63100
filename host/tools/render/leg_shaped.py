"""The leg's prints shaped by their loads, the heaviest first: the hip's, and the knee's stator clamp.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/leg_shaped.py [OUT.png]

A print's strength means nothing unless the drives sit clamped in it: each case here has its drives' housings mounted in its bands, and the
hip's yoke and block stand screwed together.

As `trunk_shaped` does the trunk's: a print of the hip's sketch (`hip_clamped.links`) is the optimiser's room as
drawn - its drawing filled to voxels on its bed, grown the way it is printed (`prints.piece`, `topo.filled`),
nothing added to it -, held where it is screwed on and loaded where the next part bears on it with the hip's loads
at the margin (`hip_laid.loads`): each force and each moment alone about the hip's middle, and all of them as they were
measured at once (`met_loads`). The thigh's arm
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

#: The prints shaped: {name: (its voxel, mm, the share of what is the optimiser's to shape that it may keep)};
#: how far round a screw's axis its boss is kept and loaded, and past a seat's face its voxels are, mm. Every room
#: as drawn carries all solid (`topo.whole`, 3 mm voxels): the knuckle x1.55, the yoke x1.37, the arm x1.23, the
#: stator clamp x1.60 and the block x1.24 - those two with their drives' housings mounted in their bands
#: (`topo.housed`), alone x1.32 and x1.11.
SHAPED = {'thigh arm': (3.0, 0.7), 'thigh knuckle': (3.0, 0.4), 'yoke': (3.0, 0.5), 'block': (3.0, 0.65),
          'stator clamp': (2.4, 0.6), 'multi-clamp': (3.0, 0.5), 'fork': (3.0, 0.5), 'pitch lever': (2.4, 0.5), 'roll lever': (2.4, 0.5),
          'pitch leaf head': (2.0, 0.5), 'roll leaf head': (2.0, 0.5)}
BOSS_MM, SEAT_MM = 9.0, 4.0
#: How deep a bonded bore's skin is held, voxels.
SKIN_H = 1.5
#: The least share of a voxel a tube's wall fills for it to be pushed by that.
LEAST_OF = 0.25
#: How far the thigh's tube goes on past the knuckle's mouth in its case, to be pushed there, mm.
STUB_MM = 12.0
#: How deep past an ear its screws' boss is kept, and how
#: far past the needles' housing's wall their bore is loaded, m.
EAR_PAST_M, BORE_PAST_M = 0.004, 0.006
#: A print's picture, px.
TILE_PX = 640


#: The hip's two prints that stand screwed together, each read with the other on it.
JOINED = {'yoke': 'block', 'block': 'yoke'}


@functools.lru_cache(maxsize=None)
def room_of(name, h, place=topo.PLACES[0]):
    """(room [across, up, deep], turn, corner, (x, y, z) mm in the hip's frame, (y, z) mm upright): a print's one
    solid (`bodied.faces`) filled to `h`-mm voxels on its bed, and its voxels' middles - upright as well: a thigh's print with the
    thigh's lean turned back about the hub, the rest as they stand."""
    from tools.render import knee_clamped as kc
    from tools.render import bodied, prints
    around = [[(t, None) for t in bodied.faces(JOINED[name])]] if name in JOINED else [_stub()] if name == 'thigh knuckle' else []
    room, turn, corner, (x, y, z) = topo.filled([(t, None) for t in bodied.faces(name)], prints.piece(name)[1], h, place=place, around=around)
    lean = kc.tilt(kl.stated()) if name.startswith('thigh ') else 0.0
    c, s = math.cos(lean), math.sin(lean)
    return room, turn, corner, (x, y, z), (c * y - s * z, s * y + c * z)


def _hipped(patch, turn, corner, lever=None):
    """(the hip's loads on `patch`, a unit of each about the hip's middle, in the bed's frame; how much of each at once: `met_loads.rows`, each of the hip's
    six at the margin alone and the instants measured, all of it as the thigh has it) - for a piece held and loaded down the thigh, `lever` mm off
    the hip's middle, a force alone with no moment there: the thigh's falls from the hip toward the foot."""
    from tools.render import met_loads
    ld = hl.loads()
    return met_loads.units(patch, turn, -corner), met_loads.rows('hip', ld['force'], ld['moment'], lever)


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
    room, turn, corner, (x, y, z), (yu, zu) = room_of(name, h, place)
    (_q0, q1, _r_q), r = hl.stacks()['pitch']['gear'], np.hypot(y, z)
    face, x0 = 1e3 * (q1 + hf.HEAD_AIR_M), 1e3 * (q1 + hl.ARM_X)
    x1, pad = x0 + 1e3 * hl.ARM_M, x0 - 1e3 * hl.PAD_M
    held = (x >= face) & (x <= face + 1.5 * h) & _flange(r)
    kept = (x >= face) & (x <= x1) & _flange(r)
    bosses = _screws(x, yu, zu, pad, x1)
    loads, rows = _hipped(bosses & room, turn, corner)
    return dict(topo.case(name, room, kept | bosses, held, loads, h, share, extruded=True), rows=rows)


def _stub():
    """[(tri, colour)] m, the hip's frame: the thigh's tube as far as the knuckle's case has it."""
    from tools.render import clamped as cl, hip_knuckled as hk, hip_thigh as ht, knee_clamped as kc, mounting as m
    at = ht.knuckled(0.0)
    return cl.tilted(m.prism(m.circle(1e-3 * kl.tube('knee')[0], hf.TUBE_N, (kc.laid()['bone'], 0.0)), 1e-3 * (hk.mouth(at) - STUB_MM), 1e-3 * at.end, em.CARBON), -kc.tilt(kl.stated()), (0.0, 0.0))


def _knuckle(name, h, share, place=topo.PLACES[0]):
    """The thigh's knuckle's case: held round its screws' sleeves, the hip's loads on its bonded tube."""
    import numpy as np
    from machine.body import structural
    from tools.render import cut_cells, hip_knuckled as hk, hip_thigh as ht, knee_clamped as kc
    room, turn, corner, (x, y, z), (yu, zu) = room_of(name, h, place)
    at, wall, lean = ht.knuckled(0.0), kl.tube('knee')[1], kc.tilt(kl.stated())
    (bone, _z), low, c, s = at.tube, hk.mouth(at), math.cos(lean), math.sin(lean)
    held = _screws(x, yu, zu, at.pad - at.sleeve[1], at.pad)
    socket = (np.hypot(x - bone, zu) <= at.bore + at.wall) & (yu <= at.end)

    def shell(x_, y_, z_):                               # the tube's wall and its glue on either side
        up, out = c * y_ - s * z_, np.hypot(x_ - bone, s * y_ + c * z_)
        return (up < at.end) & (up > low - STUB_MM) & (out > at.core) & (out < at.bore)
    filled = cut_cells.filling(shell, (x, y, z), turn, h)
    carbon = 1e3 * structural.TUBE[0] * wall / (at.bore - at.core) * filled
    middle = 0.5 * (at.end + low)
    loads, rows = _hipped((filled > LEAST_OF) & (yu < low), turn, corner, np.array((bone, c * middle, -s * middle)))
    return dict(topo.case(name, room, held | socket, held, loads, h, share, extruded=True, mounted=carbon), rows=rows, inlaid=carbon)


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
    from tools.render import bodied, met_loads
    room, turn, corner, (x, y, z), _up = room_of(name, h, place)
    st, (small, big, _tip) = hl.stacks(), hl.teeth()
    (m0, m1, can), (_g0, g1, r_g) = st['roll']['motor'], st['roll']['gear']
    (_f0, _f1), (b0, _b1) = hl.needles()
    bosses = _block_screws(x, y, z, 1e3 * (g1 - hl.EAR_M - EAR_PAST_M), 1e3 * (g1 + hl.EAR_M) + 2.0 * BOSS_MM)
    stands = topo.standing([(t, None) for t in bodied.faces(JOINED[name])], turn, corner, h, room.shape) & ~room
    round_: Any = np.ones((3, 3, 3), bool)
    other, yoke = stands & (~np.asarray(ndimage.binary_dilation(room, round_), bool) | bosses), room if name == 'yoke' else stands
    low, roll = 1e3 * min(a for a, _b, _r in st['yaw'].values()), np.hypot(x - 1e3 * hl.ROLL_AT[0], y - 1e3 * hl.ROLL_AT[1])
    under, block = np.hypot(x, z), other if name == 'yoke' else room
    held = (room | other) & _flange(under) & (y >= low - 1.5 * h) & (y <= low + 1.0)
    seat = _flange(under) & (y <= low + 1.0)
    band = (roll <= 1e3 * (can + hl.walls()['roll']) + SEAT_MM) & (roll >= 1e3 * r_g) & (z >= 1e3 * m0) & (z <= 1e3 * g1) & block
    bore = (np.hypot(x, y) <= 1e3 * (hl.NEEDLE[0] + hl.HOUSED_M + BORE_PAST_M)) & (z >= 1e3 * b0) & (z <= 1e3 * g1) & block
    ld, push = hl.loads(), np.array([1.0 / (1e3 * big), 0.0, 0.0])        # the sector's tooth's, N, a newton millimetre of the roll's moment
    # known(the plate's middle, half of its two faces' sum, m to mm)
    mesh = turn @ np.array([1e3 * hl.ROLL_AT[0], 1e3 * (hl.ROLL_AT[1] - small), 500.0 * sum(hl.plate())]) - corner
    both = room | other
    cans = (topo.housed(roll, 1e3 * can, (z >= 1e3 * m0) & (z <= 1e3 * m1), both, h)
            + topo.housed(roll, 1e3 * r_g + 1.0, (z > 1e3 * m1) & (z <= 1e3 * g1), both, h))
    cans = np.where(np.asarray(ndimage.binary_dilation(yoke, round_, iterations=2), bool), 0.0, cans)      # the drive stands in the block, off the yoke

    loads = met_loads.units(bore, turn, -corner)[:5] + [[(bore, turn @ push, np.zeros(3), -corner),       # and the roll's through the pinion
                                                         (cans > 0.0 if cans.any() else band, -(turn @ push), np.zeros(3), mesh)]]
    met: Any = ndimage.binary_dilation(bosses & other, round_, iterations=math.ceil(topo.READ_OFF_MM / h))         # the stress is read off where they meet
    kept = (seat if name == 'yoke' else band | bore) | met
    return dict(topo.case(name, room, kept | bosses, held, loads, h, share, extruded=True,
                          mounted=np.where(other, 1e3 * structural.PAHT_CF[0], cans)),
                joined=bosses if name == 'yoke' else bosses | (cans > 0.0),       # they bear on each other where a screw holds them, no more
                rows=met_loads.rows('hip_roll', ld['force'], ld['moment']))


def _made(name):
    """What makes the case of the print `name`: the hip's here, the knee's and the ankle's in a module of their own."""
    from tools.render import knee_shaped
    return {'thigh arm': _arm, 'thigh knuckle': _knuckle, 'yoke': _crossed, 'block': _crossed, **knee_shaped.MADE}[name]


def bare(name, place=topo.PLACES[0], voxel=None):
    """(the case of the print `name` before its solid is stood in it and its clamps are drawn, its voxels' middles (x, y, z), mm)."""
    h, share = SHAPED[name]
    h = voxel or h
    _room_, turn, corner, spots, _up = room_of(name, h, place)
    return dict(_made(name)(name, h, share, place), stands=(turn, corner)), spots


@functools.lru_cache(maxsize=None)
def one(name, place=topo.PLACES[0], voxel=None):
    """The case of the one print `name` for `topo`, its room's voxels laid at `place` (`topo.PLACES`) or `voxel` mm wide: the room, what must stay, what holds it and its loads, in its bed's frame, and where that stands in the
    drawing (`stands`: its turn, its low corner mm). No other is drawn or filled for it."""
    from tools.render import bodied, clamps, cut_cells, gripped
    c, spots = bare(name, place, voxel)
    held = clamps.of(name)
    c = gripped.laid(c, held, spots, *c['stands']) if held else c
    return cut_cells.laid(c, bodied.faces(name), bodied.faces(JOINED[name]) if name in JOINED else None)


def drawn(name):
    """[(tri, colour)] of a shaped print's CAD solid (`topo.faced`), its sketch's frame, m - None where it is not
    shaped yet, or its solid does not carry its loads or lost a voxel told to stay."""
    case = one(name)
    if not topo.ready(case):
        return None
    _room_, turn, corner, _at, _up = room_of(name, SHAPED[name][0])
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
        got: dict[str, Any] = topo.shaped(one(name), log)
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
