"""The knee's mount, sketched: printed clamps and a black cage round the calf's inverters.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/knee_sheet.py OUT.png [--ahead M]

The knee's stack and the ankle's two drives under it as `skeleton.cans` lays them - the two back to back on one axis,
each inverter on its motor's back between them -, the leg's tubes' radii as `[skeleton] hung` has them. Printed
pieces, each laid on a bed face across the knee's axis and grown from it with nothing past 45 degrees. The stator
clamp (the thigh's side), printed from its front face: a slit band round the motor and on round the gearbox's still
housing to that face, the saddle up to where the thigh's tube ends and that tube's socket on it (`socketed`), one print with
the clamp; where the knee's inverter rides its motor's back, the board's cover behind it (`covered`) - its face flush
with the clamp's back, an open black honeycomb, the bus's hose in a holder of its ring and its lid off beside it
(`fittings`), the saddle over it - else a lip the motor is pushed back against. The multi-clamp (the shank's side),
printed from its front face and pushed onto the knee's output ring: a sleeve round that ring, webs, a slit band
round the pitch drive's motor and on from its back a solid black cage round both inverters, a narrow slot for each
phase, and the shank's tube's socket on a foot under it - the foot on the cage and on past it on the pitch drive's band. The pitch drive goes in through the cage's open top, its inverter resting on the cage's floor; the roll
drive, its inverter first, after it, held by a collar - the third piece, printed from its flange - screwed onto the
cage's top. The drives let down the shank just so far that the cage keeps AIR_M off the knee's stator (`laid`); the
thigh's tube on a line through the hip's axis, leant (`tilt`) to pass `ahead` of the knee's by the least that lets the
knee bend to the end of its travel (`knee_stop.ahead`), the shank's tube on its own line (`shank_line`).
"""
import functools
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import boards  # noqa: E402
from tools.render import calf_wired as cw  # noqa: E402
from tools.render import clamped as cl  # noqa: E402
from tools.render import covered as cv  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import knee_mount as km  # noqa: E402
from tools.render import leaves  # noqa: E402
from tools.render import sized as ks, socketed as so  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import pinched, tees, thigh_linked, windowed  # noqa: E402

#: The air each clamp keeps off what it passes, how far a lip overlaps the face of the drive pushed against it and
#: how thick the stator clamp's lip is along the axis, m.
AIR_M, LIP_M, LIP_X = 0.002, 0.004, 0.007
#: The depth of the foot the shank's socket stands on, m; how far past its socket a tube is drawn, m; how high up the thigh's socket its saddle's
#: flanks leave it, m - the tube has handed on half its moment there, and no corner stands under it -; how far past the cover's face that socket's
#: back stands, m: so far that as much print is left between the tube and the clamp's bed as the thinnest a print has - it was 0.9 mm.
FOOT_M, STUB_M, FLARE_M, PROUD_M = 0.016, 0.060, 0.020, 0.0035
#: The least wall of the stator clamp's band, m, fifteen lines: a line more and the board's cover round it pushes the calf's drives down the shank, off the hubs their levers and rods are laid on - with eighteen they
#: stood 1.75 mm under them, and no lever went on its ring. The cover's wall ends off that band by the round the shell steps down behind it (`clamped.STEP_M`).
STATOR_M = 0.0090
#: The least wall of the multi-clamp's band round the pitch drive, m: where the cage's cone runs out on it the shank's sideways load draws it oval,
#: and there, 6.6 mm as its grip asks, it was the clamp's weakest place. Twenty-two lines.
PITCH_M = 0.0132
#: The least wall of the multi-clamp's ring round the knee's output ring, m: its two screws draw it together where half of it goes round no drive, and with 12.6 mm that bent it, x0.77. Twenty-six lines.
OUTPUT_M = 0.0156
#: The collar's band's wall, m, ten lines: with eleven the roll's rod came by it 0.8 mm off, the toes down.
COLLAR_WALL_M = 0.0060
#: The collar's flange's thickness, m, the screws holding it to the cage's top, and how far within the middle of that one's wall they stand, m: on it their holes' mouths ran out over the flange's rim.
COLLAR_M, SCREWS, BOLTS_IN_M = 0.006, 6, 0.0004
#: An insert's radius as a share of its screw's head's height.
INSERT = 0.8
#: A band clear of a drive's still housing; a band's ends in from its motor's and into a saddle's plate; the room a
#: screw's mark stands off its head, m.
SPLIT_M, IN_M, SKIN_M = em.SPLIT_M, 0.002, m.SKIN_M
#: The outlet's collar past its pipe's radius, m.
RIM_PAST_M = tees.COLLAR_PAST
#: The printed pieces: (still's, turning's, turning's, still's) parts each takes in.
PIECES = (('thigh link',), ('link',),
          ('collar',), ('board cover',), ('board lid',))


def _named():
    """{joint: ({part: (x0, x1, r)}, (y, z))} of the knee's and the ankle's drives as `skeleton.cans` lays them."""
    from machine.body import drives, skeleton
    stacks = {}
    for joint, _rides, at, _axis, r, half in skeleton.cans():
        if joint in ('left_knee', 'left_ankle', 'left_ankle_roll'):
            parts, _yz = stacks.setdefault(joint, ([], (float(at[1]), float(at[2]))))
            parts.append((float(at[0]) - half, float(at[0]) + half, float(r)))
    return {j: ({p: s for (p, *_), s in zip(drives.along(j), parts)}, yz) for j, (parts, yz) in stacks.items()}


def knee_board():
    """The knee's inverter (x0, x1, r) where it rides its motor's back; None where it lies apart."""
    return _named()['left_knee'][0].get('board')


def stack():
    """(knee's motor (x0, x1, r), knee's gear (x0, x1, r), {'pitch'/'roll': ({part: (x0, x1, r)}, (y, z))}, thigh's
    tube r, shank's tube r): the knee's gearbox at +x, each ankle drive where `skeleton.cans` lays it on the shank."""
    from machine.body import skeleton
    named = _named()

    def radius(seg, end):
        r = skeleton.HUNG[seg][1]
        return float(r[end] if isinstance(r, tuple) else r)
    knee = named['left_knee'][0]
    return (knee['motor'], knee['gear'], {'pitch': named['left_ankle'], 'roll': named['left_ankle_roll']},
            radius('thigh', -1), radius('shank', 0))


def _need(a, b):
    """The least distance between the axes of two stacks of drums [(x0, x1, r)] that leaves AIR_M between each two
    sharing a span along x, m (0 where none do)."""
    return max([ra + rb + AIR_M for a0, a1, ra in a for b0, b1, rb in b if min(a1, b1) > max(a0, b0)], default=0.0)


def laid() -> dict[str, Any]:
    """The trial's layout, m: {'bone': the tubes' line along x, 'bed': (stator clamp's, multi-clamp's, collar's) bed
    faces along x, 'stator', 'output', 'pitch_band', 'collar': profiles [(x, bore, outside)], 'cage': (x0, x1, bore,
    outside), 'pitch'/'roll': ({part: (x0, x1, r)}, (y, z)) the ankle's drives back to back on one axis, let down the
    shank just so far that the cage and the collar keep AIR_M off the knee's stator, 'drop': that move, 'walls':
    each band's wall, 'cover': the knee's
    board's cover's (face, seat, board's radius, band's outside, how far on over that) or None, 'rim': the cage's rim's (wall, its
    screws' thread mm), the collar screwed into it (`sized.rim`), 'saddle': the stator clamp's saddle's (from, to)
    along x - from the clamp's back to AIR_M short of the multi-clamp, the stator's band on round the gearbox's
    still housing to its front: the clamp grows off that face, nothing hung}."""
    (m0, m1, can), (g0, g1, ring), ankles, thigh, _shank = stack()
    (pitch, (py, pz)), (roll, (ry, rz)) = ankles['pitch'], ankles['roll']
    assert abs(py - ry) < 1e-9 and abs(pz - rz) < 1e-9, "the ankle's drives on one axis"
    (pm0, _pm1, r_m), (rm0, rm1, _rm) = pitch['motor'], roll['motor']
    (pg0, pg1, _pgr) = pitch['gear']
    assert rm1 <= pm0 and 'board' in pitch and 'board' in roll, 'the inverters on the motors\' backs, facing'
    k_split = g0 + em.OUTPUT_SHARE * (g1 - g0)           # the knee's gearbox's still housing, then its output ring
    bed_s = max(g1, pg0 + em.OUTPUT_SHARE * (pg1 - pg0) - SPLIT_M)   # the pitch drive's housing's end
    board = knee_board()
    bed_t = board[0] - AIR_M - cv.WALL_M if board else m0 - LIP_X   # the cover's face, else the lip behind the motor
    back = bed_t - PROUD_M                               # the thigh's socket's back, PROUD_M past the cover's face
    bone = back + so.roofed(thigh)
    front = min(bone + so.roofed(thigh), min(k_split + SPLIT_M, pm0) - AIR_M)   # its saddle's front, AIR_M
    t_s, t_o, t_p, t_l = STATOR_M, OUTPUT_M, PITCH_M, COLLAR_WALL_M                    # short of the multi-clamp
    stator = ([] if board else [(bed_t, can - LIP_M, can + t_s), (m0, can - LIP_M, can + t_s)]) + [
        (m0, can, can + t_s), (front, can, can + t_s)]   # to the saddle's front, round the gearbox's housing or short
    cover = (bed_t, m0 - cl.STEP_M, board[2], can + t_s, cl.STEP_M + cv.ON_M) if board else None
    output = [(k_split + SPLIT_M, ring, ring + t_o), (bed_s, ring, ring + t_o)]   # on past the ring, a sleeve
    r_c = max(pitch['board'][2], roll['board'][2]) + boards.LEAD_M   # round the inverters and their leads
    rim = ks.rim(ks.torque('ankle'), 1e3 * r_c, SCREWS)  # the collar screwed into its rim, carrying the roll's torque
    o_c, o_m = r_c + 1e-3 * rim[0], r_m + t_p
    pitch_band = [(pm0, r_m, o_c), (pm0 + o_c - o_m, r_m, o_m), (bed_s, r_m, o_m)]   # its outside a 45-degree cone
    cage = (rm1, pm0, r_c, o_c)                          # from the roll motor's back to the pitch motor's
    collar = [(rm0 + IN_M, r_m, r_m + t_l), (rm1 - COLLAR_M, r_m, r_m + t_l), (rm1 - COLLAR_M, r_m, o_c),
              (rm1, r_m, o_c)]
    still = [(m0, m1, can), (g0, k_split, ring)] + cl.hull(stator) + ([board, cv.span(*cover)] if board and cover else [])
    held = (list(pitch.values()) + list(roll.values()) + cl.hull(pitch_band) + [(cage[0], cage[1], o_c)]
            + cl.hull(collar))
    cy = min(py, -math.sqrt(max(_need(held, still) ** 2 - pz ** 2, 0.0)))
    return {'bone': bone, 'bed': (bed_t, bed_s, rm1), 'stator': stator, 'output': output, 'pitch_band': pitch_band,
            'cage': cage, 'collar': collar, 'pitch': (pitch, (cy, pz)), 'roll': (roll, (cy, rz)), 'drop': py - cy,
            'walls': {'stator': t_s, 'output': t_o, 'pitch': t_p, 'collar': t_l}, 'cover': cover, 'rim': rim, 'saddle': (back, front)}


@functools.lru_cache(maxsize=None)
def fittings():
    """(pad, spot, marks): the knee's hose's two outlets, (y, z) m about the knee's axis with the leg straight - `spot`
    on the calf's collar's flange midway across it, `pad` on the knee's board's guard's face - and the bus's marks
    on that guard [(kind, (y, z) shares of its bore)]. The collar's ahead of the calf's drives, off their rods
    behind, as far round as its pipe still runs to the knee's axis clear of the collar - where that way grazes
    the flange's circle -, the nearest there clear of the flange's screws' heads; the guard's across the knee's
    axis from it with the knee at the middle of its travel (`covered.across`), but for what bows the hose one way (`tees.BOWED_DEG`). None
    with no board on the knee."""
    import numpy as np
    from machine.body import drives
    lay = laid()
    if not lay['cover']:
        return None
    (cy, cz), (_c0, _c1, r_c, o_c) = lay['roll'][1], lay['cage']
    ring, rim = 0.5 * (lay['collar'][0][2] + o_c), tees.PIPE[1] + RIM_PAST_M   # midway across; the outlet's collar
    head = 1e-3 * ks.PINCHES[ks.THREADS.index(lay['rim'][1])][1]         # a screw's head, on the rim's circle
    screws = np.arange(SCREWS) * 2.0 * math.pi / SCREWS
    clear = math.asin(min(1.0, (rim + head + AIR_M) / (0.5 * (r_c + o_c))))
    turns = np.radians(np.arange(0.0, 180.0, 0.5))                       # ahead of the calf's axis
    free = turns[np.abs((turns[:, None] - screws[None, :] + math.pi) % (2.0 * math.pi) - math.pi).min(axis=1) >= clear]
    graze = math.acos(ring / math.hypot(cy, cz))                         # its way to the knee's axis a tangent
    turn = float(free[free <= graze].max())
    spot = (cy + ring * math.cos(turn), cz + ring * math.sin(turn))
    pad, marks = cv.across(math.atan2(spot[1], spot[0]) + math.radians(tees.BOWED_DEG[0]), drives.TRAVEL['knee'], *lay['cover'][2:4])
    return pad, spot, marks


def seats(ahead=0.0):
    """(top, low), m: the stator clamp's saddle's top on its band, the socket's width `ahead` of the axis, and the
    multi-clamp's foot's bottom under the cage - where the two tubes end, each in its socket from there on."""
    (_m0, _m1, can), _gear, _ankles, thigh, _shank = stack()
    lay = laid()
    over = can + lay['walls']['stator'] - 0.001
    over = max(over, cv.span(*lay['cover'])[2] + cv.FIT_M) if lay['cover'] else over   # over the board's cover
    half = so.bore_r(thigh) + socketed_in('thigh')[0]
    z_t = (ahead - half, ahead + half)
    near = 0.0 if z_t[0] <= 0.0 <= z_t[1] else min(abs(z_t[0]), abs(z_t[1]))
    top = math.sqrt(max(over ** 2 - near ** 2, 0.0)) + em.SADDLE_M
    return top, lay['pitch'][1][0] - (lay['cage'][3] - 0.001) - FOOT_M


def seated():
    """[(tri, colour)]: the multi-clamp and the shank's tube's socket under it, as `bodies` draws them."""
    return _linked(laid(), seats()[1])


def tilt(ahead):
    """The thigh's tube's lean back from upright about the knee's axis, rad: its line through the hip's axis - radial
    there, where nothing folds against it - and `ahead` of the knee's, m."""
    from machine.body.figure import THIGH
    return math.asin(ahead / THIGH)


def shank_line():
    """How far ahead of the ankle's drives' axis the shank's tube runs, m: nearly through it - the slimmest shin -,
    as far forward as keeps its fork AIR_M off the rods' lower ends where the toes are farthest down (`leaves`)."""
    return leaves.reach()[1] + AIR_M + em.flanged(stack()[4], kl.loads('knee'))[2][1]


def moved(tris, x=0.0, y=0.0, z=0.0):
    """`tris` moved by (x, y, z), m."""
    return [(tri + (x, y, z), c) for tri, c in tris]


def _drums(stack, y, z, turn=0.0):
    """[(tri, colour)] of a drive's `stack` about (y, z): its inverter the board itself where its model is beside."""
    inks, out = {'board': em.BOARD, 'motor': em.SERVO, 'gear': em.GEAR}, []
    for part, (x0, x1, r) in stack.items():
        board = part == 'board' and boards.placed(x0, x1, (y, z), x1 if stack['motor'][0] >= x1 - 1e-9 else x0, turn)
        out += board or moved(em.drum(r, x0, x1, inks[part]), y=y, z=z)
    return out


@functools.lru_cache(maxsize=None)
def socketed_in(limb):
    """(its wall, how far under the tube's axis its flat on the bed is, how far over it its top is cut flat), m, of the socket the `limb`'s tube
    ('thigh', 'shank') stands in at the knee (`socketed`): the least wall that bears the knee's loads and closes over its bore's roof -
    the clamps' beds ahead of the tubes' line, their backs behind it."""
    lay, (thigh, shank) = laid(), stack()[3:]
    back, tube = lay['bone'] - lay['saddle'][0], thigh if limb == 'thigh' else shank
    bed = (lay['saddle'][1] if limb == 'thigh' else lay['bed'][1]) - lay['bone']
    return so.walled(tube, kl.loads('knee'), bed, back), bed, back


def collar():
    """[(tri, colour)]: the calf's collar round its roll drive, one solid (`ringed`), the knee's frame."""
    from tools.render import knee_eared as ke
    from tools.render import ringed
    lay = laid()
    return [(tri, em.FRAME) for tri in ringed.drawn(ke.collar_ears(lay), [tuple(1e3 * v for v in row) for row in lay['collar']])]


def _still(ahead):
    """({name: tris} of the thigh's side, leant to the hip, its tube's face's height): the knee's drive, its inverter under
    its guard - its bus's terminals beside the hose's holder, its lid off -, the stator clamp - its band, and its saddle one with
    the socket of the thigh's tube -, and that tube."""
    from tools.render import knee_eared as ke
    (m0, m1, can), (g0, g1, ring), _ankles, thigh, _shank = stack()
    lay, board = laid(), knee_board()
    still = {'knee drive': em.drum(can, m0, m1, em.SERVO) + em.drum(ring, g0, g0 + em.OUTPUT_SHARE * (g1 - g0), em.GEAR)}
    sizes = ke.thigh_sizes(ahead)
    stood = thigh_linked.flanks(sizes)
    if board:
        fitted: Any = fittings()
        pad, _spot, marks = fitted
        face, _seat, board_r, band_r, _on = lay['cover']
        laid_at = (board[0], board[1], (0.0, 0.0), board[1], cv.turned(pad))
        still['knee drive'] += boards.placed(*laid_at) or em.drum(board[2], board[0], board[1], em.BOARD)
        still['knee leads'] = boards.leads(*laid_at, band_r) + boards.wired(      # the phases' leads; the bus's, a branch
            *laid_at, 0.0, pad, lid=board[1] - face, tee=True)                    # off the holder's T-cross
        still['board cover'] = cv.cover(*lay['cover'], outlet=pad, window=boards.window(cv.turned(pad)), stood=(0.5 * (stood[0] + stood[1]), 0.5 * (stood[1] - stood[0]) + AIR_M / band_r))
        still['board lid'] = cv.lid(face, board_r, band_r, marks, pad)
    top = seats(ahead)[0]
    still['thigh link'], still['stator screws'] = [(tri, em.FRAME) for tri in thigh_linked.drawn(sizes)], pinched.metal(sizes.ears)
    still['thigh tube'] = m.prism(m.circle(thigh, em.TUBE_N, (lay['bone'], ahead)), top, top + so.deep(thigh) + STUB_M, em.CARBON)
    still['thigh tube'] = cl.tilted(still['thigh tube'], -tilt(ahead), (0.0, 0.0))        # drawn upright, then leant to the hip
    return windowed.joined('stator clamp', still, PIECES[0]), top


def bolted(lay):
    """How far off the calf's axis the collar's screws stand, m."""
    return 0.5 * sum(lay['cage'][2:]) - BOLTS_IN_M


def _screwed(lay, socket):
    """[(tri, colour)]: the screws through the collar's flange into the cage's top rim, a brass insert under each."""
    import numpy as np
    heads, (cy, cz), bed = [], lay['pitch'][1], lay['bed'][2]
    head_r, head_h = 1e-3 * ks.PINCHES[ks.THREADS.index(lay['rim'][1])][1], 1e-3 * lay['rim'][1]
    bolt, x_f = bolted(lay), bed - COLLAR_M
    for t in np.arange(SCREWS) * 2.0 * math.pi / SCREWS:
        c = (cy + bolt * math.cos(t), cz + bolt * math.sin(t))
        heads += m.cylinder_x(head_r, x_f - head_h, x_f, em.BOLT, k=16, at=c)
        heads += m.prism(m.socket_outline(socket, head_r * 0.5) + c, x_f - head_h - SKIN_M, x_f - head_h, em.VOID, axis=0)
        heads += m.cylinder_x(INSERT * head_h, bed - 0.0001, bed + 0.0001, m.BRASS, k=16, at=c)
    return heads


def way_in():
    """(where, which way (3,)), m, the knee's frame: the trunk's hose's end on the shank's socket's foremost bevel behind the cage, from there straight to the well over the tube's end."""
    import numpy as np
    from tools.render import bored
    (wall, _bed, roof), low = socketed_in('shank'), seats()[1]
    half, ahead = so.bore_r(stack()[4]) + wall, shank_line()
    deep, well = roof - half * (math.sqrt(2.0) - 1.0), low + 0.5 * bored.WELL_M                    # known(the bevel's: a flat at 45 degrees round a circle)
    at, aim = np.array((laid()['bone'] - roof + 0.5 * deep, well, ahead + half - 0.5 * deep)), np.array((laid()['bone'], well, ahead))
    return tuple(at), tuple((aim - at) / np.linalg.norm(aim - at))


def _linked(lay, low):
    """[(tri, colour)]: the multi-clamp with the shank's tube's socket, that one's end at `low` (y), one solid (`knee_linked`)."""
    from tools.render import knee_eared as ke
    from tools.render import knee_linked
    return [(tri, em.FRAME) for tri in knee_linked.drawn(ke.link_sizes(lay, low))]


def _turning(low, socket):
    """{name: tris} of the shank's side, the leg straight: the knee's output ring, the multi-clamp round it (`knee_linked`), the calf's two
    drives in the cage and the collar with their leads, the shank's tube's socket at `low` (y) and that tube."""
    from tools.render import knee_eared as ke
    _motor, (g0, g1, ring), _ankles, _thigh, shank = stack()
    lay, spot = laid(), fittings()
    (pitch, (py, pz)), (roll, (ry, rz)) = lay['pitch'], lay['roll']
    out = {'output ring': em.drum(ring, g0 + em.OUTPUT_SHARE * (g1 - g0), g1, em.OUTPUT),
           'link': _linked(lay, low), 'pitch drive': _drums(pitch, py, pz),
           'roll drive': _drums(roll, ry, rz, cw.TURNS['roll']),
           'calf leads': cw.leads(lay, spot[1]) if spot else [],       # its boards branches off the collar's T-cross
           'collar': collar(), 'collar screws': _screwed(lay, socket) + pinched.metal(ke.collar_ears(lay))}
    from tools.render import knee_linked
    out['link screws'] = [t for ears in knee_linked.ears(ke.link_sizes(lay, low)) for t in pinched.metal(ears)]
    out['shank tube'] = m.prism(m.circle(shank, em.TUBE_N, (lay['bone'], shank_line())), low - so.deep(shank) - STUB_M, low, em.CARBON)
    return windowed.joined('multi-clamp', out, PIECES[1])


def bodies(flex=0.0, socket='torx', ahead=0.0):
    """(parts, cables, still {name: tris}, turning {name: tris}) of the knee's trial, the shank's side turned by
    `flex` degrees, the thigh's tube's line through the hip's axis and `ahead` of the knee's, the shank's on its own
    (`shank_line`), m. known(form: the cables' drawn length and round, m)"""
    (still, face_t), low = _still(ahead), seats(ahead)[1]
    turning = _turning(low, socket)
    bone, run, ahead_s = laid()['bone'], so.deep(stack()[3]) + STUB_M, shank_line()
    cables = cl.tilted(km.wire([(bone, face_t + run, ahead), (bone, face_t, ahead)], 0.002, em.CABLE), -tilt(ahead), (0.0, 0.0))
    cables += km.turn(km.wire([(bone, low, ahead_s), (bone, low - run, ahead_s)], 0.002, em.CABLE), flex)
    parts = [t for v in still.values() for t in v] + km.turn([t for v in turning.values() for t in v], flex)
    return parts, cables, still, turning
