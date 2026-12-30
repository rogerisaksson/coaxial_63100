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
from tools.render import tees  # noqa: E402

#: The air each clamp keeps off what it passes, how far a lip overlaps the face of the drive pushed against it and
#: how thick the stator clamp's lip is along the axis, m.
AIR_M, LIP_M, LIP_X = 0.002, 0.004, 0.007
#: The depth of the foot the shank's socket stands on, m; how far past its socket a tube is drawn, m; how high up the thigh's socket its saddle's
#: flanks leave it, m - the tube has handed on half its moment there, and no corner stands under it -; how far past the cover's face that socket's
#: back stands, m.
FOOT_M, STUB_M, FLARE_M, PROUD_M = 0.012, 0.060, 0.020, 0.002
#: The least wall of the stator clamp's band, m: as thin as its hoop and its screws ask, 7.5 mm, its room carried the knee's loads x0.96 where the
#: saddle meets the band; this x1.17 at the least place of its grid.
STATOR_M = 0.0085
#: The collar's flange's thickness, m, and the screws holding it to the cage's top.
COLLAR_M, SCREWS = 0.006, 6
#: An insert's radius as a share of its screw's head's height.
INSERT = 0.8
#: How far the exploded view pulls each part along the way it goes on, m.
APART_M = 0.05
#: A band clear of a drive's still housing; a band's ends in from its motor's and into a saddle's plate; the room a
#: screw's mark stands off its head, m.
SPLIT_M, IN_M, SKIN_M = em.SPLIT_M, 0.002, m.SKIN_M
#: The outlet's collar past its pipe's radius, m; the round a web leaves its circles by, m, and how many times as deep it is as the neck a hand
#: check asks (`sized.neck`): as deep alone it bore the knee's swing x1.04 by the elements, all solid.
RIM_PAST_M, WEB_SOFT_M, WEB_X = tees.COLLAR_PAST, 0.018, 1.2
#: The printed pieces: (still's, turning's, turning's, still's) parts each takes in.
PIECES = (('stator band', 'saddle'), ('output band', 'web', 'pitch band', 'cage', 'shank seat'),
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
    each band's wall, gripping its drum's torque and hiding its pinch screws (`sized.band`), 'cover': the knee's
    board's cover's (face, seat, board's radius, band's outside) or None, 'rim': the cage's rim's (wall, its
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
    knee, ankle = kl.loads('knee')['swing'], ks.torque('ankle')                       # short of the multi-clamp
    grips = {'stator': (knee, 1e3 * can, 1e3 * (min(m1 - IN_M, front) - m0)), 'output': (knee, 1e3 * ring, 1e3 * (
        g1 - k_split - SPLIT_M)), 'pitch': (ankle, 1e3 * r_m, 1e3 * (bed_s - pm0)), 'collar': (ankle, 1e3 * r_m, 1e3 * (
            rm1 - COLLAR_M - rm0 - IN_M))}
    walls = {k: 1e-3 * ks.band(*grip) for k, grip in grips.items()}
    walls['stator'] = max(walls['stator'], STATOR_M)
    t_s, t_o, t_p, t_l = walls['stator'], walls['output'], walls['pitch'], walls['collar']
    stator = ([] if board else [(bed_t, can - LIP_M, can + t_s), (m0, can - LIP_M, can + t_s)]) + [
        (m0, can, can + t_s), (front, can, can + t_s)]   # to the saddle's front, round the gearbox's housing or short
    cover = (bed_t, m0, board[2], can + t_s) if board else None
    output = [(k_split + SPLIT_M, ring, ring + t_o), (bed_s, ring, ring + t_o)]   # on past the ring, a sleeve
    r_c = max(pitch['board'][2], roll['board'][2]) + boards.LEAD_M   # round the inverters and their leads
    rim = ks.rim(ankle, 1e3 * r_c, SCREWS)               # the collar screwed into its rim, carrying the roll's torque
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
            'walls': walls, 'cover': cover, 'rim': rim, 'saddle': (back, front)}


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
    """[(tri, colour)]: the shank's seat under the cage, as `bodies` draws it."""
    return _seated(laid(), seats()[1])


def tilt(ahead):
    """The thigh's tube's lean back from upright about the knee's axis, rad: its line through the hip's axis - radial
    there, where nothing folds against it - and `ahead` of the knee's, m."""
    from machine.body.figure import THIGH
    return math.asin(ahead / THIGH)


def shank_line():
    """How far ahead of the ankle's drives' axis the shank's tube runs, m: nearly through it - the slimmest shin -,
    as far forward as keeps its fork AIR_M off the rods' lower ends where the toes are farthest down (`leaves`)."""
    return leaves.reach()[1] + AIR_M + em.flanged(stack()[4], kl.loads('knee'))[2][1]


def _moved(tris, x=0.0, y=0.0, z=0.0):
    """`tris` moved by (x, y, z), m."""
    return [(tri + (x, y, z), c) for tri, c in tris]


def _drums(stack, y, z, turn=0.0):
    """[(tri, colour)] of a drive's `stack` about (y, z): its inverter the board itself where its model is beside."""
    inks, out = {'board': em.BOARD, 'motor': em.SERVO, 'gear': em.GEAR}, []
    for part, (x0, x1, r) in stack.items():
        board = part == 'board' and boards.placed(x0, x1, (y, z), x1 if stack['motor'][0] >= x1 - 1e-9 else x0, turn)
        out += board or _moved(em.drum(r, x0, x1, inks[part]), y=y, z=z)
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


def _still(ahead):
    """({name: tris} of the thigh's side, leant to the hip, its tube's face's height): the knee's drive, its inverter under
    its guard - its bus's terminals beside the hose's holder, its lid off -, the stator clamp - its band, and its saddle one with
    the socket of the thigh's tube -, and that tube."""
    import numpy as np
    (m0, m1, can), (g0, g1, ring), _ankles, thigh, _shank = stack()
    lay, board = laid(), knee_board()
    still = {'knee drive': em.drum(can, m0, m1, em.SERVO) + em.drum(ring, g0, g0 + em.OUTPUT_SHARE * (g1 - g0), em.GEAR)}
    over = can + lay['walls']['stator'] - 0.001     # the saddle on the band, its waist the least that holds
    x_t = lay['saddle']                                  # the saddle AIR_M short of the multi-clamp, however bent
    wide, first = over, x_t[0]
    if board:
        fitted: Any = fittings()
        pad, _spot, marks = fitted
        face, _seat, board_r, band_r = lay['cover']
        laid_at = (board[0], board[1], (0.0, 0.0), board[1], cv.turned(pad))
        still['knee drive'] += boards.placed(*laid_at) or em.drum(board[2], board[0], board[1], em.BOARD)
        still['knee leads'] = boards.leads(*laid_at, band_r) + boards.wired(      # the phases' leads; the bus's, a branch
            *laid_at, 0.0, pad, lid=board[1] - face, tee=True)                    # off the holder's T-cross
        still['board cover'] = cv.cover(*lay['cover'], outlet=pad, window=boards.window(cv.turned(pad)))
        still['board lid'] = cv.lid(face, board_r, band_r, marks, pad)
        _a, first, outside = cv.span(*lay['cover'])      # over the cover the saddle keeps off it, on the band it holds
        wide = max(over, outside + cv.FIT_M)
    still['stator band'] = cl.turned(lay['stator'], math.pi)
    top, bone, (wall, bed, roof) = seats(ahead)[0], lay['bone'], socketed_in('thigh')
    half = so.bore_r(thigh) + wall
    round_ = [np.round(ring - (bone, top, ahead), 9) for ring in cl.saddled(x_t, over, top + FLARE_M, (ahead - half, ahead + half), first, wide)]
    still['saddle'] = _moved(so.lying(thigh, wall, so.deep(thigh), 1.0, grow=-1.0, bed=bed, roof=roof, on=round_), bone, top, ahead)
    still['thigh tube'] = m.prism(m.circle(thigh, em.TUBE_N, (bone, ahead)), top, top + so.deep(thigh) + STUB_M, em.CARBON)
    for k in ('saddle', 'thigh tube'):                   # the thigh's side drawn upright, then leant to the hip
        still[k] = cl.tilted(still[k], -tilt(ahead), (0.0, 0.0))
    return still, top


def _screwed(lay, socket):
    """[(tri, colour)]: the screws through the collar's flange into the cage's top rim, a brass insert under each."""
    import numpy as np
    heads, (cy, cz), (_c0, _c1, r_c, o_c), bed = [], lay['pitch'][1], lay['cage'], lay['bed'][2]
    head_r, head_h = 1e-3 * ks.PINCHES[ks.THREADS.index(lay['rim'][1])][1], 1e-3 * lay['rim'][1]
    bolt, x_f = 0.5 * (r_c + o_c), bed - COLLAR_M
    for t in np.arange(SCREWS) * 2.0 * math.pi / SCREWS:
        c = (cy + bolt * math.cos(t), cz + bolt * math.sin(t))
        heads += m.cylinder_x(head_r, x_f - head_h, x_f, em.BOLT, k=16, at=c)
        heads += m.prism(m.socket_outline(socket, head_r * 0.5) + c, x_f - head_h - SKIN_M, x_f - head_h, em.VOID, axis=0)
        heads += m.cylinder_x(INSERT * head_h, bed - 0.0001, bed + 0.0001, m.BRASS, k=16, at=c)
    return heads


def _seated(lay, low):
    """[(tri, colour)]: the shank's seat: the foot its tube's socket stands on at `low` (y), on the cage and on past it on the pitch drive's
    band, straight down as wide as the socket - and that socket, its own foot on the print's bed."""
    shank, (cy, cz), (c0, c1, _r_c, o_c), ahead, bone = stack()[4], lay['pitch'][1], lay['cage'], shank_line(), lay['bone']
    (wall, bed, roof), long_ = socketed_in('shank'), so.deep(shank)
    half, foot = so.bore_r(shank) + wall, []
    zs, (first, last) = (ahead - half, ahead + half), (bone - roof, lay['bed'][1])
    for round_, x0, x1 in ((o_c - 0.001, c0, c1), (lay['pitch_band'][-1][2] - 0.001, c1, last), (o_c + AIR_M, first, c0)):
        foot += em.rounded(cl.cupped((cy, cz), round_, low, zs), x0, x1, em.FRAME, axis=0, r=cl.EDGE_M, steps=1)
    return foot + _moved(so.lying(shank, wall, long_, -1.0, grow=-1.0, bed=bed, roof=roof, foot=so.footed(shank, wall, long_, bed)), bone, low, ahead)


def _turning(low, socket):
    """{name: tris} of the shank's side, the leg straight: the knee's output ring, the multi-clamp round it, the calf's two
    drives in the cage and the collar with their leads, the shank's seat at `low` (y) and its tube."""
    _motor, (g0, g1, ring), _ankles, _thigh, shank = stack()
    lay, spot = laid(), fittings()
    (pitch, (py, pz)), (roll, (ry, rz)), (c0, c1, r_c, o_c) = lay['pitch'], lay['roll'], lay['cage']
    out = {'output ring': em.drum(ring, g0 + em.OUTPUT_SHARE * (g1 - g0), g1, em.OUTPUT),
           'output band': cl.turned(lay['output'], em.SLIT), 'pitch drive': _drums(pitch, py, pz),
           'roll drive': _drums(roll, ry, rz, cw.TURNS['roll']),
           'calf leads': cw.leads(lay, spot[1]) if spot else [],       # its boards branches off the collar's T-cross
           'pitch band': _moved(cl.turned(lay['pitch_band'], em.SLIT), y=py, z=pz),
           'cage': _moved(cl.slotted(r_c, o_c, c0, c1, cw.slots(lay), cv.BLACK), y=py, z=pz),
           'collar': _moved(cl.turned(lay['collar'], em.SLIT), y=py, z=pz), 'collar screws': _screwed(lay, socket)}
    first, bed, web = lay['output'][0][0], lay['bed'][1], []     # the web starts at the cage's end or its band
    depth = 1e-3 * WEB_X * ks.neck(1e3 * (bed - first))  # from the knee's output band down to the cage, then the band
    for x0, x1, outside in ((first, c1, o_c), (c1, bed, lay['pitch_band'][-1][2])):
        if x1 > x0:
            outline = cl.bridged((0.0, 0.0), lay['output'][-1][2] - 0.001, (py, pz), outside - 0.001, depth, WEB_SOFT_M)
            web += em.rounded(outline, x0, x1, em.FRAME, axis=0, r=cl.EDGE_M, steps=1)
    out.update({'web': web, 'shank seat': _seated(lay, low), 'shank tube': m.prism(
        m.circle(shank, em.TUBE_N, (lay['bone'], shank_line())), low - so.deep(shank) - STUB_M, low, em.CARBON)})
    return out


def _pulled(still, turning):
    """[(tri, colour)] of both sides drawn apart, each part pulled the way it goes on: known(form: how far, shares of
    APART_M)."""
    parts = still['knee drive'] + turning['output ring']
    parts += [t for k in PIECES[0] + ('thigh tube',) for t in _moved(still[k], x=-APART_M)]   # off the motor
    parts += _moved(still.get('board cover', []), x=-2.0 * APART_M)                  # off the board behind it
    parts += _moved(still.get('board lid', []), x=-2.6 * APART_M)                    # its lid off it
    parts += [t for k in PIECES[1] + ('shank tube',) for t in _moved(turning[k], x=APART_M)]  # off the output
    parts += _moved(turning['pitch drive'], x=-1.8 * APART_M)          # out through the cage's open top
    parts += [t for k in ('collar', 'collar screws') for t in _moved(turning[k], x=-2.8 * APART_M)]
    return parts + _moved(turning['roll drive'], x=-3.8 * APART_M)


def bodies(apart=False, flex=0.0, socket='torx', ahead=0.0):
    """(parts, cables, still {name: tris}, turning {name: tris}) of the knee's trial, the shank's side turned by
    `flex` degrees, the thigh's tube's line through the hip's axis and `ahead` of the knee's, the shank's on its own
    (`shank_line`), m. known(form: the cables' drawn length and round, m)"""
    (still, face_t), low = _still(ahead), seats(ahead)[1]
    turning = _turning(low, socket)
    if apart:
        return _pulled(still, turning), [], still, turning
    bone, run, ahead_s = laid()['bone'], so.deep(stack()[3]) + STUB_M, shank_line()
    cables = cl.tilted(km.wire([(bone, face_t + run, ahead), (bone, face_t, ahead)], 0.002, em.CABLE), -tilt(ahead), (0.0, 0.0))
    cables += km.turn(km.wire([(bone, low, ahead_s), (bone, low - run, ahead_s)], 0.002, em.CABLE), flex)
    parts = [t for v in still.values() for t in v] + km.turn([t for v in turning.values() for t in v], flex)
    return parts, cables, still, turning


def framed(parts, pad=1.08):
    """(centre, half) taking in every part, m."""
    import numpy as np
    pts = np.concatenate([tri for tri, _c in parts])
    lo, hi = pts.min(axis=0), pts.max(axis=0)
    return tuple(0.5 * (lo + hi)), 0.5 * pad * float((hi - lo).max())
