"""The hip's layout: its three drives about its middle, what stands between them, sized from its loads.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/hip_laid.py

The hip's frame: its middle the origin, x out to the leg's side, y up, z ahead; the left's. The pitch drive stands
where `skeleton.cans` lays it, on the hip's own axis. The yaw drive stands over it on its own axis, RAISE_M higher
than the build lays it: the thigh's tube, folded to the deepest bend the scenarios ask (POSED), passes under its
gearbox. The roll drive stands behind and over the roll's axis, its own parallel to it and ROLL_AT off: a pinion on
its output's hub turns a toothed sector (GEARS, the build's ratio) - under it nothing, so the thigh swings back past.
The pitch drive's motor is clamped in the cradle (a slit band, `sized.band`), the cradle's back a saddle a steel plate
is screwed onto: the sector at its top, a hollow pin (KINGPIN) welded in its middle. The pin turns in two needle
bearings (NEEDLE) in the yaw's block under the roll drive - the cradle hung from behind alone, since a bearing ahead
of the hip stands in the thigh's way however its strut is led (the thigh folds to 142 degrees and turns out while
folded) - and the block clamps the roll drive's motor. The block's two cheeks reach forward past the pinion to a
crown screwed under the yaw drive's hub, the block screwed on their back ends. The thigh hangs from the pitch
drive's hub: a head on its face under the hub's own screws - they carry the swing too, in steel sleeves through the
head: no band grips the output ring -, an arm down the hip's outer side and a knuckle screwed on its foot - the jog
in under the cradle to the thigh's tube's spigot: a neck, as a thigh bone's, round what the roll turns.

`loads` are the hip's as the scenarios stood through loaded it (MEASURED), at the structural margin, no moment under
its drive's own peak; `hip_held.checks` holds each member to them by hand. A joint on a bought unit turns on its own
bearing (`caught`): its hub's cap as its catch is sized, the keeper round it still - the yoke's bore, its cheeks, the
thigh's head and the block's screws follow the hubs and the pinion (`bore`, `cheek`, `block_at`, `arm_x`, `slot`), its
fins the yaw drive's body (`fin`), its cheeks rise where no keeper stands (`ribbed`), and its crown and the thigh's
arm are as thick as the hip's loads ask (`crown`, `arm_m`).
"""
import math
import os
import sys
from typing import Any

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import knee_loads as kl  # noqa: E402
from tools.render import sized as ks  # noqa: E402

#: The poses a hip stood in through the scenarios it stood through, both builds, the right's mirrored
#: (tools/sim/legload.py --all, 99 runs): {pitch's cell: (roll from, to, yaw from, to)}, each a cell's lower edge,
#: deg, a cell `legload.CELL_DEG` wide - pitch negative folded forward, roll positive out to the side, yaw positive toes out.
#: Folded past 100 degrees a hip turns out 15 at the most and in 35; standing it turns out 40 (the bed's side step).
POSED = {-145: (-35, 15, -15, 0), -140: (-35, 15, -15, 0), -135: (-30, 15, -15, 20), -130: (-30, 15, -15, 25),
         -125: (-30, 10, -15, 25), -120: (-30, 10, -10, 20), -115: (-30, 10, -10, 20), -110: (-30, 10, -10, 20),
         -105: (-30, 10, -10, 20), -100: (-30, 5, -10, 20), -95: (-30, 5, -10, 20), -90: (-30, 5, -10, 25),
         -85: (-30, 5, -10, 25), -80: (-30, 5, -10, 25), -75: (-25, 5, -10, 25), -70: (-25, 5, -15, 25),
         -65: (-20, 10, -15, 25), -60: (-20, 10, -15, 25), -55: (-20, 10, -25, 25), -50: (-20, 10, -25, 25),
         -45: (-20, 15, -25, 25), -40: (-25, 20, -30, 25), -35: (-25, 25, -25, 25), -30: (-20, 25, -25, 15),
         -25: (-20, 35, -25, 25), -20: (-20, 40, -25, 25), -15: (-15, 40, -30, 25), -10: (-15, 20, -30, 25),
         -5: (-15, 20, -30, 25), 0: (-15, 20, -25, 25), 5: (-15, 20, -25, 25), 10: (-15, 20, -25, 25),
         15: (-15, 15, -25, 25), 20: (-15, 20, -25, 25), 25: (-15, 5, -25, 25), 30: (-15, 5, -25, 25),
         35: (-15, 5, -25, 25), 40: (-15, 5, -25, 25), 45: (-15, 5, -25, 25), 50: (-15, 5, 0, 25),
         55: (-10, -5, 20, 25), 60: (-10, -5, 20, 25), 65: (-10, -5, 25, 25)}
#: The farthest a hip folded and swung back through them, deg (sitting down; a leg laid on the bed).
TURNED = (-142.0, 66.0)
#: The most a hip carried through those scenarios, a peak at least 2 ms above its half: the force along x, y and z,
#: N (1048 sitting down, 1326 and 1074 lying down on the bed), and the moment about them, N m (215 about the pitch's
#: axis on the bed - past its gearbox's shock, its rotor's inertia through the gears -, 97 about the yaw's sitting
#: down, 136 about the roll's strafing).
MEASURED = {'force': (1048.0, 1326.0, 1074.0), 'moment': (215.0, 97.0, 136.0)}
#: How much higher the yaw drive stands than the build lays it, m. The roll's gears are the build's (`geared`):
#: GEARS their module mm, the pinion's teeth and the sector's as a whole wheel's; ROLL_AT the roll drive's axis off
#: the roll's, (x, y) m - their centres apart.
RAISE_M = 0.0185
#: Steel: the roll's plate's thickness and the air it and the pinion keep, m; the pin's outside and bore radii, m;
#: a drawn-cup needle bearing HK 3020: its outside radius and length, m, its static rating, N; the housing's wall, m.
PLATE_M, AIR_M, KINGPIN, NEEDLE, HOUSED_M = 0.010, 0.002, (0.015, 0.009), (0.0185, 0.020, 27.5e3), 0.006
#: A case-hardened steel's tooth root at the margin, a quenched and tempered steel's yield, MPa.
ROOT_MPA, YIELD_MPA = 500.0, 650.0
#: The cradle's saddle behind its band at the roll's axis, its half height, m; the plate's stem's half width.
SADDLE_M, SADDLE_Y, STEM_M = 0.003, 0.044, 0.012
#: The crown under the yaw's hub: its least thickness (`crown`), the hub's flange's radius, m; the cheeks on it either
#: side of the yaw's ring (`cheek`): their width, the air their bore keeps round the hub and the pinion's tips; how far
#: ahead of the yaw's axis the crown reaches, round its hub's screws' heads.
CROWN_M, HUB_R, CHEEK_M, BORE_M, CROWN_Z = 0.018, 0.028, 0.030, 0.0022, 0.0245
#: The thigh's neck: the arm's inner face off the gearbox's end, one plane with its head's on the hub (`arm_x`) - inboard of it a
#: step's corner bore all the arm was worth -, its
#: least thickness (`arm_m`), its head's radius past its ring's - the
#: yaw's crown passes 2.9 mm over it at the arm's outer face, 1.9 over one a millimetre more -, where it widens from its head (the
#: reach from the hip's axis), its back there - the roll's plate, swung back, passes 50 mm behind the axis 40..48 mm
#: down - and its z behind and ahead of that axis below; the jog's reach (from, to), its z and how much of its
#: back top corner is cut off; m.
ARM_IN, ARM_MIN, HEAD_M, ARM_FROM, ARM_NECK, ARM_Z = -0.0005, 0.0336, 0.002, 0.058, -0.047, (-0.058, 0.006)
JOG, JOG_Z, JOG_CUT = (0.106, 0.1638), (-0.034, 0.0), 0.014
#: Where the knuckle may be more than the jog, by what sweeps past the thigh through every pose asked (each other
#: link's points in the thigh's frame, 2.5 deg of pitch a step, cells of 2 mm): ahead of it the pelvis's yaw band
#: comes no nearer than 16 mm at 128..136 mm down the thigh, 18 at 140, 22 at 148, 28 at 156 - a chin of 45 degrees
#: under the tube's front half, straight down its last NOSE_M so its tip stays whole under the collar, clears it by
#: 3.7 mm, the arm's foot's own stopped CHIN_M ahead by 6 -; behind it the yaw's block passes 40 mm back at 124 mm
#: down, 44 at 128..132, nothing below 136: the back swells from (reach, by) at 45 degrees on to the arm's foot's
#: cut. The jog alone bore 53 MPa of 50, its twist counted.
CHIN_M, NOSE_M, JOG_SWELL = 0.020, 0.006, (0.128, 0.010)
#: The pad on the arm's foot's inner face the knuckle is screwed on - the foot alone, 58 mm wide beside the jog,
#: bore 54 MPa of 50, and 16.5 mm deep it left the tube's collar 3 mm of wall at its flat, x0.84 - and how far under the jog's top the bus goes into the knuckle's inner end, between its
#: screws' two rows; m.
PAD_M, ENTRY_M = 0.0135, 0.025
#: The yoke's fins (`fin`): how far under the yaw drive's body's far end - under its guard - they stop, and from the
#: cheeks' back ends ahead to z - 5.6 mm off the pelvis's yaw band at their inner front corners -; how long the
#: block's ears lie on them, along the roll's axis; m.
FIN_M, FIN_Z, EAR_M = 0.008, -0.045, 0.030
#: Two prints' joint: its screws (`knee_loads.SCREWS`); a steel sleeve round each - its radius and the length
#: either side of the joint's face its bearing is counted over -; the steel strap under their heads, its width - an
#: ear's back beside the band is no wider -; a cross dowel for a nut - its radius, its length in the print; m. The
#: sleeves round the hub's screws through the thigh's head: radius, m.
JOINT, SLEEVE, STRAP_M, BARREL, HUB_SLEEVE = 'M6', (0.006, 0.012), 0.013, (0.006, 0.025), 0.004
#: The block's screws either side of the roll drive (`block_at`): in from the cheeks' outer faces, over the crown's
#: under face, under the fins' tops, and how far apart its two rows stand, m. The knuckle's: (reach down the thigh,
#: w ahead of its axis) m, the upper two and the lower, each pair's back one first - the bus's bore between the lower.
BLOCK_IN, BLOCK_SPAN = (0.0075, 0.009, 0.008), 0.041
KNUCKLE_AT = ((0.118, -0.022), (0.127, -0.009), (0.149, -0.027), (0.149, 0.005))
#: The thigh's tube in the knuckle: how far down its end stands, how deep in, the wall round it, m.
SEATED_M, SEATED_WALL_M = (0.172, 0.038), 0.0098
#: The socket's flat by the folded calf's rod: rad from the arm's way, off the tube's axis, under its end, m.
PASSED = (math.radians(200.0), 0.0253, 0.0065)
#: The air round a tube in a pocket that holds it inside and out, m: both faces as printed.
POCKET_M = 0.0004
#: The cable's channel out of the knuckle and its pipe's root there, their radii, m.
CHANNEL_R = (0.0042, 0.0058)
#: The arm's back cut away at its foot, where the ankle's pre-curved leaf lies with the knee folded to its travel's
#: end: how far ahead of the arm's back the cut stands at the foot and how far up the arm it runs out, m. Measured
#: with the arm uncut, the knee at 155 deg (`leg_clamped.folded`): the leaf's front 12.3 mm ahead of the arm's back
#: at its foot, out of that back 29 mm up, the leaf across the arm's whole width - 12 mm inside it, 2.3 mm clear at
#: 152.5; the cut that line and 3 mm, crawling back turning the knee 0.2 deg past its travel at 5.8 mm a degree.
ARM_CUT = (0.0192, 0.038)
#: What a derived thickness grows by at a time till it carries its load; a band's ends in from its motor's, both, m.
THICKER_M, BAND_IN_M = 0.0005, 0.004


def loads():
    """The hip's loads at the margin: {'force': (x, y, z) N, 'moment': (x, y, z) N mm}, each moment no less than its
    drive's own peak - the build's own where its loads are measured (`mechatronics.load_table`), else MEASURED."""
    from machine.body import drives, mechatronics, structural
    k, bore = structural.MARGIN, mechatronics.load_table().get('hip', MEASURED)
    peaks = [drives.peak(j) for j in ('hip', 'hip_yaw', 'hip_roll')]
    return {'force': tuple(k * f for f in bore['force']),
            'moment': tuple(k * 1e3 * max(got, own) for got, own in zip(bore['moment'], peaks))}


def _cans(joint):
    """{part: (from, to, radius)} of a drive's stack along its own axis, m, as `skeleton.cans` lays it."""
    from machine.body import drives, skeleton
    letter = {'left_hip': 0, 'left_hip_yaw': 1, 'left_hip_roll': 2}[joint]
    parts = [(float(at[letter]) - half, float(at[letter]) + half, float(r)) for j, _rides, at, _axis, r, half
             in skeleton.cans() if j == joint]
    out, fit = {p: s for (p, *_), s in zip(drives.along(joint), parts)}, caught(joint[5:])
    if fit:                                              # a hub as its catch is sized: its cap's rim, AIR_M past its
        (a, b, _r), way = out['gear'], (1.0 if out['gear'][0] > out['motor'][0] else -1.0)   # keeper - its face where
        back = way * max(0.0, fit['ring'][3] + AIR_M - (b - a))                 # the build lays it, the unit pushed back
        out = {p: (lo - back, hi - back, r) for p, (lo, hi, r) in out.items()}
        out['gear'] = ((a - back, b) if way > 0.0 else (a, b - back)) + (0.5 * fit['flange'][0],)
    return out


_CAUGHT: dict = {}


def caught(kind) -> Any:
    """What `bushed.sized` tells of a hip's joint that turns on its own bearing - a bought unit's, its cap's flange
    caught under a keeper ring that stands still round its hub -, else None."""
    if not _CAUGHT:
        from tools.sim import bushed
        _CAUGHT.update(bushed.sized(), told=True)
    return _CAUGHT.get(kind)


def _half(v):
    return round(2e3 * v) / 2e3                          # known(to the half millimetre)


def bore():
    """The yoke's bore's radius, m: BORE_M round the yaw's hub and the roll's pinion's tips, whichever is wider."""
    small, _big, tip = teeth()
    return round(max(stacks()['yaw']['gear'][2], small + tip) + BORE_M, 6)


def cheek():
    """(from x, to x, up to y) m of the yoke's cheeks either side of the yaw's hub: from its bore's half millimetre,
    CHEEK_M wide, up to AIR_M under the yaw drive's body - over the crown only as near the yaw's axis as `ribbed`."""
    yaw, inner = stacks()['yaw'], _half(bore())
    return inner, round(inner + CHEEK_M, 6), _half(yaw['motor'][0] - AIR_M)


def ribbed():
    """How near the yaw's axis the cheeks rise over the crown, m: from their own inner faces, or BORE_M off the
    keeper that stands still round a hub on its own bearing (`caught`) - a rib a cheek, outside it."""
    fit = caught('hip_yaw')
    return fit['ring'][1] + BORE_M if fit else cheek()[0]


def fin():
    """(up to y, ahead to z) m of the yoke's fins: as high as the block's two rows of screws ask over the crown's
    under face (BLOCK_IN, BLOCK_SPAN), no higher than FIN_M under the yaw drive's body's far end, to the half
    millimetre; ahead to FIN_Z."""
    yaw = stacks()['yaw']
    rows = min(a for a, _b, _r in yaw.values()) - crown() + BLOCK_IN[1] + BLOCK_SPAN + BLOCK_IN[2]
    return _half(min(rows, yaw['motor'][1] - FIN_M)), FIN_Z


def tilted():
    """(what tilts the yaw's hub N mm, its face over the hip's middle mm) at the hip's loads."""
    ld = loads()
    (fx, _fy, fz), (mx, _my, mz) = ld['force'], ld['moment']
    up = 1e3 * min(a for a, _b, _r in stacks()['yaw'].values())
    return math.hypot(mx + fz * up, mz + fx * up), up


def _allowed():
    """The stress, MPa, a derived size is held to: the print's allowable over the build's reserve (`[frame]`
    reserve, 1 where it states none) - how many times over such a size carries its check."""
    from machine.body import mechatronics, structural
    return structural.PAHT_CF[2] / float(mechatronics.robot().get('frame', {}).get('reserve', 1.0))


def crowned(thick):
    """The stress, MPa, in the yoke's crown `thick` m and what ribs its cheeks keep over it, bent as one section by
    the hub's tilt (`tilted`)."""
    tilt, up = tilted()
    slab, wide = 1e3 * thick, 2e3 * cheek()[1]           # known(both cheeks, m to mm)
    rib, each = 1e3 * cheek()[2] - up, 1e3 * (cheek()[1] - ribbed())
    areas = ((wide * slab, 0.5 * slab), (2.0 * each * rib, slab + 0.5 * rib))
    mid = sum(a * y for a, y in areas) / sum(a for a, _y in areas)
    inertia = (wide * slab ** 3 / 12.0 + areas[0][0] * (mid - areas[0][1]) ** 2
               + 2.0 * each * rib ** 3 / 12.0 + areas[1][0] * (mid - areas[1][1]) ** 2)
    return tilt * max(mid, slab + rib - mid) / inertia


_CROWN: list = []


def crown():
    """The yoke's crown's thickness, m: CROWN_M, thicker by half millimetres till it carries the hub's tilt at the
    print's allowable over the build's reserve (`crowned`, `_allowed`) - down from the hub's face, the yaw drive
    where the build lays it."""
    if not _CROWN:
        thick = CROWN_M
        while crowned(thick) > _allowed():
            thick = round(thick + THICKER_M, 6)
        _CROWN.append(thick)
    return _CROWN[0]


def armed(thick):
    """The stress, MPa, in the thigh's arm `thick` m: bent about both, pulled and twisted by the hip's loads as they
    stand at the hub."""
    ld = loads()
    (_fx, fy, _fz), (mx, my, mz) = ld['force'], ld['moment']
    wide, deep = 1e3 * (ARM_Z[1] - ARM_Z[0]), 1e3 * thick
    bent = 6.0 * mz / (wide * deep ** 2) + 6.0 * mx / (deep * wide ** 2) + fy / (wide * deep)
    # known(Roark's twisted rectangle, T (3 a + 1.8 b) / (a^2 b^2))
    shear = my * (3.0 * wide + 1.8 * deep) / (wide * wide * deep * deep)
    return bent / 2.0 + math.hypot(bent / 2.0, shear)


_ARM: list = []


def arm_m():
    """The thigh's arm's thickness, m: ARM_MIN, thicker by half millimetres till it carries the hip's loads at the
    print's allowable over the build's reserve (`armed`, `_allowed`)."""
    if not _ARM:
        thick = ARM_MIN
        while armed(thick) > _allowed():
            thick = round(thick + THICKER_M, 6)
        _ARM.append(thick)
    return _ARM[0]


def block_at():
    """((x off the yaw's axis, y), ..) m of the block's screws either side of the roll drive, the lower and the upper."""
    x, floor = round(cheek()[1] - BLOCK_IN[0], 6), min(a for a, _b, _r in stacks()['yaw'].values()) - crown()
    return (x, _half(floor + BLOCK_IN[1])), (x, round(fin()[0] - BLOCK_IN[2], 6))


def arm_x():
    """The thigh's arm's inner face off the pitch drive's hub's end, m: ARM_IN inboard of it, and no nearer than
    AIR_M to a keeper round that hub."""
    pitch, fit = stacks()['pitch'], caught('hip')
    return max(-ARM_IN, pitch['motor'][1] + fit['ring'][3] + AIR_M - pitch['gear'][1]) if fit else -ARM_IN


def slot():
    """The z of the yoke's slot's bottom, m: AIR_M ahead of the roll's plate, to the half millimetre."""
    return _half(plate()[0] + AIR_M)


def stacks():
    """{'pitch', 'yaw', 'roll': {part: (from, to, radius)}}, m: the pitch drive along x where the build lays it; the
    yaw drive along y over the hip's middle, RAISE_M up; the roll drive along z behind the cradle's plate, its
    gearbox's face AIR_M behind it."""
    from machine.body.figure import SEGMENTS
    pitch, yaw, roll = (_cans('left_' + j) for j in ('hip', 'hip_yaw', 'hip_roll'))
    drop = next(s for s in SEGMENTS if s[0] == 'left_thigh')[3][1]            # the hip's middle in the pelvis's frame
    yaw = {p: (a - drop + RAISE_M, b - drop + RAISE_M, r) for p, (a, b, r) in yaw.items()}
    face = plate()[1] - AIR_M
    back = max(b for _a, b, _r in roll.values())
    return {'pitch': pitch, 'yaw': yaw, 'roll': {p: (a - back + face, b - back + face, r) for p, (a, b, r) in roll.items()}}


def shell(kind, can):
    """The wall, m, of the housing round a unit `can` m in radius that turns `kind`'s joint on a bearing of its own
    (`caught`): the unit's play, then a closed shell that carries the joint's tilt across its layers
    (`bushes.rim`), a print's least wall at least. No band grips such a unit: its body hangs in the housing's
    front wall, each screw in a bush of hard elastomer (`machine.body.fits`)."""
    from machine.body import fits, structural
    from machine.solver import bushes
    play = fits.FIT[0]
    return play + bushes.rim(caught(kind)['loads'][2], can + play, 1e6 * kl.ACROSS * structural.PAHT_CF[2],
                             fits.FIT[1], fits.STEP_M)


def walls():
    """{'cradle', 'roll': a wall, m}: round the pitch drive's motor a slit band gripping the pitch's moment - or the
    housing's shell where the hip turns on a bearing of its own (`shell`) -; round the roll drive's motor a slit
    band gripping its own torque."""
    from machine.body import drives
    pitch, _yaw, roll = (_cans('left_' + j) for j in ('hip', 'hip_yaw', 'hip_roll'))
    m0, m1, can = pitch['motor']
    own = ks.torque('hip_roll') * drives.ratio('hip') / drives.ratio('hip_roll')   # its gearbox's, before the gears
    return {'cradle': (shell('hip', can) if caught('hip')
                       else 1e-3 * ks.band(loads()['moment'][0], 1e3 * can, 1e3 * (m1 - m0 - BAND_IN_M))),
            'roll': 1e-3 * ks.band(own, 1e3 * roll['motor'][2], 1e3 * (roll['motor'][1] - roll['motor'][0] - BAND_IN_M))}


def chin(whole, cap):
    """[(reach, w)] up a chin from the neck's foot's bottom: 45 degrees off the jog's front, `whole` above the
    bottom, out to `cap` ahead - and straight down from there where `cap` is short of the whole."""
    low, fore = JOG[1], JOG_Z[1]
    return ([(low, cap)] if cap < fore + whole else []) + [(low - whole + cap - fore, cap), (low - whole, fore)]


def jog(whole, cap):
    """The knuckle's outline, (reach down the thigh, w ahead of its axis) m: the jog, its back top corner cut off,
    its chin (`chin`), its back's swell on to the arm's foot's cut."""
    (top, low), (aft, fore), cut, (at, deep) = JOG, JOG_Z, JOG_CUT, JOG_SWELL
    return ([(top, aft + cut), (top, fore)] + chin(whole, cap)[::-1]
            + [(low, ARM_Z[0] + ARM_CUT[0]), (at + deep, aft - deep), (at, aft), (top + cut, aft)])


def plate():
    """(z of its front face, z of its back): the roll's steel plate behind the cradle's saddle, m."""
    can = _cans('left_hip')['motor'][2]
    front = -(can + walls()['cradle'] + SADDLE_M)
    return front, front - PLATE_M


def geared():
    """((module mm, the pinion's teeth, the sector's as a whole wheel's), (x, y) m their centres apart): the
    roll's pair as the build states it - its teeth's module and its pinion's count (`[linkage]` teeth), its wheel's
    the pair's ratio times that (`gears`) -, the roll drive's axis straight over the roll's."""
    from machine.body import linkage
    module, small = linkage.TEETH['hip_roll']
    big = round(linkage.GEARS['hip_roll'] * small)
    # known(two gears' pitch radii, half the module by their teeth, mm to m)
    return (module, small, big), (0.0, round(0.5e-3 * module * (small + big), 6))


def __getattr__(name: str) -> Any:
    if name in ('GEARS', 'ROLL_AT'):
        return geared()[('GEARS', 'ROLL_AT').index(name)]
    if name in ('CHEEK', 'BLOCK_AT', 'ARM_X', 'FIN', 'ARM_M'):
        return {'CHEEK': cheek, 'BLOCK_AT': block_at, 'ARM_X': arm_x, 'FIN': fin, 'ARM_M': arm_m}[name]()
    if name == 'HEAD_R':                                 # the thigh's head's radius: HEAD_M past its ring's
        return round(stacks()['pitch']['gear'][2] + HEAD_M, 6)
    raise AttributeError(name)


def teeth():
    """(pinion's pitch radius, sector's, tip height), m: the roll's gears, their centres ROLL_AT apart."""
    module, small, big = geared()[0]
    # known(a gear's pitch radius, half the module by its teeth, mm to m)
    return 0.5e-3 * module * small, 0.5e-3 * module * big, 1e-3 * module


def needles():
    """((z from, to) of the front needle bearing, of the back one), m: the front right behind the roll drive's
    gearbox's face, the back at the roll drive's board's far end - as far apart as the roll drive is long."""
    roll = stacks()['roll']
    front, back = max(b for _a, b, _r in roll.values()), min(a for a, _b, _r in roll.values())
    return (front - AIR_M - NEEDLE[1], front - AIR_M), (back, back + NEEDLE[1])


def main(argv=None):
    ld = loads()
    print('loads at the margin: force %s N, moment %s N m' % (
        [round(f) for f in ld['force']], [round(1e-3 * m) for m in ld['moment']]))
    print('walls: ' + ', '.join('%s %.1f mm' % (k, 1e3 * v) for k, v in walls().items()))
    for part, stack in stacks().items():
        print('%-5s %s' % (part, '  '.join('%s %.1f..%.1f r %.1f' % (p, 1e3 * a, 1e3 * b, 1e3 * r)
                                             for p, (a, b, r) in stack.items())))
    print('plate z %.1f..%.1f, needles %s mm' % (1e3 * plate()[0], 1e3 * plate()[1],
                                                 [[round(1e3 * v, 1) for v in n] for n in needles()]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
