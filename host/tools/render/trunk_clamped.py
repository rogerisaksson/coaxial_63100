"""The trunk, a first draft, sketched: the pelvis's yoke, the cardan joint, the chest's drive pair.

    COAXIAL_ROBOT=gynoid_mesomorph_medium_coax python -X utf8 tools/render/trunk_clamped.py OUT.png

`trunk_laid` lays it and tells what the pair turns; here its parts are drawn, the joint's frame, a printed part a
print (PRINTS: the way each grows off its bed). What stands with the pelvis: a web between the two hips' yaw drives'
bands in the column their yokes leave free; on it the pelvis's yoke - a base, a plate either side up to its eye on
the cross's pitch pin and back to a bar across the back, the bar out at each end to the boss round its rod's pin:
the pelvis's cross, which carries a rod's pull over to the other plate, not out of a plate's plane -, those two
pins, the legs' trunks out to the yaw drives (`trunk_bused`). What pitches: the cross - a block, its pitch pin
across, its roll journals ahead and behind. What pitches and rolls with the chest: a yoke ahead of the cross and one
behind it, each a stack of carbon sheets round its journal up to a foot under the pair's cage (`trunk_yokes`); the
calf's two drives; the clamp - the cage round their inverters and, off a 45 degree cone, the band round the left
drive's motor -; the collar - the right drive's band, coned out to the cage's rim -; the seat on the cage the
spine's tube's foot is screwed on, that foot, a stub of the tube. What each drive turns: its output ring and its
lever (`trunk_levered.lever`) - a slit band round the ring, an arm out to an eye, a carbon pin bonded through it; from
that pin down to the pelvis's a rod (`trunk_rods`) - a cardan cross either end, a swivel over the lower one, the
calf's leaves between. The pins are carbon, the cross's block steel. `posed` turns it all to a pose; what moves apart
there keeps the air `trunk_aired` tells.
"""
import argparse
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import clamped as cl  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render import hip_clamped as hc  # noqa: E402
from tools.render import hip_frame as hf  # noqa: E402
from tools.render import hip_laid as hl  # noqa: E402
from tools.render import knee_clamped as kc  # noqa: E402
from tools.render import knee_loads as kl  # noqa: E402
from tools.render import mounting as m  # noqa: E402
from tools.render import neck_laid as nl  # noqa: E402
from tools.render import sized as ks, sockets  # noqa: E402
from tools.render import trunk_bused as tb  # noqa: E402
from tools.render import trunk_laid as tl  # noqa: E402
from tools.render import trunk_levered as tv, trunk_rods as tr  # noqa: E402
from tools.render import trunk_plates as tp, trunk_room as tm  # noqa: E402
from tools.render import trunk_yokes as ty, windowed  # noqa: E402

#: The cross: its block's half side, its pitch pin's radius and reach either side - through the pelvis's plates -,
#: m; its roll journals through the chest's yokes' stacks, theirs (`trunk_yokes`).
BLOCK_M, PIN_R, PIN_X = 0.017, 0.008, 0.033
#: The pelvis's yoke: its plates' inner face off the middle - outside where the chest's rings turn - and their
#: thickness, an eye's radius round the pitch pin - the plate's front its round where steeper than 45 deg, over it
#: cut 45 deg on its tangent, as printed down: the pair's cage leant 35 deg and bowed passes -, the bed's height -
#: the plates' and the beams' top, the print grown down from it -, a plate's low edge behind - over the hips' blocks'
#: sweep -, the
#: 45 deg chamfer along its top's outer edge - the cage's cone to a drive's band dips to it leant 34 deg and bowed
#: back 30 - and the depth of the 45 deg notch in its top between the eye and the bar, where the chest's rear
#: yoke's waist and the cage come leant and bowed back; the base's
#: half width - inside the yaw drives -, its z (from, to) - behind the web as far as the hips' yokes leave room
#: over their sweep, under the plates' roots - and its top at the plates, falling 45 deg from there to
#: the middle - in print each layer reaches in from the plates - under what the chest's rings sweep bowed 85 deg
#: (43 mm off the pitch's axis); the bar's under face, over what the hips' risers sweep behind; a plate's skirt
#: outside it, as wide as the yaw drives leave, its top - a 45 deg chamfer out from the plate - under where the
#: cage comes leant: the plate's depth where the notch takes it, and down the notch's sides where they cut the
#: plate lower, so that in print no edge of it hangs off the plate; m.
ARM_X, ARM_M, EYE_R, TOP_Y, LOW_Y, CHAMFER_M, NOTCH_M = 0.021, 0.0145, 0.013, 0.013, -0.091, 0.0080, 0.031
#: How far ahead of the middle between the eye and the bar the notch's root lies, m: the chest passes its flank ahead alone, 1 mm off, so its
#: root is raised along that - 30 mm deep in the middle the room gave at that root, x0.96, and a thicker plate only drew more of the load past it.
NOTCH_ON_M = 0.002
BASE_X, BASE_Z, BASE_Y, BAR_Y, SKIRT_Y = 0.037, (-0.040, 0.012), -0.044, -0.048, 0.0045
#: The seat's thickness over the cage's top under the spine's tube's foot; the cage's floor - flat under the
#: inverters, its wall and its air over them: the round cage dips onto the pelvis's eyes leant 35 deg and bowed
#: back, and the hubs 6 mm higher would cost a tenth of the pair's least share; m.
SADDLE_M, FLOOR_M = 0.008, (1e-3 * kl.THIN, 0.002)
#: How far the seat's tongue between the chest's drives reaches back into the seat, m.
TONGUE_IN_M = 0.004
#: The base's foot over the yaw drives' bands, the joint's frame, m: the web stands under it.
FOOT_Y = -0.0455
#: A band's ends in from its motor's, each and both, a rod's pin's end past its cross's collar, the bar's corners' round,
#: the drawn stub's end over the seat, m.
IN_M, BOTH_M, PIN_PAST_M, BAR_SOFT_M, STUB_M = 0.002, 0.004, 0.003, 0.002, 0.120
#: How deep the gussets under the bar's ends are sunk in the bar and in the plates, m: past the bar's edges' chamfer. Square on the plates, the corner
#: the bar's ends made with them was where the yoke bore least.
GUSSET_IN_M = 0.002
#: The bar's end round each rod's pin, its half depth and how far it stands over the pin, m; the pin's seat in it
#: and its face are the rods' (`trunk_rods`).
PIN_EYE = 0.014
#: The web's z between the yaw drives' bands - ahead of what the hips' yokes sweep, as deep as the base's toe - and its reach into a band's wall, m.
WEB_Z, WEB_IN = (0.0, 0.026), 0.0025
#: How far ahead of the eye's middle a plate's front goes straight down from the eye to the base, m: what the chest sweeps passes 3 mm off it. Cut in
#: under the eye there was a hollow that bore x0.89.
FRONT_M = 0.0085
#: Where the two slopes from the plates' front down to the toe's end begin, (y, z) m: stepped out by two 45 degree corners there the yoke bore least.
SLOPES = ((-0.012, FRONT_M), (-0.034, 0.0130))
#: The base's toe, by which it stands as deep on the web as that is: (x, y, z) of its corners on the left, m, down 45 degrees off the base's face and
#: under the legs' buses' outlets at its sides; its foot is the base's. On the 12 mm of the web the base alone covers it bore x0.81.
TOE = ((0.031, -0.053, 0.011), (0.031, -0.068, 0.026), (0.037, -0.070, 0.011), (0.037, -0.085, 0.026))
#: The printed parts, each a print: (its link, the way it grows off its bed in the joint's frame).
PRINTS = {'web': ('pelvis', (0.0, 0.0, 1.0)), 'yoke': ('pelvis', (0.0, -1.0, 0.0)),
          'clamp': ('chest', (-1.0, 0.0, 0.0)), 'collar': ('chest', (1.0, 0.0, 0.0)), 'seat': ('chest', (0.0, -1.0, 0.0)),
          'tube shim': ('chest', (0.0, 1.0, 0.0)), 'tube foot': ('chest', (0.0, 1.0, 0.0)),
          'lever': ('left crank', (1.0, 0.0, 0.0))}
#: How many of a print a robot has where it is not one, nor one a side drawn on the left.
COUNTS: dict = {}
if tm.stated():                     # a frame: its slabs printed on their faces over the plates round the yaw drives
    del PRINTS['yoke'], PRINTS['web']
    for _name in tm.NAMES:
        PRINTS['frame ' + _name] = ('pelvis', (1.0, 0.0, 0.0))
        COUNTS['frame ' + _name] = 1 if _name == 'keel' else 2


def printed():
    """({print: (its link, its way)}, {print: how many}): PRINTS and COUNTS, a frame's plates round the yaw drives
    with them - their ways worked out (`trunk_plates.ways`), so asked for only when the prints are."""
    if not tm.stated():
        return dict(PRINTS), dict(COUNTS)
    ways = {'frame ' + name: ('pelvis', way) for name, way in tp.ways().items()}
    return {**PRINTS, **ways}, {**COUNTS, **{name: 2 for name in ways}}


def _bar(outline, back, rear):
    """[(tri, colour)]: the yoke's bar across the back, its ends chamfered as `csg.extrude` chamfers them - a CAD
    solid (`primitives.shaped`)."""
    from tools.render import primitives
    solid = primitives.shaped(outline, (), back, rear, 2, 0.0010, 0.0010, slope=0.85)
    return [(t, em.FRAME) for t in solid]


def _seat_y():
    """The seat's top over the joint's middle, the chest's frame, m: SADDLE_M over the pair's cage."""
    return tl.HUB[1] + kc.laid()['cage'][3] + SADDLE_M


def seat_top():
    """How far over the build's torso's anchor the seat's top is, m."""
    return tl.raised() + _seat_y()


def seat():
    """How far over the build's torso's anchor the spine's tube's low end stands, on its foot's flange on the seat, m."""
    return tl.raised() + _seat_y() + nl.SEAT_M + em.FLANGE_M


def _pair():
    """({'left', 'right': {part: (from, to, radius)}} along x, the pair's axis's (y, z)): the calf's two drives as
    the build lays them (`knee_clamped.laid`), their axis the hubs'."""
    lay = kc.laid()
    return {'left': lay['pitch'][0], 'right': lay['roll'][0]}, tl.HUB[1:]


def _moved(tris, at):
    """`tris` drawn about the x axis, moved to the axis through `at` (y, z)."""
    return [(tri + (0.0, at[0], at[1]), colour) for tri, colour in tris]


def _mirrored(tris):
    """`tris` on the robot's other side, their faces kept outward."""
    return [((tri * (-1.0, 1.0, 1.0))[::-1], colour) for tri, colour in tris]


def _hulled(points, colour):
    """[(tri, colour)]: the convex solid round `points` (k, 3), a CAD solid (`primitives.hulled`)."""
    from tools.render import primitives
    return [(t, colour) for t in primitives.hulled(points)]


def _plated(top, low, ends, notch):
    """[(y, z)] m: a yoke's plate's outline, its top at `top`: `low` its foot and its low end; `ends` the bar's back and where the eye's round leaves its tangent (y + z); the `notch` in it, how deep and its middle."""
    import numpy as np
    (roof_y, low_y), (back, tip), (dip, mid) = low, ends, notch
    start = min(math.asin(min(top / EYE_R, 1.0)), 0.25 * math.pi)      # the eye's round where it falls past 45 deg
    arc = [(EYE_R * math.sin(a), EYE_R * math.cos(a)) for a in np.linspace(start, -math.acos(FRONT_M / EYE_R), 13)]
    return np.array(([(top, tip - top)] if top > arc[0][0] + 1e-9 else []) + arc + [
        (BASE_Y + BASE_Z[1] - FRONT_M, FRONT_M), (BASE_Y, BASE_Z[1]), (roof_y, BASE_Z[1]), (roof_y, BASE_Z[0]), (low_y, BASE_Z[0] - (low_y - roof_y)),
        (BAR_Y, back), (top, back), (top, mid - (top - dip)), (dip, mid), (top, mid + (top - dip))])


def _fallen(cut, edge, tip):
    """[(x, y, z)] m: the chamfer along a plate's top ahead of its eye, as the plate's front falls: from `cut` and the `edge` it is off by at the most, the eye's tangent (y + z) at `tip`."""
    import numpy as np
    out = []
    for z in np.linspace(0.0, math.sqrt(EYE_R ** 2 - cut ** 2), 9):
        top = min(TOP_Y, tip - z, math.sqrt(EYE_R ** 2 - z * z))
        out += [(edge, cut, z), (ARM_X + ARM_M, cut, z), (edge + TOP_Y - top, top, z), (edge, top, z)]
    return out


def _stood():
    """{part: tris} of what stands with the pelvis: the web between the yaw drives' bands, the yoke - its base, its
    plates with their eyes, its bar across the back with the bosses at its ends - and the rods' two pins. The base's
    foot stands on the bands' tops; its plates and skirts hang no lower than that foot, where the web stands."""
    import numpy as np
    (j, hip), yaw = tl.joint(), hl.stacks()['yaw']['motor']
    low, high = (hip[1] + yaw[k] + d - j[1] for k, d in ((0, IN_M), (1, -IN_M)))        # the yaw bands' y here
    half, ball = hip[0] - yaw[2] - WEB_IN, np.array(tl.BALL)
    roof_y = min(high, FOOT_Y)                          # the base's foot, and the plates' low end no lower
    low_y = max(LOW_Y, roof_y)
    back, boss = ball[2] - PIN_EYE, (ball[0] - tr.LEAN_M - tr.SEAT_M, ball[0] - tr.LEAN_M)
    front, rear = -EYE_R, ball[2] + PIN_EYE                          # the notch's ends: by the eye, by the beam
    dip, mid, tip = TOP_Y - NOTCH_M, 0.5 * (front + rear) + NOTCH_ON_M, EYE_R * math.sqrt(2.0)   # tip: y + z on the eye's tangent
    outline = lambda top: _plated(top, (roof_y, low_y), (back, tip), (dip, mid))
    cut, edge = TOP_Y - CHAMFER_M, ARM_X + ARM_M - CHAMFER_M
    tri = [(edge, cut), (ARM_X + ARM_M, cut), (edge, TOP_Y)]          # the chamfer's section, ended on the notch's flanks
    ahead = _fallen(cut, edge, tip)
    knee = boss[1] - (TOP_Y - ball[1] - PIN_EYE)                     # the bar's top falls 45 deg to each boss
    bar = [(-boss[1], BAR_Y), (boss[1], BAR_Y), (boss[1], ball[1] + PIN_EYE), (knee, TOP_Y), (-knee, TOP_Y),
           (-boss[1], ball[1] + PIN_EYE)]
    side = (hf.slab(outline(TOP_Y), ARM_X, edge, em.FRAME, rounded=False)
            + hf.slab(outline(cut), edge, ARM_X + ARM_M, em.FRAME, rounded=False)
            + _hulled([(x, y, back) for x, y in tri] + [(x, y, mid - (y - dip)) for x, y in tri], em.FRAME)
            + _hulled([(x, y, mid + (y - dip)) for x, y in tri] + ahead, em.FRAME)
            + hf.slab(outline(SKIRT_Y), ARM_X + ARM_M - CHAMFER_M, BASE_X, em.FRAME, 0, False, chamfer_hi=BASE_X - ARM_X - ARM_M, slope=1.0))
    roof = [(-BASE_X, roof_y), (BASE_X, roof_y), (BASE_X, BASE_Y - (BASE_X - ARM_X - ARM_M)), (ARM_X + ARM_M, BASE_Y),
            (ARM_X, BASE_Y), (0.0, BASE_Y - ARM_X), (-ARM_X, BASE_Y), (-ARM_X - ARM_M, BASE_Y),
            (-BASE_X, BASE_Y - (BASE_X - ARM_X - ARM_M))]
    toe = _hulled([(way * x, y, z) for way in (1.0, -1.0) for x, y, z in TOE + tuple((TOE[-1][0], roof_y, z) for z in (TOE[0][2], TOE[-1][2]))], em.FRAME)
    (x_t, y_t, z_t), (x_o, y_o, z_o) = TOE[1:3]                       # two soft slopes from the plates' front down to the toe's end, no step between
    (y_s, z_s), (y_m, z_m), rim = SLOPES[0], SLOPES[1], (ARM_X, ARM_X + ARM_M)
    slope = _hulled([(x, *at) for x in rim for at in ((y_s, z_s), (y_m, z_m), (y_s, 0.0), (y_m - z_m, 0.0))], em.FRAME) + _hulled(
        [(x, *at) for x in rim for at in ((y_m, z_m), (y_m, 0.0))] + [
            (ARM_X, y_t, z_t), (x_t, y_t, z_t), (x_o, y_o, z_o), (x_o, y_o, 0.0), (ARM_X, y_o, 0.0), (ARM_X, y_o, z_t), (x_t, y_o, z_t),
            (BASE_X, BASE_Y - BASE_X + ARM_X + ARM_M, BASE_Z[1])], em.FRAME)
    inside, over, low_ = BASE_X - GUSSET_IN_M, BAR_Y + GUSSET_IN_M, BAR_Y - boss[1] + BASE_X          # under the bar's ends, 45 degrees down on the plates
    gusset = _hulled([(inside, over, rear), (boss[1], over, rear), (boss[1], BAR_Y, rear), (inside, low_, rear), (inside, over, back), (boss[1], over, back),
                      (boss[1], BAR_Y, back), (inside, BAR_Y, back)], em.FRAME)
    pin = m.cylinder_x(tr.PIN_R[0], boss[0], ball[0] + tr.COLLAR_X + PIN_PAST_M, em.CARBON, at=(ball[1], ball[2]))
    from tools.render import csg_flat
    if tm.stated():                                      # a frame out of the room: the pins one rod through it
        far = ball[0] + tr.COLLAR_X + PIN_PAST_M
        return {**tm.parts(), 'pins': m.cylinder_x(tr.PIN_R[0], -far, far, em.CARBON, at=(ball[1], ball[2]))}
    out = {'web': hf.prism(hf.box((-half, half), (low, high)), WEB_Z[0], WEB_Z[1], em.FRAME, 2),
            'yoke': windowed.opened('trunk yoke', side + _mirrored(side) + hf.slab(np.array(roof), BASE_Z[0], BASE_Z[1], em.FRAME, 2, False)
                                    + toe + slope + _mirrored(slope) + gusset + _mirrored(gusset) + _bar(csg_flat.filleted2d(bar, r=BAR_SOFT_M), back, rear)),
            'pins': pin + _mirrored(pin)}
    return out


def _chest():
    """{part: tris} of what the chest carries, upright: the pair, the clamp and the collar, the two yokes, the seat,
    the tube's foot and a stub of the tube."""
    stacks, at = _pair()
    c0, c1, bore, outside = kc.laid()['cage']
    still, bands = [], {}
    for side, stack in stacks.items():
        (b0, b1, r_b), (m0, m1, can), (g0, g1, ring) = stack['board'], stack['motor'], stack['gear']
        gable, inner = (g1, g0) if side == 'left' else (g0, g1)
        split = inner + math.copysign(em.OUTPUT_SHARE * (g1 - g0), gable)     # the still housing, then the ring

        still += (em.drum(r_b, b0, b1, em.BOARD, at) + em.drum(can, m0, m1, em.SERVO, at)
                  + em.drum(ring, min(inner, split), max(inner, split), em.GEAR, at))
        over = can + 1e-3 * ks.band(ks.torque('left_ankle'), 1e3 * can, 1e3 * (m1 - m0 - BOTH_M))
        rim, end = (c1, m1 - IN_M) if side == 'left' else (c0, m0 + IN_M)
        cone = rim + math.copysign(outside - over, end)
        bands[side] = _moved(cl.turned(sorted([(rim, can, outside), (cone, can, over), (end, can, over)]), em.SLIT), at)
    floor = tl.HUB[1] - stacks['left']['board'][2] - sum(FLOOR_M)            # the floor's under face, its height
    half = math.acos((tl.HUB[1] - floor) / outside)                          # the bearing its edges stand at
    chord = outside * math.sin(half)
    cage = cl.honeycomb(bore, outside, c0, c1, gap=(math.pi - half, math.pi + half))
    flat = hf.prism(hf.box((c0, c1), (at[1] - chord, at[1] + chord)), floor, floor + FLOOR_M[0], em.FRAME, 1)
    out = {'pair still': still, 'clamp': _moved(cage, at) + flat + bands['left'], 'collar': bands['right']}
    out.update(ty.drawn())
    _seat, spine_z, tube = nl.laid()['seat']
    half_x, half_z = em.flanged(tube, kl.loads('spine'))[2]   # the spine's foot's flange, as wide as its collar asks
    oval, top = em.oval((half_x, half_z)) + (0.0, spine_z), _seat_y()
    out['seat'] = hf.slab(cl.cupped(at, outside + 0.001, top, (spine_z - half_z, spine_z + half_z), below=False),
                           -half_x, half_x, em.FRAME, rounded=False)
    # A tongue of it on down the cage's round ahead, between the chest's drives, to the plate that bears them (`chest_plate`).
    from tools.render import chest_plate as cp
    half, low, _high, ahead = cp.tongue()
    down = cl.cupped(at, outside + 0.001, top, (spine_z + half_z - TONGUE_IN_M, ahead), below=False)
    out['seat'] += hf.slab([(max(float(y), low - tl.raised()), z) for y, z in down], -half, half, em.FRAME, rounded=False)
    out['tube shim'] = m.prism(oval, top, top + nl.SEAT_M, em.PLATE, axis=1)
    dress, limb = em.limb_seat(top + nl.SEAT_M, 1.0, tube, -sockets.bored(tube, em.BORE_R), 'torx', False, kl.loads('spine'))
    out['tube foot'] = [(tri + (0.0, 0.0, spine_z), c) for tri, c in dress + limb]
    out['tube'] = m.prism(m.circle(tube, em.TUBE_N, (0.0, spine_z)), top + nl.SEAT_M + em.FLANGE_M, top + STUB_M, em.CARBON, axis=1)
    return out


@functools.lru_cache(maxsize=None)
def links():
    """{'pelvis', 'hips', 'cross', 'chest', 'left crank', 'right crank': {part: [(tri, colour)]}} in the joint's
    frame, the trunk upright: 'hips' the two hips' yaw drives as the hip's sketch lays them (`hip_clamped`)."""
    import numpy as np
    j, hip = tl.joint()
    off = np.asarray(hip, float) - np.asarray(j, float)
    hips = {}
    for name, tris in hc.links()['pelvis'].items():
        hips['left ' + name] = [(tri + off, c) for tri, c in tris]
        hips['right ' + name] = [((tri + off) * (-1.0, 1.0, 1.0), c) for tri, c in tris]
    return {'pelvis': {**_stood(), **_buses()}, 'hips': hips, **_moving()}


@functools.lru_cache(maxsize=None)
def _buses():
    """The legs' trunks (`trunk_bused.laid`)."""
    return tb.laid(_stood())


@functools.lru_cache(maxsize=None)
def _moving():
    """{'chest', 'left crank', 'right crank', 'cross': {part: [(tri, colour)]}}: what turns with the trunk, upright,
    the joint's frame."""
    crank, reach = tv.lever(), [max(abs(z) for z in ty.stack_sheets(name)[-1][:2]) for name in ty.STACKS]
    return {'chest': _chest(), 'left crank': crank, 'right crank': {name: _mirrored(tris) for name, tris in crank.items()},
            'cross': {'block': hf.prism(hf.box((-BLOCK_M, BLOCK_M), (-BLOCK_M, BLOCK_M)), -BLOCK_M, BLOCK_M, hf.STEEL, 2),
                      'pitch pin': m.cylinder_x(PIN_R, -PIN_X, PIN_X, em.CARBON),
                      'roll journals': hf.put(m.cylinder_x(ty.JOURNAL_R, -reach[1], reach[0], em.CARBON),
                                               hf.along('roll'))}}


def posed(roll=0.0, pitch=0.0):
    """{(link, part): [(tri, colour)]} of the trunk at `roll` and `pitch`, deg: what stands with the pelvis as it
    stands, what moves as `moved` lays it."""
    out = {(link, name): tris for link in ('pelvis', 'hips') for name, tris in links()[link].items()}
    out.update(moved(roll, pitch))
    return out


def moved(roll=0.0, pitch=0.0):
    """{(link, part): [(tri, colour)]} of what moves with the trunk at `roll` and `pitch`, deg: the cross pitched,
    the chest pitched and rolled, each crank turned on its drive to where its rod holds it (`trunk_laid.cranked`),
    the two rods between their pins - 'left rod', 'right rod', each its parts (`trunk_rods.rods`)."""
    cross, chest = tl.turn(roll, pitch)
    got = tl.cranked(roll, pitch)
    if got is None:
        raise ValueError('the trunk cannot stand at roll %.1f, pitch %.1f deg: a rod does not reach' % (roll, pitch))
    turns = {'cross': cross, 'chest': chest}
    out = {(link, name): hf.put(tris, turns[link]) for link, parts in _moving().items()
           for name, tris in parts.items() if 'crank' not in link}
    rest = math.radians(tl.CRANK[1])
    for side, (bearing, _pin, _ball) in zip(('left', 'right'), got):
        for name, tris in _moving()[side + ' crank'].items():
            out[(side + ' crank', name)] = hf.put(cl.tilted(tris, bearing - rest, tl.HUB[1:]), chest)
    out.update(tr.rods(roll, pitch))
    return out


def main(argv=None):
    """The trunk's sheet, its air told: known(form: its tiles, px, its views, deg and m)."""
    from PIL import Image, ImageDraw
    from tools.render import trunk_aired
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('out')
    args = parser.parse_args(argv)
    looks = [((0.0, 0.0), 200.0, 10.0), ((0.0, 0.0), 90.0, 4.0), ((0.0, 0.0), 20.0, 8.0), ((0.0, 0.0), 215.0, 40.0),
             ((35.0, 0.0), 180.0, 6.0), ((0.0, 85.0), 90.0, 4.0), ((0.0, -30.0), 90.0, 4.0), ((35.0, 60.0), 215.0, 12.0)]
    px = 640
    sheet = Image.new('RGB', (px * 4, px * 2 + 30), m.PAPER)
    for i, (pose, yaw, pitch) in enumerate(looks):
        tris = [t for part in posed(*pose).values() for t in part]
        sheet.paste(m.draw(tris, yaw=yaw, pitch=pitch, px=px, half=0.25, centre=(0.0, 0.02, -0.01)),
                    (px * (i % 4), 30 + px * (i // 4)))
    ImageDraw.Draw(sheet).text((12, 8), 'trunk, a first draft: behind | from its side | ahead | behind, above | leant 35 |'
                               ' bowed 85 | bowed back 30 | leant 35 and bowed 60', fill=m.INK)
    sheet.save(args.out)
    print(args.out)
    for (roll, pitch), ((gap, mine, other), (far, bay, met)) in trunk_aired.aired().items():
        print('roll %4.0f pitch %5.1f: %5.1f mm, %s off %s; the bay %5.1f mm, %s off %s'
              % (roll, pitch, 1e3 * gap, mine, other, 1e3 * far, bay, met))
    return 0


if __name__ == '__main__':
    sys.exit(main())
