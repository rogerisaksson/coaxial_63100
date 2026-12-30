"""The 700 class helicopter's drive as CAD solids: what is on the mast's axis, and the tail's belt.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    turned()                 # (how many turns the motor makes one of the mast's, of the tail's): the gear's own teeth

The board, the motor under a planetary gear of two stages in one ring, the tail's pulley and the mast stand in one line; two rollers lead the
belt off the pulley, broader than the boom, into that. A bought part is its envelope.
"""
import math

from machine.aircraft.heli_form import form
from machine.body import mechatronics
from tools.render import board_solid, cad, cad_shapes as hs, fasteners, heli_screws, honeycombs

#: What a maker says his part weighs, kg: the board - its laminate with its copper, its terminals, its parts -, a 4530 class motor, the heatsink, the
#: belt.
LAMINATE_KG, TERMINALS_KG, CHIPS_KG, MOTOR_KG, BELT_KG = 0.130, 0.040, 0.030, 0.565, 0.0405
SINK_KG = float(mechatronics.library()['inverters']['coaxial_63100']['heatsink']['sink_mass_kg'])
#: What of the motor its wound stator weighs, a share.
WOUND_SHARE = 0.55
#: Where a phase's lead leaves the windings, along and up, and how far apart the three are, across; the slot in the motor's foot they go out aft by: half its breadth
#: and how far in from the rim, mm.
WIRED, WIRE_APART, WIRE_SLOT = (-19.5, 102.0), 4.0, (6.5, 8.0)
#: The motor's shaft: its radius, its bore's through the motor and the board, how far it stands over the motor into the first sun, mm.
SHAFT_R, SHAFT_BORE, SHAFT_OVER = 3.0, 4.0, 14.0
#: The motor's standing foot: its thickness, how far within the can its rim is, the gap to what turns, how far out its four screws are, mm.
FOOT, FOOT_IN, FOOT_GAP, FOOT_BOLTS = 3.0, 3.0, 1.5, 15.0
#: The motor's can: its wall, its bell's thickness and its hub's radius, how many spokes that has and how broad one is, deg; the vents under its upper rim: how far
#: under it and how high; the stator's windings' room within, mm.
CAN_WALL, BELL, BELL_HUB, SPOKES, SPOKE_DEG, VENT_FROM, VENT, WOUND_ROOM = 2.2, 2.5, 7.5, 8, 14.0, 3.0, 9.0, 0.6
#: The gear's end walls' bore, half a lug's height about its screw and how far it runs into the ring, mm.
END_BORE, LUG, LUG_IN = 11.0, 5.0, 1.0
#: How broad each stage's teeth are, a planet's play, mm; a carrier's thickness with its room, how far within the ring it ends; what a stage
#: takes over its teeth.
FACES, PLAY, CARRIER, CARRIER_IN, STAGE_OVER = (8.0, 14.0), 0.05, 2.0, 3.0, 2.5
#: The pulley's flanges: their thickness, how far they stand over the belt; its two dished faces: the rim's breadth, the hub's radius, how deep; its fit
#: on the mast, mm.
FLANGE, FLANGE_OVER, RIM, HUB, DISHED, FIT = 0.8, 1.0, 6.0, 12.0, 2.5, 0.02
#: The belt as HTD's 3 mm row has it: its back's thickness, over its teeth, and how deep in that its pitch line lies, mm - the pulley's rim is as far
#: within its pitch; where on its way from the rollers to the tail its quarter turn is told, shares of that; in how many
#: steps it is told on round the pulley to where it comes off that, and how far off what it runs on it is drawn, mm.
BELT_BACK, PITCH_IN, TWISTED, WRAPPED, LAID = 1.2, 0.38, (0.2, 0.4, 0.6, 0.8, 1.0), 6, 0.1
#: A roller's half height, its pin's radius and half length, mm; the bridges the pins stand in: from and to off the boom's axis, half their
#: length along, their room round the gear.
ROLLER_HALF, PIN_R, PIN_HALF, BRIDGE, BRIDGE_ALONG, GEAR_ROOM = 6.5, 1.5, 27.0, (19.0, 28.0), 6.0, 1.0
#: The slack strand's roller is sprung: how far its pin slides in its slots either way, mm; a spring's outside radius and its pocket's room round it - two of
#: them, one at each of the pin's ends, between that and the side.
SLIDES, SPRING_R, SPRING_ROOM = 3.0, 2.5, 0.2
#: Which side of the craft the slack strand runs, off the mast's pulley toward the tail: the head turns to the left seen from above.
SLACK = -1.0

#: The mast's bore's radius, mm: its blades bend it by 200 N m twice a turn (`airframe.BENDS_NM`), 660 MPa where a shaft of 12 mm bored 6 would bear 1 260. What
#: the two springs weigh, kg: each five coils of WIRE mm steel, cold drawn, 2 000 MPa so thin at the least (EN 10270-1, SM), a spring's shear
#: 0.56 of that at the most as it stands (EN 13906-1), Pa; what Wahl's factor has of the shear itself, over the coil's index.
MAST_BORE, SPRINGS_KG, WIRE, WIRE_PA, WAHL = 4.0, 0.0004, 0.7, 0.56 * 2.0e9, 0.615


def turned():
    """How many turns the motor makes one of the mast's and one of the tail rotor's: each stage's ring over its sun and one more."""
    down = math.prod(1.0 + form.GEARS.ring / sun for sun, _planet in form.GEARS.stages)
    return down, down / form.TAIL_BELT


def _board(*names):
    """The pieces `names` of the crafts' board (`board_solid`), hung under the motor, their parts down."""
    from tools.render import heli_wired
    return hs.joined(heli_wired.hung(board_solid.board()[name]) for name in names)


def _motor():
    """The motor as it is bought, hung by its foot: the can that turns, open between its spokes below and between its ribs above, the standing foot."""
    r, foot, top = hs.mm(form.MOTOR)
    high = top - FOOT - FOOT_GAP
    out = hs.disc(r, foot, high, r - CAN_WALL).union(hs.disc(r, foot, foot + BELL, SHAFT_BORE)).union(hs.disc(BELL_HUB, foot, foot + 2.0 * BELL, SHAFT_BORE))
    turn = 360.0 / SPOKES
    for k in range(SPOKES):
        out = out.cut(cad.sector(BELL_HUB + 1.0, r - CAN_WALL - 1.0, turn * k, turn * (k + 1) - SPOKE_DEG, foot - hs.THROUGH, foot + BELL + hs.THROUGH))
        out = out.cut(cad.sector(r - CAN_WALL - hs.THROUGH, r + hs.THROUGH, turn * k, turn * (k + 1) - SPOKE_DEG, high - VENT_FROM - VENT, high - VENT_FROM))
    standing = hs.disc(r - FOOT_IN, top - FOOT, top, SHAFT_BORE)
    for x, z in _foot_screws():
        standing = standing.cut(hs.bar((x, top - FOOT - hs.THROUGH, z), (x, top + hs.THROUGH, z), fasteners.PASSED[4]))
    half, deep = WIRE_SLOT
    return out.union(standing.cut(hs.block((-half, half), (top - FOOT - hs.THROUGH, top + hs.THROUGH), (-r, deep - r))))


def _windings():
    """The motor's stator within its can, wound."""
    r, foot, top = hs.mm(form.MOTOR)
    return hs.disc(r - CAN_WALL - WOUND_ROOM, foot + 2.0 * BELL + hs.AIR, top - FOOT - fasteners.CAP[4][1] - hs.AIR, SHAFT_BORE)


def _foot_screws():
    """[(across, along)] of the four screws the motor hangs by."""
    return [(FOOT_BOLTS * math.cos(a), FOOT_BOLTS * math.sin(a)) for a in (0.25 * math.pi * k for k in (1, 3, 5, 7))]


def _hung():
    """The motor's four screws, up into the gear's housing."""
    top = hs.mm(form.MOTOR.top)
    return hs.joined(fasteners.capped((x, top - FOOT, z), (0.0, 1.0, 0.0), 4, FOOT + hs.WALL) for x, z in _foot_screws())


def _gear():
    """The gear's ring, its two end walls, its lugs out to the sides."""
    r, foot, top = hs.mm(form.GEAR)
    side = hs.mm(form.SIDE.inside)
    out = hs.disc(r, foot, top, 0.5 * form.GEARS.ring).union(hs.disc(r, foot, foot + hs.WALL, END_BORE)).union(hs.disc(r, top - hs.WALL, top, END_BORE))
    for x, z in _foot_screws():
        out = out.cut(hs.bar((x, foot - hs.THROUGH, z), (x, foot + hs.WALL + hs.THROUGH, z), 2.0))
    for z, y in form.SCREWS['gear']:
        lug = hs.block((-side, side), (hs.MM * y - LUG, hs.MM * y + LUG), (hs.MM * z - LUG, hs.MM * z + LUG))
        out = out.union(lug.cut(hs.disc(r - LUG_IN, 0.0, hs.MM)))
    return heli_screws.screwed(out, -side - hs.THROUGH, side + hs.THROUGH, ('gear',), heli_screws.THREADED)


def _stages():
    """The two stages in the ring: each its sun, its planets and their carrier, the first over the motor."""
    teeth, turn = form.GEARS, math.tau / form.GEARS.planets
    floor, parts = hs.mm(form.GEAR.foot) + hs.WALL + hs.AIR, []
    for (sun, planet), wide in zip(teeth.stages, FACES):
        out = 0.5 * (sun + planet)
        parts.append(hs.disc(0.5 * sun, floor, floor + wide, SHAFT_R))
        for at in (turn * k for k in range(teeth.planets)):
            x, z = out * math.sin(at), out * math.cos(at)
            parts.append(hs.bar((x, floor, z), (x, floor + wide, z), 0.5 * planet - PLAY))
        parts.append(hs.disc(0.5 * teeth.ring - CARRIER_IN, floor + wide + hs.AIR, floor + wide + CARRIER, SHAFT_R))
        floor += wide + STAGE_OVER
    return hs.joined(parts)


def _mast():
    from tools.render import heli_rotor
    r, foot, top = hs.mm(form.MAST)
    return hs.disc(r, foot, top, MAST_BORE).cut(heli_rotor.hub_bored())


def _mast_foot():
    """The mast's lower bearing, in the gear's upper wall."""
    top = hs.mm(form.GEAR.top)
    return hs.disc(END_BORE, top - hs.WALL, top, hs.mm(form.MAST.r))


def _pulley():
    """The tail's pulley on the mast: a rim between two flanges, dished either side."""
    r, foot, top = hs.mm(form.PULLEY)
    bore = hs.mm(form.MAST.r) + FIT
    out = hs.disc(r - PITCH_IN, foot + FLANGE, top - FLANGE, bore)
    for low, high in ((foot, foot + FLANGE), (top - FLANGE, top)):
        out = out.union(hs.disc(r + FLANGE_OVER, low, high, bore))
    for low, high in ((foot - hs.THROUGH, foot + DISHED), (top - DISHED, top + hs.THROUGH)):
        out = out.cut(hs.disc(r - RIM, low, high, HUB))
    return out


def _run(p, r, q, s, way):
    """(the length of a strand's straight run between the wheels at `p` and `q` (out, back), `r` and `s` in radius, either on its one side; how far it
    leans in on its way aft, rad), `way` 1 where the first wheel is on its inside, -1 where the second is."""
    apart = math.dist(p, q)
    return math.sqrt(apart * apart - (r + s) ** 2), math.atan2(p[0] - q[0], q[1] - p[1]) + way * math.asin((r + s) / apart)


def belt_long():
    """How long the belt's pitch line is, mm: round the mast's pulley, past a roller's inside either way and round the tail's."""
    big, (out, back, roller) = hs.mm(form.PULLEY.r), hs.mm(form.ROLLERS)
    small, bent = big / form.TAIL_BELT, roller + BELT_BACK - PITCH_IN
    end = math.hypot(hs.mm(form.TAIL.z), hs.mm(form.TAIL.y - form.BOOM.y))
    (first, inward), (second, onward) = _run((0.0, 0.0), big, (out, back), bent, 1.0), _run((out, back), bent, (0.0, end), small, -1.0)
    return 2.0 * (first + second + bent * abs(inward - onward)) + big * (math.pi + 2.0 * inward) + small * (math.pi - 2.0 * onward)


def _belt():
    """The tail's belt: its two strands off the pulley between the rollers and on through the boom, a quarter turned on their way."""
    import numpy as np
    r, foot, top = hs.mm(form.PULLEY)
    out, back, roller = hs.mm(form.ROLLERS)
    inside, half = r - PITCH_IN, 0.5 * hs.mm(form.BELT.wide)
    led, small, end = out - roller - BELT_BACK - LAID, inside / form.TAIL_BELT, hs.mm(form.TAIL.z)
    leaves = math.atan2(inside - led, back) + math.asin(min(1.0, inside * (1.0 - math.cos(math.atan2(inside - led, back))) / math.hypot(back, inside - led)))
    round_ = [leaves * k / WRAPPED for k in range(WRAPPED + 1)]                 # on round the pulley to where a strand comes off it, out to nothing's air
    way = [(-(inside + LAID) * math.sin(a), (inside + LAID) * math.cos(a), 0.0) for a in round_] + [(-back, led, 0.0)] + [(-back + (end + back) * share, led + (small - led) * share, share) for share in TWISTED]
    strands = []
    for side in (-1.0, 1.0):
        rings = []
        for z, off, turn in way:
            a = 0.5 * math.pi * turn
            outward, along = side * np.array((math.cos(a), math.sin(a), 0.0)), half * np.array((-math.sin(a), math.cos(a), 0.0))
            rises = form.BOOM.slope * max(0.0, hs.mm(form.BOOM.root) - z)
            middle = np.array((0.0, 0.5 * (foot + top) + rises, z)) + off * outward
            rings.append([middle - along, middle - along + BELT_BACK * outward, middle + along + BELT_BACK * outward, middle + along])
        strands.append(honeycombs.cq_loft(np.array(rings) / hs.MM))
    middle = 0.5 * (foot + top)
    ahead = hs.disc(inside + LAID + BELT_BACK, middle - half, middle + half, inside + LAID).intersect(hs.block((-hs.ALL, hs.ALL), (0.0, hs.ALL), (0.0, hs.ALL)))
    return ahead.add(ahead.newObject(strands))


def _rollers():
    """The two rollers that lead the belt into the boom, on their pins."""
    (out, back, r), y = hs.mm(form.ROLLERS), hs.mm(form.BOOM.y)
    return hs.joined(hs.bar((side * out, y - ROLLER_HALF, -back), (side * out, y + ROLLER_HALF, -back), r)
                     .union(hs.bar((side * out, y - PIN_HALF, -back), (side * out, y + PIN_HALF, -back), PIN_R)) for side in (-1.0, 1.0))


def strand_hz(newton):
    """How fast a strand of the belt swings across, Hz, between its roller and the tail on a pull of `newton`: a string's first."""
    big, (out, back, roller) = hs.mm(form.PULLEY.r), hs.mm(form.ROLLERS)
    free = _run((out, back), roller + BELT_BACK - PITCH_IN, (0.0, -hs.mm(form.TAIL.z)), big / form.TAIL_BELT, -1.0)[0] / hs.MM
    return math.sqrt(newton * belt_long() / hs.MM / BELT_KG) / (2.0 * free)


def sprung_n():
    """What the two springs push the slack strand's roller in with, N, to hold that strand taut: the pull's own share by how far it bends there."""
    big, (out, back, roller) = hs.mm(form.PULLEY.r), hs.mm(form.ROLLERS)
    bent = roller + BELT_BACK - PITCH_IN
    inward = _run((0.0, 0.0), big, (out, back), bent, 1.0)[1] - _run((out, back), bent, (0.0, -hs.mm(form.TAIL.z)), big / form.TAIL_BELT, -1.0)[1]
    return 2.0 * form.BELT.taut * math.sin(0.5 * inward)


def wound_pa():
    """The shear in either spring's wire as the two hold the slack strand taut, Pa: a coil's torsion, by Wahl's factor more on its inside."""
    across = 2.0 * SPRING_R - WIRE
    curl = across / WIRE
    more = (4.0 * curl - 1.0) / (4.0 * curl - 4.0) + WAHL / curl
    return more * 8.0 * (0.5 * sprung_n()) * across / (math.pi * WIRE ** 3) * hs.MM * hs.MM


def _springs(room=0.0):
    """The two springs behind the slack strand's roller's pin, each in its bridge, out to the side: their room, `room` mm round them."""
    (out, back, _r), y, side, middle = hs.mm(form.ROLLERS), hs.mm(form.BOOM.y), hs.mm(form.SIDE.inside), 0.5 * sum(BRIDGE)
    return hs.joined(hs.bar((SLACK * (out + PIN_R), y + way * middle, -back), (SLACK * side, y + way * middle, -back), SPRING_R + room) for way in (1.0, -1.0))


def _guide():
    """What the rollers' pins stand in: a bridge over and one under the belt, between the sides; the slack strand's pin in slots, its springs' pockets
    beside them."""
    (out, back, _r), y, side = hs.mm(form.ROLLERS), hs.mm(form.BOOM.y), hs.mm(form.SIDE.inside)
    near, far = BRIDGE
    bridges = hs.joined(hs.block((-side, side), (y + way * near, y + way * far), (-back - BRIDGE_ALONG, -back + BRIDGE_ALONG)) for way in (1.0, -1.0))
    for x in (-out, out):
        bridges = bridges.cut(hs.bar((x, y - far - hs.THROUGH, -back), (x, y + far + hs.THROUGH, -back), PIN_R))
    slot = hs.block((SLACK * out - SLIDES, SLACK * out + SLIDES), (y - far - hs.THROUGH, y + far + hs.THROUGH), (-back - PIN_R, -back + PIN_R))
    return bridges.cut(hs.disc(hs.mm(form.GEAR.r) + GEAR_ROOM, 0.0, hs.MM)).cut(slot).cut(_springs(SPRING_ROOM))


PARTS = {
    'board': (lambda: _board('pcb'), hs.BOARD, LAMINATE_KG), 'board terminals': (lambda: _board('terminals'), hs.METAL, TERMINALS_KG),
    'board chips': (lambda: _board('chips', 'coils'), hs.BLADE, 0.7 * CHIPS_KG), 'board capacitors': (lambda: _board('capacitors'), (176, 150, 112), 0.2 * CHIPS_KG),
    'board plugs': (lambda: _board('plugs'), (222, 222, 214), 0.1 * CHIPS_KG), 'sink': (lambda: _board('sink', 'blocks'), hs.METAL, SINK_KG),
    'motor': (_motor, hs.STEEL, (1.0 - WOUND_SHARE) * MOTOR_KG), 'motor windings': (_windings, hs.COPPER, WOUND_SHARE * MOTOR_KG), 'motor screws': (_hung, hs.STEEL, 'steel'),
    'motor shaft': (lambda: hs.disc(SHAFT_R, hs.mm(form.BOARD.top) + hs.THROUGH, hs.mm(form.MOTOR.top) + SHAFT_OVER), hs.METAL, 'steel'),
    'gear': (_gear, hs.METAL, 'aluminium'), 'gear stages': (_stages, hs.STEEL, 'steel'), 'mast': (_mast, hs.METAL, 'steel'), 'mast foot': (_mast_foot, hs.STEEL, 'steel'),
    'pulley': (_pulley, hs.METAL, 'aluminium'), 'belt': (_belt, hs.BLADE, BELT_KG),
    'belt rollers': (_rollers, hs.METAL, 'aluminium'), 'belt springs': (_springs, hs.STEEL, SPRINGS_KG), 'belt guide': (_guide, hs.PRINT, 'paht_cf')}
