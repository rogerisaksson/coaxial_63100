"""The 700 class helicopter's drive as CAD solids: what is on the mast's axis, and the tail's belt.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    turned()                 # (how many turns the motor makes one of the mast's, of the tail's): the gear's own teeth

The board, the motor under a planetary gear of two stages in one ring, the tail's pulley and the mast stand in one line; two rollers lead the
belt off the pulley, broader than the boom, into that. A bought part is its envelope.
"""
import math

from machine.aircraft.heli700 import form
from tools.render import board_sink, heli_shapes as hs, honeycombs

#: What a maker says his part weighs, kg: the board - its laminate with its copper, its terminals, its parts -, a 4530 class motor, the heatsink, the
#: belt.
LAMINATE_KG, TERMINALS_KG, CHIPS_KG, MOTOR_KG, SINK_KG, BELT_KG = 0.130, 0.040, 0.030, 0.565, 0.017, 0.018
#: The heatsink's base's thickness, its fins' and their pitch, mm, as the board's own is laid (`board_sink`), and how far ahead of the board's middle it lies: over
#: the switches, aft.
SINK_BASE, FIN, FIN_PITCH, SINK_OFF = (hs.MM * v for v in (board_sink.BASE_M, board_sink.FIN_M, board_sink.FIN_PITCH, -0.0178))
#: What else stands on the board's tall side: (across, along, half its breadth, half its length, how high), mm: the three phases' terminals and the
#: supply's two, tinned; its coils and its chips, black.
TERMINALS = ((-14.6, -37.0, 5.75, 5.75, 7.1), (0.0, -43.0, 5.75, 5.75, 7.1), (14.6, -37.0, 5.75, 5.75, 7.1), (40.5, -2.3, 5.75, 5.75, 7.1), (38.9, 9.9, 5.75, 5.75, 7.1))
CHIPS = ((22.9, 14.9, 5.2, 6.8, 8.0), (-12.5, -2.6, 4.5, 2.5, 8.0), (-41.5, 19.1, 2.5, 2.5, 4.0), (-17.0, 10.9, 7.0, 7.0, 1.4), (33.3, 25.1, 2.2, 2.1, 2.9))
#: The motor's shaft: its radius, its bore's through the motor and the board, how far it stands over the motor into the first sun, mm.
SHAFT_R, SHAFT_BORE, SHAFT_OVER = 3.0, 4.0, 14.0
#: The motor's standing foot: its thickness, how far within the can its rim is, the gap to what turns, mm.
FOOT, FOOT_IN, FOOT_GAP = 3.0, 3.0, 1.5
#: The gear's end walls' bore, half a lug's height about its screw and how far it runs into the ring, mm.
END_BORE, LUG, LUG_IN = 11.0, 5.0, 1.0
#: How broad each stage's teeth are, a planet's play, mm; a carrier's thickness with its room, how far within the ring it ends; what a stage
#: takes over its teeth.
FACES, PLAY, CARRIER, CARRIER_IN, STAGE_OVER = (8.0, 14.0), 0.05, 2.0, 3.0, 2.5
#: The pulley's flanges: their thickness, how far they stand over the belt; its two dished faces: the rim's breadth, the hub's radius, how deep; its fit
#: on the mast, mm.
FLANGE, FLANGE_OVER, RIM, HUB, DISHED, FIT = 1.0, 2.0, 6.0, 12.0, 2.5, 0.02
#: The belt as HTD's 3 mm row has it: its back's thickness, over its teeth, and how deep in that its pitch line lies, mm - the pulley's rim is as far
#: within its pitch; where on its way from the rollers to the tail its quarter turn is told, shares of that.
BELT_BACK, PITCH_IN, TWISTED = 1.2, 0.38, (0.2, 0.4, 0.6, 0.8, 1.0)
#: A roller's half height, its pin's radius and half length, mm; the bridges the pins stand in: from and to off the boom's axis, half their
#: length along, their room round the gear.
ROLLER_HALF, PIN_R, PIN_HALF, BRIDGE, BRIDGE_ALONG, GEAR_ROOM = 6.5, 1.5, 27.0, (19.0, 28.0), 6.0, 1.0
#: The mast's upper bearing: its radius, how far within its block's faces it lies; the block's two pockets: how far out, half their breadth, mm.
BEARING_R, BEARING_IN, POCKET_AT, POCKET_HALF = 12.0, 2.0, 22.5, 5.0
#: The mast's bore's radius, mm.
MAST_BORE = 3.0


def turned():
    """How many turns the motor makes one of the mast's and one of the tail rotor's: each stage's ring over its sun and one more."""
    down = math.prod(1.0 + form.GEARS.ring / sun for sun, _planet in form.GEARS.stages)
    return down, down / form.TAIL_BELT


def _laminate():
    r, foot, top = hs.mm(form.LAMINATE)
    return hs.disc(r, foot, top, SHAFT_BORE)


def _on_board(rows):
    """The parts `rows` hung under the board's laminate."""
    foot = hs.mm(form.LAMINATE.foot)
    return hs.joined(hs.block((x - half, x + half), (foot - tall, foot), (z - along, z + along)) for x, z, half, along, tall in rows)


def _sink():
    """The finned strip under the board's power stage."""
    across, along, foot, top = hs.mm(form.SINK)
    out = hs.block((-across, across), (top - SINK_BASE, top), (SINK_OFF - along, SINK_OFF + along))
    for k in range(int((2.0 * along - FIN) / FIN_PITCH) + 1):
        aft = SINK_OFF - along + FIN_PITCH * k
        out = out.union(hs.block((-across, across), (foot, top - SINK_BASE), (aft, aft + FIN)))
    return out


def _motor():
    """The motor's can and its standing foot."""
    r, foot, top = hs.mm(form.MOTOR)
    return hs.disc(r, foot, top - FOOT - FOOT_GAP, SHAFT_BORE).union(hs.disc(r - FOOT_IN, top - FOOT, top, SHAFT_BORE))


def _gear():
    """The gear's ring, its two end walls, its lugs out to the sides."""
    r, foot, top = hs.mm(form.GEAR)
    side = hs.mm(form.SIDE.inside)
    out = hs.disc(r, foot, top, 0.5 * form.GEARS.ring).union(hs.disc(r, foot, foot + hs.WALL, END_BORE)).union(hs.disc(r, top - hs.WALL, top, END_BORE))
    for z, y in form.SCREWS['gear']:
        lug = hs.block((-side, side), (hs.MM * y - LUG, hs.MM * y + LUG), (hs.MM * z - LUG, hs.MM * z + LUG))
        out = out.union(lug.cut(hs.disc(r - LUG_IN, 0.0, hs.MM)))
    return hs.screwed(out, -side - hs.THROUGH, side + hs.THROUGH, ('gear',))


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
    return hs.disc(r, foot, top, MAST_BORE).cut(heli_rotor.spindle())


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
    led, small, end = out - roller - BELT_BACK, inside / form.TAIL_BELT, hs.mm(form.TAIL.z)
    way = [(0.0, inside, 0.0), (-back, led, 0.0)] + [(-back + (end + back) * share, led + (small - led) * share, share) for share in TWISTED]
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
    import cadquery as cq
    return cq.Workplane('XY').newObject(strands)


def _rollers():
    """The two rollers that lead the belt into the boom, on their pins."""
    (out, back, r), y = hs.mm(form.ROLLERS), hs.mm(form.BOOM.y)
    return hs.joined(hs.bar((side * out, y - ROLLER_HALF, -back), (side * out, y + ROLLER_HALF, -back), r)
                     .union(hs.bar((side * out, y - PIN_HALF, -back), (side * out, y + PIN_HALF, -back), PIN_R)) for side in (-1.0, 1.0))


def _guide():
    """What the rollers' pins stand in: a bridge over and one under the belt, between the sides."""
    (out, back, _r), y, side = hs.mm(form.ROLLERS), hs.mm(form.BOOM.y), hs.mm(form.SIDE.inside)
    near, far = BRIDGE
    bridges = hs.joined(hs.block((-side, side), (y + way * near, y + way * far), (-back - BRIDGE_ALONG, -back + BRIDGE_ALONG)) for way in (1.0, -1.0))
    for x in (-out, out):
        bridges = bridges.cut(hs.bar((x, y - far - hs.THROUGH, -back), (x, y + far + hs.THROUGH, -back), PIN_R))
    return bridges.cut(hs.disc(hs.mm(form.GEAR.r) + GEAR_ROOM, 0.0, hs.MM))


def _bearing_block():
    """The mast's upper bearing's block between the sides, a pocket either side of the bearing."""
    across, along, foot, top = hs.mm(form.BEARING)
    out = hs.block((-across, across), (foot, top), (-along, along)).cut(hs.disc(BEARING_R, foot - hs.THROUGH, top + hs.THROUGH))
    for x in (-POCKET_AT, POCKET_AT):
        out = out.cut(hs.block((x - POCKET_HALF, x + POCKET_HALF), (foot - hs.THROUGH, top + hs.THROUGH), (-along + hs.WALL, along - hs.WALL)))
    return hs.screwed(out, -across - hs.THROUGH, across + hs.THROUGH, ('upper',))


def _bearing():
    _across, _along, foot, top = hs.mm(form.BEARING)
    return hs.disc(BEARING_R, foot + BEARING_IN, top - BEARING_IN, hs.mm(form.MAST.r))


PARTS = {
    'board': (_laminate, hs.BOARD, LAMINATE_KG),
    'board terminals': (lambda: _on_board(TERMINALS), hs.METAL, TERMINALS_KG), 'board chips': (lambda: _on_board(CHIPS), hs.BLADE, CHIPS_KG), 'sink': (_sink, hs.METAL, SINK_KG),
    'motor': (_motor, hs.STEEL, MOTOR_KG),
    'motor shaft': (lambda: hs.disc(SHAFT_R, hs.mm(form.BOARD.top) + hs.THROUGH, hs.mm(form.MOTOR.top) + SHAFT_OVER), hs.METAL, 'steel'),
    'gear': (_gear, hs.METAL, 'aluminium'), 'gear stages': (_stages, hs.STEEL, 'steel'), 'mast': (_mast, hs.METAL, 'steel'),
    'pulley': (_pulley, hs.METAL, 'aluminium'), 'belt': (_belt, hs.BLADE, BELT_KG),
    'belt rollers': (_rollers, hs.METAL, 'aluminium'), 'belt guide': (_guide, hs.PRINT, 'paht_cf'),
    'bearing block': (_bearing_block, hs.PRINT, 'paht_cf'), 'bearing': (_bearing, hs.STEEL, 'steel')}
