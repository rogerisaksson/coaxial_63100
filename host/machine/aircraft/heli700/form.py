"""The form of a 700 class helicopter of our own: one axis from the board to the head, a printed frame.

Metres: x right, y up from the ground under the skids, z ahead of the mast. What its class is bought by - the rotors, the blades, the
motor, the servos, the packs - has its class's sizes; all else is drawn here, its sides shaped by their loads
(`tools/render/heli_plate.py`). CAD builds it whole and weighs it (`tools/render/heli_solids.py`).

Up the mast's axis: the inverter's board, the motor under a planetary gear, the tail's pulley, the mast's two bearings, the swashplate and
the head. The boom is a straight carbon tube; the tail's belt comes off a pulley wider than that and is led into it between two rollers.
Two sides stand on their own legs, the board and the motor hung in the arch between those, the canopy over the upper half alone, one line
from the nose over the mast into the boom. Three servos stand as a star about the mast, two of them in the sides' windows.
"""
import math
from typing import NamedTuple


class Round(NamedTuple):

    """What is round on the mast's axis: its radius, its foot's and its top's height."""

    r: float
    foot: float
    top: float


class Block(NamedTuple):

    """What is square on the mast's axis: half its breadth, half its length along, its foot's and its top's height."""

    across: float
    along: float
    foot: float
    top: float


class Blade(NamedTuple):

    """A blade: its length, its chord, how thick it is of that."""

    length: float
    chord: float
    thick: float


class Gears(NamedTuple):

    """A planetary gear, a module of a millimetre: the teeth of its one ring, of each stage's (sun, planets), and how many of those."""

    ring: int
    stages: tuple
    planets: int


class Swash(NamedTuple):

    """The swashplate: its standing ring's radius and top, half its thickness, how far out the balls of the servos' rods stand; the
    turning star's ball a blade's link stands on: how far across, toward its blade, and how far ahead of the mast."""

    r: float
    y: float
    half: float
    ball: float
    star: tuple


class Servo(NamedTuple):

    """A servo: its length up, its width, its depth out from the mast."""

    up: float
    wide: float
    deep: float


class Star(NamedTuple):

    """The swashplate's servos about the mast: their backs' radius, their feet's height, their horns' radius, each one's bearing, deg from
    ahead to the right."""

    back: float
    foot: float
    horn: float
    bearings: tuple


class Boom(NamedTuple):

    """The boom, a roll-wrapped tube: its root's and its end's z, its radius, its wall, its height at the root, how much it rises of its length."""

    root: float
    end: float
    r: float
    wall: float
    y: float
    slope: float


class Belt(NamedTuple):

    """A toothed belt, as it is bought: its pitch, its teeth, its breadth; how many teeth its two pulleys have, the mast's and the tail's."""

    pitch: float
    teeth: int
    wide: float
    pulleys: tuple


class Rollers(NamedTuple):

    """The two rollers that lead the tail's belt into the boom: how far out and how far behind the mast their axes stand, their radius."""

    out: float
    back: float
    r: float


class Point(NamedTuple):

    """A place, or a box's half breadth, height and length."""

    x: float
    y: float
    z: float


class Side(NamedTuple):

    """The frame's right side, a print: its inside's and its outside's x; its outline (z, y); its window for a servo."""

    inside: float
    outside: float
    outline: tuple
    window: tuple


class Groove(NamedTuple):

    """Where a side servo's horn and rod go in a side's outside: z from and to, from which height up, and the x it is cut to."""

    aft: float
    ahead: float
    foot: float
    floor: float


class Pack(NamedTuple):

    """A pack of cells: half its breadth, its height, its length, its aft end's z."""

    half: float
    up: float
    long: float
    aft: float


class Tray(NamedTuple):

    """The packs' tray: its underside's height, its floor's thickness, its aft end's z."""

    foot: float
    thick: float
    aft: float


class Skids(NamedTuple):

    """The skids: how far out they stand, their tube's radius, z from and to where they lie on the ground, their nose's (y, z)."""

    out: float
    r: float
    aft: float
    ahead: float
    nose: tuple


class Bows(NamedTuple):

    """The bows between the sides' legs and the skids: each one's z, and where it leaves a side (x, y)."""

    at: tuple
    top: tuple


class Section(NamedTuple):

    """A section of the canopy: its z, its bottom's and its top's height, half its breadth."""

    z: float
    bottom: float
    top: float
    half: float


class Collar(NamedTuple):

    """The canopy's opening about the mast: its radius, from which height up."""

    r: float
    foot: float


class Arch(NamedTuple):

    """How the canopy's opening below closes ahead: the z of its point, and how much of the way behind that it is wide, either side."""

    point: float
    slope: float


#: The rotors' radii, the disc's height; how many turns the drive makes one of the head's.
ROTOR, TAIL_ROTOR, DISC, MAIN_GEAR = 0.779, 0.142, 0.315, 10.13
MAIN_BLADE, TAIL_BLADE = Blade(length=0.690, chord=0.061, thick=0.12), Blade(length=0.105, chord=0.028, thick=0.12)
#: On the mast's axis: the inverter's board, as high as its library says with its parts and its heatsink, its thin laminate in that and the finned
#: strip under its power stage; the motor's can, the gear, the tail's pulley, the mast, its upper bearing's block.
BOARD, LAMINATE = Round(r=0.050, foot=0.030, top=0.045), Round(r=0.050, foot=0.0419, top=0.0435)
SINK = Block(across=0.034, along=0.0125, foot=0.030, top=0.0379)
MOTOR, GEAR = Round(r=0.02785, foot=0.048, top=0.1085), Round(r=0.032, foot=0.1085, top=0.1425)
MAST = Round(r=0.006, foot=0.1385, top=0.327)
BEARING = Block(across=0.033, along=0.023, foot=0.2055, top=0.2215)
GEARS = Gears(ring=57, stages=((21, 18), (33, 12)), planets=3)
SWASH = Swash(r=0.034, y=0.253, half=0.006, ball=0.042, star=(0.0265, 0.014))
SERVO, SERVOS = Servo(up=0.040, wide=0.020, deep=0.038), Star(back=0.0145, foot=0.163, horn=0.0570, bearings=(0.0, 120.0, 240.0))
#: The tail's belt, a size the class's own is sold in (HTD, 3 mm), and the pulley on the mast, as round as its teeth make it; how many turns the tail
#: rotor makes one of the head's.
BELT = Belt(pitch=0.003, teeth=687, wide=0.006, pulleys=(59, 12))
PULLEY, TAIL_BELT = Round(r=BELT.pitch * BELT.pulleys[0] / math.tau, foot=0.1465, top=0.1555), BELT.pulleys[0] / BELT.pulleys[1]
#: The boom, its two clamps' z from and to, half their height; its end stands where the belt's length has the tail.
BOOM = Boom(root=-0.060, end=-0.9426, r=0.020, wall=0.001, y=0.151, slope=0.0262)
CLAMPS, CLAMP_HALF, ROLLERS = ((-0.076, -0.061), (-0.105, -0.090)), 0.029, Rollers(out=0.0215, back=0.051, r=0.0055)
#: The tail rotor's hub; the case its shaft turns in; the fin's outline (z, y) on the case's other side, its inside's x and its thickness.
TAIL, CASE = Point(x=-0.056, y=0.1750, z=-0.9752), Point(x=0.024, y=0.025, z=0.032)
FIN = ((-0.950, 0.186), (-0.973, 0.230), (-0.995, 0.236), (-0.988, 0.188), (-1.003, 0.120), (-1.039, 0.031), (-1.057, 0.010),
       (-1.037, 0.010), (-0.989, 0.086), (-0.950, 0.158))
FIN_X, FIN_THICK = 0.0245, 0.005
SIDE = Side(
    inside=0.033, outside=0.043,
    outline=((0.138, 0.022), (0.138, 0.074), (0.0525, 0.074), (0.0525, 0.127), (0.050, 0.154), (0.050, 0.194), (0.034, 0.214), (0.025, 0.2215),
             (-0.025, 0.2215), (-0.036, 0.214), (-0.052, 0.190), (-0.1065, 0.182), (-0.1065, 0.116), (-0.086, 0.096), (-0.088, 0.078),
             (-0.1065, 0.038), (-0.1065, 0.022), (-0.060, 0.022), (-0.052, 0.042), (-0.046, 0.0515), (0.046, 0.0515), (0.053, 0.042), (0.080, 0.022)),
    window=((-0.035, 0.160), (-0.035, 0.206), (-0.005, 0.206), (-0.005, 0.160)))
GROOVE = Groove(aft=-0.054, ahead=-0.030, foot=0.166, floor=0.0365)
#: The sides' screws (z, y) by what each holds between them.
SCREWS = {'gear': ((-0.026, 0.116), (0.026, 0.116), (-0.026, 0.135), (0.026, 0.135)), 'upper': ((-0.016, 0.2135), (0.016, 0.2135)),
          'boom': ((-0.0685, 0.174), (-0.0975, 0.174), (-0.0685, 0.128), (-0.0975, 0.128)),
          'rail': ((0.044, 0.065), (0.070, 0.065), (0.128, 0.065)),
          'skid': ((-0.083, 0.030), (-0.083, 0.043), (0.110, 0.030), (0.110, 0.043)),
          'servo': ((-0.020, 0.154), (-0.020, 0.211), (0.040, 0.160), (0.022, 0.160))}
#: The two packs lie side by side on their tray, whose floor lies on the sides' rails and runs on aft between the sides.
PACK, TRAY = Pack(half=0.023, up=0.048, long=0.155, aft=0.074), Tray(foot=0.074, thick=0.0030, aft=0.036)
SKIDS = Skids(out=0.093, r=0.005, aft=-0.155, ahead=0.145, nose=(0.020, 0.176))
BOWS = Bows(at=(0.110, -0.083), top=(0.0435, 0.037))
#: The canopy, nose to back; how square its sections are - two an ellipse -; its shell.
CANOPY = tuple(Section(*row) for row in (
    (0.3550, 0.0814, 0.0826, 0.0006), (0.3500, 0.0775, 0.0870, 0.0045), (0.3390, 0.0710, 0.0960, 0.0120), (0.3165, 0.0645, 0.1095, 0.0222),
    (0.2860, 0.0595, 0.1265, 0.0362), (0.2510, 0.0560, 0.1445, 0.0505), (0.2100, 0.0540, 0.1630, 0.0612), (0.1670, 0.0545, 0.1800, 0.0640),
    (0.1200, 0.0558, 0.1975, 0.0648), (0.0750, 0.0585, 0.2125, 0.0646), (0.0300, 0.0625, 0.2235, 0.0640), (-0.0150, 0.0695, 0.2285, 0.0626),
    (-0.0600, 0.0800, 0.2250, 0.0580), (-0.1050, 0.0925, 0.2130, 0.0510), (-0.1500, 0.1100, 0.1970, 0.0402), (-0.1950, 0.1245, 0.1830, 0.0290),
    (-0.2350, 0.1323, 0.1788, 0.0235)))
SQUARE, SHELL = 2.4, 0.0012
#: The canopy stands neither under its belly's line (z, y) nor about the mast over the collar; printed nose up, the arch's edge hangs over
#: no more than its slope.
BELLY = ((0.284, 0.092), (0.224, 0.069), (0.150, 0.084), (0.060, 0.103), (-0.030, 0.119), (-0.110, 0.134), (-0.190, 0.148), (-0.240, 0.154))
COLLAR, ARCH = Collar(r=0.063, foot=0.1960), Arch(point=0.276, slope=0.62)
#: Where the canopy is cut in three prints, z: ahead the nose's and the middle's feet are one plane, over the mast the tail's ends.
CUT_AHEAD, CUT_MAST = 0.150, 0.0
#: The canopy's glass's raked back edge and its ahead one, a line each: (z, at y; how far it leans ahead for each metre up); its orange line, nose to
#: back: (z, y).
GLASS_BACK, GLASS_AHEAD = (0.086, 0.137, 0.60), (0.308, 0.102, -0.5)
STRIPE = ((0.3530, 0.083), (0.3080, 0.086), (0.2220, 0.093), (0.1500, 0.105), (0.0600, 0.125), (-0.0300, 0.144), (-0.1100, 0.158),
          (-0.1900, 0.165), (-0.2350, 0.167))
