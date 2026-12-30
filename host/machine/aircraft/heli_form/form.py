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

    """A toothed belt, as it is bought: its pitch, its teeth, its breadth; how many teeth its two pulleys have, the mast's and the tail's; what its slack
    strand is held taut by, N."""

    pitch: float
    teeth: int
    wide: float
    pulleys: tuple
    taut: float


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


class Pad(NamedTuple):

    """Where a side is thicker, out on its outside: its corners (z, y), and how much."""

    outline: tuple
    thick: float


class Pack(NamedTuple):

    """The packs of eight cells of 5 Ah and of seven, as the class's hardest flown are sold: half their breadth, their heights, their length, their aft ends' z."""

    half: float
    up: tuple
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

    """A section of the canopy, eight straight sides: its z, its bottom's and its top's height, half its breadth, how much its upper corners are cut off
    and its lower ones, at 45 degrees."""

    z: float
    bottom: float
    top: float
    half: float
    cut: float
    under: float


class Collar(NamedTuple):

    """The canopy's opening about the mast: its radius, from which height up; ahead of where the canopy parts it closes to a point: half its breadth there, how much of
    the way back from its point it is wide, either side, and how much of that way is left off its point."""

    r: float
    foot: float
    rim: float
    slope: float
    blunt: float


class Ball(NamedTuple):

    """The ball in the nose the two cameras look out of: its radius, its middle's height and z, how far up its mount looks, rad."""

    r: float
    y: float
    z: float
    up: float


class Arch(NamedTuple):

    """How the canopy's opening below closes ahead: the z of its point, the height that is told from, and how much of the way behind the point it goes round
    the skin either side: out and up from there together."""

    point: float
    foot: float
    slope: float


#: The rotors' radii, the disc's height.
ROTOR, TAIL_ROTOR, DISC = 0.789, 0.152, 0.315
MAIN_BLADE, TAIL_BLADE = Blade(length=0.700, chord=0.062, thick=0.12), Blade(length=0.115, chord=0.032, thick=0.12)
#: On the mast's axis: the inverter's board, as high as its library says with its parts and its heatsink, its thin laminate in that and the finned
#: strip under its power stage; the motor's can, the gear, the tail's pulley, the mast, its upper bearing's block.
BOARD, LAMINATE = Round(r=0.050, foot=0.030, top=0.045), Round(r=0.050, foot=0.0419, top=0.0435)
SINK = Block(across=0.034, along=0.0125, foot=0.030, top=0.0379)
MOTOR, GEAR = Round(r=0.02785, foot=0.048, top=0.1085), Round(r=0.032, foot=0.1085, top=0.1425)
MAST = Round(r=0.0075, foot=0.1385, top=0.308)
BEARING = Block(across=0.033, along=0.023, foot=0.2050, top=0.2215)
GEARS = Gears(ring=57, stages=((21, 18), (27, 15)), planets=3)
#: How many turns the drive makes one of the head's: known(a planetary gear's, its ring held).
MAIN_GEAR = math.prod(1.0 + GEARS.ring / sun for sun, _planet in GEARS.stages)
SWASH = Swash(r=0.034, y=0.253, half=0.010, ball=0.042, star=(0.0265, 0.014))
SERVO, SERVOS = Servo(up=0.040, wide=0.020, deep=0.038), Star(back=0.0145, foot=0.165, horn=0.0555, bearings=(0.0, 120.0, 240.0))
#: The tail's belt, a size the class's own is sold in (HTD, 3 mm), its slack strand held taut by a sprung roller, and the pulley on the mast, as round as its
#: teeth make it; how many turns the tail rotor makes one of the head's.
BELT = Belt(pitch=0.003, teeth=687, wide=0.009, pulleys=(66, 11), taut=150.0)
PULLEY, TAIL_BELT = Round(r=BELT.pitch * BELT.pulleys[0] / math.tau, foot=0.1450, top=0.1558), BELT.pulleys[0] / BELT.pulleys[1]
#: The boom, its two clamps' z from and to, half their height; its end stands where the belt's length has the tail.
BOOM = Boom(root=-0.060, end=-0.9370, r=0.020, wall=0.001, y=0.151, slope=0.0262)
CLAMPS, CLAMP_HALF, ROLLERS = ((-0.076, -0.061), (-0.105, -0.090)), 0.029, Rollers(out=0.0215, back=0.051, r=0.0055)
#: The tail rotor's hub; the fin's outline (z, y) on its housing's other side, its inside's x and its thickness.
TAIL = Point(x=-0.056, y=0.1748, z=-0.9696)
FIN = ((-0.9604, 0.200), (-0.9804, 0.240), (-1.0094, 0.250), (-1.0274, 0.250), (-1.0004, 0.196), (-0.9984, 0.130), (-1.0274, 0.034), (-1.0504, 0.012),
       (-1.0274, 0.010), (-0.9994, 0.034), (-0.9804, 0.092), (-0.9604, 0.150))
FIN_X, FIN_THICK = 0.0084, 0.005
SIDE = Side(
    inside=0.033, outside=0.043,
    outline=((0.138, 0.022), (0.138, 0.074), (0.0525, 0.074), (0.0525, 0.127), (0.050, 0.154), (0.050, 0.194), (0.034, 0.214), (0.025, 0.2215),
             (-0.040, 0.2215), (-0.055, 0.192), (-0.1065, 0.182), (-0.1065, 0.116), (-0.086, 0.096), (-0.088, 0.078),
             (-0.1065, 0.038), (-0.1065, 0.022), (-0.060, 0.022), (-0.052, 0.042), (-0.046, 0.0515), (0.046, 0.0515), (0.053, 0.042), (0.080, 0.022)),
    window=((-0.0325, 0.1545), (-0.0365, 0.1585), (-0.0365, 0.2135), (-0.0036, 0.2135), (-0.0036, 0.1595), (-0.0086, 0.1545)))
GROOVE = Groove(aft=-0.055, ahead=-0.030, foot=0.166, floor=0.0350)
#: ... thicker round its window's lower corner ahead, that all of the head's moment goes round.
PAD = Pad(outline=((-0.020, 0.1545), (-0.0086, 0.1545), (-0.0036, 0.1595), (-0.0036, 0.182), (0.006, 0.182), (0.012, 0.172), (0.012, 0.146), (0.004, 0.138),
                   (-0.014, 0.138), (-0.020, 0.145)), thick=0.003)
#: The sides' screws (z, y) by what each holds between them.
SCREWS = {'gear': ((-0.026, 0.116), (0.026, 0.116), (-0.026, 0.135), (0.026, 0.135)), 'upper': ((0.018, 0.2135), (0.004, 0.2165), (-0.022, 0.2178)),
          'boom': ((-0.0685, 0.174), (-0.0975, 0.174), (-0.0685, 0.128), (-0.0975, 0.128)),
          'rail': ((0.044, 0.065), (0.070, 0.065), (0.128, 0.065)),
          'skid': ((-0.083, 0.030), (-0.083, 0.043), (0.110, 0.030), (0.110, 0.043)),
          'servo': ((0.0375, 0.1607), (0.022, 0.1607))}
#: Two packs in series side by side, fifteen cells, the one of eight to the right, on a deck over the sides' rails, that stands on two walls screwed to those; the
#: electronics hang under it, between the walls. The packs' bays are open behind, for a longer pack.
PACK, TRAY = Pack(half=0.024, up=(0.059, 0.052), long=0.155, aft=0.0575), Tray(foot=0.109, thick=0.0030, aft=0.056)
SKIDS = Skids(out=0.093, r=0.006, aft=-0.155, ahead=0.145, nose=(0.020, 0.176))
BOWS = Bows(at=(0.110, -0.083), top=(0.0435, 0.037))
#: The ball in the nose, the crafts' own, its mount up by as much as the craft leans ahead in level flight at 11 m/s (40 km/h): there the cameras look level
#: in the middle of their turns; what the canopy leaves round it.
BALL, ROUND_BALL = Ball(r=0.036, y=0.0700, z=0.2260, up=0.2094), 0.0012
#: The canopy, nose to back: flat from one of these to the next, an insect's: a head as broad as the two packs, its sides flat all the way to its face so that no post stands in what is seen from it, the back. The shell, and
#: as thick as that is at its edges and in the bubble's frame, where it is taken hold of and borne.
CANOPY = tuple(Section(*row) for row in (
    (0.2620, 0.0295, 0.1455, 0.0605, 0.0220, 0.0340), (0.2085, 0.0300, 0.1765, 0.0615, 0.0120, 0.0260),
    (0.1050, 0.0320, 0.2030, 0.0635, 0.0200, 0.0260), (0.0435, 0.0540, 0.2240, 0.0660, 0.0340, 0.0300), (-0.0500, 0.0770, 0.2285, 0.0620, 0.0330, 0.0300),
    (-0.1060, 0.0910, 0.2150, 0.0530, 0.0300, 0.0300), (-0.1930, 0.1301, 0.1789, 0.0244, 0.0143, 0.0143)))
SHELL, EDGE = 0.0020, 0.0030
#: Where the canopy parts, straight across, z: the bubble ahead of it is one print stood on that rim, the hood behind one stood on its tail, as tall as the
#: printer has room for either.
PART = 0.0435
#: The canopy's face, a flat print of its own ahead of the packs, square to the ball's line: the plane its outside lies in, as its z at a height, and how far that comes on ahead for each metre down.
FACE, RAKED = Point(x=0.0, y=0.1680, z=0.2170), 0.2126
#: The canopy stands neither under its belly's line (z, y) nor about the mast over the collar. As it is printed neither edge hangs over more than 45 degrees:
#: both close ahead to a point.
BELLY = ((0.215, 0.060), (0.145, 0.060), (0.110, 0.070), (0.0435, 0.098), (-0.030, 0.119), (-0.110, 0.134), (-0.190, 0.148), (-0.240, 0.1485))
COLLAR, ARCH = Collar(r=0.072, foot=0.1900, rim=0.0610, slope=0.88, blunt=0.003), Arch(point=0.2075, foot=0.0310, slope=0.95)
