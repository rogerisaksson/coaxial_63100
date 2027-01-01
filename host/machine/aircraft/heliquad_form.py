"""The heliquad's form, mm: four rotors on four arms, their four drives in one hull."""
import math

from machine import libm

#: A rotor's hub from the middle, to the right. The front pair's discs and the rear's lean to one another (CANT_DEG), so they meet along one line across the middle and nowhere else.
HUB_X, HUB_Z = 564.37, 257.0
#: The blades as bought (`propellers.toml`): their tips' radius, their chord, how thick; where their bolt stands and their root ends; how many.
TIP, CHORD, DEEP, BOLT, ROOT, BLADES = 427.0, 43.0, 6.5, 42.0, 34.5, 2
#: How far back in its chord a blade is pitched about, a share, and its bolt's hole; the two weights on its grip: each one's, g, and how far off that line.
AXIS, HOLED, EVENED = 0.275, 0.30, (3.0, 20.0)
#: The arms' height, the drives' axes' too.
BOOM_Y, BOOM_R, BOOM_WALL, CANT_DEG, DISC = 8.0, 22.5, 2.0, 18.0, 100.0
#: From where to where an arm's tube goes: half a metre, from right by the other motor's pulley, its belt and that's guard, to short of the rollers.
ARM = (18.0, 518.0)
#: The quickest it rolls or pitches, rad/s, and all that turns with its rotors is made for; no figure asks for more.
TURNED = 25.0
#: The pulleys' teeth on the motor and on the rotor: two to one, as many as a rotor has blades, so one turn of a motor is one blade's place.
TEETH, PITCH, WIDE, BELT = (18, 36), 5.0, 9.0, 254
#: A motor's pulley's middle off its pair's, its belt's and its arm's; its plate from where to where; its can's radius and length, mm.
PINION_Z, BULK, CAN_R, CAN_L, BOARD_Z, BOARD_R, DRIVE_Z = 7.1, (30.5, 35.5), 24.4, 64.9, 115.0, 50.0, 128.0
#: The rollers that lead a belt's strands out of the tube: how far in from the rotor's shaft and how far off the boom's line they stand; their radius, a 635 bearing's.
ROLLER_AT, ROLLER_R = (37.02, 25.2), 9.5
#: The pack, three as they are sold beside one another (`crafts.toml`), PACKS of 27 mm: across, up, along, and its middle's height.
PACKS, PACK, PACK_Y = 3, (81.0, 44.0, 138.0), 6.0
#: The skids, a helicopter's own, that no foot sinks in; where along the two bows that hold them cross under the belly: at the ends of the box's floor.
FOOT_X, FOOT_Y, FOOT_Z, FOOT_R, FOOT_WALL, BOW_Z = 105.0, -120.0, (-250.0, 250.0), 6.0, 1.0, (-110.0, 110.0)
#: Where the two axes of its stereo camera's gimbal cross in the nose, their height and place along the hull. Where the hull ends ahead of it: at that dome's rim.
EYES, FACE = (-2.0, 434.5), 428.6
#: The hull's plane facets: a section's six a side from its back to its belly, each one's way out, deg up from the right.
FACETS = (90.0, 50.0, 14.0, -10.0, -50.0, -90.0)
#: The hull's sections, nose to tail. They clear the boards' boots, their sinks and the box's corners by two millimetres and more; the foremost goes round the dome's rim, 58.5 mm off its middle.
RIBS = ((436.0, 61.2, 8.0, 56.5, -60.5, 21.3, 21.3), (408.0, 68.5, 19.0, 61.0, -59.0, 43.0, 25.0), (290.0, 70.0, 32.0, 69.0, -61.5, 46.0, 23.0),
        (70.0, 70.0, 32.0, 88.0, -61.5, 24.0, 23.0), (-120.0, 70.0, 32.0, 75.0, -61.5, 39.0, 23.0), (-386.0, 70.0, 32.0, 62.0, -60.0, 53.5, 24.0),
        (-466.0, 35.0, 32.0, 49.0, 8.0, 17.0, 18.0))

#: The rotors by name, front left, front right, rear right, rear left (`polars.layout`'s order, the diagonals turning alike).
ROTORS = (('FL', -1.0, 1.0, 1.0), ('FR', 1.0, 1.0, -1.0), ('RR', 1.0, -1.0, -1.0), ('RL', -1.0, -1.0, 1.0))


def way(side, end):
    """Which way the rotor at that `side` and `end` turns about its shaft."""
    return -side * end


def drive_z(end, ahead, off):
    """Where along the hull a drive's part stands, `off` from its boom's middle."""
    return end * HUB_Z + ahead * off


def hub_z(end, ahead):
    """Where along the hull an arm lies, and its rotor's shaft at its height."""
    return end * HUB_Z + ahead * PINION_Z


def pulley(teeth):
    """The radius a belt runs at round a pulley of `teeth`, mm."""
    return teeth * PITCH / math.tau


def solved():
    """How many places its blades may have for one place of a motor within its turn."""
    return TEETH[1] // math.gcd(BLADES * TEETH[0], TEETH[1])


def gear():
    """A motor's turns a rotor's turn."""
    return TEETH[1] / TEETH[0]


def under_at(z, x):
    """The belly's height at `x` from the middle in the section at `z`."""
    *_over, (side, low), (belly, keel) = corners(z)
    return keel if abs(x) <= belly else keel + (abs(x) - belly) / (side - belly) * (low - keel)


def looks_from():
    """Where its two cameras are turned about, in the frame's axes, m."""
    return 0.0, 1e-3 * EYES[0], 1e-3 * EYES[1]


def rib(z):
    """The section at `z`."""
    rows = sorted(RIBS)
    k = max(1, min(len(rows) - 1, sum(row[0] < z for row in rows)))
    a, b = rows[k - 1], rows[k]
    t = (z - a[0]) / (b[0] - a[0])
    return tuple(p + t * (q - p) for p, q in zip(a[1:], b[1:]))


def corners(z, within=0.0):
    """The section's corners on the right at `z`, (x, y) from its back down, `within` mm inside the skin."""
    half, belt, top, keel, back, belly = rib(z)
    ways = [(libm.cos(math.radians(a)), libm.sin(math.radians(a))) for a in FACETS]
    through = ((back, top), (back, top), (half, belt), (half, belt), (belly, keel), (belly, keel))                     # a point on each facet
    lines = [(u, v, u * x + v * y - within) for (u, v), (x, y) in zip(ways, through)]
    return [((c * v - d * q) / (p * v - q * u), (p * d - u * c) / (p * v - q * u)) for (p, q, c), (u, v, d) in zip(lines, lines[1:])]


def half_at(z, y, within=0.0):
    """Half the hull's width at the height `y` in the section at `z`, `within` mm inside its skin."""
    at = corners(z, within)
    for (x0, y0), (x1, y1) in zip(at, at[1:]):
        if y1 <= y <= y0:
            return x0 + (y0 - y) / (y0 - y1) * (x1 - x0)
    return 0.0


def reach():
    """From the middle to the furthest a blade's tip goes over the floor, mm."""
    return math.hypot(HUB_X, HUB_Z + PINION_Z) + TIP
