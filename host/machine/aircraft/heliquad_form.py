"""The heliquad's form, mm: four rotors on four arms, their four drives in one hull.

The frame's own axes, x right, y up, z ahead, its middle between its rotors. The plant flies and stands on these
(`heliquad.airframe`, `heliquad_blocks`), the solids are built to them (`tools.render.heliquad_hull`, `heliquad_parts`,
`heliquad_head`, `heliquad_solid`) and the page draws those; outside the package, so the compiler reads the form without importing
the craft. Two motors lie along the hull at each pair of arms, one ahead of it and one behind, their shafts to one another: a pulley
each, and from it a belt out through its own arm, a quarter turned on its way. An arm is a tube as it is sold, half a metre, uncut.
"""
import math

from machine import libm

#: A rotor's hub from the middle, to the right - as far out as an arm of half a metre and a belt of a length that is sold (BELT) have it - and ahead, but for what its own
#: motor's pulley is off its pair's middle (`hub_z`). The front pair's discs and the rear's lean to one another (CANT_DEG), so they meet along one line across the middle and
#: nowhere else.
HUB_X, HUB_Z = 564.37, 257.0
#: The blades as bought (`propellers.toml`): their tips' radius, their chord, how thick; where their bolt stands and their root ends; how many.
TIP, CHORD, DEEP, BOLT, ROOT, BLADES = 427.0, 43.0, 6.5, 42.0, 34.5, 2
#: How far back in its chord the line lies that a blade is pitched about, a share, and where its bolt's hole is as it is bought; and the two weights on its grip, over that line and under it: each
#: one's, g, and how far off the line it is. A blade pitched up is flung flat again: a rotor's two, bare, would ask 1.6 N m of a servo that stands at 1.5. On weights of 6 g, pitched about its
#: own bolt, that held it less than its lift turned it: let go by its rod it went to its stop in 20 ms, 350 N on one corner. So it lies near flat and lifts by the air that comes up through it.
AXIS, HOLED, EVENED = 0.275, 0.30, (3.0, 20.0)
#: The arms' height, the drives' axes' too; their tube's radius and wall, a carbon one of 45 (41) mm, that gives 3/5 of what 40 (37) did; how far each is turned about itself, deg: the front
#: pair's discs lean back, the rear's ahead, so the four pitches alone turn the nose - by its rotors' drag a quad turns it slowly,
#: and at no thrust not at all -, and a pitch pushes the frame the way it tilts; a disc's height over its arm, along its shaft.
BOOM_Y, BOOM_R, BOOM_WALL, CANT_DEG, DISC = 8.0, 22.5, 2.0, 18.0, 100.0
#: From where to where an arm's tube goes: half a metre, from right by the other motor's pulley, its belt and that's guard, to short of the rollers.
ARM = (18.0, 518.0)
#: The quickest it rolls or pitches, rad/s, and all that turns with its rotors is made for: its discs' spin then stands against it through the blades' roots
#: (`tools.render.heliquad_head`), the shafts and the booms; no figure asks for more.
TURNED = 25.0
#: The pulleys' teeth on the motor and on the rotor: two to one, to the tooth, as many as a rotor has blades, so a motor's whole turn is
#: one blade's place on to the next and its board's angle sensor, that knows one turn, knows where the blades stand from the first
#: moment it is powered. The belt, Gates GT3 1270-5MGT-09: PITCH mm a tooth, WIDE, a length that is sold, BELT teeth. On its board's most a motor
#: pulls it with 208 N, 1.9 times what Gates rates it for by the hour on so small a pulley, as a helicopter's own belts are run; it hovers on a tenth.
TEETH, PITCH, WIDE, BELT = (18, 36), 5.0, 9.0, 254
#: A motor's pulley's middle off its pair's, and its belt's and its arm's; the plate a motor is screwed on, from where to where off that - past the arm and the horn beside it, for a groove for
#: either in its face hangs over the bed as it is printed -; its
#: can's radius and length; its board's bare face's place and its radius; a pair's outermost, its board's sink's top.
PINION_Z, BULK, CAN_R, CAN_L, BOARD_Z, BOARD_R, DRIVE_Z = 7.1, (30.5, 35.5), 24.4, 64.9, 115.0, 50.0, 128.0
#: The rollers that lead a belt's strands out of the tube: how far in from the rotor's shaft and how far off the boom's line they
#: stand; their radius, a 635 bearing's.
ROLLER_AT, ROLLER_R = (37.02, 25.2), 9.5
#: The pack, three as they are sold beside one another (`crafts.toml`), PACKS of 27 mm: across, up, along, and its middle's height.
PACKS, PACK, PACK_Y = 3, (81.0, 44.0, 138.0), 6.0
#: The skids, a helicopter's own, that no foot sinks in: how far out and down their tubes lie, from where to where along, half a metre as it is sold,
#: their radius and wall; where along the two bows that hold them cross under the belly: at the ends of the box's floor.
FOOT_X, FOOT_Y, FOOT_Z, FOOT_R, FOOT_WALL, BOW_Z = 105.0, -120.0, (-250.0, 250.0), 6.0, 1.0, (-110.0, 110.0)
#: Where the two axes of its stereo camera's gimbal cross in the nose, their height and place along the hull: the middle of the round dome it looks out of too (`tools.render.gimbal_eyes`),
#: so that its glass is alike before the cameras wherever they look. Where the hull ends ahead of it: at that dome's rim.
EYES, FACE = (-2.0, 434.5), 428.6
#: The hull is laid of plane facets: a section has six a side - its back, its shoulder, its side over the belt line and under it, its chine's lower one, its
#: belly -, each facing the same way from the nose to the tail, deg up from the right, so between two sections every one of them is a plane.
FACETS = (90.0, 50.0, 14.0, -10.0, -50.0, -90.0)
#: The hull's sections, nose to tail: z, half its width at its belt line and how high that is, its back's height, its belly's, half the width of either
#: (`tools.render.heliquad_hull`). They clear the boards' boots, their sinks and the box's corners by two millimetres and more; the foremost goes round the dome's rim, 58.5 mm off its middle.
RIBS = ((436.0, 61.2, 8.0, 56.5, -60.5, 21.3, 21.3), (408.0, 68.5, 19.0, 61.0, -59.0, 43.0, 25.0), (290.0, 70.0, 32.0, 69.0, -61.5, 46.0, 23.0),
        (70.0, 70.0, 32.0, 88.0, -61.5, 24.0, 23.0), (-120.0, 70.0, 32.0, 75.0, -61.5, 39.0, 23.0), (-386.0, 70.0, 32.0, 62.0, -60.0, 53.5, 24.0),
        (-466.0, 35.0, 32.0, 49.0, 8.0, 17.0, 18.0))

#: The rotors by name, front left, front right, rear right, rear left (`polars.layout`'s order, the diagonals turning alike):
#: which side and which end each is at, and whether its motor lies ahead of its boom or behind it.
ROTORS = (('FL', -1.0, 1.0, 1.0), ('FR', 1.0, 1.0, -1.0), ('RR', 1.0, -1.0, -1.0), ('RL', -1.0, -1.0, 1.0))


def way(side, end):
    """Which way the rotor at that `side` and `end` turns about its shaft: 1 counter-clockwise seen from over it, -1 clockwise. So its drag turns the nose the way its thrust
    does, its shaft leant (CANT_DEG): the other way round the one would take from the other."""
    return -side * end


def drive_z(end, ahead, off):
    """Where along the hull a drive's part stands, `off` from its boom's middle."""
    return end * HUB_Z + ahead * off


def hub_z(end, ahead):
    """Where along the hull an arm lies, and its rotor's shaft at its height: in line with its own motor's pulley, so no belt goes aslant."""
    return end * HUB_Z + ahead * PINION_Z


def pulley(teeth):
    """The radius a belt runs at round a pulley of `teeth`, mm."""
    return teeth * PITCH / math.tau


def solved():
    """How many places its blades may have for one place of a motor within its turn: one, where a blade's pitch round the rotor is a whole number of the motor's turns. A motor's sensor tells that turn
    and no more, and the belt is laid on with both at their marks."""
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
    """The section at `z`: (half its width at its belt line, that's height, its back's, its belly's, half the width of either), straight between two of RIBS."""
    rows = sorted(RIBS)
    k = max(1, min(len(rows) - 1, sum(row[0] < z for row in rows)))
    a, b = rows[k - 1], rows[k]
    t = (z - a[0]) / (b[0] - a[0])
    return tuple(p + t * (q - p) for p, q in zip(a[1:], b[1:]))


def corners(z, within=0.0):
    """The section's corners on the right at `z`, (x, y) from its back's edge down to its belly's, `within` mm inside the skin: the third is on the belt line."""
    half, belt, top, keel, back, belly = rib(z)
    ways = [(libm.cos(math.radians(a)), libm.sin(math.radians(a))) for a in FACETS]
    through = ((back, top), (back, top), (half, belt), (half, belt), (belly, keel), (belly, keel))                     # a point on each facet
    lines = [(u, v, u * x + v * y - within) for (u, v), (x, y) in zip(ways, through)]
    return [((c * v - d * q) / (p * v - q * u), (p * d - u * c) / (p * v - q * u)) for (p, q, c), (u, v, d) in zip(lines, lines[1:])]


def half_at(z, y, within=0.0):
    """Half the hull's width at the height `y` in the section at `z`, `within` mm inside its skin; none over its back or under its belly."""
    at = corners(z, within)
    for (x0, y0), (x1, y1) in zip(at, at[1:]):
        if y1 <= y <= y0:
            return x0 + (y0 - y) / (y0 - y1) * (x1 - x0)
    return 0.0


def reach():
    """From the middle to the furthest a blade's tip goes over the floor, mm."""
    return math.hypot(HUB_X, HUB_Z + PINION_Z) + TIP
