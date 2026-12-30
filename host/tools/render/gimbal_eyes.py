"""A craft's two eyes in CAD, mm: a ball on a three axis gimbal, a camera either side of its middle.

    pieces = gimbal_eyes.laid(y, z)       # {name: (its group, its ink's name, CadQuery solid)}, the ball's middle there, looking ahead, z

Two cameras BASE apart tell how far off a thing is by how much nearer the middle the one has it than the other. They look out of a ball that
stands in the hull's round mouth and turns in it every way alike, so nothing of the hull has to give way for it. Out in: a motor in the
hull rolls a post, that carries a motor that pans a yoke, that carries one that tilts the ball: each stage a joint of its own
(`coaxial.graphics.eyes_moved`), the ball's middle on all three of their lines. Over the cameras lies a visor of smoked plastic, the ball's own
round, and in the dark behind it a lit ring round each: at dusk they are what one sees of the craft first. What the roll's motor stands on is
the craft's own, cut to its hull: its front face FOOT behind the ball's middle.
"""
import functools
import math

from tools.render.sketched import across, facing, on, rod

#: The ball's radius. How far apart the cameras are, middle to middle: as far as the ball has room; a camera's barrel's radius and where its glass ends, ahead of the
#: ball's middle.
R, BASE, BARREL, LENS_Z = 36.0, 42.0, 6.4, 20.4
#: The ball's shell's wall and where it is open behind; the visor's window, its right half's corners from its brow's middle round to its foot's: the brow falls in to
#: the middle, as low as the cameras' pictures leave it; its wall; the plate the cameras stand in, from where to where, and how far down and up it goes: no
#: farther down than lets it by over the pan's motor as the sight goes down; the lit rings: their inside and outside.
FACED = (-10.5, 16.0)
SHELL, OPEN, WINDOW, VISOR, FACE, RING = 2.0, -8.5, ((5.0, 5.5), (27.0, 11.5), (31.0, 7.5), (31.0, -3.5), (25.0, -9.0), (6.0, -9.0)), 1.2, (11.5, 13.5), (7.6, 9.4)
#: The cone the ball's room closes in ahead: where its point is, ahead of the ball's middle, and how far its sides lean, deg.
ROOF = (44.4, 44.0)
#: How far the motors may go and nothing of the eyes meets, deg either way of the roll, of the pan and of the sight's tilt: what a craft's seat may ask (`machine.aircraft.gimbal`).
ENDS = ((-40.0, 40.0), (-40.0, 40.0), (-35.0, 50.0))
#: The motors' radii: the roll's, the pan's and the tilt's; what the roll's stands on behind the ball's middle, its own front.
MOTORS, FOOT, FRONT = (13.0, 9.0, 9.0), -55.0, -47.0


def _window(more, low, high):
    """The visor's window as a prism ahead, `more` mm within its edge."""
    flat = facing(low).polyline([*WINDOW, *((-x, y) for x, y in reversed(WINDOW))]).close()
    return (flat.offset2D(-more) if more else flat).extrude(high - low)


def _ball():
    """{piece: (group, ink, solid)} of what tilts: the shell, its face, the cameras, their glass, the lit rings, the visor. known(shape: the
    barrels' rims)."""
    import cadquery as cq
    r, wide, spots = R, 200.0, [(s * 0.5 * BASE, 0.0) for s in (1.0, -1.0)]
    round_ = lambda q: cq.Workplane('XY').sphere(q)                                                  # noqa: E731
    a, apex = math.radians(ROOF[1]), ROOF[0]                                                  # inside it closes ahead as a cone, so that it is printed with no support
    room = round_(r - SHELL).intersect(cq.Workplane(obj=cq.Solid.makeCone((apex + 2.0 * r) * math.tan(a), 0.0, apex + 2.0 * r, cq.Vector(0.0, 0.0, -2.0 * r), cq.Vector(0.0, 0.0, 1.0))))
    shell = round_(r).cut(room).cut(facing(OPEN - wide).rect(wide, wide).extrude(wide)).cut(_window(0.0, FACE[0], wide))
    face = room.intersect(facing(FACE[0], 0.5 * sum(FACED)).rect(wide, FACED[1] - FACED[0]).extrude(FACE[1] - FACE[0])).cut(facing(0.0).pushPoints(spots).circle(BARREL).extrude(wide))
    barrel = facing(3.0).pushPoints(spots).circle(BARREL).extrude(LENS_Z - 3.0).edges('>Z').chamfer(0.8).cut(facing(LENS_Z - 2.0).pushPoints(spots).circle(BARREL - 1.6).extrude(5.0))
    glass = facing(LENS_Z - 2.0).pushPoints(spots).circle(BARREL - 1.6).extrude(1.6).edges('>Z').fillet(0.9)
    rings = facing(FACE[1]).pushPoints(spots).circle(RING[1]).extrude(1.0).cut(facing(0.0).pushPoints(spots).circle(RING[0]).extrude(wide))
    motor = across(0.5).circle(MOTORS[2]).extrude(9.5).edges().chamfer(0.6)
    web = facing(-1.0).center(8.5, 0.0).rect(3.0, 12.0).extrude(FACE[0] + 1.0)
    visor = round_(r - 0.2).cut(round_(r - 0.2 - VISOR)).intersect(_window(0.25, FACE[0], wide))
    return {'ball': ('outside', 'case', shell), 'eye face': ('outside', 'black', face), 'eye barrels': ('outside', 'steel', barrel), 'eye lenses': ('outside', 'lens', glass),
            'eye lit': ('outside', 'lit', rings), 'eye tilt': ('inside', 'steel', motor.union(web)), 'visor': ('glass', 'smoke', visor)}


def _behind():
    """{piece: (group, ink, solid)} of what the ball hangs in: the roll's motor, the post it turns with the pan's motor, the yoke that turns with the tilt's.
    known(shape: the post's bend)."""
    roll, pan, tilt = MOTORS
    base = facing(FOOT).circle(roll).extrude(FRONT - FOOT - 0.5).edges('>Z').chamfer(0.6)
    post = facing(FRONT).circle(roll).extrude(3.0).edges().chamfer(0.6).union(rod((0.0, 0.0, FRONT + 2.0), (0.0, -24.0, -16.0), 3.0)).union(
        rod((0.0, -24.0, -16.0), (0.0, -24.0, 0.0), 3.0)).union(on(-29.0).circle(pan).extrude(9.0).edges().chamfer(0.6))
    yoke = on(-19.6).circle(pan).extrude(3.2).edges().chamfer(0.6).union(on(-16.5).center(-5.5, 6.0).rect(5.0, 5.0).extrude(16.5)).union(
        across(-10.0).circle(tilt).extrude(10.0).edges().chamfer(0.6))
    return {'eye base': ('inside', 'steel', base), 'eye post': ('inside', 'steel', post), 'eye yoke': ('inside', 'steel', yoke)}


@functools.cache
def laid(y, z):
    """{name: (its group, its ink's name, its solid)} of the eyes, the ball's middle at the height `y`, `z` ahead, looking straight ahead."""
    return {name: (group, ink, solid.translate((0.0, y, z))) for name, (group, ink, solid) in {**_ball(), **_behind()}.items()}
