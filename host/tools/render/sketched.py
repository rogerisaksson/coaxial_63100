"""The planes a craft's CAD parts are sketched on, mm: x right, y up, z ahead; a round rod.

    solid = sketched.on(12.0).circle(4.0).extrude(3.0)        # a disc lying at the height 12, stood up from there
    solid = sketched.facing(-5.0).rect(8.0, 2.0).extrude(9.0) # a bar from 5 behind the middle, on ahead
    solid = sketched.rod((0, 0, 0), (0, 10, 20), 1.5)         # a rod from one point to another

Primitives alone: what a part is made of is drawn on one of these and stood, turned or cut.
"""


def on(y=0.0):
    """A sketch facing up at the height `y`: x to the right, then z back."""
    import cadquery as cq
    return cq.Workplane(cq.Plane(origin=(0.0, y, 0.0), xDir=(1.0, 0.0, 0.0), normal=(0.0, 1.0, 0.0)))


def across(x=0.0):
    """A sketch facing right at `x`: y, then z."""
    import cadquery as cq
    return cq.Workplane('YZ', origin=(x, 0.0, 0.0))


def facing(z=0.0, y=0.0):
    """A sketch facing ahead at `z`: x, then y from `y` up."""
    import cadquery as cq
    return cq.Workplane('XY', origin=(0.0, y, z))


def rod(a, b, r):
    """A round rod from `a` to `b`."""
    import cadquery as cq
    a, b = cq.Vector(*a), cq.Vector(*b)
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, (b - a).Length, a, b - a))
