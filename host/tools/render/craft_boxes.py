"""A craft's electronics in CAD, mm: its flight controller, its radio's receiver, its bus converter.

    pieces = craft_boxes.laid((x, y, z))          # {name: (its ink's name, CadQuery solid)}: stood at (x, y, z), the bed's middle, ahead z
    spots = craft_boxes.PLUGS                     # where their leads leave them, off there: 'bus' the converter's two, 'servos', 'throttle' its two ends

The controller flies the craft (`terminal.fusta_craft`); the receiver hears the sticks; the converter reads the throttle's pulses off the
receiver and tells the drives' boards their speed and their rotors' phase in Modbus RTU, all in one frame. Two transceivers on it, one a pair of
drives, a plug each.
"""
#: Where the leads leave, off the bed's middle.
PLUGS = {'bus': ((-19.5, 8.0, -38.3), (-8.5, 8.0, -38.3)), 'servos': (-15.0, 6.5, 11.6), 'throttle': ((14.0, 6.0, 4.4), (-14.0, 11.5, 1.0)), 'aerials': ((20.0, 6.0, -40.3), (10.0, 6.0, -40.3))}


def box(at, size, soft=1.2):
    """A box of `size` (across, up, along) whose foot's middle is `at`, its upright edges rounded, its top's chamfered. known(shape: by how much)."""
    import cadquery as cq
    solid = cq.Workplane('XY').box(*size).edges('|Y').fillet(soft).edges('>Y').chamfer(min(0.4 * soft, 0.3 * size[1]))
    return solid.translate((at[0], at[1] + 0.5 * size[1], at[2]))


def laid(at):
    """{name: (ink, solid)}: the flight controller and its plugs, the receiver, the converter's board, its processor, its two transceivers, its plugs.
    known(shape: the boxes' measures as bought and their places on the bed)."""
    out = {'controller': ('case', box((0.0, 0.0, 36.0), (38.0, 13.0, 40.0), 3.0)), 'controller plugs': ('plug', box((0.0, 3.0, 13.9), (30.0, 7.5, 4.0), 0.6)),
           'receiver': ('case', box((14.0, 0.0, -18.0), (24.0, 12.0, 44.0), 2.5)), 'receiver label': ('label', box((14.0, 12.0, -18.0), (17.0, 0.4, 30.0), 1.0)),
           'converter': ('mask', box((-14.0, 3.0, -18.0), (24.0, 1.6, 40.0), 1.5))}
    out['converter chips'] = ('chip', box((-14.0, 4.6, -12.0), (8.0, 1.4, 8.0), 0.4).union(box((-8.5, 4.6, -27.0), (4.0, 1.5, 5.0), 0.3)).union(
        box((-19.5, 4.6, -27.0), (4.0, 1.5, 5.0), 0.3)))
    out['converter plugs'] = ('plug', box((-14.0, 4.6, 0.0), (9.0, 6.0, 5.0), 0.5).union(box((-8.5, 4.6, -35.5), (8.0, 6.0, 5.0), 0.5)).union(
        box((-19.5, 4.6, -35.5), (8.0, 6.0, 5.0), 0.5)))
    return {name: (ink, solid.translate(at)) for name, (ink, solid) in out.items()}
