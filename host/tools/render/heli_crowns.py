"""What the 700 class helicopter's three swashplate servos stand in: two crowns about the mast.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    body(ears)               # a servo as it is bought, laid ahead of the mast: its case with its ribbed middle, its ears, its spline
    starred(solid, bearing)  # a part laid ahead of the mast turned to its place in the star

The lower crown is a floor between the sides with a bay for each servo, walls half way up it; the upper one is the block of the mast's upper bearing,
grown out over each. A servo is held by its four ears, two screws into each crown, so the three tie the two together about the mast. Both print as they
stand, flat side down, and ask for no support.
"""
from machine.aircraft.heli_form import form, linkage
from tools.render import ball_links, cad_shapes as hs, fasteners, heli_screws

#: What a maker says a servo weighs, kg.
SERVO_KG = 0.0732
#: A servo's ears: how far off its back they are, their thickness, how far over its case each way; their holes either side of its middle, how far over it
#: they stand, their radius; how its case is parted off its back: the ribbed middle from and to, a rib's pitch, breadth and depth; the top's step round
#: the shaft: its height, half its length, mm.
EARS, EAR, EAR_UP, HOLES, HOLE_UP, HOLE_R = 27.0, 2.5, 7.0, 5.0, 4.5, 2.1
MIDDLE, RIB, RIB_WIDE, RIB_DEEP, STEP, STEP_LONG = (8.0, 26.0), 3.0, 1.4, 1.0, 2.5, 11.0
#: A bay: its wall, its room round a case, how high its walls go, a share of the servo; the crowns' bore about the mast; the lower one's floor's foot, how
#: far about the mast that is whole; how much its bays' lower corners are cut, that stand in the sides' windows'; the upper one's top over a bay; the
#: notches in the lower one for the leads of the servos behind: in from the side, and ahead, mm.
WALL, ROOM, HALF_UP, BORE, FLOOR, ROUND, CORNER, LID = 2.5, 0.15, 0.45, 9.5, 156.5, 24.0, 4.0, 213.0
NOTCH = 6.0, 3.0
#: The mast's upper bearings, two of 15 x 28 x 7 in one seat: their radius, how far within their block's faces they lie, mm.
BEARING_R, BEARING_IN = 14.0, 1.25
AHEAD, BACK = (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)


def starred(solid, bearing):
    """A part laid ahead of the mast turned to its place in the servos' star."""
    return solid.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), bearing)


def _stands():
    """(a servo's half breadth, its foot, its top, its back, its face) as it stands ahead of the mast, mm."""
    (up, wide, deep), (back, foot, _horn) = hs.mm(form.SERVO), hs.mm(form.SERVOS[:3])
    return 0.5 * wide, foot, foot + up, back, back + deep


def _holes():
    """[(across, up)] of a servo's four ears' holes."""
    _half, foot, top, _back, _face = _stands()
    return [(side * HOLES, y) for side in (-1.0, 1.0) for y in (foot - HOLE_UP, top + HOLE_UP)]


def body(ribbed):
    """A servo: its aluminium middle where `ribbed`, else its case's two ends, its ears and its spline."""
    half, foot, top, back, face = _stands()
    near, far = (back + v for v in MIDDLE)
    if ribbed:
        out = hs.block((-half, half), (foot, top), (near, far))
        for k in range(int((far - near - RIB_WIDE) / RIB)):
            at = near + RIB_WIDE + RIB * k
            ring = hs.block((-half - hs.THROUGH, half + hs.THROUGH), (foot - hs.THROUGH, top + hs.THROUGH), (at, at + RIB - RIB_WIDE))
            out = out.cut(ring.cut(hs.block((-half + RIB_DEEP, half - RIB_DEEP), (foot + RIB_DEEP, top - RIB_DEEP), (0.0, hs.ALL))))
        return out
    ear, shaft = back + EARS, foot + linkage.SHAFT_UP * (top - foot)
    out = hs.block((-half, half), (foot, top), (back, near)).edges('|Z').fillet(1.0).union(hs.block((-half, half), (foot, top), (far, face - STEP)).edges('|Z').fillet(1.0))
    ears = hs.block((-half + 0.5, half - 0.5), (foot - EAR_UP, top + EAR_UP), (ear, ear + EAR)).edges('|Z').fillet(1.5)
    out = out.union(ears).union(hs.block((-half + 1.0, half - 1.0), (shaft - STEP_LONG, top - 1.0), (face - STEP, face)).edges('|Z').fillet(3.0))
    for x, y in _holes():
        out = out.cut(hs.bar((x, y, ear - hs.THROUGH), (x, y, ear + EAR + hs.THROUGH), HOLE_R))
    return out.union(hs.bar((0.0, shaft, face), (0.0, shaft, hs.mm(form.SERVOS.horn)), ball_links.SPLINE_R))


def _bay(bearing, ups, r1, half, r0=0.0, *, cut=0.0):
    """A bay's block ahead of the mast, turned to its `bearing`; its two lower edges out along it `cut` aslant."""
    out = hs.block((-half, half), ups, (r0, r1))
    return starred(out.edges('|Z').edges('<Y').chamfer(cut) if cut > 0.0 else out, bearing)


def _seats(out, y):
    """`out` bored for the ears' screws' inserts at the height `y`."""
    _half, _foot, _top, back, _face = _stands()
    for bearing in form.SERVOS.bearings:
        for x in (-HOLES, HOLES):
            out = out.cut(starred(fasteners.seat((x, y, back + EARS), BACK, 3), bearing))
    return out


def _lower():
    """The lower crown: its floor from side to side ahead, round the mast and out under each servo, two walls up beside that."""
    half, foot, top, back, _face = _stands()
    side, rim = hs.mm(form.SIDE.inside), back + EARS
    out = hs.block((-side, side), (FLOOR, foot), (back, rim)).union(hs.disc(ROUND, FLOOR, foot))
    for bearing in form.SERVOS.bearings:
        out = out.union(_bay(bearing, (FLOOR, foot), rim, half + ROOM + WALL, cut=CORNER)).union(
            _bay(bearing, (FLOOR, foot + HALF_UP * (top - foot)), rim, half + ROOM + WALL, back, cut=CORNER))
    for bearing in form.SERVOS.bearings:
        out = out.cut(_bay(bearing, (foot, hs.ALL), hs.ALL, half + ROOM, back - ROOM))
    for way in (1.0, -1.0):                                 # the servos' leads behind go down there, between it, its side and the pulley
        out = out.cut(hs.block((way * (side - NOTCH[0]), way * hs.ALL), (0.0, hs.ALL), (back - hs.THROUGH, back + NOTCH[1])))
    return heli_screws.seated(_seats(out.cut(hs.disc(BORE, 0.0, hs.ALL)), foot - HOLE_UP), side, ('servo',))


def _upper():
    """The upper crown: the mast's bearing's block between the sides, grown out over each servo."""
    half, _foot, top, back, _face = _stands()
    across, along, low, high = hs.mm(form.BEARING)
    out = hs.block((-across, across), (low, high), (-along, along))
    for bearing in form.SERVOS.bearings:
        out = out.union(_bay(bearing, (low, LID), back + EARS, half + ROOM + WALL))
    out = out.cut(hs.disc(BEARING_R, low + BEARING_IN, hs.ALL)).cut(hs.disc(BEARING_R - BEARING_IN, 0.0, hs.ALL))
    return heli_screws.seated(_seats(out, top + HOLE_UP), across, ('upper',))


def _screws():
    """The twelve screws through the servos' ears, and their inserts."""
    _half, _foot, _top, back, _face = _stands()
    rim, out = back + EARS, []
    for bearing in form.SERVOS.bearings:
        for x, y in _holes():
            out += [starred(fasteners.capped((x, y, rim + EAR), BACK, 3, EAR + 6.0), bearing), starred(fasteners.insert((x, y, rim), BACK, 3), bearing)]
    return hs.joined(out)


def _bearing():
    """The mast's upper bearings."""
    foot, top = hs.mm(form.BEARING.foot) + BEARING_IN, hs.mm(form.BEARING.top) - BEARING_IN
    return hs.disc(BEARING_R, foot, top, hs.mm(form.MAST.r))


PARTS = {
    'servo crown': (_lower, hs.PRINT, 'paht_cf'), 'bearing block': (_upper, hs.PRINT, 'paht_cf'), 'bearing': (_bearing, hs.STEEL, 'steel'),
    'servo screws': (_screws, hs.STEEL, 'steel'),
    **{'%s %.0f' % (name, at): (lambda at=at, ribbed=ribbed: starred(body(ribbed), at), ink, 0.5 * SERVO_KG)
       for at in form.SERVOS.bearings for name, ribbed, ink in (('servo', False, hs.PRINT), ('servo case', True, hs.METAL))}}
