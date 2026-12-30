"""The 700 class helicopter's canopy as it comes apart by hand: a bubble snaps on, a hood is locked.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material or what it weighs, kg)}
    snapped(solid)           # the bubble's skin cut for the two buttons it snaps on: a hole each in a dish for a finger
    fastened(solid)          # the hood's cut for its two studs, the ring that holds the boom put in its end

The bubble slides on from ahead, over the ball, onto a yoke a side: a button on a sprung tongue gives way under its rim and springs out into its hole. Both
pressed in it comes off, and the packs lie bare on their tray. The hood goes aft along the boom, a quarter of a turn on a stud a side and on one
upright behind the mast first: what one of them lost would let shake loose under the rotor two still hold. Then the servos, the swashplate, the gear and the belt's rollers are at hand. The yokes stand out from the sides where the two meet.

Nothing of either lies hard on the frame: both are drawn onto soft prints, so nothing rattles. A strip on each yoke's rim under both; a ring round the
eyes' mount in the bubble's nose (`heli_eyes`), two pads a side between that and the tray's edges; a liner on the boom the hood's end springs over.
"""
import math

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, fasteners, heli_canopy, heli_frame, heli_screws, honeycombs, quarter_turn

#: A yoke's web across: half its thickness, up to which height it goes, how much broader it is where it meets its foot and its rim; its foot on the side: its
#: thickness, from and to up and along, mm; the screws of the sides' that hold it.
WEB, WEB_TOP, FLARE, FOOT, FOOT_UP, FOOT_LONG, FOOT_SCREWS = 2.0, 189.0, 1.5, 3.5, (109.0, 141.0), (18.0, 52.0), ('gear',)
#: The post's rim under the skins: its thickness; [(up, how far aft of where the canopy parts, how far ahead)]: broader no faster than up; the web's window: its middle and its
#: half height, a diamond, mm, as broad as this share of its height.
RIM, RIM_ROWS, WINDOW = 2.5, ((123.0, 2.0, 2.0), (138.0, 16.0, 20.0), (174.0, 16.0, 20.0), (189.0, 4.0, 6.0)), (160.0, 9.0)
DIAMOND = 0.62
#: The soft strip on the rim, as thick as the rim's room to the skins, and how much it is pressed, mm.
STRIP, PRESSED = 1.2, 0.1
#: Where a stud stands: how high, how far aft of the parting, mm.
STUD = (157.0, 10.5)
#: The bubble's snap: its tongue's middle ahead of the parting, half its breadth, the slit beside it; [(up, its thickness)] from its root up; its button: how high, its
#: radius; the dish round its hole: the wall left in it and its radius; how far the button stands out of that, the hole's room, mm.
TONGUE, TONGUE_HALF, SLIT, TONGUE_ROWS = 10.5, 5.0, 1.2, ((134.0, 2.5), (146.0, 1.8), (171.0, 1.8))
BUTTON, BUTTON_R, DISH, DISH_R, PROUD, HOLE = 163.0, 4.6, 1.5, 9.0, 0.8, 0.3
#: The tail's grip: its length, how far under the boom's middle it reaches, how much tighter than the boom it is there, half the gap at its top; its liner, mm.
GRIP_LONG, GRIP_UNDER, TIGHTER, GRIP_GAP, LINER = 10.0, 6.0, 0.3, 10.0, 1.2
#: A pad: its length, how far under the tray's floor it holds on by and in over it; where the pads stand along, mm.
CLIP, PADS_AT = (12.0, 2.5, 2.4), (120.0, 192.0)
#: Where along the canopy parts, mm.
PART = hs.mm(form.PART)
#: The hood's third stud, upright behind the mast: where along; its post on the boom's clamps: its two feet, from and to out and how thick; its legs, how thick; its head
#: under the skin, half its breadth and half its length; its four screws, out and off its middle along, mm.
BACK, POST_FEET, POST_FOOT, POST_LEG, POST_HEAD, POST_SCREWS = -83.0, (14.0, 30.0), 5.0, 4.0, (15.0, 13.0), (23.0, 14.5)


def _edge(within, height, along):
    """How far out the canopy is `within` mm inside its skin at a `height` and `along` it, mm."""
    import numpy as np
    ring = hs.MM * heli_canopy.section(along / hs.MM, within / hs.MM)
    right = ring[ring[:, 0] > 0.0]
    order = np.argsort(right[:, 1])
    return float(np.interp(height, right[order, 1], right[order, 0]))


def _band(rows, side):
    """What lies under the skin over `rows` [(up, from and to along off where the canopy parts, from and to within the skin)]: bent there, as the skin is."""
    import cadquery as cq
    import numpy as np
    out = []
    for halves in ([(y, min(aft, 0.0), min(ahead, 0.0), near, far) for y, aft, ahead, near, far in rows], [(y, max(aft, 0.0), max(ahead, 0.0), near, far) for y, aft, ahead, near, far in rows]):
        if max(ahead - aft for _y, aft, ahead, _near, _far in halves) > 0.0:
            rings = [[(side * _edge(within, y, PART + off), y, PART + off) for within, off in ((near, aft), (near, ahead), (far, ahead), (far, aft))] for y, aft, ahead, near, far in halves]
            out.append(cq.Workplane('XY').add(honeycombs.cq_loft(np.array(rings) / hs.MM)))
    return out[0] if len(out) < 2 else out[0].union(out[1])


def _between(rows, steps):
    """`rows` of numbers, `steps` of them to a stretch, more where the skin bends."""
    out = [tuple(a + (b - a) * k / steps for a, b in zip(one, two)) for one, two in zip(rows, rows[1:]) for k in range(steps)]
    return [*out, tuple(rows[-1])]


def _rim(near, far, side):
    return _band([(y, -aft, ahead, near, far) for y, aft, ahead in _between(RIM_ROWS, 4)], side)


def _skin():
    """How far in from the outside a rim's outside lies, mm."""
    return hs.mm(form.EDGE) + STRIP


def _tongue_room(near, far, side):
    """The window in the rim round the tongue, its top a gable, so that it asks for no support."""
    half, (low, _thick), (high, _same) = TONGUE_HALF + SLIT, TONGUE_ROWS[0], TONGUE_ROWS[-1]
    rows = [(low + 3.0, half), (high + SLIT, half), (high + SLIT + half - 0.5, 0.5)]
    return _band([(y, TONGUE - wide, TONGUE + wide, near, far) for y, wide in _between(rows, 3)], side)


def _button(side):
    """The button on its tongue: square aft, where the bubble's hole bears on it; aslant ahead, where the rim rides over it, and below, for the print."""
    along, foot = PART + TONGUE, _edge(_skin(), BUTTON, PART + TONGUE)
    top, out = foot + STRIP + DISH + PROUD, hs.THROUGH + BUTTON_R
    solid = hs.bar((side * (foot - hs.THROUGH), BUTTON, along), (side * top, BUTTON, along), BUTTON_R)
    ahead = [(side * (foot - hs.THROUGH), along + out), (side * top, along + out), (side * top, along + BUTTON_R - top + foot), (side * foot, along + BUTTON_R), (side * (foot - hs.THROUGH), along + BUTTON_R)]
    under = [(side * (foot - hs.THROUGH), BUTTON - out), (side * top, BUTTON - out), (side * top, BUTTON - BUTTON_R + top - foot), (side * foot, BUTTON - BUTTON_R), (side * (foot - hs.THROUGH), BUTTON - BUTTON_R)]
    return solid.cut(hs.prism(ahead, 'y', 0.0, hs.ALL)).cut(hs.prism(under, 'z', 0.0, hs.ALL))


def _stud_at(side):
    """(the skin's outside at a stud, the way out), mm."""
    up, aft = STUD
    along = PART - aft
    return (side * _edge(0.0, up, along), up, along), (side, 0.0, 0.0)


UPRIGHT, ACROSS = (0.0, 1.0, 0.0), (1.0, 0.0, 0.0)


def _web(side):
    """A yoke's web: from the side's outside to the rim, leant as the canopy parts, sloped under so that it prints, a window in it."""
    import cadquery as cq
    out, low, skin = hs.mm(form.SIDE.outside), FOOT_UP[0], _skin()
    far = _edge(skin, low + 16.0, PART)
    first = low + far - out - FOOT
    ups = [first + (WEB_TOP - first) * k / 6.0 for k in range(7)]
    line = [(out, low), (out + FOOT, low), *((_edge(skin, y, PART) - 0.5 * RIM, y) for y in ups), (out, WEB_TOP)]

    def stood(points, half):
        """A flat outline [(out, up)] on the plane the canopy parts on, `half` thick either way along."""
        wire = cq.Wire.makePolygon([cq.Vector(side * x, y, PART - half) for x, y in points], close=True)
        return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(0.0, 0.0, 2.0 * half)))
    web = stood(line, WEB)
    middle, half = WINDOW
    centre = out + 0.5 * (_edge(skin, middle, PART) - out)
    web = web.cut(stood([(centre, middle + half), (centre + DIAMOND * half, middle), (centre, middle - half), (centre - DIAMOND * half, middle)], 4.0 * WEB))
    root = [(out, low), (out + FOOT + FLARE, low), (out + FOOT + FLARE, FOOT_UP[1] - FLARE), (out, FOOT_UP[1] - FLARE)]
    rims = [(_edge(skin, y, PART) - RIM - FLARE * way, y) for way, ys in ((1.0, ups), (-0.5, ups[::-1])) for y in ys]
    return web.union(stood(root, WEB + FLARE)).union(stood(rims, WEB + FLARE)).intersect(_inside(skin / hs.MM)).cut(hs.block((0.0, side * out), (0.0, hs.ALL), (-hs.ALL, hs.ALL)))


def _yoke(side):
    """A yoke, printed as it stands: its foot on the side's outside, its web, the rim with a stud's hole and its wire's rivets' behind where the canopy
    parts, the bubble's sprung tongue ahead of that."""
    out, skin = hs.mm(form.SIDE.outside), _skin()
    (low, high), (aft, ahead) = FOOT_UP, FOOT_LONG
    foot = hs.prism([(aft, low), (ahead, low), (ahead, high), (aft, high)], 'x', side * out, side * (out + FOOT), 0.0, hs.OUTER + hs.OUTER)
    solid = _rim(skin, skin + RIM, side).cut(_tongue_room(skin - hs.THROUGH, skin + RIM + hs.THROUGH, side)).union(foot).union(_web(side))
    tongue = _band([(y, TONGUE - TONGUE_HALF, TONGUE + TONGUE_HALF, skin, skin + thick) for y, thick in _between(TONGUE_ROWS, 3)], side)
    solid = solid.union(tongue).union(_button(side))
    at, way = _stud_at(side)
    solid = solid.cut(quarter_turn.hole(at, way, 0.5))
    for tool in quarter_turn.seats(at, way, UPRIGHT, skin + RIM).vals():
        solid = solid.cut(solid.newObject([tool]).intersect(hs.block((side * (out + FOOT), side * hs.ALL), (0.0, hs.ALL), (-hs.ALL, hs.ALL))))
    return heli_screws.screwed(solid, side * (out - hs.THROUGH), side * (out + FOOT + hs.THROUGH), FOOT_SCREWS)


def _strip(side):
    """The soft strip on a yoke's rim, under both skins: none over the tongue, none in a stud's way."""
    skin, (at, way) = hs.mm(form.EDGE), _stud_at(side)
    return _rim(skin, skin + STRIP, side).cut(_tongue_room(skin - hs.THROUGH, skin + STRIP + hs.THROUGH, side)).cut(quarter_turn.hole(at, way, 0.5)).cut(
        hs.bar((0.0, BUTTON, PART + TONGUE), (side * hs.ALL, BUTTON, PART + TONGUE), BUTTON_R + HOLE))


def snapped(solid):
    """The bubble's top with a dish for a finger either side, thin in its middle, and in that the hole its button springs out in."""
    along = PART + TONGUE
    face, deep = _edge(0.0, BUTTON, along), hs.mm(form.EDGE) - DISH
    r = 0.5 * (DISH_R * DISH_R + deep * deep) / deep
    for side in hs.SIDES:
        solid = solid.cut(hs.ball((side * (face + r - deep), BUTTON, along), r))
        solid = solid.cut(hs.bar((side * (face - 2.0 * hs.mm(form.EDGE)), BUTTON, along), (side * hs.ALL, BUTTON, along), BUTTON_R + HOLE))
    return solid


def fastened(solid):
    """The hood's top bored for its three studs, each with a flat under its head and a finger's room round it; the ring that holds the boom in its end."""
    for at, way, _wire in _studs():
        solid = solid.cut(quarter_turn.hole(at, way)).cut(quarter_turn.dish(at, way))
    return solid.union(_grip())


def _on_boom():
    """(the hood's end's two z's, the boom's middle's height there, mm)."""
    aft = hs.mm(form.CANOPY[-1].z)
    return (aft, aft + GRIP_LONG), heli_frame.boom_axis(aft + 0.5 * GRIP_LONG)[1]


def _grip():
    """Within the hood's end two halves of a ring on the boom's liner, that go on under its middle and there press on it."""
    ends, y = _on_boom()
    out = hs.block((-hs.ALL, hs.ALL), (y - GRIP_UNDER, hs.ALL), ends).intersect(_inside(0.5 * form.SHELL))
    axis, r = (heli_frame.boom_axis(ends[0] - hs.THROUGH), heli_frame.boom_axis(ends[1] + hs.THROUGH)), hs.mm(form.BOOM.r) + LINER
    out = out.cut(hs.bar(*axis, r - TIGHTER)).cut(hs.bar(*axis, r).intersect(hs.block((-hs.ALL, hs.ALL), (y, hs.ALL), (-hs.ALL, hs.ALL))))
    return out.cut(hs.block((-GRIP_GAP, GRIP_GAP), (y, hs.ALL), (-hs.ALL, hs.ALL)))


def _liner():
    """The soft half ring between that and the boom."""
    ends, y = _on_boom()
    (aft, ahead), r = [heli_frame.boom_axis(z) for z in ends], hs.mm(form.BOOM.r)
    ring = hs.bar(aft, ahead, r + LINER).cut(hs.bar(aft, ahead, r)).intersect(hs.block((-hs.ALL, hs.ALL), (y - GRIP_UNDER, hs.ALL), (-hs.ALL, hs.ALL)))
    return ring.cut(hs.block((-GRIP_GAP, GRIP_GAP), (y, hs.ALL), (-hs.ALL, hs.ALL)))


def _inside(within):
    """All that lies `within` m and more in from the canopy's outside."""
    from tools.render import heli_shells
    return heli_shells.inner(within * hs.MM)


def _pads():
    """The soft pads on the tray's edges, out to the bubble's sides."""
    (foot, thick), (long, under, within), edge, out = hs.mm(form.TRAY[:2]), CLIP, heli_frame.decked(), []
    shell = _inside(form.EDGE - PRESSED / hs.MM)
    for side in hs.SIDES:
        for at in PADS_AT:
            pad = hs.block((side * (edge - within), side * hs.ALL), (foot - under, foot + thick), (at, at + long)).intersect(shell)
            out.append(pad.cut(hs.block((side * (edge - hs.ALL), side * edge), (foot, foot + thick), (at - 1.0, at + long + 1.0))))
    return hs.joined(out)


def _back_at():
    """(the skin's outside at the hood's third stud, the way out of it there), mm."""
    import numpy as np
    z = np.array((BACK - 1.0, BACK + 1.0)) / hs.MM
    low, high = (hs.MM * float(ring[:, 1].max()) for ring in heli_canopy.corners(z))
    size = math.hypot(high - low, 2.0)
    return (0.0, 0.5 * (low + high), BACK), (0.0, 2.0 / size, (low - high) / size)


def back_way():
    """The way out of the skin at the hood's third stud."""
    return _back_at()[1]


def _post():
    """What the hood's third stud goes in: a gate over the boom's clamps' ears, its feet screwed down on those, its head as the skin leans, soft on top. The room in it is
    closed above by a gable, so that it prints standing."""
    (at, way), foot = _back_at(), hs.mm(form.BOOM.y + form.CLAMP_HALF)
    (near, far), half, behind = POST_FEET, POST_HEAD[0], _skin()
    z = (hs.mm(form.CLAMPS[1][0]), hs.mm(form.CLAMPS[0][1]))
    top = at[1] + hs.THROUGH
    gate = [(near, foot), (far, foot), (far, foot + POST_FOOT), (near + POST_LEG, foot + POST_FOOT + far - near - POST_LEG), (half, top), (-half, top), (-near - POST_LEG, foot + POST_FOOT + far - near - POST_LEG),
            (-far, foot + POST_FOOT), (-far, foot), (-near, foot), (-near, top - behind - RIM - near - 2.0), (0.0, top - behind - RIM - 2.0), (near, top - behind - RIM - near - 2.0)]
    solid = hs.prism(gate, 'z', *z, hs.INNER, 1.0)
    lean = math.degrees(math.atan2(-way[2], way[1]))
    over = hs.turned(hs.block((-hs.ALL, hs.ALL), (at[1] - behind, hs.ALL), (at[2] - hs.ALL, at[2] + hs.ALL)), at, lean)
    solid = solid.cut(over).cut(quarter_turn.hole(at, way, 0.5))
    for tool in quarter_turn.seats(at, way, ACROSS, behind + RIM).vals():
        solid = solid.cut(solid.newObject([tool]).intersect(hs.block((-near, near), (at[1] - 3.0 * near, hs.ALL), (-hs.ALL, hs.ALL))))
    wire = quarter_turn.HALF + quarter_turn.RIVET_HEAD + hs.AIR, quarter_turn.RIVET_HEAD + hs.AIR                 # its room is open ahead, upward as it is printed
    solid = solid.cut(hs.turned(hs.block((-wire[0], wire[0]), (at[1] - behind - RIM - 2.0 * near, at[1] - behind - RIM), (at[2] - wire[1], hs.ALL)), at, lean))
    for x, along in _post_screws():
        solid = solid.cut(hs.bar((x, 0.0, along), (x, hs.ALL, along), fasteners.PASSED[3])).cut(hs.bar((x, foot + POST_FOOT, along), (x, foot + 2.0 * POST_FOOT + 3.0, along), fasteners.CAP[3][0] + hs.AIR))
    return solid


def _post_screws():
    out, along = POST_SCREWS
    middle = 0.5 * (hs.mm(form.CLAMPS[1][0]) + hs.mm(form.CLAMPS[0][1]))
    return [(side * out, middle + way * along) for side in hs.SIDES for way in (1.0, -1.0)]


def posted(solid, along):
    """A boom's clamp, its middle at `along`, bored for the inserts the post's screws go in."""
    foot = hs.mm(form.BOOM.y + form.CLAMP_HALF)
    for x, z in _post_screws():
        solid = solid.cut(fasteners.seat((x, foot, z), (0.0, -1.0, 0.0), 3)) if abs(z - along) < POST_SCREWS[1] else solid
    return solid


def _posted():
    foot = hs.mm(form.BOOM.y + form.CLAMP_HALF)
    return hs.joined(solid for x, z in _post_screws() for solid in (fasteners.capped((x, foot + POST_FOOT, z), (0.0, -1.0, 0.0), 3, POST_FOOT + 6.0), fasteners.insert((x, foot, z), (0.0, -1.0, 0.0), 3)))


def _back_strip():
    """The soft pad between the post's head and the hood."""
    (at, way), (half, deep), skin = _back_at(), POST_HEAD, hs.mm(form.EDGE)
    lean = math.degrees(math.atan2(-way[2], way[1]))
    return hs.turned(hs.block((-half + 2.0, half - 2.0), (at[1] - skin - STRIP, at[1] - skin), (at[2] - deep, at[2] + deep)), at, lean).cut(quarter_turn.hole(at, way, 0.5))


def _studs():
    """[(where, the way out, the way its wire lies)] of the hood's three studs."""
    return [(*_stud_at(side), UPRIGHT) for side in hs.SIDES] + [(*_back_at(), ACROSS)]


PARTS = {
    'yoke R': (lambda: _yoke(1.0), hs.PRINT, 'paht_cf'), 'yoke L': (lambda: _yoke(-1.0), hs.PRINT, 'paht_cf'),
    'quarter turns': (lambda: hs.joined(quarter_turn.stud(*at) for at in _studs()), hs.METAL, 0.6 * quarter_turn.KG * 3),
    'quarter turn springs': (lambda: hs.joined(quarter_turn.catch(*at, _skin() + RIM) for at in _studs()), hs.STEEL, 0.4 * quarter_turn.KG * 3),
    'hood post': (_post, hs.PRINT, 'paht_cf'), 'hood post screws': (_posted, hs.STEEL, 'steel'),
    **{name: (make, hs.SOFT, 'tpu_68d') for name, make in (('hood strip R', lambda: _strip(1.0)), ('hood strip L', lambda: _strip(-1.0)), ('hood strip back', _back_strip), ('hood liner', _liner), ('hood pads', _pads))}}
