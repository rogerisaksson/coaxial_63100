"""The 700 class helicopter's canopy as CAD solids: the bubble's frame, its flat panes, the hood.

    PARTS                    # {a part's name: (what makes its solid, its ink, its material)}
    SCOOPS, scoop_way(name)  # the scoops glued on, which way up each is printed
    PANES                    # {a pane: (its stretch between two sections, which of the canopy's sides)}
    way(name)                # which way is out of a pane, that it is printed lying on

Every side of the canopy is flat between two sections, so each pane is: printed lying on a smooth plate a see-through filament is clearest. One colour a print. The
frame's windows are L shaped at their edge: a pane is laid in from outside on a ledge all round, glued there and flush. A window is square ahead, so that no
post is broader than it has to be there, and closes aft to a point: the frame is printed stood on its face's end, and asks for no support. What the frame and the hood are held by is cut in them by `heli_hoods`.
"""
import functools
import math

from machine.aircraft.heli_form import form
from tools.render import cad_shapes as hs, heli_canopy, heli_eyes, heli_hoods, heli_wings, honeycombs

#: How far in from an opening's edge the hood's wall is thick, and behind where the canopy parts, where the yokes bear, mm.
RIMMED, BORNE = 8.0, 22.0
#: A frame's bar beside a window: half of it, the other half its neighbour's; the ledge a pane lies on: how broad; the pane's thickness; the glue's line; the least a window's
#: corners behind are cut off, mm.
BAR, LEDGE, PANE, GLUE, CORNER = 2.0, 2.0, 1.8, 0.15, 5.0
#: The canopy's sides by where their first corner stands in its section (`heli_canopy.corners`).
TOP_R, TOP, TOP_L, SIDE_L, SIDE_R = 0, 1, 2, 3, 7
#: The panes in the tops and the face: a pane's stretch between two sections and which of the canopy's sides it is in.
PANES = {'roof': (2, TOP)}
#: How far either way of the middle the roof's window goes, between the two scoops, mm.
ROOF_HALF = 15.0
#: The face's two panes, its eyes, on the right and on the left: their outline on its plane [(across, up it from its top)], mm. How thick it is; the ring round the ball, laid in from outside: its
#: outside's radius, how deep.
EYES, FACE_THICK, RING_R, RING_DEEP = ((2.0, -54.0), (20.0, -58.5), (34.0, -70.5), (56.5, -84.0), (56.5, -11.0), (46.5, 0.0), (2.0, 0.0)), 3.2, 42.0, 1.4
FACED = ('eye R', 'eye L')
#: The panes in its sides, each on the right and on the left: the stretch it lies in, its outline [(z, up)] mm, square ahead, where one looks, closed aft at 45 degrees, for the frame is printed on its face's end.
WINDOWS = {'flank': (2, ((225.0, 97.0), (211.8, 159.0), (138.0, 173.0), (110.0, 145.0), (110.0, 136.0), (149.0, 97.0))),
           'mast': (3, ((102.5, 113.0), (102.5, 178.5), (96.0, 180.0), (71.0, 155.0), (71.0, 144.5)))}
#: The scoops, each a print of its own glued on: the stretch and the side it stands on, where on that its mouth and its end are, along [z], from and to across it off the side's middle [mm],
#: how high its mouth is. Two on the roof for the packs' air, two low on the flanks for the motor's.
SCOOPS = {'scoop pack R': (2, TOP, (196.0, 126.0), (-41.0, -21.0), 13.0), 'scoop pack L': (2, TOP, (196.0, 126.0), (21.0, 41.0), 13.0),
          'scoop motor R': (2, SIDE_R, (200.0, 122.0), (-51.0, -23.0), 20.0), 'scoop motor L': (2, SIDE_L, (200.0, 122.0), (23.0, 51.0), 20.0)}
#: A scoop's wall, its foot's breadth all round, how much its outer edges are cut off, how far its mouth leans back a millimetre up; how much of its length its hole through the skin is.
SCOOPED, SCOOP_FOOT, SCOOP_CUT, SCOOP_LEAN, SCOOP_HOLE = 2.0, 3.0, 5.0, 0.35, (0.12, 0.62)
#: ... how high it is at its end, mm, and so far on toward its mouth, a share of the way, to that share of its height; how high the room in it is at the least and how much of that its edges'
#: cut takes at the most; how far down in the skin it stands, mm.
SCOOP_ENDS, SCOOP_RISES, SCOOP_LEAST, SCOOP_ASLANT, SCOOP_SUNK = 0.6, (0.55, 0.8), 0.3, 0.45, 0.4
#: A height within the canopy all its sides are out from, mm.
WITHIN_UP = 120.0
PANES.update({'side %s %s' % (name, word): (row[0], side) for name, row in WINDOWS.items() for word, side in (('R', SIDE_R), ('L', SIDE_L))})
PANES.update({name: (0, TOP) for name in FACED})
#: The hood's nacelles, a side each: the stretch of its side they stand on; [(z, how far out)]; from and to up; their upper and lower edges' slant; their wall; how far
#: the mouth is raked: ahead a millimetre up; the hole in the hood behind them: from and to along and up, mm.
NACELLE, NACELLE_UP, NACELLE_SLANT, NACELLE_WALL, RAKED, BREATHES = ((-74.0, 0.4), (-34.0, 13.0), (-10.0, 16.0), (24.0, 16.0)), (137.0, 185.0), 9.0, 2.0, 0.30, ((-34.0, 6.0), (143.0, 176.0))
#: ... from how far out that hole goes; how broad a nacelle's room is at the least, mm, and how much of that its edges' slant takes at the most.
BREATHES_FROM, NACELLE_LEAST, NACELLE_ASLANT = 40.0, 0.4, 0.8
#: The plates that lie over one another along the hood, as on an insect's back: from and to along each, how far it stands off at its front edge.
PLATES, PROUD = ((-176.0, -134.0), (-134.0, -98.0), (-98.0, -76.0)), 2.2
#: ... how far off it begins, and how deep in the skin it goes, mm.
RISES, ROOTED = 0.05, 0.3
#: The mouth's ring: how much of its wall goes on back in the frame's, inside, and how far, mm.
LAPPED, LAP = 1.5, 2.0
#: The hood's gills, through its shoulders aft: each one's place along, its breadth, from and to up; how far it slants.
GILLS, GILL, GILL_UP, GILL_SLANT = (-122.0, -133.0, -144.0), 4.5, (158.0, 214.0), 0.9
#: ... from how far out it goes, mm.
GILL_FROM = 14.0


@functools.lru_cache(maxsize=None)
def inner(far):
    """All that lies `far` mm and more within the canopy's outside."""
    import cadquery as cq
    import numpy as np
    z = np.array([row.z for row in form.CANOPY])
    ring = heli_canopy.corners(z, far / hs.MM)
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.concatenate([ring, np.broadcast_to(z[:, None, None], (*ring.shape[:2], 1))], 2)))


def _under(more=0.0):
    """What is open under the belly's line, `more` mm past its edge, closed ahead by two planes as steep as the arch has them, up the skin as fast as out."""
    import cadquery as cq
    line, (point, foot, slope) = [(z, y + more) for z, y in (hs.mm(p) for p in form.BELLY)], (*hs.mm(form.ARCH[:2]), form.ARCH.slope)
    aft, point = 2.0 * hs.mm(form.CANOPY[-1].z), point + more / slope
    under = hs.slab([[(point + more, 0.0), (point + more, line[0][1]), *line, (aft, line[-1][1]), (aft, 0.0)]], -hs.ALL, hs.ALL)
    wires = [cq.Wire.makePolygon([cq.Vector(0.0, foot + wide, z), cq.Vector(foot + wide, 0.0, z), cq.Vector(-foot - wide, 0.0, z)], close=True)
             for z, wide in ((aft, slope * (point - aft)), (point, 0.0))]
    return under.intersect(cq.Workplane('XY').add(cq.Solid.makeLoft(wires, True)))


def _about(more=0.0):
    """What is open about the mast, `more` mm past its edge: round, ahead of it a drop's point."""
    (near, wide), (far, end) = (hs.mm(p) for p in heli_canopy.collar())
    foot = hs.mm(form.COLLAR.foot) - more
    line = [(-wide - more, near), (wide + more, near), (end + more, far + more), (-end - more, far + more)]
    beside = hs.block((-hs.ALL, hs.ALL), (foot, hs.ALL), (0.0, near + hs.THROUGH))
    return hs.disc(hs.mm(form.COLLAR.r) + more, foot, hs.ALL).union(hs.prism(line, 'y', foot, hs.ALL)).union(beside.intersect(_along(0.0, near)))


def _mouth(back=0.0):
    """All that is ahead of the plane `back` mm behind the face's outside."""
    lean = math.degrees(math.atan(form.RAKED))
    y, z = hs.mm(form.FACE.y), hs.mm(form.FACE.z)
    return hs.turned(hs.block((-hs.ALL, hs.ALL), (y - hs.ALL, y + hs.ALL), (z - back, z + hs.ALL)), (0.0, y, z), lean)


def _along(near, far):
    return hs.block((-hs.ALL, hs.ALL), (0.0, hs.ALL), (near, far))


def _inset(line, by):
    """The convex outline `line` [(u, v)], gone round by the left, `by` a side's own number of mm within each of its sides."""
    import numpy as np
    p = np.array(line, float)
    way = np.roll(p, -1, axis=0) - p
    normal = np.stack([-way[:, 1], way[:, 0]], 1) / np.linalg.norm(way, axis=1)[:, None]
    far = (normal * p).sum(axis=1) + np.array(by, float)
    return [tuple(np.linalg.solve(normal[[k - 1, k]], far[[k - 1, k]])) for k in range(len(p))]


def _clipped(line, over):
    """The convex outline less what lies past nought of `over` (a, b, c): a u + b v + c."""
    a, b, c = over
    out, value = [], [a * u + b * v + c for u, v in line]
    for (p, m), (q, n) in zip(zip(line, value), zip(line[1:] + line[:1], value[1:] + value[:1])):
        if m >= 0.0:
            out.append(p)
        if m * n < 0.0:
            out.append(tuple(s + (t - s) * m / (m - n) for s, t in zip(p, q)))
    return out


def _widdershins(line):
    """The outline the way round that goes to the left."""
    turned = sum(u0 * v1 - u1 * v0 for (u0, v0), (u1, v1) in zip(line, line[1:] + line[:1]))
    return line if turned > 0.0 else line[::-1]


def _faces(way):
    """`_flat` of one of the face's two panes, the right one's `way` 1."""
    import numpy as np
    size = math.hypot(1.0, form.RAKED)
    across, up, out = np.array((way, 0.0, 0.0)), np.array((0.0, 1.0, -form.RAKED)) / size, np.array((0.0, form.RAKED, 1.0)) / size
    return np.array(hs.mm(form.FACE)), across, up, out, _widdershins(list(EYES))


def _pointed(line):
    """A pane's `line` closed to a point aft, its corners ahead cut."""
    (low, high), (back, front) = ((min(p[k] for p in line), max(p[k] for p in line)) for k in (0, 1))
    middle = 0.5 * (low + high)
    for way, end in ((1.0, low), (-1.0, high)):
        line = _clipped(line, (way, 1.0, -back - way * middle))
        line = _clipped(line, (way, -1.0, front - CORNER - way * end))
    return line


@functools.lru_cache(maxsize=None)
def _flat(name):
    """(a place on a pane's outside, its ways across, ahead and out; the outline of its window's room on that, ahead closed to a point)."""
    import numpy as np
    if name in FACED:
        return _faces(1.0 if name.endswith('R') else -1.0)
    stretch, side = PANES[name]
    fore, aft = form.CANOPY[stretch - 1].z, form.CANOPY[stretch].z
    ring = hs.MM * heli_canopy.corners(np.array((aft, fore)))
    a, b, c, d = (np.array((*ring[k][j % heli_canopy.SIDES], hs.MM * z)) for k, z, j in ((0, aft, side), (0, aft, side + 1), (1, fore, side + 1), (1, fore, side)))
    across = (b - a) / np.linalg.norm(b - a)
    ahead = (d - a) - ((d - a) @ across) * across
    ahead /= np.linalg.norm(ahead)
    out = np.cross(across, ahead)
    out *= math.copysign(1.0, out[:2] @ (a[:2] - np.array((0.0, hs.MM * 0.5 * (form.CANOPY[stretch].bottom + form.CANOPY[stretch].top)))))
    if name.startswith('side'):                                                     # as it is told, seen from the side
        told = [np.array((a[0] + (d[0] - a[0]) * (z - a[2]) / (d[2] - a[2]), y, z)) for z, y in WINDOWS[name.split()[1]][1]]
        return a, across, ahead, out, _widdershins([(float((p - a) @ across), float((p - a) @ ahead)) for p in told])
    line = [(float((p - a) @ across), float((p - a) @ ahead)) for p in (a, b, c, d)]
    past, middle = hs.mm(heli_canopy.collar()[1][0]) + 2.0 * BAR, 0.5 * float(np.linalg.norm(b - a))
    line = _inset(_clipped(line, (0.0, float(ahead[2]), float(a[2]) - past)), [BAR] * 4)
    return a, across, ahead, out, _pointed(_clipped(_clipped(line, (1.0, 0.0, ROOF_HALF - middle)), (-1.0, 0.0, ROOF_HALF + middle)))


def _stood(name, line, near, far):
    """An outline on a pane's outside stood in from it, from `near` to `far` mm."""
    import cadquery as cq
    at, across, ahead, out, _room = _flat(name)
    foot = [cq.Vector(*(float(v) for v in at + u * across + w * ahead - near * out)) for u, w in line]
    return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(cq.Wire.makePolygon(foot, close=True)), cq.Vector(*(float(v) for v in (near - far) * out))))


def _pane(name):
    line = _flat(name)[-1]
    return _stood(name, _inset(line, [GLUE] * len(line)), 0.0, PANE)


def way(name):
    """Which way is out of a pane."""
    return tuple(float(v) for v in _flat(name)[3])


def _faced(near, far):
    """The face's plate's outline between two planes, `near` and `far` mm behind its outside."""
    return inner(0.0).intersect(_mouth(far)).cut(_mouth(near))


def _on_face(r, near, far):
    """A bar of radius `r` square to the face where the ball stands out of it, between `near` and `far` mm behind its outside."""
    size = math.hypot(1.0, form.RAKED)
    way, (_x, y, z) = (form.RAKED / size, 1.0 / size), heli_eyes.middle()
    out = (hs.mm(form.FACE.z) - z) * way[1] + (hs.mm(form.FACE.y) - y) * way[0]
    ends = [(0.0, y + (out - back) * way[0], z + (out - back) * way[1]) for back in (far, near)]
    return hs.bar(ends[0], ends[1], r)


def _ring():
    """The ring round the ball, a flat print of its own colour, laid in the face from outside."""
    return _on_face(RING_R - GLUE, 0.0, RING_DEEP).cut(heli_eyes.room())


def _plated():
    """The plates over the hood's back: each rises from nothing as it goes ahead and ends square, so that the hood prints with them, tail down."""
    import cadquery as cq
    import numpy as np
    out = None
    for near, far in PLATES:
        z = np.array((near, far)) / hs.MM
        ring = np.concatenate([heli_canopy.corners(z[k:k + 1], -off / hs.MM) for k, off in ((0, RISES), (1, PROUD))])
        one = cq.Workplane('XY').add(honeycombs.cq_loft(np.concatenate([ring, np.broadcast_to(z[:, None, None], (*ring.shape[:2], 1))], 2))).cut(inner(ROOTED))
        out = one if out is None else out.union(one)
    return out


def _on(side, stretch):
    """(a place in the middle of a side's after edge, its ways across, ahead and out) between two sections."""
    import numpy as np
    ring = hs.MM * heli_canopy.corners(np.array((form.CANOPY[stretch].z, form.CANOPY[stretch - 1].z)))
    a, b, c, d = (np.array((*ring[k][n % heli_canopy.SIDES], hs.MM * form.CANOPY[stretch - k].z)) for k, n in ((0, side), (0, side + 1), (1, side + 1), (1, side)))
    across, ahead = (b - a) / np.linalg.norm(b - a), 0.5 * (c + d - a - b)
    ahead /= np.linalg.norm(ahead)
    out = np.cross(across, ahead)
    return 0.5 * (a + b), across, ahead, out * math.copysign(1.0, out[:2] @ (0.5 * (a + b)[:2] - np.array((0.0, WITHIN_UP))))


def _scooped(name, within, foot=0.0):
    """A scoop's body `within` mm in from its outside: from nothing at its end up to its mouth, its outer edges cut off; or its foot alone, `foot` mm broader all round."""
    import cadquery as cq
    stretch, side, (mouth, end), (left, right), high = SCOOPS[name]
    at, across, ahead, out = _on(side, stretch)
    rings = []
    for z, up in ((end, SCOOP_ENDS), (end + SCOOP_RISES[0] * (mouth - end), SCOOP_RISES[1] * high), (mouth, high), (mouth + high, high)):
        base = at + (z - at[2]) / ahead[2] * ahead
        top = max(up - within, SCOOP_LEAST)
        cut = min(SCOOP_CUT, SCOOP_ASLANT * top)
        rows = [(left + within, -SCOOP_SUNK), (right - within, -SCOOP_SUNK), (right - within, top - cut), (right - within - cut, top), (left + within + cut, top), (left + within, top - cut)]
        rings.append([base + u * across + v * out for u, v in rows])
    if foot:
        line = [(left - foot, end - foot), (right + foot, end - foot), (right + foot, mouth), (left - foot, mouth)]
        wire = cq.Wire.makePolygon([cq.Vector(*(at + (z - at[2]) / ahead[2] * ahead + u * across)) for u, z in line], close=True)
        return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(*(SCOOPED * out))))
    import numpy as np
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.array(rings) / hs.MM))


def _scoop(name):
    """A scoop, printed on its mouth: open ahead and under, a foot round it that is glued on the skin."""
    stretch, side, (mouth, _end), _wide, _high = SCOOPS[name]
    at, _across, ahead, out = _on(side, stretch)
    solid = _scooped(name, 0.0).union(_scooped(name, 0.0, SCOOP_FOOT)).cut(_scooped(name, SCOOPED))
    import cadquery as cq
    base = at + (mouth - at[2]) / ahead[2] * ahead
    solid = solid.cut(cq.Workplane(hs.plane(base, ahead + SCOOP_LEAN * out, out - SCOOP_LEAN * ahead)).rect(hs.ALL, hs.ALL).extrude(hs.ALL))
    return solid.cut(cq.Workplane(hs.plane(base, -out, ahead)).rect(hs.ALL, hs.ALL).extrude(hs.ALL))


def scoop_way(name):
    """Which way is up as a scoop is printed: its mouth on the bed."""
    _at, _across, ahead, out = _on(*SCOOPS[name][1::-1])
    way = -(ahead + SCOOP_LEAN * out)
    return tuple(float(v) for v in way)


def _breathed(name):
    """The hole through the skin under a scoop."""
    import cadquery as cq
    stretch, side, (mouth, end), (left, right), _high = SCOOPS[name]
    at, across, ahead, out = _on(side, stretch)
    (near, far), room, half = SCOOP_HOLE, SCOOPED + 1.0, 0.5 * (right - left) - SCOOPED - 1.0
    ends = [mouth + share * (end - mouth) for share in (near, far)]
    middle = 0.5 * (left + right)
    line = [(middle, ends[0]), (middle + half, ends[0] - half), (middle + half, ends[1]), (middle - half, ends[1]), (middle - half, ends[0] - half)]
    wire = cq.Wire.makePolygon([cq.Vector(*(at + (z - at[2]) / ahead[2] * ahead + u * across + room * out)) for u, z in line], close=True)
    return cq.Workplane('XY').add(cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(*(-(room + 3.0 * hs.mm(form.EDGE)) * out))))


def _glazed(solid, names):
    """`solid` with the windows of the panes `names` cut in it, each a ledge round it."""
    for name in names:
        line = _flat(name)[-1]
        solid = solid.cut(_stood(name, line, -hs.THROUGH, PANE)).cut(_stood(name, _inset(line, [LEDGE] * len(line)), 0.0, 3.0 * hs.mm(form.EDGE)))
    return solid


def _head(near, far):
    """The bubble's wall between two places along, open where it is."""
    out = inner(0.0).intersect(_along(near, far)).cut(inner(hs.mm(form.EDGE)))
    for tool in (_under(), _about(), _mouth(), heli_eyes.room()):
        out = out.cut(tool)
    return out


def _bubble():
    """The bubble's frame, but its face: that is glued on its end, a rim on it that goes in."""
    out = _head(hs.mm(form.PART), hs.ALL).cut(_mouth(FACE_THICK)).cut(inner(LAPPED).intersect(_mouth(FACE_THICK + LAP + GLUE)))
    for name in SCOOPS:
        out = out.cut(_breathed(name))
    return heli_hoods.snapped(_glazed(out, [name for name in PANES if name not in FACED]))


def _face():
    """The bubble's face: a flat plate, printed lying on its outside, a rim behind that goes in the frame."""
    rim = inner(LAPPED + GLUE).cut(inner(hs.mm(form.EDGE))).intersect(_mouth(FACE_THICK + LAP)).cut(_mouth(FACE_THICK - 0.1))
    out = _faced(0.0, FACE_THICK).union(rim).cut(heli_eyes.room()).cut(_on_face(RING_R, -hs.THROUGH, RING_DEEP + GLUE))
    return _glazed(out, FACED)


def _nacelled(side, within):
    """The body of a nacelle on the hood's side, `within` mm in from its outside: broader no faster than it goes ahead, its mouth raked."""
    import cadquery as cq
    import numpy as np
    (low, high), slant = NACELLE_UP, NACELLE_SLANT
    rings = []
    for z, far in NACELLE:
        foot = hs.MM * float(np.interp(z / hs.MM, [row.z for row in form.CANOPY[::-1]], [row.half for row in form.CANOPY[::-1]])) - hs.mm(form.SHELL) + 0.1
        out = foot + max(hs.mm(form.SHELL) + far - within, NACELLE_LEAST)                     # the room in it runs out where it is no thicker than its walls
        cut = min(slant, NACELLE_ASLANT * (out - foot))
        rings.append([(side * foot, low + within, z), (side * (out - cut), low + within, z), (side * out, low + within + cut, z), (side * out, high - within - cut, z),
                      (side * (out - cut), high - within, z), (side * foot, high - within, z)])
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.array(rings) / hs.MM))


def _nacelle(side):
    """A nacelle: a scoop open ahead, that leads the air of its way through the hood's side onto the servos and the motor under them."""
    (low, high), front = NACELLE_UP, NACELLE[-1][0]
    solid = _nacelled(side, 0.0).cut(_nacelled(side, NACELLE_WALL))
    rake = [(front, low), (front - RAKED * (high - low), high), (front + hs.ALL, high), (front + hs.ALL, low)]
    solid = solid.cut(hs.prism([(z, y + (0.0 if y == low else hs.THROUGH)) for z, y in rake], 'x', -hs.ALL, hs.ALL))
    return solid


def _gills(side):
    """The gills in the hood's shoulder aft on one side, slanted so that they print."""
    low, high = GILL_UP
    ahead = GILL_SLANT * (high - low)
    return hs.joined(hs.prism([(z, low), (z + GILL, low), (z + GILL + ahead, high), (z + ahead, high)], 'x', side * GILL_FROM, side * hs.ALL) for z in GILLS)


def _hood():
    """The hood: thin in its fields, thick at every edge, open over its sides from the mast to where the canopy parts, so that it draws off aft."""
    part, tail, shell, edge = (hs.mm(v) for v in (form.PART, form.CANOPY[-1].z, form.SHELL, form.EDGE))
    field = inner(shell).intersect(_along(tail + RIMMED, part - BORNE)).cut(_under(RIMMED)).cut(_about(RIMMED))
    out = inner(0.0).intersect(_along(-hs.ALL, part)).cut(inner(edge).union(field)).union(_plated()).cut(_under()).cut(_about())
    for side in (1.0, -1.0):
        out = out.cut(_gills(side)).cut(hs.block((side * BREATHES_FROM, side * hs.ALL), BREATHES[1], BREATHES[0], 0.0)).union(_nacelle(side))
    return heli_hoods.fastened(heli_wings.slotted(out))


PARTS = {'mouth ring': (_ring, heli_canopy.ORANGE, 'petg'), 'bubble': (_bubble, heli_canopy.HULL, 'asa'), 'bubble face': (_face, hs.PRINT, 'paht_cf'), **{name: (lambda name=name: _scoop(name), hs.PRINT, 'paht_cf') for name in SCOOPS}, 'hood': (_hood, heli_canopy.HULL, 'asa'),
         **{name: (lambda name=name: _pane(name), heli_canopy.CLEAR, 'pei_1010') for name in PANES}}
