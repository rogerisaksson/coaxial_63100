"""A slit clamp's ears: drawn together by short screws, an insert let in from the far side of each.

    ears = pinched.Ears(middle, turn, bore, outside, (x0, x1), screws)     # mm and rad, about an axis along x of its frame
    circles = pinched.rounds(ears)               # what the ring's outline goes round besides (`belts`), or `ridge` where it does not
    shape = pinched.slitted(ears, shape)         # the print parted once it is bored and its outline's edges are off
    shape = pinched.drilled(ears, shape)         # ... and its screws' holes in it, last
    told = pinched.drawn(torque, thrust, wide, ears)     # {'hoop', 'pull' N, 'turn' N m, 'drive', 'seat' MPa}: what holds the drive
    tris = pinched.metal(ears)                   # [(tri, colour)]: its screws, washers and inserts

A drive is held by a clamp's grip alone, and that by its screws: they pull a hoop in the ring that presses it on the drive's housing, and the friction of
that carries the drive's torque and thrust. Printed carbon-fibre polymer grips as sandpaper does (`materials.toml`: `grip`). A screw hid in a ring's
own wall pressed 214 MPa under its head on a print that bears 50, and an insert pulled the way it came in holds by its knurls alone; so here the
screws stand in ears outside the ring: each low head sunk on its washer in the one, its short insert let into the other from behind, up to a shoulder
of the bore: the pull seats it. The ears' sides run out on the ring as tangents to it: the screws pull outside the ring and bend it beside its ears, where it bore x0.71 with their sides
square on it and x0.69 with them 25 degrees aslant.
"""
import math
from typing import Any, NamedTuple

from tools.render import elbow_mount as em, knee_loads as kl, outlines
from tools.render import socketed as so

#: The least that stands round a recess, and over it at the ears' tops, how much print stands between the slit and a head's seat or an insert's shoulder - it bends over the slit with what is left between two recesses for its
#: ribs, and 5.4 mm of it bore x0.83 there -, how deep an insert stands under its
#: face, how far a recess stands off the ring's own round, and how deep it is where it is least so, mm: with nought there its mouth had no edge to take off.
WALL_MM, OVER_MM, BITE_MM, LET_MM, OFF_MM, DEEP_MM = kl.THIN, 4.2, 7.4, 0.4, 0.5, 1.0
#: How far within the ring's round an ear's sides touch, mm: on it the kernel had two surfaces all but one; the round of its top's corner, mm, in so many corners.
WITHIN_MM, TOP_MM, ROUND_N = 0.4, 5.0, 6
#: What is off the edges of a slit's two walls all the way round, mm, and off a screw's hole's mouths and its recesses', the widest first.
MOUTH_MM, LEADS_MM = 1.5, (0.6, 0.4)
#: How deep the ears are sunk in the ring, the play round what is let in, and how far what is cut goes on past, mm; how far out from its seat a recess goes on
#: through what stands in the way of a driver or of the iron that lets an insert in, mm.
SUNK_MM, PLAY_MM, PAST_MM, REACH_MM = 4.0, 0.15, 1.0, 40.0
#: A screw's torque for its pull and its size: dry steel in brass, a share; and how much of its thread in an insert stretches with it, a share.
NUT, HELD = 0.2, 0.5
#: How much of an edge's length goes along a recess for the edge to be one of its roof's own, a share.
LEVEL = 0.999
#: The frame a ring stands in where none is told, its drawing's own: the ways of its x, y and z, and where its nought is, mm.
DRAWN = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, 0.0))


class Ears(NamedTuple):
    """A ring's ears, mm, in a frame of its own whose x is its axis, down onto the bed it is printed on: its `middle` (y, z), the slit's bearing `turn`, rad from +y toward +z, its `bore` and `outside` radii, from where to where along x it
    goes, how many screws of what size draw it, and how far off the axis they stand at the least, for a straight driver and a straight iron to reach them; and
    the radius of what the ring goes over into where they begin, on which they run out by a slope of 45 degrees, nought where nothing stands there; what else of
    the print the slit goes through `beside` them, or it held the ring open - the rest of the ring, a flange, a cage's wall -: (from, to along x, how far out) each; how much print
    stands over a recess at their tops; and that `frame` in the print's drawing (`DRAWN`)."""
    middle: tuple[float, float]
    turn: float
    bore: float
    outside: float
    along: tuple[float, float]
    screws: int
    size: str = 'M4'
    least: float = 0.0
    onto: float = 0.0
    beside: tuple[tuple[float, float, float], ...] = ()
    over: float = OVER_MM
    frame: tuple[tuple[float, float, float], ...] = DRAWN


class _Metal(NamedTuple):
    """A size's screw, washer and insert, mm: the clearance hole, the insert's hole and its length, the head's radius and height, the washer's."""
    hole: float
    bore: float
    long: float
    head: float
    tall: float
    washer: float
    thick: float


def _bought(ears):
    """The ears' `_Metal`, as the library has it (`materials.toml`), the screw's hole as wide as one that lies is printed."""
    from machine.body import mechatronics
    told = mechatronics.materials()
    (hole, bore, _long), (head, tall, _socket, long, washer, thick) = told['fasteners'][ears.size], told['pinch'][ears.size]
    return _Metal(float(hole) + kl.SAG, float(bore), float(long), 0.5 * float(head), float(tall), 0.5 * float(washer), float(thick))


def grip():
    """What a printed clamp's friction on a drive's housing is reckoned as (`materials.toml`)."""
    from machine.body import mechatronics
    return float(mechatronics.materials()['grip'])


def slid():
    """What is left of a ring's pull at its slit, a share, on the mean round it: drawn on, it slides on its drive toward the slit and is held back all the way."""
    return (1.0 - math.exp(-math.pi * grip())) / (math.pi * grip())          # known(a band's pull on a drum dies off so, here from the slit to the far side)


def most(ears):
    """The most a screw of the ears may pull, N."""
    return kl.SCREWS[ears.size][0]


def drawn(torque, thrust, wide, ears):
    """{'hoop': N in the ring of `ears` that holds a drive's `torque`, N mm, and `thrust`, N, by friction on `wide` mm of its housing, were the ring free to close; 'pull': N each
    of its screws; 'turn': N m that one is tightened with; 'drive', 'seat': MPa on the housing and under a washer}."""
    got, size = _bought(ears), float(ears.size[1:])
    hoop = math.hypot(torque / ears.bore, thrust) / (2.0 * math.pi * grip() * slid())
    pull = hoop / ears.screws
    return {'hoop': hoop, 'pull': pull, 'turn': 1e-3 * NUT * pull * size, 'drive': hoop / (ears.bore * wide),
            'seat': pull / (math.pi * (got.washer ** 2 - 0.25 * got.hole ** 2))}


def seat(slit=1e3 * em.SLIT_M):
    """How far across the slit a washer's seat and an insert's shoulder stand, mm."""
    return 0.5 * slit + BITE_MM


def line(ears):
    """How far off the ring's axis its screws run, mm: a recess OFF_MM clear of the ring's own round, or as far as is told."""
    return max(math.sqrt(ears.outside ** 2 - seat() ** 2) + OFF_MM + _recess(ears), ears.least)


def _recess(ears):
    """The radius of the recess a washer stands in, mm."""
    return _bought(ears).washer + PLAY_MM + 0.5 * kl.SAG


def half(ears):
    """How far across the slit an ear's side stands at the top of its recess, mm: the head sunk in it, or the insert, whichever goes deeper, and DEEP_MM on."""
    got = _bought(ears)
    return seat() + max(got.thick + got.tall, got.long) + LET_MM + DEEP_MM


def places(ears):
    """[x], mm: where along the ring its screws stand, from its bed on: as much print round each one's recess, its roof counted, as between two."""
    (x0, x1), r = ears.along, _recess(ears)
    high = r + 1e3 * so.crest(1e-3 * r)
    wall = (x1 - x0 - ears.screws * high) / (ears.screws + 1)
    return [x1 - wall - r - k * (high + wall) for k in range(ears.screws)]


def facing(along, out, at_, heads=1.0) -> Any:
    """A ring's frame in its print's drawing: its axis' way `along` down onto its bed, the way `out` through its slit, and a place `at_` on its axis, mm; its screws' heads on the side
    along x out, or with `heads` -1 on the other. The ears' `middle` and `turn` are nought there."""
    import numpy as np
    along, out = (np.array(v, float) / np.linalg.norm(v) for v in (along, out))
    return tuple(tuple(float(v) for v in row) for row in (along, out, heads * np.cross(along, out), np.asarray(at_, float)))


def turned_over(ears):
    """The `ears` with their screws the other way round: the heads where the inserts were."""
    along, up, fore, nought = ears.frame
    return ears._replace(middle=(ears.middle[0], -ears.middle[1]), turn=-ears.turn, frame=(along, up, tuple(-v for v in fore), nought))


def ways(ears):
    """(the way along the ring's axis, out through its slit, across that), (3,) each, in the print's drawing."""
    import numpy as np
    along, up, fore = (np.array(way) for way in ears.frame[:3])
    c, s = math.cos(ears.turn), math.sin(ears.turn)
    return along, c * up + s * fore, c * fore - s * up


def at(ears, x, out, across):
    """(3,) mm in the print's drawing: the place `out` off the ring's axis through its slit and `across` that, at `x` along it."""
    import numpy as np
    (along, u, v), (_x, up, fore, nought) = ways(ears), ears.frame
    return np.array(nought) + x * along + ears.middle[0] * np.array(up) + ears.middle[1] * np.array(fore) + out * u + across * v


def _block(ears, corners, x0, x1) -> Any:
    """The CadQuery solid of an outline `corners` [(out, across)] mm from `x0` to `x1`."""
    import cadquery as cq
    along, u, v = ways(ears)
    face = outlines.across([(1e-3 * out, 1e-3 * across) for out, across in corners], 1e-3 * at(ears, x0, 0.0, 0.0), u, v)
    return cq.Solid.extrudeLinear(face, cq.Vector(*along) * (x1 - x0))


def _hole(ears, x, span, r) -> Any:
    """The CadQuery solid of a hole `r` mm round along the screws at `x`, across the slit over `span` (from, to), roofed up the layers, -x, where it is too wide
    to bridge (`socketed.holed`)."""
    import cadquery as cq
    (along, out, across), (a, b) = ways(ears), span
    return cq.Solid.extrudeLinear(so.holed(1e-3 * r, 1e-3 * at(ears, x, line(ears), a), -along, out), cq.Vector(*across) * (b - a))


def _past(ears, x0, top, slope) -> Any:
    """What of the ears stands over the plane that falls at 45 degrees from their `top` at `x0` back along x, mm."""
    import cadquery as cq
    corners, far = [(x0, top), (x0, top + PAST_MM), (x0 - slope - PAST_MM, top + PAST_MM), (x0 - slope - PAST_MM, top - slope - PAST_MM)], ears.outside
    wire = cq.Wire.makePolygon([cq.Vector(*at(ears, x, out, -far)) for x, out in corners], close=True)
    return cq.Solid.extrudeLinear(cq.Face.makeFromWires(wire), cq.Vector(*ways(ears)[2]) * (2.0 * far))


def _side(ears):
    """[(out, across)] mm: an ear's outline from where its side touches the ring up that, over the round that touches it and the ear's top."""
    run, r, wide = line(ears), _recess(ears), half(ears)
    peak, rim, within = run + r + ears.over, run + r, ears.outside - WITHIN_MM
    turn = math.atan2(wide, rim) + math.acos(within / math.hypot(rim, wide))                   # known(a line from a point on to a circle)
    foot = within * math.cos(turn)
    lean = (within * math.sin(turn) - wide) / (rim - foot)
    low, slant = wide + lean * (rim - foot), math.atan(lean)
    # known(a round that touches a level line and one that leans by so much: its middle TOP_MM under the one and off the other)
    middle = (peak - TOP_MM, wide - lean * (peak - TOP_MM - rim) - TOP_MM / math.cos(slant))
    turns = [slant + (0.5 * math.pi - slant) * k / ROUND_N for k in range(ROUND_N + 1)]
    return [(foot - SUNK_MM, low), (foot, low), *((middle[0] + TOP_MM * math.sin(t), middle[1] + TOP_MM * math.cos(t)) for t in turns)]


def rounds(ears):
    """[(y, z, r)] mm: the rounds at the ears' tops, for a ring about x whose outline goes round them too (`belts`): in the order that turns y toward z."""
    peak = reach(ears)
    (foot, low), (up, aside) = _side(ears)[1:3]
    slant = math.atan2(low - aside, up - foot)
    middle = aside - TOP_MM * math.cos(slant)
    two = [at(ears, 0.0, peak - TOP_MM, side * middle)[1:] for side in (-1.0, 1.0)]
    (y0, z0), (y1, z1) = two
    y, z = at(ears, 0.0, 0.0, 0.0)[1:]
    return [(float(p), float(q), TOP_MM) for p, q in (two if (y0 - y) * (z1 - z) > (z0 - z) * (y1 - y) else two[::-1])]


def reach(ears):
    """How far off the ring's axis its ears reach, mm."""
    return _side(ears)[-1][0]


def parted(ears):
    """((from, to) along x, how far off the axis it goes), mm: all that the slit goes through, from within the ring's bore out: its ears and what else stands beside them."""
    rows = (*ears.along, reach(ears)), *ears.beside
    return (min(row[0] for row in rows), max(row[1] for row in rows)), max(row[2] for row in rows)


def slitted(ears, shape, slit=1e3 * em.SLIT_M) -> Any:
    """The CadQuery solid `shape`, bored and its outline's edges off, with the slit of its ears through it, `slit` mm wide, and MOUTH_MM off the edges of either of that one's walls all the way round: along the bore,
    out through each end, up over every step of the outside. Refused where the slit parts it in two, or does not part its ring."""
    from machine.errors import MachineError
    from tools.render import rims, softened
    (low, high), far = parted(ears)
    across, wide = ways(ears)[2], 0.5 * slit
    cut = softened.uncrumbed(shape.cut(_block(ears, [(ears.bore - 2.0 * PAST_MM, -wide), (ears.bore - 2.0 * PAST_MM, wide), (far + PAST_MM, wide), (far + PAST_MM, -wide)], low - PAST_MM, high + PAST_MM)))
    if len(cut.Solids()) != 1:
        raise MachineError('refused: a slit parts its print in %d' % len(cut.Solids()))
    middle = float(at(ears, 0.0, 0.0, 0.0) @ across)
    return rims.off(cut.Solids()[0], across, (middle - wide, middle + wide), MOUTH_MM)


def ridge(ears) -> Any:
    """The CadQuery solid of the ears by themselves, mm, uncut, for a print whose outline is not drawn round them (`rounds`): from the ring out, over what they begin on by a slope of 45 degrees."""
    (x0, x1), side, peak = ears.along, _side(ears), reach(ears)
    outline = side + [(out, -across) for out, across in side[::-1]]
    if not ears.onto:
        return _block(ears, outline, x0, x1)
    slope = peak - ears.onto + PAST_MM
    return _block(ears, outline, x0 - slope, x1).cut(_past(ears, x0, peak, slope))


def drilled(ears, shape, more=(), slit=1e3 * em.SLIT_M) -> Any:
    """The CadQuery solid `shape` with each screw's hole in it, its head's recess and its insert's, and what `more` is told, mm: last of all, so that nothing is laid in them after. The edges of a hole are off where it comes
    out in the slit, and those of a recess where it comes out on the ear's side, which leans by its axis, by the widest of LEADS_MM the kernel takes there (`blunted`), or by none."""
    import cadquery as cq
    from tools.render import blunted
    got, low, far, tools, open_ = _bought(ears), seat(slit), half(ears) + REACH_MM, [*more], []
    across, r = cq.Vector(*map(float, ways(ears)[2])), 0.5 * got.hole
    for x in places(ears):
        tools += [_hole(ears, x, (-low - PAST_MM, low + PAST_MM), r), _hole(ears, x, (low, far), _recess(ears)),
                  _hole(ears, x, (-low - got.long - LET_MM, -low), 0.5 * got.bore), _hole(ears, x, (-far, -low - got.long - LET_MM), got.washer)]
        middle, wide = cq.Vector(*map(float, at(ears, x, line(ears), 0.0))), 0.5 * slit + LEADS_MM[0]
        tools += [cq.Solid.makeCone(r + wide, r, wide, middle, across * side) for side in (1.0, -1.0)]
        # the insert's own mouth, in its recess's floor: what it melts there has a place to go
        tools.append(cq.Solid.makeCone(0.5 * got.bore + LEADS_MM[0], 0.5 * got.bore, LEADS_MM[0], middle - across * (low + got.long + LET_MM), across))
        open_ += [(x, _recess(ears), low), (x, got.washer, -low - got.long - LET_MM)]
    return blunted.worked(shape.cut(*tools).Solids()[0], 'out', ways(ears)[2], lambda edge: any(_mouth(ears, edge, *mouth) for mouth in open_), LEADS_MM)


def _mouth(ears, edge, x, r, start):
    """Whether a CadQuery `edge` is of where the recess `r` round of the screw at `x` comes out, that goes from `start` across the slit away from it."""
    import numpy as np
    (along, out, across), middle, way = ways(ears), at(ears, x, line(ears), 0.0), math.copysign(1.0, start)
    spots = [np.array(edge.positionAt(t).toTuple()) - middle for t in (0.0, 0.25, 0.5, 0.75, 1.0)]
    level = max(abs(float((a - b) @ across)) for a in spots for b in spots) > LEVEL * edge.Length()             # one of its roof's own, along it
    return not level and all(way * float(spot @ across) > abs(start) + 0.5 * DEEP_MM and so.rimmed(1e-3 * r, 1e-3 * float(-spot @ along), 1e-3 * float(spot @ out)) for spot in spots)


class Tie(NamedTuple):
    """A screw in a case of `topo`: the voxels under its washer and those over its insert's shoulder, the way from the one to the other in the bed's frame, where the two
    stand there, mm, how stiff it is, N a mm, and what it pulls, N."""
    seat: Any
    shoulder: Any
    way: Any
    at: tuple[Any, Any]
    stiff: float
    pull: float

    def drawn(self, pull=1.0):
        """What a `pull` of it, N, lays on the print: two of a case's loads."""
        none = 0.0 * self.way
        return [(self.seat, pull * self.way, none, self.at[0]), (self.shoulder, -pull * self.way, none, self.at[1])]


def tied(ears, pull, turn, corner, spots):
    """[`Tie`]: the ears' screws, each pulling `pull` N, in a case of `topo` whose voxels' middles are `spots` (x, y, z) mm and whose bed stands `turn`ed with its low `corner`
    there: no steel in its voxels, for a screw is as stiff as its thread along itself and touches the print at its two ends alone."""
    import numpy as np
    from machine.body import structural
    got, run, low, across = _bought(ears), line(ears), seat(), ways(ears)[2]
    area = kl.SCREWS[ears.size][0] / (0.7 * 970.0)                            # known(the preload's own share of its proof)
    stiff, off, out = 1e3 * structural.STEEL[0] * area / (2.0 * low + got.thick + HELD * got.long), np.stack(spots, axis=-1), []
    for x in places(ears):
        ends = []
        for side, wide in ((low, got.washer), (-low, 0.5 * got.bore)):
            place = at(ears, x, run, side)
            into = (off - place) @ across * math.copysign(1.0, side)          # into the ear from its seat
            beside = np.linalg.norm(off - place - ((off - place) @ across)[..., None] * across, axis=-1)
            ends.append(((into > -1.0) & (into < 3.0) & (beside < wide + 1.0), turn @ place - corner))
        (seat_, over), (shoulder, under) = ends
        out.append(Tie(seat_, shoulder, turn @ -across, (over, under), stiff, pull))
    return out


def let_in(ears):
    """(x, y, z) mm -> bool: where the ears' inserts are, each with its screw's thread in it."""
    import numpy as np
    got, run, low, across = _bought(ears), line(ears), seat(), ways(ears)[2]

    def inside(*spots):
        out = np.zeros(spots[0].shape, bool)
        for x in places(ears):
            off = np.stack(spots, axis=-1) - at(ears, x, run, -low)
            into = -(off @ across)
            out |= (into >= 0.0) & (into <= got.long) & (np.linalg.norm(off + into[..., None] * across, axis=-1) <= 0.5 * got.bore)
        return out
    return inside


def metal(ears):
    """[(tri, colour)] m: the ears' screws with their washers, and their inserts."""
    from tools.render import knee_mount as km, mounting as m
    got, run, low, out = _bought(ears), line(ears), seat(), []
    rod = lambda x, a, b, r, ink: km.rod(1e-3 * at(ears, x, run, a), 1e-3 * at(ears, x, run, b), 1e-3 * r, ink)
    for x in places(ears):
        out += rod(x, low, low + got.thick, got.washer, em.BOLT) + rod(x, low + got.thick, low + got.thick + got.tall, got.head, em.BOLT)
        out += rod(x, -low - got.long, low, 0.5 * float(ears.size[1:]), em.BOLT) + rod(x, -low - got.long, -low, 0.5 * got.bore, m.BRASS)
    return out
