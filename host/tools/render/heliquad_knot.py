"""The heliquad's two knots as CAD solids: where a pair of arms goes into its hull.

    pieces = heliquad_knot.laid()         # {name: (its ink's name, CadQuery solid)}: outer plates, clamps, keepers, servo plates, rods

Across the hull stand two plates, a motor screwed on each, shafts to one another: the inner one is the barrel's own end (`heliquad_barrel`), the outer one a print
of its own with the pillars its board lies on. Between them, a side each, a clamp in one print: bored for its arm's tube and slit under it, keyed into both
plates, so no screw is sheared. Round each pinion stands a keeper, glued in a groove in its plate, less than a tooth over the belt's back, so that cannot climb. Four
rods go right through it all, from the one motor's board to the other's, over and under the tubes, and two bolts more under them: they draw the clamps shut on the
tubes and the knot into one stiff piece. In each clamp's head a flat print reaches in over the tube with a servo in its window, screwed on by all four of its
ears; the horn hangs down beside the tube, its pin through a cut in the tube's end to the pitch's rod inside.

A motor is screwed to its plate first, its pinion then put on its shaft. The belts lie round the pinions as the outer plate comes on; the arms go in from outside
last, and any of them comes out by its three nuts loosened: no screw is hid behind what it holds.
"""
import functools
import math
from typing import Any

from machine.aircraft import heliquad_form as form
from tools.render import heliquad_barrel as barrel, heliquad_belt
from tools.render.heliquad_housing import EASE, HEAD, INSERT, screw
from tools.render.heliquad_parts import EARED, HOLES, HORN, SERVED, SERVO, SPLINED, TIPS
from tools.render.heliquad_placed import driven, joined, less, placed
from tools.render.sketched import across, facing, on

#: What a keeper leaves over the belt's back and how thick it is; how wide it is open where the belt goes out, deg; how far off its pair's middle it begins; how deep its groove is.
GUARD, KEEPER, OPEN, KEPT, GROOVED = 0.9, 1.3, 150.0, 1.6, 1.0
#: The pitch's rod in an arm: how high over the tube's middle, how far off it toward the craft's: in the quarter the belt's strands never sweep.
ROD_AT = (13.5, -6.6)
#: A servo from the middle along its arm; how high its spline is; how far off the tube's middle, toward the craft's, its horn's inner side is.
SERVO_X, SERVO_Y, SERVO_W = 29.0, form.BOOM_Y + ROD_AT[0] + HORN, -19.6
#: How far out along its arm a servo's horn and its pin swing, mm.
SWINGS = 14.5
#: A clamp: from where to where along its arm; its foot, its top over the tube, its head's top; from where on out that is; its slit; what it has of air between the plates.
CLAMP, CLAMP_Y, HEAD_X, SLIT, LOOSE = (form.ARM[0], 57.0), (-25.0, 35.0, 45.0), 37.0, 1.6, 0.05
#: The keys on a clamp's two faces, squares on edge: where, (along the arm, height), half their diagonal, how far they stand out, what a plate leaves round them.
KEYS, KEYED = ((33.5, 26.5), (35.5, -17.0)), (6.5, 4.6, 0.1)
#: A servo's plate: how far in it goes, past the craft's middle, how thick it is, its lower and its upper edge, and where that is cut off for the hull's slant: from where along the arm, to
#: how high at its end; what its window leaves a case; the notch under the servo's lead: how wide, how high.
PLATE, SLANT, LEFT, LED = (-2.5, 4.0, 31.6, 60.0), (46.5, 45.0), 0.25, (4.0, 5.0)
#: What a clamp's head leaves a servo's ear and the screws in it, mm; an eyelet in an ear's hole: its fit there, its flange's radius and thickness.
EASED, EYELET = 0.4, (0.05, 2.9, 0.5)
#: An outer plate: half its breadth, its foot and its top, how much of its corners is cut off; how far up a pillar its two gussets go, and how far out at its foot.
OUTER, GUSSET = (57.0, -26.0, 50.0, 12.0), (44.0, 20.0)
#: A nut's width over its corners and its height, by its thread; the washer over a board's rim: its radius and its thickness.
NUT, WASHER = {4: (8.0, 3.2)}, (4.5, 0.8)
#: How far outside a board's rim a rod's middle is, and how far round, deg from its supply's way.
OUTSIDE, ROUND = 2.6, 60.0


def spots():
    """Where a board's four rods stand round its drive's axis, (x, z) in the drive's own frame: alike on both sides of it, so a pair's lie in one line."""
    from tools.render import board_parts
    r, a = board_parts.RADIUS + OUTSIDE, math.radians(ROUND)
    return [(p * r * math.cos(a), q * r * math.sin(a)) for p in (1.0, -1.0) for q in (1.0, -1.0)]


def rimmed(end, ahead):
    """What a pillar's end is cut out for: the board of the drive there, a hair round it. known(shape: that hair, mm)"""
    from tools.render import board_parts
    return placed(on(form.BOARD_Z).circle(board_parts.RADIUS + 0.15).extrude(20.0), driven(end, ahead))


def pillar():
    """How far off its pair's middle a pillar goes: past the board's rim, a hair less than that is thick."""
    from tools.render import board_parts
    return form.BOARD_Z + board_parts.LAMINATE - 0.1


def keyed(ahead, end, more=0.0):
    """The clamps' keys into the plate `ahead` of its pair's middle or behind, `more` mm round them: what stands on the clamps, or is cut in the plate."""
    (half, tall, _air), z = KEYED, end * form.HUB_Z + ahead * form.BULK[0]
    out = facing(z)
    for x, y in KEYS:
        for side in (1.0, -1.0):
            r = half + more
            out = out.union(facing(z - ahead * 0.5).center(side * x, y).polyline([(r, 0.0), (0.0, r), (-r, 0.0), (0.0, -r)]).close().extrude(ahead * (tall + 0.5 + 4.0 * more)))
    return out


def outer(end):
    """The outer plate of the knot at that `end`, a print on its arms' face, shaped by its loads: its motor on it, four pillars up to the board, gusseted across the craft and up it.
    known(shape: a gusset's thickness)."""
    from machine.aircraft import heliquad_shape_rows as rows
    from tools.render import heliquad_shaped as shaped
    near, far = form.BULK
    z, (tall, out), (r, _bore) = end * (form.HUB_Z + near), GUSSET, barrel.PILLAR
    plate = shaped.stood(rows.OUTER, facing(z), end * (far - near))
    root, more = end * (form.HUB_Z + far - 0.5), []
    for x, y in barrel.rods():
        more.append(facing(root).center(x, y).circle(r).extrude(end * (pillar() - far + 0.5)))
        up = math.copysign(1.0, form.BOOM_Y - y)
        more.append(across(x - 1.2).polyline([(y, root), (y + up * out, root), (y, root + end * tall)]).close().extrude(2.4))
        aside = math.copysign(0.5 * out, -x) if y > form.BOOM_Y else math.copysign(0.3 * out, x)                       # the lower ones out, clear of the clamps' keys
        more.append(on(y - 1.2).polyline([(x, -root), (x + aside, -root), (x, -root - 2.0 * end * abs(aside))]).close().extrude(2.4))
    side = next(row[1] for row in form.ROTORS if row[2] == end and row[3] == end)
    return less(joined(plate, more), [*barrel.bored(end, end), keyed(end, end, KEYED[2]), rimmed(end, end), grooved(side, end, end)])


def _kept(side, start, high, more=0.0):
    """A keeper's ring from `start` along the hull `high` on, `more` round it: over the belt's back on its pinion, open where that goes out to that `side`."""
    r, reach, half = form.pulley(form.TEETH[0]) + heliquad_belt.BACK + GUARD, 60.0, math.radians(0.5 * OPEN)
    ring = facing(start).center(0.0, form.BOOM_Y).circle(r + KEEPER + more).circle(r - more).extrude(high)
    x, y = side * reach * math.cos(half), reach * math.sin(half)
    return ring.cut(facing(start).center(0.0, form.BOOM_Y).polyline([(0.0, 0.0), (x, y), (side * reach, reach), (side * reach, -reach), (x, -y)]).close().extrude(high))


def keepers():
    """A keeper round each pinion, stood in its plate's groove, cut out over the motor's screws' heads there. known(shape: how far over them, mm)"""
    import cadquery as cq
    out, near = [], form.BULK[0]
    for _name, side, end, ahead in form.ROTORS:
        ring = _kept(side, end * form.HUB_Z + ahead * KEPT, ahead * (near + GROOVED - KEPT))
        heads = facing(end * form.HUB_Z + ahead * (near - 0.3)).pushPoints([(a, form.BOOM_Y + b) for a, b in barrel.flanged()]).circle(HEAD[4] + EASE).extrude(ahead * 5.0)
        out += ring.cut(heads).vals()
    return cq.Workplane().newObject(out)


def grooved(side, end, ahead):
    """What is cut in a plate for the keeper of the rotor on that `side`. known(shape: the glue's room, mm)"""
    return _kept(side, end * form.HUB_Z + ahead * (form.BULK[0] - 1.0), ahead * (1.0 + GROOVED + 0.1), 0.1)


def _seated(side, end, ahead):
    """(where along the hull the arm of that rotor lies; which way from there the craft's middle is; where its servo's plate begins and ends)."""
    z, in_ = form.hub_z(end, ahead), -end
    face = z + end * (SERVO_W + 1.0 - EARED[0] - 0.0)                                            # behind its ears, seen from its horn
    return z, in_, (face, face + end * PLATE[1])


def servo_at(side, end, ahead, cased):
    """Where a servo's own frame lies in the craft's, its spline over its rod's pin and toward the craft's middle: its case's, that goes in from there, or, not `cased`, its horn's,
    that is put on it hanging down."""
    import cadquery as cq
    return cq.Location(cq.Plane(origin=(side * SERVO_X, SERVO_Y, form.hub_z(end, ahead) + end * SERVO_W), xDir=(side if cased else -end, 0.0, 0.0), normal=(0.0, 0.0, -end)))


def _eared(side):
    """Where the screws of the servo on that `side` go through its ears, (x, y): its case lies in toward the middle."""
    left, right, aside = HOLES
    return [(side * (SERVO_X + x), SERVO_Y + y) for x in (left, right) for y in (aside, -aside)]


def servo_plate(side, end, ahead):
    """The flat print that carries a rotor's servo: its window, its ears' holes, the hole of the rod that pins it in its clamp. known(shape: an ear's screw's hole, mm)"""
    _z, _in, (near, far) = _seated(side, end, ahead)
    (within, thick, low, high), out = PLATE, CLAMP[1]
    middle, wide, tall = SERVO_X + SPLINED - 0.5 * SERVO[0], SERVO[0] + 2.0 * LEFT, SERVO[1] + 2.0 * LEFT
    (slant, foot), ways = SLANT, facing(near)
    plate = ways.polyline([(side * x, y) for x, y in ((within, low), (out, low), (out, foot), (slant, high), (within, high))]).close().extrude(end * thick).edges('|Z').fillet(1.5)
    start, deep = near - end, end * (thick + 2.0)
    cuts = [facing(start).center(side * middle, SERVO_Y).rect(wide, tall).extrude(deep), facing(start).pushPoints(_eared(side)).circle(1.35).extrude(deep),
            facing(start).pushPoints(barrel.rods()).circle(barrel.PILLAR[1]).extrude(deep), facing(start).center(side * barrel.LIGHT[0], low).rect(LED[0], 2.0 * LED[1]).extrude(deep)]
    del far
    return less(plate, cuts)


def clamp(side, end, ahead):
    """The clamp round the arm of the rotor on that `side` and at that `end`, its motor `ahead` of the pair's middle or behind: printed on its outer face, its bore and its slit
    straight up. known(shape: the room its servo's horn swings in, a tube's fit)."""
    z, _in, (near, far) = _seated(side, end, ahead)
    (inner, out), (foot, neck, head), deep, bore = CLAMP, CLAMP_Y, form.BULK[0] - LOOSE, form.BOOM_R + 0.05
    start, middle, eared = side * inner, end * form.HUB_Z, SERVO_X + TIPS[1] + EASED
    body = across(start).center(0.5 * (foot + neck), middle).rect(neck - foot, 2.0 * deep).extrude(side * (out - inner))
    body = joined(body, [across(side * HEAD_X).center(0.5 * (neck - 4.0 + head), middle).rect(head - neck + 4.0, 2.0 * deep).extrude(side * (out - HEAD_X))])
    keys = [keyed(way, end).intersect(across(0.0).rect(300.0, 1200.0).extrude(side * 100.0)) for way in (1.0, -1.0)]
    ends = sorted((near - end * 0.05, far + end * 0.05))
    horn = sorted((z + end * (SERVO_W + 5.6), z + end * (SERVO_W - 4.0)))                     # in to the bore, for its pin, that rises at its ways' ends
    cuts = [across(side * inner - side * 0.01).center(form.BOOM_Y, z).circle(bore).extrude(side * (out - inner + 1.0)), across(start - side).center(foot, z).rect(2.0 * (form.BOOM_Y - foot), SLIT).extrude(side * (out - inner + 2.0)),
            facing(ends[0]).center(side * 0.5 * (inner + out), 0.5 * (PLATE[2] - 0.05 + head + 5.0)).rect(out - inner + 40.0, head + 5.05 - PLATE[2]).extrude(ends[1] - ends[0]),
            facing(middle - 2.0 * deep).pushPoints(barrel.rods()).circle(barrel.PILLAR[1]).extrude(4.0 * deep),
            facing(middle - 2.0 * deep).pushPoints([(s * barrel.CLOSED[0], barrel.CLOSED[1]) for s in (1.0, -1.0)]).circle(barrel.PILLAR[1]).extrude(4.0 * deep),
            facing(middle - 2.0 * deep).center(side * 0.5 * (inner + eared), SERVO_Y - 0.5 * SERVO[1] - EASED + 10.0).rect(eared - inner, 20.0).extrude(4.0 * deep),
            facing(horn[0]).polyline([(side * 3.0, SERVO_Y + 10.0), (side * (SERVO_X + SWINGS), SERVO_Y + 10.0), (side * (SERVO_X + SWINGS), form.BOOM_Y + ROD_AT[0] - 5.0), (side * 3.0, form.BOOM_Y + ROD_AT[0] - 5.0)]).close().extrude(horn[1] - horn[0])]
    whole: Any = less(joined(body, keys), cuts)
    return whole.newObject([max(whole.val().Solids(), key=lambda v: v.Volume())])


def _nut(at, way, m):
    """A nut of a thread `m`, its foot at `at`, along `way`."""
    import cadquery as cq
    wide, high = NUT[m]
    return cq.Workplane(cq.Plane(origin=at, normal=way)).polygon(6, wide).circle(0.5 * m).extrude(high)


def held():
    """What holds the servos: an eyelet in each hole of their ears, an M2.5 through that and their plate, its nut behind that. known(shape: a head's, a nut's)."""
    import cadquery as cq
    out, (fit, wide, thin) = [], EYELET
    for _name, side, end, ahead in form.ROTORS:
        _z, _in, (near, far) = _seated(side, end, ahead)
        ear = near - end * (EARED[1] - EARED[0])
        for x, y in _eared(side):
            out.append(facing(ear).center(x, y).circle(wide).circle(1.3).extrude(-end * thin).union(facing(ear).center(x, y).circle(SERVED[0] - fit).circle(1.3).extrude(end * abs(near - ear))))
            out.append(facing(ear - end * thin).center(x, y).circle(2.2).extrude(-end * 2.0).union(facing(ear).center(x, y).circle(1.2).extrude(end * (abs(far - ear) + 3.0))))
            out.append(facing(far).center(x, y).polygon(6, 5.4).circle(1.25).extrude(end * 2.0))
    return cq.Workplane().newObject([v for one in out for v in one.vals()])


def drawn():
    """{what: solid}: 'rods', right through from board to board, a washer over each rim and a nut on that; 'clamp bolts', the two more under a pair's arms, from the outer
    plate into an insert in the inner one; 'motor screws', four a motor. known(shape: a head's radius and height)."""
    import cadquery as cq
    from tools.render import board_parts
    out: dict = {'rods': [], 'clamp bolts': [], 'motor screws': []}
    (near, far), bore, (wide, thin), up = form.BULK, barrel.PILLAR[1], WASHER, (0.0, 1.0, 0.0)
    top, (hole, long_) = form.BOARD_Z + board_parts.LAMINATE, INSERT[4]
    for _name, _side, end, ahead in form.ROTORS:
        at = driven(end, ahead)
        for x, z in spots():
            out['rods'] += [placed(on(top).center(x, -z).circle(wide).circle(bore).extrude(thin), at), placed(_nut((x, top + thin, z), up, 4), at)]
        out['motor screws'] += [placed(screw((x, near, z), up, 4, 10.0), at) for x, z in barrel.flanged()]
    long = top + thin + NUT[4][1] + 1.0
    for end in (1.0, -1.0):
        out['rods'] += [facing(end * form.HUB_Z - long).center(x, y).circle(2.0).extrude(2.0 * long) for x, y in barrel.rods()]
        for side in (1.0, -1.0):
            spot, face, back = (side * barrel.CLOSED[0], barrel.CLOSED[1]), end * (form.HUB_Z + far), end * (form.HUB_Z - far - barrel.NUTTED)
            out['clamp bolts'] += [facing(face).center(*spot).circle(3.6).extrude(end * 2.6), facing(face).center(*spot).circle(2.0).extrude(back - face),
                                   facing(back).center(*spot).circle(hole).circle(2.05).extrude(end * long_)]
    return {name: cq.Workplane().newObject([v for one in made for v in one.vals()]) for name, made in out.items()}


@functools.cache
def laid():
    """{name: (its ink's name, its solid)}: the two knots but for the barrels' own ends."""
    out = {'outer plate %s' % ('ahead' if end > 0.0 else 'aft'): ('printed', outer(end)) for end in (1.0, -1.0)}
    out.update({'clamp %d' % k: ('printed', clamp(side, end, ahead)) for k, (_name, side, end, ahead) in enumerate(form.ROTORS)})
    out.update({'servo plate %d' % k: ('printed', servo_plate(side, end, ahead)) for k, (_name, side, end, ahead) in enumerate(form.ROTORS)})
    out['keepers'], out['knot screws'] = ('printed', keepers()), ('bright', held())
    out.update({name: ('bright', solid) for name, solid in drawn().items()})
    return out
