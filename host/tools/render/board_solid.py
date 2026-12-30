"""The coaxial 63100 board as CAD solids, its heatsink, and the lugs its leads come in, mm.

    solids = board_solid.board()          # {name: CadQuery solid}: laminate, chips, capacitors, coils, plugs, terminals, sink, blocks
    solid, mouth = board_solid.lug((0.0, -43.3))          # the robot's tube lug on that terminal, where its lead goes in
    solid = board_solid.boot((40.5, -2.6), (1.0, 0.0), 12.2)          # what insulates one that goes out that way, so far
    solid = board_solid.screw((0.0, -43.3), y)            # its screw's round head on what it holds at the height `y`

The laminate's bare face is down on y 0, toward the motor, its parts and its screw terminals up, its phases aft (`board_parts`).
The sink is `board_sink`'s: a plate from the middle's hole to the rim, 3 mm off whatever stands up through it, fins along it, stood
clear of the capacitors on small blocks glued on the half bridges' switches and on the shunts. The lugs are the robot's
(`boards`): a tinned tube, its palm pressed flat on the terminal and its barrel turned down past the rim, a round head with a Torx
socket over it; a boot goes over each, lug, screw and all, so no bare plus stands beside a bare minus.
"""
import functools
import math
from typing import Any

from tools.render import board_parts as parts, board_sink, boards, mounting

MM = 1e3
#: The room a terminal's screw takes in it.
SCREW_R = 2.6
#: The robot's lug in mm: its tube's outside, its bore, its screw's hole; its barrel, its palm's width, how far off its hole its
#: barrel stands, its bend; a screw's head, across and high; a boot's wall.
TUBE, BARE, HOLE = (MM * v for v in boards.LUG)
BARREL, PALM, REACH, BEND, (HEAD, HIGH) = (
    MM * boards.BARREL_M, MM * boards.PALM_M, MM * boards.REACH_M, MM * boards.BEND_M, tuple(MM * v for v in boards.HEAD_M))
BOOT = 0.7
#: A terminal's top over the board's bare face, where a lug lies.
SCREWED = parts.LAMINATE + parts.TERMINAL[1]


def _up(y=0.0):
    """A sketch facing up at the height `y`: x to the right, then z ahead downward on it."""
    import cadquery as cq
    return cq.Workplane(cq.Plane(origin=(0.0, y, 0.0), xDir=(1.0, 0.0, 0.0), normal=(0.0, 1.0, 0.0)))


def _boxes(rows, soft=0.25):
    """The parts `rows` (x, z, across, along, high) stood on the laminate, their upper edges chamfered. known(shape: a flat part's
    chamfer's share of its height)."""
    import cadquery as cq
    return cq.Workplane().newObject([v for x, z, a, b, high in rows for v in _up(parts.LAMINATE).center(x, -z).rect(a, b).extrude(high).edges('>Y').chamfer(
        min(soft, 0.2 * high)).vals()])


def _one(work) -> Any:
    """The one solid of a sketch pulled up."""
    return work.val()


def _base():
    """How high over the board's bare face the heatsink's base lies: clear of its capacitors."""
    return parts.LAMINATE + parts.CAPACITORS[0][-1] + MM * board_sink.AIR_M


def sink():
    """The board's heatsink (`board_sink`), one piece: its base, its fins along it from the middle's hole to the rim, cut out round
    what stands up through it; what the cuts leave loose at the rim is not of it. known(shape: a cutter's radius in the cutouts'
    corners)."""
    import cadquery as cq
    base, fin, pitch, clear = (MM * v for v in (board_sink.BASE_M, board_sink.FIN_M, board_sink.FIN_PITCH, board_sink.CLEAR_M))
    rim, near = parts.RADIUS - MM * board_sink.RIM_M, parts.BORE + MM * board_sink.HOLE_M
    foot, high, over = _base(), parts.LAMINATE + parts.HIGHEST - _base(), MM * board_sink.TONGUE_M
    fins = [_one(_up(foot).center(0.0, near + k * pitch + 0.5 * fin).rect(2.0 * rim, fin).extrude(high)) for k in range(
        -math.ceil((near + rim) / pitch), math.ceil((rim - near) / pitch))]
    past = [(x, -z - 0.5 * b - over, a + 2.0 * over) for x, z, a, b, _high in parts.blocks(clear) if -z - 0.5 * b < near - over]
    tongues = [_one(_up(foot).center(x, 0.5 * (low + near)).rect(wide, near - low).extrude(high)) for x, low, wide in past]
    room = [_one(_up().center(x, -z).rect(a + 2.0 * clear, b + 2.0 * clear).extrude(foot + 2.0 * high).edges('|Y').fillet(1.0))
            for x, z, a, b, _high in parts.standing()]
    plan = _one(_up(foot).center(0.0, 0.5 * (near + rim)).rect(2.0 * rim, rim - near).extrude(high)).fuse(*tongues)
    pieces: list[Any] = _one(_up(foot).rect(2.0 * rim, 2.0 * rim).extrude(base)).fuse(*fins).intersect(plan).intersect(
        _one(_up().circle(rim).extrude(foot + 2.0 * high))).cut(*room).Solids()
    return cq.Workplane(obj=max(pieces, key=lambda piece: piece.Volume()))


def blocks():
    """The small aluminium blocks the heatsink stands on, a glue's line over each and under it. known(shape: their corners' chamfer)."""
    import cadquery as cq
    glue, tall = MM * board_sink.GLUE_M, _base() - parts.LAMINATE
    return cq.Workplane().newObject([_one(_up(parts.LAMINATE + high + glue).center(x, -z).rect(a, b).extrude(tall - high - 2.0 * glue).edges('|Y').chamfer(0.3))
                                     for x, z, a, b, high in parts.blocks(MM * board_sink.CLEAR_M)])


@functools.cache
def board():
    """{name: solid} of the board on its own middle; its files name no holes but the middle's: what holds it holds its rim.
    known(shape: how round its coils' edges are)."""
    (side, high), low, r = parts.TERMINAL, parts.LAMINATE, parts.RADIUS
    pcb = _up().circle(r).circle(parts.BORE).extrude(low)
    posts = [v for x, z in parts.PHASES + parts.SUPPLY for v in _up(low).center(x, -z).rect(side, side).extrude(high).edges('|Y').fillet(1.0).edges(
        '>Y').chamfer(0.5).cut(_up(low + 2.0).center(x, -z).circle(SCREW_R).extrude(high)).vals()]
    chips = [(*at, *parts.PACKAGE) for at in parts.SWITCHES] + [(*at, *parts.SHUNT) for at in parts.SHUNTS] + list(parts.CHIPS)
    return {'pcb': pcb, 'chips': _boxes(chips), 'capacitors': _boxes(parts.CAPACITORS), 'coils': _boxes(parts.COILS, 0.8), 'plugs': _boxes(parts.PLUGS),
            'terminals': pcb.newObject(posts), 'sink': sink(), 'blocks': blocks()}


def screw(at, y):
    """A terminal's screw's round head at `at` (x, z) on what it holds at the height `y`, its Torx socket cut. known(shape: the head's
    rounding and its socket's depth, shares of its height)."""
    x, z = at
    head = _up(y).center(x, -z).circle(0.5 * HEAD).extrude(HIGH).edges('>Y').fillet(0.45 * HIGH)
    star = [(float(a), float(b)) for a, b in mounting.socket_outline('torx', 0.25 * HEAD)]
    return head.cut(_up(y + 0.4 * HIGH).center(x, -z).polyline(star).close().extrude(HIGH))


def _outward(solid, at, way):
    """A lug's part laid going aft from the middle, its way turned to `way` (x, z) and set on the terminal at `at`."""
    return solid.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), math.degrees(math.atan2(-way[0], -way[1]))).translate((at[0], 0.0, at[1]))


@functools.cache
def _lug(reach):
    """A lug laid from its hole in the middle out aft, its barrel `reach` from it: a tube pressed flat round its hole, bent down
    past the rim. known(shape: how far its nose is round)."""
    import cadquery as cq
    thick, r = TUBE - BARE, 0.5 * TUBE
    turn = BEND + r
    neck = reach - turn
    palm = _up(SCREWED).circle(0.5 * PALM).extrude(thick).union(
        _up(SCREWED).polyline([(-0.42 * PALM, 0.34 * PALM), (-r, neck), (r, neck), (0.42 * PALM, 0.34 * PALM)]).close().extrude(thick))
    y = SCREWED + 0.5 * thick
    foot, corner = y - turn - BARREL, (neck + turn * math.sin(0.25 * math.pi), turn * (1.0 - math.cos(0.25 * math.pi)))
    line = [cq.Vector(0.0, v, u) for v, u in ((y, 1.2 - neck), (y, -neck), (y - corner[1], -corner[0]), (y - turn, -reach), (foot, -reach))]
    way = cq.Wire.assembleEdges([cq.Edge.makeLine(line[0], line[1]), cq.Edge.makeThreePointArc(line[1], line[2], line[3]), cq.Edge.makeLine(line[3], line[4])])
    tube = cq.Workplane('XY', origin=(0.0, y, 1.2 - neck)).circle(r).sweep(cq.Workplane(obj=way))
    tube = tube.cut(_up(foot - 1.0).center(0.0, reach).circle(0.5 * BARE + 0.2).extrude(4.0))
    return palm.cut(_up(SCREWED - 1.0).circle(0.5 * HOLE).extrude(thick + 2.0)).union(tube), foot


def lug(at, way=(0.0, -1.0), reach=REACH):
    """(solid, the mouth (x, y, z) its lead goes in at, downward) of a lug on the terminal at `at` (x, z), out along `way`, a unit
    (x, z), its barrel `reach` from its screw."""
    solid, foot = _lug(reach)
    return _outward(solid, at, way), (at[0] + reach * way[0], foot + 1.0, at[1] + reach * way[1])


def boot(at, way, reach):
    """The boot over a lug (`lug`), its screw and its barrel down past its mouth: a cap with round edges and a sleeve, hollow where
    they are. known(shape: its cap's rounding and how far its sleeve goes past the mouth)."""
    foot, thick, r = _lug(reach)[1], TUBE - BARE, 0.5 * TUBE
    side, high = PALM + 2.0 * BOOT, thick + HIGH + BOOT + 0.3
    cap = _up(SCREWED + 0.1).center(0.0, 0.5 * (reach + r - 0.5 * PALM)).rect(side, reach + r + 0.5 * PALM + 2.0 * BOOT).extrude(high).edges('|Y').fillet(
        0.42 * side).edges('>Y').fillet(1.8)
    sleeve = _up(foot - 5.0).center(0.0, reach).circle(r + BOOT).extrude(SCREWED + 1.0 - foot + 5.0)
    room = _up(SCREWED - 1.0).circle(0.5 * PALM + 0.05).extrude(thick + 1.05 + 0.05).union(_up(SCREWED).circle(0.5 * HEAD + 0.1).extrude(thick + HIGH + 0.1))
    room = room.union(_up(SCREWED - 1.0).center(0.0, 0.5 * reach).rect(TUBE + 0.1, reach).extrude(TUBE - 0.3)).union(
        _up(foot - 6.0).center(0.0, reach).circle(r + 0.05).extrude(SCREWED + thick - foot + 6.0))
    return _outward(cap.union(sleeve).cut(room).cut(_lug(reach)[0]), at, way)
