"""The 700 class helicopter's wiring as CAD solids: each lead from terminal to terminal, its joints.

    PARTS                    # {a part's name: (what makes its solid, its ink, what it weighs, kg)}
    terminals()              # {a terminal's name: where a lead's end is in it (x, y, z), mm}
    LEADS                    # {a lead's name: (its net, from which terminal, to which)}; how thick each is, THICK
    lined(name)              # its line between them, by the places `heli_leads` has laid it by
    loose()                  # [what is wrong]: a lead's end that is not in its terminal, a terminal no lead comes to, two nets on one

The two packs are in series: the lower one's minus and the upper one's plus on one lead behind them, the other two on the plug one pulls apart by hand. From there the
pair goes in the robot's hose over the side to the board's two lugs, each in a boot. The board's three phases go up aft of the can to the motor. Off the plug a supply makes the servos' volts, that
the controller hands on to them. The controller, the receiver and the converter to the bus hang under the tray (`craft_boxes`, `heli_held`): the converter tells the
board its speed over one twisted pair, and hears from there how warm it is.
"""
import functools
import math
from typing import Any

from machine.aircraft.heli_form import form, lead_rows, linkage
from tools.render import board_parts, board_solid, cabled, cad_shapes as hs, craft_boxes, heli_drive, heli_eyes, heli_frame, honeycombs

#: A lead's radius, mm: the packs' and the board's supply, a phase, what feeds the servos' supply, a servo's, one of the bus's pair, an aerial, the eyes' bundle.
CORE, PHASE, FED, SERVO, PAIR, AERIAL, BUNDLE = 2.0, 1.6, 1.2, 1.3, 0.75, 0.7, 2.2
#: Where a pack's two poles are on its after end, off its middle: out toward its own side, up; how far within an end a lead begins, mm. The left one's plus and the right one's
#: minus are out, the other two beside one another in the middle.
POLED_AT, IN = {'plus': (12.0, -8.0), 'minus': (-12.0, -8.0)}, 1.0
#: The plug, that is pulled apart upward beside the packs, behind the side's window: its middle, its halves' size (across, up, along); how far either way of its middle its two
#: poles are, along.
PLUG, PLUG_SIZE, POLES = (-49.0, 84.0, 86.0), (9.0, 10.0, 17.0), {'plus': -4.0, 'minus': 4.0}
#: ... how much broader its lower half is, round the upper; how far off its middle across its third contact, the supply's tap, mm.
PLUG_LIP, TAPPED = 1.6, 3.0
#: The hose's bore, that both cores lie in.
BORED = 4.15
#: The hose over the side: its radius, where it runs outside that (across, up), from and to along; the pipe on its end, up past the rail: its corners.
HOSE, RUN, HOSED, OVER = 5.0, (-54.0, 64.0), (22.0, 36.0), ((-54.0, 64.0, 36.0), (-54.0, 64.0, 54.0), (-53.4, 65.0, 64.0))
#: A pipe's wall over the hose; a stub's over its core and its core's room; how much its inside is less at the bend; how far past its end a bore goes, a share of its last stretch.
PIPE, STUB, STUB_ROOM, BENT_IN, BORED_ON = 0.6, 1.6, 0.6, 0.2, 0.2
#: The places a core of the supply's goes by in the hose, (out of the run, over it, along), and then over its lug, (out, over, off the lug along), mm.
BY, OVER_LUG = ((1.2, 2.0, 69.0), (0.1, 0.0, 56.0), (0.0, 0.0, 48.0), (0.0, 0.0, 39.0), (0.0, 0.0, 30.0)), ((0.0, 0.0, 13.0), (0.3, -5.0, 3.0), (0.9, -11.0, 0.0))
#: How far a supply's lug's barrel stands off its screw, plus's and minus's; the phases' boots' inks and their barrels'.
OUTS, PHASED = {'plus': 12.2, 'minus': 13.8}, (('yellow', 13.0), ('green', 11.5), ('blue', 13.0))
#: A lead's facets: how many sides, how far its line turns from one to the next, rad, in how many steps at the least that is looked for; the pair's steps a turn.
SIDED, TURNED, FINE, WOUND = 6, 0.28, 60, 8
#: One of the pair's two: its radius as it is drawn, a share of its own, and its sides: wound tight they would stand in one another.
PAIRED, PAIR_SIDES = 0.95, 4
#: Where along the boxes' bed the controller's middle is (`craft_boxes`).
CONTROLLER_OFF = 36.0
#: The first socket for a servo's lead, and how far apart they are; its socket for the eyes': across, up, along, off its own middle; where a servo's lead comes out of that: off its middle, how
#: high, off its back; and the tail's servo's: ahead of its shaft, mm.
SOCKET, SOCKETS_APART, EYES_AT, SERVO_LEAD, TAIL_LEAD = (12.0, 6.5, 13.0), 5.0, (8.0, 6.5, 55.0), (9.0, 188.0, 4.5), 18.0
#: The boxes under the tray: how far under its floor, where along their bed's middle is; where along the controller's is, that stands on the tie between the walls' feet.
UNDER, BED, CONTROLLER_AT = 1.5, 98.0, 118.0
#: The servos' supply under the deck too: half its breadth, its height, from and to along; its two poles off its middle.
SUPPLY, SPLIT = (15.0, 11.0, (110.0, 145.0)), (-6.0, -3.0)
#: Where all that comes from above goes down behind the deck: from and to along; how high the leads run under the boxes, how far apart.
GAP, LOW, APART = (39.0, 49.0), 93.6, 3.2
INKS = {'red': (206, 34, 30), 'black': (26, 26, 28), 'yellow': (240, 206, 40), 'green': (40, 170, 80), 'blue': (44, 112, 214), 'brown': (122, 72, 38), 'lead': (150, 92, 40),
        'phase': (54, 56, 62), 'amber': (238, 176, 30), 'tin': (206, 208, 212), 'hose': (255, 48, 200), 'hose deep': (186, 30, 142), 'pipe': (22, 22, 26), 'case': (30, 32, 38),
        'plug': (222, 222, 214), 'label': (236, 120, 30), 'mask': (24, 92, 160), 'chip': (28, 28, 30)}
#: What the wiring weighs, kg: the plug, the hose with its pair, the lugs with their boots, the phases, the thin leads, the servos' supply, the boxes.
KG = {'plug': 0.012, 'hose': 0.024, 'lugs': 0.014, 'phases': 0.018, 'thin': 0.020, 'supply': 0.032, 'boxes': 0.042}
SERVOS, AERIALS = ('servo 0', 'servo 120', 'servo 240', 'tail servo'), ('aerial 0', 'aerial 1')
#: What is plugged in the controller's sockets, from the right: in the order the leads come down to it, none over another.
PLUGGED = ('volts', 'servo 120', 'tail servo', 'servo 0', 'servo 240')
#: Where the receiver's aerials end, square to one another, clear of the packs and the drive, mm.
IN_AIR = ((-24.0, 66.0, 60.0), (-14.0, 40.0, 60.0))
#: Every lead: its net, from which terminal, to which.
LEADS = {
    'series': ('link middle', 'pack L minus', 'pack R plus'), 'pack plus': ('link plus', 'pack L plus', 'plug plus pack'), 'pack minus': ('link minus', 'pack R minus', 'plug minus pack'),
    **{'link %s' % pole: ('link ' + pole, 'plug %s board' % pole, 'board %s' % pole) for pole in POLED_AT},
    **{'phase %s' % name: ('phase ' + name, 'board ' + name, 'motor ' + name) for name in 'UVW'},
    **{'fed %s' % pole: ('link ' + pole, 'plug %s tap' % pole, 'supply %s in' % pole) for pole in POLED_AT},
    'servo volts': ('servo volts', 'supply out', 'controller volts'), 'bus': ('bus', 'converter bus', 'board bus'),
    **{name: (name, name, 'controller ' + name) for name in SERVOS}, 'eyes': ('eyes', 'eyes', 'controller eyes'), 'throttle': ('throttle', 'receiver throttle', 'converter throttle'),
    **{name: (name, 'receiver ' + name, 'air ' + name) for name in AERIALS}}
#: How thick each lead is, its radius, mm; how far off the hose's middle the supply's two lie in it, up, in the order of their lugs.
THICK = {**{name: CORE for name in ('series', 'pack plus', 'pack minus', 'link plus', 'link minus')}, **{'phase ' + name: PHASE for name in 'UVW'}, 'fed plus': FED, 'fed minus': FED,
         **{name: SERVO for name in (*SERVOS, 'servo volts', 'throttle')}, 'bus': 2.0 * PAIR, 'eyes': BUNDLE, **{name: AERIAL for name in AERIALS}}
CORED = {'link plus': 2.1, 'link minus': -2.1}


def _hung(point):
    """A place in the board's own frame, its bare face down on nought, where the board hangs under the motor: its parts down."""
    x, y, z = point
    return -x, hs.mm(form.LAMINATE.top) - y, z


def hung(solid):
    """What is made in the board's own frame, hung there."""
    return solid.rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 180.0).translate((0.0, hs.mm(form.LAMINATE.top), 0.0))


def _bed():
    return hs.mm(form.TRAY.foot) - UNDER


def _boxed(point):
    """A place on the boxes' bed, that hangs under the tray."""
    x, y, z = point
    return -x, _bed() - y, BED + z


def _stood(point):
    """A place of the controller's on the boxes' bed, that stands on the tie."""
    x, y, z = point
    return x, heli_frame.WALL_FOOT + hs.mm(form.TRAY.thick) + y, CONTROLLER_AT + z - CONTROLLER_OFF


def _packed():
    """The packs' terminals and the plug's."""
    aft, half, (px, py, pz), low = hs.mm(form.PACK.aft), 0.5 * hs.mm(form.PACK.up), PLUG, hs.mm(form.TRAY.foot + form.TRAY.thick)
    out = {'pack %s %s' % (word, pole): (heli_frame.pack_at(side) - off, low + half + up, aft + IN)
           for word, side in (('R', 1.0), ('L', -1.0)) for pole, (off, up) in POLED_AT.items()}
    out.update({'plug %s %s' % (pole, end): (px, py + way * (PLUG_SIZE[1] - IN), pz + off) for pole, off in POLES.items() for end, way in (('pack', 1.0), ('board', -1.0))})
    return {**out, **{'plug %s tap' % pole: (px + TAPPED, py - PLUG_SIZE[1] + IN, pz + off) for pole, off in POLES.items()}}


def _boarded():
    """The board's terminals and the motor's."""
    out = {'board ' + pole: _hung(board_solid.lug(at, (1.0, 0.0), OUTS[pole])[1]) for pole, at in zip(POLED_AT, board_parts.SUPPLY)}
    out.update({'board ' + name: _hung(board_solid.lug(at, reach=reach)[1]) for name, at, (_ink, reach) in zip('UVW', board_parts.PHASES, PHASED)})
    x, z = board_parts.SERIAL[0]
    out['board bus'] = _hung((x, board_parts.LAMINATE + board_parts.PLUGS[-1][4] - IN, z))
    return {**out, **{'motor ' + name: (heli_drive.WIRE_APART * way, *heli_drive.WIRED[::-1]) for name, way in zip('UVW', (1.0, 0.0, -1.0))}}


def _controlled():
    """The terminals of the servos' supply, of the boxes under the tray and of the servos."""
    _half, high, (aft, ahead) = SUPPLY
    middle, (across, up, along) = _bed() - 0.5 * high, SOCKET
    out = {'supply plus in': (SPLIT[0], middle, aft + IN), 'supply minus in': (SPLIT[1], middle, aft + IN), 'supply out': (0.0, middle, ahead - IN),
           'converter bus': _boxed(craft_boxes.PLUGS['bus'][0]), 'controller eyes': _stood(EYES_AT)}
    out.update({'controller ' + name: _stood((across - SOCKETS_APART * k, up, along)) for k, name in enumerate(PLUGGED)})
    out['receiver throttle'], out['converter throttle'] = (_boxed(at) for at in craft_boxes.PLUGS['throttle'])
    off, high, out_of = SERVO_LEAD
    out.update({'servo %.0f' % bearing: _starred((side * off, high, hs.mm(form.SERVOS.back) + out_of), bearing) for bearing, side in zip(form.SERVOS.bearings, (-1.0, -1.0, 1.0))})
    x, y, z = hs.mm(linkage.TAIL_SHAFT)
    out['tail servo'] = (x + hs.mm(form.SERVOS.horn - form.SERVOS.back) - 1.0, y, z + TAIL_LEAD)
    return {**out, **{'receiver ' + name: _boxed(at) for name, at in zip(AERIALS, craft_boxes.PLUGS['aerials'])}}


@functools.lru_cache(maxsize=1)
def terminals():
    """{a terminal: where a lead's end is in it}."""
    return {**_packed(), **_boarded(), **_controlled(), **{'air ' + name: at for name, at in zip(AERIALS, IN_AIR)}, 'eyes': heli_eyes.led()}


def _starred(point, bearing):
    a = math.radians(bearing)
    x, y, z = point
    return x * math.cos(a) + z * math.sin(a), y, z * math.cos(a) - x * math.sin(a)


def _hosed(name):
    """The places a lead of the supply's goes by in the hose, from its pipe's mouth to over its lug; none, another's."""
    if name not in CORED:
        return ()
    (run, high), off, z = RUN, CORED[name], board_parts.SUPPLY[list(CORED).index(name)][1]
    (clears, *lies) = OVER_LUG
    return (*((run + out, high + up + off, at) for out, up, at in BY), (run + clears[0], high + clears[1] + off, z + clears[2]), *((run + out, high + up, z + at) for out, up, at in lies))


def lined(name):
    """A lead's line, end to end: its two terminals, between them the places it is laid by (`heli_leads`) and those in the hose."""
    at, (_net, one, other) = terminals(), LEADS[name]
    return [at[one], *lead_rows.WAYS[name], *_hosed(name), at[other]]


def hosed(name):
    """How much of a lead's end lies in the hose, mm."""
    line = [*_hosed(name), terminals()[LEADS[name][2]]]
    return sum(math.dist(p, q) for p, q in zip(line, line[1:]))


def _bent(points):
    """(its places, its ways) of a lead's line, a spline through `points`: one wherever that has turned TURNED on, mm."""
    import cadquery as cq
    import numpy as np
    line: Any = cq.Edge.makeSpline([cq.Vector(*(float(v) for v in p)) for p in points])
    share = np.linspace(0.0, 1.0, max(FINE, int(line.Length())))
    at, way = (np.array([told(float(u)).toTuple() for u in share]) for told in (line.positionAt, line.tangentAt))
    turned = np.concatenate([[0.0], np.cumsum(np.arccos(np.clip((way[1:] * way[:-1]).sum(axis=1), -1.0, 1.0)))])
    keep = np.unique(np.concatenate([[0], np.searchsorted(turned, np.arange(TURNED, turned[-1], TURNED)), [len(share) - 1]]))
    return at[keep], way[keep]


def _faced(at, way, r, sides):
    """A lead laid of flat facets through the places `at` on its ways: a kernel builds it at once, where a sweep of circles took its time or failed."""
    import cadquery as cq
    import numpy as np
    side, rings = np.cross(way[0], np.eye(3)[np.abs(way[0]).argmin()]), []
    round_ = math.tau * np.arange(sides) / sides
    for p, t in zip(at, way):
        side = side - (side @ t) * t                                     # carried along, not turned by the bends
        side = side / np.linalg.norm(side)
        rings.append(p + r * (np.cos(round_)[:, None] * side + np.sin(round_)[:, None] * np.cross(t, side)))
    return cq.Workplane('XY').add(honeycombs.cq_loft(np.array(rings) / hs.MM))


def _cable(name):
    return _faced(*_bent(lined(name)), THICK[name], SIDED)


def loose():
    """[what is wrong with how it is joined]."""
    at, out, net_of = terminals(), [], {}
    for name, (net, *ends) in LEADS.items():
        for end in ends:
            if end not in at:
                out.append('%s ends at %s, that is no terminal' % (name, end))
            elif net_of.setdefault(end, net) != net:
                out.append('%s joins %s and %s' % (end, net_of[end], net))
    return out + ['no lead comes to %s' % end for end in at if end not in net_of]


def _plug():
    """The plug between the packs and the board, its two halves together."""
    (x, y, z), (across, up, along) = PLUG, PLUG_SIZE
    return hs.joined(hs.block((x - 0.5 * a, x + 0.5 * a), at, (z - 0.5 * b, z + 0.5 * b), 1.0) for a, b, at in ((across, along, (y, y + up)), (across + PLUG_LIP, along + PLUG_LIP, (y - up, y))))


def _lugs(what):
    """The board's lugs, or their boots of a pole or a phase."""
    out = []
    for pole, at in zip(POLED_AT, board_parts.SUPPLY):
        out.append((pole, at, (1.0, 0.0), OUTS[pole]))
    out += [(ink, at, (0.0, -1.0), reach) for at, (ink, reach) in zip(board_parts.PHASES, PHASED)]
    if what == 'lugs':
        return hs.joined(hung(solid) for _name, at, way, reach in out for solid in (board_solid.lug(at, way, reach)[0], board_solid.screw(at, board_solid.SCREWED + board_solid.TUBE - board_solid.BARE)))
    return hs.joined(hung(board_solid.boot(at, way, reach)) for name, at, way, reach in out if name == what)


def _pipes():
    """The hose's black pipes: over the supply's two lugs a stub down for each, at its other end over the rail and in."""
    (x, y), aft = RUN, HOSED[0]
    spots = [z for _x, z in board_parts.SUPPLY]
    out = hs.bent([(x, y, min(spots) - HOSE), (x, y, aft)], HOSE + PIPE)
    for z in spots:
        out = out.union(hs.bar((x, y, z), (x, y - HOSE - 3.0, z), CORE + STUB))
    out = out.cut(hs.bent([(x, y, min(spots) - HOSE), (x, y, aft + hs.THROUGH)], BORED))
    for z in spots:
        out = out.cut(hs.bar((x, y, z), (x, y - hs.ALL, z), CORE + STUB_ROOM)).cut(hs.ball((x, y, z), HOSE - BENT_IN))
    past = [OVER[0][:2] + (OVER[0][2] - hs.THROUGH,), *OVER[1:-1], tuple(b + BORED_ON * (b - a) for a, b in zip(*OVER[-2:]))]
    return out.add(hs.bent(OVER, HOSE + PIPE).cut(hs.bent(past, BORED)))


def _hose(crest):
    (x, y), (aft, ahead) = RUN, HOSED
    crests, valleys = cabled.hose((x, y, aft), (x, y, ahead), HOSE)
    bore = hs.bar((x, y, 0.0), (x, y, hs.ALL), BORED)
    return hs.joined(crests.newObject([crest_]).cut(valleys) for crest_ in crests.vals()) if crest else valleys.cut(bore)


def _supply():
    half, high, along = SUPPLY
    return hs.block((-half, half), (_bed() - high, _bed()), along, 1.0)


def _box(ink):
    """The boxes under the tray of one ink."""
    out = []
    for name, (own, solid) in craft_boxes.laid((0.0, 0.0, 0.0)).items():
        if own == ink:
            out.append(solid.translate(_stood((0.0, 0.0, 0.0))) if name.startswith('controller') else solid.rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 180.0).translate((0.0, _bed(), BED)))
    return hs.joined(out)


def _some(names):
    return hs.joined(_cable(name) for name in names)


def _pair(k):
    """One wire of the bus's pair, wound about the other a turn each `cabled.LAY`, its end `k` half a turn off."""
    import numpy as np
    at, way = _bent(lined('bus'))
    far = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(at, axis=0), axis=1))])
    step = np.linspace(0.0, far[-1], int(WOUND * far[-1] / cabled.LAY))
    at, way = (np.stack([np.interp(step, far, rows[:, j]) for j in range(3)], 1) for rows in (at, way))
    side, out = np.cross(way[0], (0.0, 1.0, 0.0)), []
    for p, t, on in zip(at, way / np.linalg.norm(way, axis=1)[:, None], step):
        side = side - (side @ t) * t
        side = side / np.linalg.norm(side)
        a = math.tau * on / cabled.LAY + math.pi * k
        out.append(p + PAIR * (math.cos(a) * side + math.sin(a) * np.cross(t, side)))
    out = np.array(out)
    ways = np.gradient(out, axis=0)
    return _faced(out, ways / np.linalg.norm(ways, axis=1)[:, None], PAIRED * PAIR, PAIR_SIDES)


_POLED = {'plus': 'red', 'minus': 'black'}
PARTS = {
    'link plug': (_plug, INKS['amber'], KG['plug']), 'link plus': (lambda: _some(['pack plus', 'link plus']), INKS['red'], 0.3 * KG['hose']),
    'link minus': (lambda: _some(['pack minus', 'link minus']), INKS['black'], 0.3 * KG['hose']), 'link series': (lambda: _cable('series'), INKS['red'], 0.1 * KG['hose']),
    'hose': (lambda: _hose(True), INKS['hose'], 0.1 * KG['hose']), 'hose deep': (lambda: _hose(False), INKS['hose deep'], 0.1 * KG['hose']), 'hose pipes': (_pipes, INKS['pipe'], 0.1 * KG['hose']),
    'lugs': (lambda: _lugs('lugs'), INKS['tin'], 0.6 * KG['lugs']),
    **{'boot ' + name: (lambda name=name: _lugs(name), INKS[ink], 0.08 * KG['lugs']) for name, ink in (*_POLED.items(), *((ink, ink) for ink, _reach in PHASED))},
    'phase leads': (lambda: _some(['phase ' + name for name in 'UVW']), INKS['phase'], KG['phases']),
    **{'fed ' + pole: (lambda pole=pole: _cable('fed ' + pole), INKS[ink], 0.1 * KG['thin']) for pole, ink in _POLED.items()},
    'servo leads': (lambda: _some([*SERVOS, 'servo volts', 'throttle']), INKS['lead'], 0.4 * KG['thin']), 'eye lead': (lambda: _cable('eyes'), INKS['black'], 0.1 * KG['thin']),
    'bus yellow': (lambda: _pair(0), INKS['yellow'], 0.1 * KG['thin']), 'bus brown': (lambda: _pair(1), INKS['brown'], 0.1 * KG['thin']), 'aerials': (lambda: _some(AERIALS), INKS['black'], 0.1 * KG['thin']),
    'servo supply': (_supply, INKS['case'], KG['supply']),
    **{'box ' + ink: (lambda ink=ink: _box(ink), INKS[ink], share * KG['boxes']) for ink, share in (('case', 0.7), ('plug', 0.08), ('label', 0.02), ('mask', 0.12), ('chip', 0.08))}}
