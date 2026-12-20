"""The atlas's mirror world laid: the nodes a flow joins, their lanes, signs and words, in cells.

What atlas/mirror.py draws, its head saying how it reads: `mirrored` lays the loop and the wire
(atlas/schematic.py) of the flows between the nodes the tree names, side by side or one over the other.
"""
import math
from typing import Any

from terminal.views.atlas import detail, nested, scene, schematic
from terminal.views.atlas.nest import INKS, made as _made, names as _names
from tools.dev import atlas_flow
from tools.dev.atlas_tree import LAYERS

#: The flow world in the world: how far under the trunk's foot its plane stands; a terminal cell's width
#: there, world units - a row two of them, braille's dots square, a cell two across and four down; the loop
#: and the wire apart, cells.
DEPTH, CELL, APART = 6.0, 0.1, 6
#: The kind of a flow that comes back (INKS).
BACK = len(INKS) - 1


def _passing(tree, named, flow):
    """({(from, to, kind): [what passes]}, [the pass's stages in order]) of `flow`, its ends taken to the nearest
    of `named`."""
    passed, stages = {}, []
    for a, b, kind, label in flow:
        a, b = scene.shown_of(tree, named, a), scene.shown_of(tree, named, b)
        if a >= 0 and b >= 0 and a != b:
            passed.setdefault((a, b, kind), []).append(label)
            stages += [n for n in (a, b) if kind == 0 and n not in stages]
    return passed, stages


def _lane_of(a, b, links, *, index, hung, depth):
    """The lane (from, to) a flow a to b runs on: the loop's, a hung stage's, one laid already, else the wire's left
    to right; `index` {the loop's stage: its place}, `hung` (schematic.hanging), `depth` {the wire's: its column}."""
    n, both = len(index), a in index and b in index
    if both and (index[b] - index[a]) % n == 1:
        return a, b
    if both and n > 2 and (index[a] - index[b]) % n == 1:
        return b, a
    if a in hung and hung[a][0] == b:
        return b, a
    if (a in index or a in hung) and (b in index or b in hung):
        return (b, a) if (b, a) in links else (a, b)
    return (a, b) if depth.get(a, -1) < depth.get(b, -1) else (b, a)


def _linked(tree, named, passed, **place):
    """({lane: ([what goes its way], [what comes back])}, [(a, b, kind, text, lane, where made)]): each flow of
    `passed` on the lane it runs (`_lane_of`, `place` its stages'), laid a to b."""
    made, took = {label: _made(tree, node) for label, node in atlas_flow.makers(tree).items()}, atlas_flow.takers(tree)
    links, flows = {}, []
    for (a, b, kind), labels in sorted(passed.items()):
        words = sorted(set(labels))
        text, by = ', '.join(words), ', '.join(sorted({made[w] for w in words if made.get(w)}))
        told = [(w, made[w], detail.took(tree, [t for t in took.get((kind, w), ())
                                                if t >= 0 and scene.shown_of(tree, named, t) == b]))
                if w in made else (w, None, None) for w in words]   # each word, where it is made and taken
        key = _lane_of(a, b, links, **place)
        links.setdefault(key, ([], []))[key != (a, b)].append((kind, text, told))
        flows.append((a, b, kind, text, key, by))
    return links, flows


def _placed(ring, wire, room):
    """(the ring's corner, the wire's, (width, height), the panel's kept room) of a ring and a wire (width, height)
    each: side by side or the loop over the wire, beside the panel where it fits, else on the whole width."""
    (rw, rh), (ww, wh), (cols, rows, beside) = ring, wire, room
    gap = APART if rw and ww else 0
    shapes = {True: (rw + gap + ww, max(rh, wh)), False: (max(rw, ww), rh + 2 + wh)}
    side, beside = next(((s, p) for p in (beside, 0) for s in (True, False)
                         if shapes[s][0] + p <= cols and shapes[s][1] <= rows), (True, 0))
    width, height = shapes[side]
    ro, wo = ((0, (height - rh) // 2), (rw + gap, (height - wh) // 2)) if side \
        else (((width - rw) // 2, 0), ((width - ww) // 2, rh + 2))
    return ro, wo, (width, height), beside


def _moved(corner, marks, routes):
    """`marks` {node: cell} and `routes` [(a, b, corners, heavy)] laid from (0, 0) put at `corner`."""
    x0, y0 = corner
    return ({k: (x + x0, y + y0) for k, (x, y) in marks.items()},
            [(a, b, [(x + x0, y + y0) for x, y in cs], heavy) for a, b, cs, heavy in routes])


def _inked(way):
    """The ink of what goes one `way` of a lane: what comes back's, else its first kind's; None of nothing."""
    kinds = [kind for kind, _s, _t in way]
    return (INKS[BACK] if BACK in kinds else INKS[kinds[0]]) if kinds else None


def _reaching(marks, names, flows, lit):
    """({node: its flows [(arrow, what, the other's name, where made)]}, {node: the flows the lit reach it by}, {node:
    those it reaches the lit by}) of `flows` (`_linked`)."""
    rings, out, into = {nd: [] for nd in marks}, {}, {}
    for a, b, kind, text, _key, by in flows:
        arrows = ('\u21ba', '\u21ba') if kind == BACK else ('\u2192', '\u2190')
        rings[a].append((arrows[0], text, names[b], by))
        rings[b].append((arrows[1], text, names[a], by))
        if b in lit and a not in lit:
            into[a] = into.get(a, 0) + 1
        elif a in lit and b not in lit:
            out[b] = out.get(b, 0) + 1
    return rings, out, into


def _worded(tree, focus, marks, inks, named, *, keys, own):
    """The words [(x, y, across, down, text, ink, node)]: each node's sign, then its key in the keys' ink, as the tree
    writes it, and its name."""
    texts = [(*marks[nd], 0, 0, nested.sign(tree, nd), inks[nd], nd) for nd in inks]
    for nd in inks:
        (dx, dy), key = named.get(nd, (2, 0)), keys.get(nd, '')
        texts += [(*marks[nd], dx, dy, key, scene.KEY, None)] if key else []
        texts.append((*marks[nd], dx + len(key) + bool(key), dy, own[nd], scene.TOLD if nd == focus else scene.NAME, nd))
    return texts


def _world(cell, width, height):
    """Where the cell `cell` of a flow world `width` by `height` stands in the world."""
    return ((cell[0] + 0.5 - width / 2) * CELL, -DEPTH - (2 * cell[1] + 1 - height) * CELL, 0.0)


def _flat(nodes, at, inks, lit):
    """The nodes' dots as `scene.picture` reads them, none of its own names, all in focus."""
    from coaxial.model.blocks import numpy as np
    return {'nodes': np.array(nodes, np.intp), 'pos': np.array([at[nd] for nd in nodes], float).reshape(-1, 3),
            'disc': np.zeros(len(nodes)), 'ink': np.array([inks[nd] for nd in nodes], np.uint8), 'lit': lit,
            'from': np.zeros((0, 3)), 'to': np.zeros((0, 3)), 'segink': np.zeros(0, np.uint8), 'thick': np.zeros(0, bool)}


def _lanes(links, routes, marks):
    """[(a, b, corners, ink, head in, head out, heavy)] of `routes`, and any lane of `links` left: from beside its
    left sign to beside its right one."""
    laid = {(a, b) for a, b, _cs, _h in routes}
    routes = routes + [(a, b, [(marks[a][0] + 1, marks[a][1]), (marks[b][0] - 1, marks[b][1])], False)
                       for a, b in links if (a, b) not in laid]
    return [(a, b, cs, _inked(links[(a, b)][0]) or _inked(links[(a, b)][1]), _inked(links[(a, b)][0]),
             _inked(links[(a, b)][1]), heavy) for a, b, cs, heavy in routes]


def _ring(loop, hung, links, names, index):
    """The loop laid (schematic.ring), its chords the lanes across it and each lane told by what passes; nothing of
    none."""
    def said(a, b):
        return tuple(', '.join(('\u21ba ' if kind == BACK else '') + s for kind, s, _t in way)
                     for way in links.get((a, b), ((), ())))
    if not loop:
        return {}, {}, [], [], (0, 0)
    chords = [k for k in links if k[0] in index and k[1] in index and (index[k[1]] - index[k[0]]) % len(loop) != 1]
    return schematic.ring(loop, hung, chords, said, names)


def mirrored(placed, flow, room, kin=(), keys=None, reach=None):
    """The flow world of the scene `placed` (show_atlas.placed) for a drawing `room` (cols, rows, the panel's
    width) - side by side or the loop over the wire, beside the panel where either fits (`beside` the room
    kept for it), else on the whole width -, mirror.py's head; its nodes those the tree names at the node
    open - its children `kin`, those above it, the layers -, a flow's ends taken to the nearest of them,
    each named as the tree names it, its key (`keys` {node: its key}) before; kept to the files `reach`
    holds where it holds any (atlas/apps.py: a page's), flows and parts. `marks` {node: its sign's
    cell}, `lanes` [(a, b, corners, ink, head in, head out, heavy)], `texts` [(x, y, across, down, text, ink,
    node)] - each by a cell and its offset in the terminal's cells, `node` the one it names -, in its cells;
    `said` [(what goes a to b, what comes back)] a lane, each [(kind, [(word, where it is made, where it is
    taken)])] - a command's none -, `slots` where a hung stage's lane is written (schematic.ring), in its
    cells, by lane; `dots` [(lane, forward)] a flow; its nodes' dots as `scene.picture` reads them (`flat`, none
    of its own names, all in focus), `anchors` the cells the camera places; `flows_out` and `flows_in` {node:
    flows} the chosen node's flows reach and come from; `rings` {node: its flows [(arrow, what passes, the name
    at the other end, where it is made)]}; `loop` the loop's stages in order; `center` and `extent`; a level
    its nodes open in (atlas/nested.py): `own`, `named`, `inks`, `owner`, `flow`, `nests`."""
    tree, focus, keys = placed['tree'], placed['focus'], keys or {}
    named = set(kin) | set(scene.chain(tree, focus)) | set(range(len(LAYERS)))
    lit = _lit(tree, named, focus)
    flow = _of_reach(flow, reach)
    laid = _laid_out(tree, named, flow, room, keys)
    marks, names, flows, (width, height) = laid['marks'], laid['own'], laid.pop('flows'), laid['extent']
    rings, out, into = _reaching(marks, names, flows, lit)
    nodes = sorted(marks, key=lambda nd: (nd != focus, nd not in lit, nd))
    inks = {nd: _node_ink(nd, focus, lit, out, into) for nd in nodes}
    plain, which = laid.pop('plain'), laid.pop('which')
    texts = _worded(tree, focus, marks, inks, laid['named'], keys=keys, own=plain)
    at = {nd: _world(c, width, height) for nd, c in marks.items()}
    return {**placed, 'at': at, 'out': {}, 'into': {}, 'flows_out': out, 'flows_in': into, 'rings': rings, 'faint': [],
            'flat': _flat(nodes, at, inks, lit), **laid, 'texts': texts,
            'anchors': _anchors(laid['lanes'], marks, texts + laid['slots']),
            'dots': [(which[key], key == (a, b)) for a, b, _k, _s, key, _by in flows], 'groups': ((), ()),
            'field': math.inf, 'center': (0.0, -DEPTH, 0.0), 'kept': {}, 'inks': inks, 'flow': flow,
            'owner': lambda n, _out=True: scene.shown_of(tree, named, n), 'origin': (0.0, 0.0), 'anchor': (0, 0), 'unit': 1.0,
            'nests': {}, 'reach': reach}


def _lit(tree, named, focus):
    """Those of `named` the node `focus` holds, itself among them; none at the trunk."""
    return {n for n in named if focus in scene.chain(tree, n)} if focus >= 0 else set()


def _of_reach(flow, reach):
    """`flow`'s between two files `reach` holds, all of it where that is None."""
    return [f for f in flow if reach is None or f[0] in reach and f[1] in reach]


def _laid_out(tree, named, flow, room, keys) -> dict[str, Any]:
    """The loop and the wire of `flow` laid in `room`: `mirrored`'s `loop`, `marks`, `lanes`, `said`, `slots`, `extent`,
    `beside`, `own` and `named`; besides `flows` (`_linked`), `which` {lane: its place}, `plain` {node: its name, no key
    before}."""
    passed, stages = _passing(tree, named, flow)
    loop, hung, among = _stages(passed, stages)
    own, index = _names(tree, set(loop) | set(hung) | set(among)), {s: k for k, s in enumerate(loop)}
    names = {nd: ('%s %s' % (keys[nd], name) if nd in keys else name) for nd, name in own.items()}
    asks = [(a, b) for a, b, kind in passed if kind != BACK and a in among and b in among]
    depth = schematic.depths(among, asks)
    links, flows = _linked(tree, named, passed, index=index, hung=hung, depth=depth)
    rmarks, rnamed, rroutes, rslots, ring = _ring(loop, hung, links, names, index)
    wmarks, wroutes, wire = schematic.wire(among, [k for k in links if k[0] in depth and k[1] in depth], asks, names) \
        if among else ({}, [], (0, 0))
    ro, wo, extent, beside = _placed(ring, wire, room)
    (rmarks, rroutes), (wmarks, wroutes) = _moved(ro, rmarks, rroutes), _moved(wo, wmarks, wroutes)
    marks = {**rmarks, **wmarks}
    lanes = _lanes(links, rroutes + wroutes, marks)
    which = {lane[:2]: k for k, lane in enumerate(lanes)}
    return {'loop': loop, 'marks': marks, 'lanes': lanes, 'said': _carried(links, lanes),
            'slots': [(x + ro[0], y + ro[1], dx, dy, which[lane], d, grows) for x, y, dx, dy, lane, d, grows in rslots],
            'extent': extent, 'beside': beside, 'own': names, 'named': _offsets(marks, rnamed), 'flows': flows,
            'which': which, 'plain': own}


def _offsets(marks, named):
    """{node: where its name stands from its sign}: the ring's, else beside it."""
    return {nd: named.get(nd, (2, 0)) for nd in marks}


def _stages(passed, stages):
    """(the loop's stages in order, {a stage off it: where it hangs}, [the nodes left to the wire]) of `passed`
    (`_passing`) and its pass's `stages`."""
    ahead = {(a, b) for a, b, kind in passed if kind == 0}
    home = {(a, b) for a, b, kind in passed if kind == BACK and a in stages and b in stages}
    loop = schematic.looped(stages, ahead | home, home)
    hung = schematic.hanging(loop, stages, ahead | home) if loop else {}
    return loop, hung, sorted({n for a, b, _k in passed for n in (a, b)} - set(loop) - set(hung))


def _node_ink(nd, focus, lit, out, into):
    """A node's ink: the chosen one's, one the lit reach or are reached by (the more of the two), a lit one's, else dim."""
    if nd == focus:
        return scene.OPEN
    if nd in out or nd in into:
        return scene.OUT if out.get(nd, 0) >= into.get(nd, 0) else scene.IN
    return scene.NODE if nd in lit else scene.EDGE


def _carried(links, lanes):
    """What each lane carries each way: [(kind, [(word, where made, where taken)])]."""
    return [tuple([(kind, t) for kind, _s, t in way] for way in links[(a, b)]) for a, b, *_rest in lanes]


def _anchors(lanes, marks, placed):
    """The cells the camera places: the lanes' corners, the signs, where each of the texts and slots `placed` hangs."""
    return sorted({c for lane in lanes for c in lane[2]} | set(marks.values()) | {(x, y) for x, y, *_t in placed})
