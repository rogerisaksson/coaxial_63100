"""A mirror node opened as one nears it: its parts in a frame, the data through them, what each uses.

The mirror (atlas/mirror.py) draws a node of the tree as its sign and its name. Nearer, one holding parts
opens where its frame fits clear of all else (`scale`): its children the data passes through
(tools/dev/atlas_flow.py) and those they use - the atlas's imports, includes and names, the used one's data
into its user -, each hung from the nearest already in it, laid in columns as the wire is (schematic.wire);
its ports on its frame where its lanes meet it - left and right on its row, top and bottom on its column -,
the data on through them to the part that takes it (`nest`). An open node's parts open in turn: a layer its
folders, a folder its files (`opened`). A node's sign says what it is (SIGNS): an estimator, the robot's eyes,
senses, law and drives, the world, the wire, the board, a process, what wears.
"""
import math

from terminal.views.atlas import detail, scene, schematic
from terminal.views.atlas.nest import box as box_of, nest
from tools.dev.atlas_tree import FILE

#: A node's sign by the first word of its path naming what it is, its own name first: an estimator or an
#: observer, the robot's eyes, senses, law and drives, the world, the wire, the board, a process, what
#: wears; a dot for the rest.
SIGNS = tuple((word, sign) for sign, words in (
    ('\u25c8', 'ekf estimat observ kalman filter'), ('\u25c9', 'eye sight registry vision camera'),
    ('\u25ce', 'sens edge grip felt imu angle adc thermal'),
    ('\u2394', 'law modal se2 latent impedance stack wrench chain ctrl'), ('\u229b', 'motion drive motor gate pwm power'),
    ('\u2295', 'world twin physics'), ('\u2301', 'wire comm link uart protocol shtp cmd'), ('\u25a3', 'board'),
    ('\u27f3', 'process worker'), ('\u29d6', 'wear watch identify')) for word in words.split())
#: The way out of an open node's port (nest.PORTS): left, right, up, down.
OUTWARD = {-1: (-1, 0), -2: (1, 0), -3: (0, -1), -4: (0, 1)}


def sign(tree, node):
    """`node`'s sign (SIGNS): of its path's parts, its own first, the first holding a word that names one."""
    for part in reversed(tree.id[node].lower().rstrip('/').split('/')):
        for word, glyph in SIGNS:
            if word in part:
                return glyph
    return '\u25cf'


def _clear(spot, box, thing, off=((0, 0), (0, 0))):
    """The least zoom from which a frame `box` (left, right, up, down) about `spot` is clear of a thing: `thing` (low,
    high) zoomed, `off` (low, high) beside it not."""
    (nx, ny), (left, right, up, down), (lo, hi), (olo, ohi) = spot, box, thing, off
    ways = ((lo[0] - nx, right - olo[0]), (nx - hi[0], left + ohi[0]), (lo[1] - ny, down - olo[1]), (ny - hi[1], up + ohi[1]))
    return min(max(h / g, 0.0) if g > 0 else 0.0 if g == 0 and h < 0 else math.inf for g, h in ways)


def _halfway(ahead, box, other):
    """The zoom from which two frames, `box` and `other`, `ahead` (across, down) cells from one another, each keep
    within half the way between: across or down, as both take the same way."""
    (ax, ay), (left, right, up, down), (ml, mr, mu, md) = ahead, box, other
    ways = [max(right if ax > 0 else left, ml if ax > 0 else mr) / abs(ax)] if ax else []
    ways += [max(down if ay > 0 else up, mu if ay > 0 else md) / abs(ay)] if ay else []
    pick = min(range(len(ways)), key=lambda i: ways[i])
    return 2 * ((right if ax > 0 else left) / abs(ax) if ax and pick == 0 else (down if ay > 0 else up) / abs(ay))


def _of_lanes(level, node, box):
    """The zooms from which `node`'s frame is clear of each piece of `level`'s lanes but where one meets it."""
    marks, need = level['marks'], []
    for a, b, corners, *_rest in level['lanes']:
        points = [(marks[a], (corners[0][0] - marks[a][0], corners[0][1] - marks[a][1]))] \
            + [(c, (0, 0)) for c in corners[1:-1]] + [(marks[b], (corners[-1][0] - marks[b][0], corners[-1][1] - marks[b][1]))]
        for i, ((p, op), (q, oq)) in enumerate(zip(points, points[1:])):
            if not (i == 0 and a == node or i == len(points) - 2 and b == node):
                need.append(_clear(marks[node], box, _spanned(p, q), _spanned(op, oq)))
    return need


def _spanned(p, q):
    """(low, high): the corners of the box that holds the cells `p` and `q`."""
    return (min(p[0], q[0]), min(p[1], q[1])), (max(p[0], q[0]), max(p[1], q[1]))


def scale(level, node, boxes):
    """The zoom over `level`'s cells - terminal cells to one of them - from which `node`'s frame, its box
    (`boxes` {node: (left, right, up, down) terminal cells from where it is}) clear about it, keeps clear of
    every other node's sign and name, of every lane but where one meets it, of `level`'s own frame, and within
    half the way to a node beside it that opens too, across or down whichever lets the two open sooner, so no
    two frames meet; a zoom key's step at least, inf where it never does."""
    spot, box, need = level['marks'][node], boxes[node], [scene.ZOOM]
    for m, at in level['marks'].items():
        if m != node and m >= 0:
            dx, dy = level['named'].get(m, (2, 0))
            need += [_clear(spot, box, (at, at)),
                     _clear(spot, box, (at, at), ((dx, dy), (dx + len(level['own'][m]) - 1, dy)))]
            if m in boxes:
                need.append(_halfway((at[0] - spot[0], at[1] - spot[1]), box, boxes[m]))
    need += _of_lanes(level, node, box)
    if level.get('frame'):
        x0, y0, x1, y1 = level['frame']
        need += [_clear(spot, box, edge) for edge in (((x0, y0), (x1, y0)), ((x0, y1), (x1, y1)),
                                                      ((x0, y0), (x0, y1)), ((x1, y0), (x1, y1)))]
    return max(need)


def _anchored(level, n, inner, boxes):
    """`inner`, the nest of `level`'s node `n`, laid where the node is from the column it opens soonest by: each bound
    on it falls or rises as that column goes right, so coarse, then fine."""
    (x0, _y0, x1, _y1), cy = inner['frame'], inner['anchor'][1]

    def soon(c):
        return scale(level, n, {**boxes, n: box_of(inner, c)}), abs(2 * c - x0 - x1)
    step = max(1, (x1 - x0) // 16)
    cx = min(range(x0, x1 + 1, step), key=soon)
    cx = min(range(max(x0, cx - step + 1), min(x1, cx + step - 1) + 1), key=soon)
    inner['anchor'], inner['box'] = (cx, cy), box_of(inner, cx)


def _laid(level):
    """The nests of `level`'s nodes that hold parts laid in it, `scale` each, `origin` and `unit`."""
    for node in level['marks']:
        if node >= 0 and level['tree'].kind[node] < FILE:
            level['nests'][node] = nest(level, node)
    inners = {n: inner for n, inner in level['nests'].items() if inner}
    boxes = {n: inner['box'] for n, inner in inners.items()}
    for n, inner in inners.items():
        _anchored(level, n, inner, boxes)
    boxes = {n: inner['box'] for n, inner in inners.items()}
    (ox, oy), (ax, ay), unit = level['origin'], level['anchor'], level['unit']
    for n, inner in inners.items():
        inner['scale'] = scale(level, n, boxes)
        inner['origin'] = (ox + (level['marks'][n][0] - ax) * unit, oy + (level['marks'][n][1] - ay) * unit)
        inner['unit'] = unit / inner['scale']


def opened(mirror, z):
    """[(nest, terminal cells to one of its cells)] the nodes open at zoom `z` (terminal cells to a cell of
    the mirror), the outer before those in it: one holding parts opens from its `scale`, a level's all laid
    (`nest`) once the zoom is a key's step in, then their scales with each other's frames known."""
    out = []

    def walk(level, near):
        if near < scene.ZOOM:
            return
        if not level['nests']:
            _laid(level)
        for node in sorted(level['nests']):
            inner = level['nests'][node]
            if inner and near >= inner['scale']:
                out.append((inner, near / inner['scale']))
                walk(inner, near / inner['scale'])
    walk(mirror, z)
    return out


def _gate(inner, at, lane, toward):
    """An open node's port its lane meets it by, out, along its margin: (the way in from `toward`, the cell in the
    frame beside the port); `inner` its nest, `at` {cell: where it is drawn}."""
    g = inner['ports'][lane]
    (px, py), (ox, oy) = at[inner['port'][g]], OUTWARD[g]
    return [(px, py), (px + ox, py + oy), (toward[0], py + oy) if oy else (px + ox, toward[1])], (px - ox, py - oy)


def _end(at, mark, cell):
    """A lane's end where it stands from its node's sign `mark`, in the terminal's cells."""
    sx, sy = at[mark]
    return sx + cell[0] - mark[0], sy + cell[1] - mark[1]


def _routed(level, at, opened):
    """`level`'s lanes as schematic.laid takes them, an open node's met at its port; `at` {a level: {cell: where it is
    drawn}}, `opened` {node: its nest}."""
    pos, marks, lanes = at[id(level)], level['marks'], []
    for a, b, cs, ink, into, out, heavy in level['lanes']:
        route = [_end(pos, marks[a], cs[0])] + [pos[c] for c in cs[1:-1]] + [_end(pos, marks[b], cs[-1])]
        ends = [pos[marks[a]], pos[marks[b]]]
        if a in opened:
            (start, ends[0]) = _gate(opened[a], at[id(opened[a])], (a, b), route[1])
            route = start + route[1:]
        if b in opened:
            (stop, ends[1]) = _gate(opened[b], at[id(opened[b])], (a, b), route[-2])
            route = route[:-1] + stop[::-1]
        lanes.append((*ends, route, ink, into, out, heavy))
    return lanes


def _own_words(mirror, at, opened):
    """(the mirror's own texts, its slots - an open node's at the port its lane meets it by) as drawn."""
    pos, hidden, slots = at[id(mirror)], {mirror['marks'][n] for n in opened}, []
    texts = [(pos[(x, y)][0] + dx, pos[(x, y)][1] + dy, text, ink, node)
             for x, y, dx, dy, text, ink, node in mirror['texts'] if (x, y) not in hidden]
    for x, y, dx, dy, k, d, way in mirror['slots']:
        a, b = mirror['lanes'][k][:2]
        inner = opened.get(b if d == 0 else a)
        sx, sy = at[id(inner)][inner['port'][inner['ports'][(a, b)]]] if inner else pos[(x, y)]
        slots.append((sx + dx, sy + dy, way, k, mirror['said'][k], d))
    return texts, slots


def _framed(level, pos, opened, cols, rows):
    """An open node's texts: its frame, broken at its ports, its sign and name on top, its parts not open."""
    tree, (x0, y0), (x1, y1) = level['tree'], pos[level['frame'][:2]], pos[level['frame'][2:]]
    gates, up, node = {pos[c] for c in level['port'].values()}, level['up'], level['node']
    frame = [((x0, y0), '\u256d'), ((x1, y0), '\u256e'), ((x0, y1), '\u2570'), ((x1, y1), '\u256f')] \
        + [((x, y), '\u2500') for x in range(max(x0 + 1, 0), min(x1, cols)) for y in (y0, y1)] \
        + [((x, y), '\u2502') for y in range(max(y0 + 1, 0), min(y1, rows)) for x in (x0, x1)]
    texts = [(x, y, ch, scene.NAME_DIM, None) for (x, y), ch in frame if (x, y) not in gates]
    texts += [(x0 + 2, y0, ' ', scene.NAME_DIM, None), (x0 + 3, y0, sign(tree, node), up['inks'][node], node),
              (x0 + 4, y0, ' ', scene.NAME_DIM, None), (x0 + 5, y0, up['own'][node] + ' ', scene.NAME, node)]
    for n in level['own']:
        if n not in opened:
            (sx, sy), (dx, dy) = pos[level['marks'][n]], level['named'][n]
            texts += [(sx, sy, sign(tree, n), level['inks'][n], n), (sx + dx, sy + dy, level['own'][n], scene.NAME, n)]
    return texts


def _spots(texts):
    """{node: (its sign's cell, its name's cells)} of the `texts` drawn."""
    spots = {}
    for x, y, text, _ink, node in texts:
        if node is not None:
            got, name = spots.get(node, (None, []))
            spots[node] = ((x, y), name) if got is None else (got, [(x + k, y) for k in range(len(text.rstrip()))])
    return spots


def _come_out(cells, levels, at):
    """The `cells` of each open node of `levels` out of the background over a zoom key's step."""
    for level, near in levels:
        if near < scene.ZOOM:
            (x0, y0), (x1, y1), ink = at[id(level)][level['frame'][:2]], at[id(level)][level['frame'][2:]], detail.faded(near)
            cells.update({c: (ch, ink) for c, (ch, _i) in cells.items() if x0 <= c[0] <= x1 and y0 <= c[1] <= y1})


def composed(mirror, levels, places, cols, rows):
    """mirror.laid's and its flows drawn (mirror._kept: `levels` [(level, its zoom)], `places` their cells
    where the camera puts them): every level drawn at once - the mirror's, then each open node's frame (its
    sign and name on top, its ports where its lanes meet it, the lanes outside ending on them through its
    margin) and its parts within -, each open node's out of the background over a zoom key's step."""
    at = {id(level): dict(zip(level['anchors'], zip(c.tolist(), r.tolist()))) for (level, _n), (c, r) in zip(levels, places)}
    lanes, keys, said, texts, slots, flows = [], [], [], [], [], []
    for level, _near in levels:
        opened = {n: inner for n, inner in level['nests'].items() if inner and id(inner) in at}
        lanes += _routed(level, at, opened)
        mine = [k if level is mirror else (id(level), k) for k in range(len(level['lanes']))]
        keys += mine
        said += level['said']
        flows += [(mine[k], forward, level['lanes'][k][1 if forward else 0]) for k, forward in level['dots']]
        if level is mirror:
            own, slots = _own_words(mirror, at, opened)
            texts += own
        else:
            texts += _framed(level, at[id(level)], opened, cols, rows)
    cells, paths, runs = schematic.laid(lanes, [t[:4] for t in texts], cols, rows)
    spots, framed_ = _spots(texts), {level['node'] for level, _n in levels[1:]}   # an open node's brief none: it is its frame
    words = detail.detailed(mirror, cells, list(zip(keys, said)), runs, slots,
                            {n: s for n, s in spots.items() if n not in framed_}, cols - mirror['beside'], rows=rows)
    _come_out(cells, levels[1:], at)
    return cells, dict(zip(keys, paths)), spots, words, flows
