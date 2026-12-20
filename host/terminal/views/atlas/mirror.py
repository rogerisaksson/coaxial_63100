"""The atlas's mirror world: what flows between its files, drawn as a schematic of the data's way.

M turns the page to it: of the nodes the tree names at the node open - its children, those above it, the
layers -, those a flow joins (tools/dev/atlas_flow.py, a flow's ends taken to the nearest of them) and
nothing else, each written as the tree writes it, its key before, so the two match, laid out by the flow in
the terminal's own cells and drawn in box-drawing lines (atlas/schematic.py), knife sharp. Each word of the
pass is made by a function the tree holds, named beside it in the panel. The loop is a rectangle in heavy lines - of the pass
and what comes back through the world, the longest run back to where it began: its first half along the top
left to right, the rest back along the bottom, the last up the left side to the first; each stage its sign
on the line, its name inside, what passes written in the line on its way -, the rest of the pass hanging
straight off it, a flow across it inside it. The wire is columns left to right - the host's end, the
command handlers, the board's functions -, each node its sign and its name; its lanes run square along
tracks between the columns, a fan one track and its teeth, a lane past a column straight through it; where
nothing comes back the pass is columns too. A node's sign says what it is (SIGNS): the robot's eyes, senses,
law and drives, the world, the wire, the board. A lane carries both ways: a head where each of its
flows goes in. The camera faces it a world cell a terminal cell (`framed`), nearer as far as one likes, the
words beside what they name whatever the zoom; packets run every flow from its maker to its taker, the
taker's sign lit as one comes home (`drawn`); the node nearest the viewport (`middle`) is lit, named on top
and its flows listed in the panel at the right (`over`). Nearer, each lane tells more as it finds room in
its own run (`laid`, atlas/detail.py): the pass's words, then where each is made, then where it is taken;
the wire's asks and readings counted, then the commands; each node its brief - each out of the background
as its room grows by a zoom key's step.
"""
from terminal.views.atlas import leaves, nested, scene, schematic
from terminal.views.atlas.flowworld import CELL, DEPTH
from terminal.views.atlas.panel import fit

def framed(mirror, cols, rows):
    """(target, distance) facing the flow world on a drawing `cols` by `rows` cells, a world cell a terminal
    cell (CELL): its middle in the middle of the room left of the panel at the right where room was kept for
    it (`mirrored`'s `beside`) - one wider than the drawing from its left edge, where the loop begins and
    closes -, every world cell's middle in the middle of a terminal cell, whatever the sizes; the zoom's
    farthest, its words the size they are."""
    (x, y, z), (width, height), panel_ = mirror['center'], mirror['extent'], mirror['beside']
    across = (cols - width) / 2 - 1 if width > cols else (panel_ + (cols - width - panel_) % 2) / 2
    return (x + across * CELL, y + (rows - height) % 2 * CELL, z), scene.view(scene.camera(), cols, rows)['focal'] * CELL / 2


def laid(mirror, sight, cols, rows):
    """(cells {(col, row): (char, ink)}, {lane: its cells in order} - a mirror's lane by its index, an open
    node's by (its level, its index) -, {node: (its sign's cell, its name's cells)}, {(lane, way): (the level
    its writing shows, its cells)}): the schematic where `sight` (scene.view) puts its cells on a drawing
    `cols` by `rows` (schematic.laid) - a lane's ends and every word where they stand from what they name in
    the terminal's cells, only the cells between them spread by the zoom -, each node open at the zoom in its
    frame (atlas/nested.py), what each lane carries and each node's brief where they find room
    (atlas/detail.py) left of the panel's kept room; laid anew only where a cell of it moves."""
    return _kept(mirror, sight, cols, rows)[:4]


def zoom(mirror, sight):
    """Terminal cells to a cell of the mirror where `sight` (scene.view) faces it: 1 framed (`framed`)."""
    from coaxial.model.blocks import numpy as np
    ahead = float((np.array(mirror['center']) - np.array(sight['eye'])) @ np.array(sight['f']))
    return CELL * sight['focal'] / 2 / max(ahead, scene.NEAR)


def _cells(mirror, sight, at):
    """(cols, rows) of the terminal's cells where `sight` (scene.view) puts the mirror's cells `at` [(x, y)]."""
    from coaxial.model.blocks import numpy as np
    (width, height), (x, y) = mirror['extent'], np.asarray(at, float).reshape(-1, 2).T
    rel = np.stack(((x + 0.5 - width / 2) * CELL, -DEPTH - (2 * y + 1 - height) * CELL, 0 * x), 1) - np.array(sight['eye'])
    across, up, ahead = (rel @ np.array(sight[axis]) for axis in ('r', 'u', 'f'))
    ahead = np.maximum(ahead, scene.NEAR)
    return np.floor((sight['w'] / 2 + across * sight['focal'] / ahead) / 2).astype(np.intp), \
        np.floor((sight['h'] / 2 - up * sight['focal'] / ahead) / 4).astype(np.intp)


def _kept(mirror, sight, cols, rows):
    """`laid`'s, then [(lane, forward, the node it goes into)] each flow drawn: the nodes open at the zoom -
    terminal cells to a cell of the mirror - (nested.opened), each level's cells where `sight` puts them."""
    levels, places = [(mirror, 1.0)] + nested.opened(mirror, zoom(mirror, sight)), []
    for level, _near in levels:
        if 'anchors' not in level:   # a nest's: its lanes' corners, its marks, its frame's corners
            x0, y0, x1, y1 = level['frame']
            level['anchors'] = sorted({c for lane in level['lanes'] for c in lane[2]} | set(level['marks'].values())
                                      | {(x0, y0), (x1, y1)})
            mirror['rings'].update(level['rings'])
        (ox, oy), (ax, ay), unit = level['origin'], level['anchor'], level['unit']
        places.append(_cells(mirror, sight, [(ox + (x - ax) * unit, oy + (y - ay) * unit) for x, y in level['anchors']]))
    key = (tuple(c.tobytes() + r.tobytes() for c, r in places), tuple(id(level) for level, _n in levels), cols, rows)
    if key not in mirror['kept']:
        mirror['kept'] = {key: nested.composed(mirror, levels, places, cols, rows)}
    return mirror['kept'][key]


def dots(mirror, sight, cols, rows, now):
    """The cell the head of each flow's packet drawn is on at `now` (schematic.dot), on its lane as `laid`."""
    _cells_, paths, _spots, _said, flows = _kept(mirror, sight, cols, rows)
    return [schematic.dot(paths[k], forward, now, i) for i, (k, forward, _home) in enumerate(flows)]


def middle(mirror, _fell, sight, cols):
    """The node drawn nearest the middle of the room the schematic keeps (`room`), an open one's parts among
    them - its title's, its panel's and the one lit in it (`over`, show_atlas)."""
    rows, wide = sight['h'] // 4, cols - mirror['beside']
    spots = laid(mirror, sight, cols, rows)[2]
    near = {n: s for n, (s, _name) in spots.items() if n in mirror['rings'] and 0 <= s[0] < wide and 0 <= s[1] < rows}
    return min(near, key=lambda n: ((near[n][0] - wide / 2) ** 2 + (2 * near[n][1] - rows) ** 2, n), default=None)


def drawn(mirror, sight, cols, rows, now, mid=None):
    """{(col, row): (char, ink)}: the schematic as `laid`, each flow's packet at `now` bright (schematic.trail),
    a taker's sign lit as its packet comes home; the node `mid`'s sign in the chosen node's ink, its name bright."""
    cells, paths, spots, _said, flows = _kept(mirror, sight, cols, rows)
    cells = dict(cells)
    for i, (k, forward, home) in enumerate(flows):
        packet, arrived = schematic.trail(paths[k], forward, now, i)
        lit = packet + ([spots[home][0]] if arrived and home in spots else [])
        cells.update({cell: (cells[cell][0], scene.TOLD) for cell in lit if cell in cells})
    sign, name = spots.get(mid, (None, []))
    cells.update({cell: (cells[cell][0], scene.TOLD) for cell in name if cell in cells})
    cells.update({sign: (cells[sign][0], scene.OPEN)} if sign in cells else {})
    return cells


def over(mirror, sight, keyed, fell, cols, rows, taken=frozenset(), *, now=0.0):
    """{(col, row): (char, ink)}: the schematic at `now`, the node nearest the viewport lit (`drawn`,
    `middle`), then at the right a panel listing that node's flows (leaves.panels, `keyed` {node: its key}:
    `lines`, `noted`), over none of it."""
    mid = middle(mirror, fell, sight, cols)
    cells, sign = drawn(mirror, sight, cols, rows, now, mid), laid(mirror, sight, cols, rows)[2].get(mid, ((0, 0),))[0]
    rings = {mid: mirror['rings'][mid]} if mid in mirror['rings'] else {}
    return {**cells, **leaves.panels(mirror['tree'], rings, {**fell, mid: (2 * sign[0], 4 * sign[1], 0.0)},
                                     {n: keyed.get(n, '') for n in rings}, cols, rows, taken | set(cells), say=lines, noted=noted,
                                     most=1, docked=True)}


def room(mirror, sight, cols):
    """`sight` (scene.view) on a drawing `cols` cells across narrowed to the room left of the panel where room
    was kept for it (`framed`), the viewport's middle that room's."""
    return {**sight, 'w': 2 * (cols - mirror['beside'])}


def lines(_tree, flows, wide, tall, active):
    """A mirror panel's lines, `wide` cells and `tall` lines at most: a flow a line - its arrow and the name
    at its other end, what passes, where that is made in the tree -, what does not fit counted on the last."""
    shown = flows if len(flows) <= tall else flows[:tall - 1]
    named = min(max((len(name) + 2 for _a, _s, name, _b in shown), default=0), wide // 2)
    said = min(max((len(s) + 1 for _a, s, _n, _b in shown), default=0), wide - named - 1)
    out = [[(fit('%s %s' % (arrow, name), named).ljust(named + 1), scene.NAME if active else scene.NAME_DIM),
            (fit(s, said).ljust(said + 1), scene.BRIEF)] + ([(fit(by, wide - named - said - 2), scene.NAME_DIM)]
                                                             if by and wide - named - said > 4 else [])
           for arrow, s, name, by in shown]
    return out + ([[('+%d more' % (len(flows) - len(shown)), scene.BRIEF)]] if len(shown) < len(flows) else [])


def noted(flows):
    """A mirror panel's note: how many flows."""
    return ' %d flow%s ' % (len(flows), '' if len(flows) == 1 else 's')
