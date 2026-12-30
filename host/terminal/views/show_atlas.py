#!/usr/bin/env python3
"""The atlas on the terminal: the system as a tree in 3D, turned and opened by the mouse and F-keys.

    python terminal/views/show_atlas.py
    python terminal/views/show_atlas.py --frames 30 --keys f4,.,f1

The terminal stands at the trunk's foot and the shunts at its crown: tools/dev/atlas_tree.py's tree, read
when the page opens, drawn by terminal/views/atlas/scene.py. A left drag turns the tree, a right drag moves
it, the wheel brings it near. The nodes F1 to F12 offer (1 to 9 and 0 where a terminal keeps a function key)
are open, their children laid out ahead, dim with the rest; the key choosing one lights it, those above it
and all laid out below it - at the trunk the twelve layers, the terminal F1 -, PGUP PGDN the next twelve,
BKSP the node above, a click the node under it, ENTER the child nearest the viewport. Out of focus the
farther from the point the view turns about. A key's leaves are a panel on the viewport (atlas/leaves.py);
Python's package plumbing is left out, its ties landing on its folder. Along the top the child nearest the
viewport says its name and its brief; the panel beside names what it holds - Tab folds it. The trunk is the
applications' tree: what every page shares up it, branches of what pages share, a page's own on its twig, the
keys down them, a page's lighting its folders - A the layers and their folders and back (atlas/apps.py). D
turns the page to a system's dataflow - the page or branch chosen, the robot's where none is -, a schematic
of the data's way (atlas/mirror.py), D again the next system; M the tree as it was. W lays the same atlas as
a page (tools/dev/atlas.py --html) and opens it.
"""
import argparse
import functools
import math
import sys
import threading
import time
from typing import Any

from rich.segment import Segment

from coaxial.comm.session import Origin
from terminal.loader import answer
from terminal.ui import bindings
from terminal.ui.marquee import Marquee, styled
from terminal.ui.screen import FPS_CAP, PORT, run_view, say
from terminal.ui.stage import boot, frame_of, stage
from terminal.ui.taskbar import room
from terminal.views.atlas import aim, apps, flowworld, keys as _keys, leaves, mirror, panel, planted, scene
from tools.dev import atlas, atlas_flow
from tools.dev.atlas_tree import FILE, FOLDER, KINDS, LAYER, LAYERS, SYMBOL, build

TITLE = 'SYSTEM ATLAS'
#: The keys that open the context's nodes in its order: F1 to F12, and the digits 1 to 9 and 0 for a
#: terminal that keeps a function key to itself (F11 its full screen); a page of them.
FKEYS, DIGITS, PAGE = tuple('f%d' % k for k in range(1, 13)), tuple('1234567890'), 12
#: A left drag's degrees a cell across and a row down, the tip's bounds; an arrow's turn and tip; a key's
#: zoom, the distance's bounds (the ease and the orbit atlas/aim.py's).
DRAG_DEG, TIP_DEG, KEY_DEG = (2.0, 3.0), (-80.0, 85.0), (10.0, 5.0)
ZOOM_KEY, DISTANCE = scene.ZOOM, (0.25, 40.0)
#: How near a node's frame the camera is when the panel lists its children; a click's reach, dots.
LISTS_AT, CLICK_DOTS = 1.3, 10.0
#: The page where the console tells none, cells and rows; the narrowest drawing, cells.
PIPED_COLS, PIPED_ROWS, DRAWING_MIN_W = 120, 40, 40
#: How far off a node's children are framed, of their ring's radius; a node with none, m.
RING_FAR, LEAF_FAR = 2.8, 0.8


def opened(tree) -> dict[str, Any]:
    """The page's state over `tree` (atlas_tree.build): its columns, the plumbing out, the ties between
    layers, the node open (-1 the trunk), the camera and its goal, the word found, the band's origin."""
    hidden = atlas.plumbing(tree)
    kids, below = atlas.tree_of(tree, [not h for h in hidden])
    own = atlas.owners(tree)
    between = [[0] * len(LAYERS) for _ in LAYERS]
    for s, d in zip(tree.src, tree.dst):
        if own[s][LAYER] != own[d][LAYER]:
            between[own[s][LAYER]][own[d][LAYER]] += 1
    sums = [('files', str(tree.kind.count(FILE))), ('symbols', str(tree.kind.count(SYMBOL))),
            ('ties', str(len(tree.src)))]
    return {'tree': tree, 'kids': kids, 'below': below, 'hidden': hidden, 'own': own, 'between': between,
            'focus': -1, 'page': 0, 'cam': scene.camera(), 'goal': scene.camera(), 'then': None, 'orbit': False,
            'mirror': False, 'apps': True, 'app': None, 'upright': None, 'flow': None, 'flowing': None,
            'find': None, 'typing': False, 'said': '', 'memo': {}, 'sums': sums, 'fell': {}, 'view': None,
            'size': (PIPED_COLS, PIPED_ROWS), 'origin': Origin(False, 'tree', 0, 'tree',
                                                 'THE TREE AT %s' % atlas.told(atlas.commit()), 'tree', 0)}


def _memo(state, key, make):
    memo = state['memo']
    if key in memo:
        return memo[key]
    if len(memo) > 64:
        memo.clear()
    memo[key] = make()
    return memo[key]


def flowing(state):
    """What flows between the tree's files (atlas_flow.flows), read once beside the first frames."""
    reading = state.get('reading')
    if reading is not None and reading is not threading.current_thread():
        reading.join()
    if state['flow'] is None:
        state['flow'] = atlas_flow.flows(state['tree'])
    return state['flow']


@functools.lru_cache(maxsize=None)
def painted(key):
    """The style of a drawn run by its key (scene.shaded), as the marquee reads it."""
    return styled(scene.shaded(key))


def drawing(rows):
    """The scene's rows (scene.cells) as the viewport's lines, a blank one above, widths known."""
    lines = [[Segment(line[a:b], painted(k)) for a, b, k in zip(go, go[1:] + [len(line)], keys)]
             for line, go, keys in rows]
    return Marquee([[]] + lines, centred=True, widths=[0] + [len(line) for line, _go, _keys in rows])


def placed(state):
    """The scene at the node open (scene.layout): where each node shown stands, the stubs, the
    reaches, its ties; at the trunk the faint ties between layers - the terminal's applications where it
    shows them, its mirror world while M holds."""
    focus, tree, between = state['focus'], state['tree'], state['between']

    def make():
        at, stubs, reach, rings = scene.layout(tree, state['kids'], state['below'], between, focus)
        out, into = scene.tied(tree, state['own'], at, focus) if focus >= 0 else ({}, {})
        pairs = sorted(((between[a][b] + between[b][a], a, b) for a in range(len(LAYERS))
                        for b in range(a + 1, len(LAYERS))), reverse=True)
        return {'tree': tree, 'focus': focus, 'at': at, 'stubs': stubs, 'reach': reach, 'rings': rings,
                'out': out, 'into': into, 'faint': [(a, b) for n, a, b in pairs[:scene.FAINT_TIES] if n]}
    upright, app = _memo(state, ('placed', focus), make), state['app']
    if not state['mirror']:
        return planted.facing(_memo(state, ('apps', app, focus), lambda: planted.placed(tree, upright, app, None, focus)),
                              state['cam']) if apping(state) else upright
    width, height = sized(state)
    room_, kin, keys = (width, height, leaves.width(width)), context(state), keyed(state)
    return _memo(state, ('mirror', focus, app, room_, tuple(keys.items())),
                 lambda: flowworld.mirrored(upright, apps.dataflow(tree, app, flowing(state)), room_, kin, keys,
                                            apps.reach(tree, apps.system(tree, app))))


def hits(state):
    """{layer: [(node, named)]} of the word found (atlas.found), no plumbing; none under two letters."""
    word, hidden = state['find'] or '', state['hidden']

    def make():
        found = atlas.found(state['tree'], word, state['own']) if len(word) > 1 else {}
        shown = {layer: [(node, named) for node, named in rows if not hidden[node]] for layer, rows in found.items()}
        return {layer: rows for layer, rows in shown.items() if rows}
    return _memo(state, ('find', word), make)


def context(state):
    """The nodes the keys open, in order: a word's hits while one is found, those named in view in the
    applications' tree (apps.seen), the layers at the trunk, else the open node's children as laid."""
    if state['find'] is not None:
        return [node for layer in sorted(hits(state)) for node, _named in hits(state)[layer]]
    if apping(state):
        return apps.seen(placed(state), state['cam'], *sized(state), PAGE)
    if state['focus'] < 0:
        return list(range(len(LAYERS)))
    return scene.children(state['tree'], state['kids'], state['below'], state['focus'])


def keyed(state):
    """{node: its key} on the context's page: F1 to F12."""
    nodes = context(state)
    state['page'] = min(state['page'], max(0, (len(nodes) - 1) // PAGE))
    start = state['page'] * PAGE
    return {node: 'F%d' % (k + 1) for k, node in enumerate(nodes[start:start + PAGE])}


def sized(state):
    """(cells across, rows) of the drawing, the column's room left beside it."""
    return max(DRAWING_MIN_W, room(state['size'][0])), max(12, state['size'][1] - 6)


def frame(state, node) -> tuple[Any, ...]:
    """(target, distance) that frames `node` and what it opens - the trunk whole at none -, standing in the
    view's middle (aim.centred); the mirror's world whole, the applications what they light."""
    if state['mirror'] or apping(state):
        return mirror.framed(placed(state), *sized(state)) if state['mirror'] \
            else apps.framed(placed(state), state['cam'], sized(state))
    if node < 0:
        home = scene.camera()
        return home['target'], home['distance']
    tree, n = state['tree'], len(state['kids'][node])
    kind = tree.kind[node]
    far = RING_FAR * (scene.RING[0] + scene.RING[1] * n) + 1.0 if kind == LAYER else RING_FAR * (
        scene.CAP[kind][0] + scene.CAP[kind][1] * math.sqrt(n)) + 0.5 if kind in (FOLDER, FILE) and n else LEAF_FAR
    return aim.centred([p for m, p in placed(state)['at'].items() if node in scene.chain(tree, m)], state['cam'], far), far


def _mirrored(state, _key, _now):
    """M: the dataflow faced whole; M again, the tree as it was seen (framed anew where another node opened)."""
    cam, goal = state['cam'], state['goal']
    state['mirror'] = not state['mirror']
    if state['mirror']:
        state['upright'] = (state['focus'], dict(goal), cam['yaw'], cam['pitch'])
        cam['yaw'] = cam['pitch'] = 0.0
        goal['target'], goal['distance'] = frame(state, state['focus'])
        return
    focus, seen, cam['yaw'], cam['pitch'] = state['upright']
    goal['target'], goal['distance'] = (seen['target'], seen['distance']) if focus == state['focus'] \
        else frame(state, state['focus'])


def apping(state):
    """Whether the applications' tree shows (atlas/apps.py): A's, no dataflow, a node open none or anchored."""
    return state['apps'] and not state['mirror'] and (state['focus'] < 0 or apps.anchor(state['tree'], state['focus']) >= 0)


def _apps(state, _key, _now):
    """A: the trunk, the applications' tree; at it, the layers and back."""
    state['apps'] = state['focus'] >= 0 or not state['apps']
    focused(state, -1)


def _flowed(state, key, now):
    """D: the dataflow (`_mirrored`); in it, the next system's (apps.following)."""
    if not state['mirror']:
        return _mirrored(state, key, now)
    state['app'] = apps.following(state['tree'], state['app'])
    state['goal']['target'], state['goal']['distance'] = frame(state, state['focus'])


def opening(state, node):
    """`node` opened (`focused`): in the applications' tree the terminal, a branch or a page chosen - the page
    chosen opened again, its own subtree grown out of it."""
    chose = apping(state) and (node == 0 or node in apps.clades(state['tree'])['up']) \
        and not (node == state['app'] and node >= 0)
    if chose:
        state['app'] = None if node == 0 else node
    focused(state, -1 if chose else node)


def focused(state, node):
    """`node` open - those above it with it, the trunk alone at none -, the keys on their first page, the
    word let go; the camera eased to frame it."""
    state['focus'], state['page'], state['find'], state['typing'] = node, 0, None, False
    state['goal']['target'], state['goal']['distance'] = frame(state, node)


def listing(state, mid):
    """The node whose children the panel lists: the deepest of the middle node's chain the camera is as
    near as LISTS_AT its frame; -1 (the layers) where it is near none."""
    tree, distance = state['tree'], state['cam']['distance']
    for node in reversed(scene.chain(tree, mid) if mid is not None else []):
        if tree.kind[node] < SYMBOL and state['kids'][node] and distance <= LISTS_AT * frame(state, node)[1]:
            return node
    return -1


turned, moved, zoomed, wheeled = _keys.turned, _keys.moved, _keys.zoomed, _keys.wheeled
mouse, clicked = _keys.mouse, _keys.clicked
_keyed, _paged, _upped, _middled = _keys.keyed, _keys.paged, _keys.upped, _keys.middled
_turned, _homed, _finding, _web = _keys.arrows_turned, _keys.homed, _keys.finding, _keys.web
ROWS = _keys.rows_for(FKEYS, DIGITS, ZOOM_KEY, _flowed, _mirrored, _apps)
PAD = bindings.page(ROWS, take=panel.typed)


def titled(state, mid, width):
    """The viewport's title along its top: TREE, then the child nearest the viewport (`panel.middle`) by its
    name and its brief (its kind where it has none), as wide as the frame lets it."""
    tree = state['tree']
    head = ('DATAFLOW ' + apps.named(tree, apps.system(tree, state['app']))) if state['mirror'] else \
        'APPS' if apping(state) else 'TREE'
    if mid is None:
        return head
    placing = placed(state)
    name = placing.get('names', {}).get(mid) or scene.short(tree, mid)
    brief = placing.get('briefs', {}).get(mid) or tree.brief[mid] or KINDS[tree.kind[mid]]
    return panel.fit('%s  %s  %s' % (head, name, brief), width - 2)


def _over(state, placing, sight, marks, named, now):
    """What `scene.picture` lays over the scene `placing`: the flow world's cells and panel at `now` while M holds, else
    the leaves' panels of `named`."""
    if state['mirror']:
        return lambda fell, cols, rows, taken: mirror.over(placing, sight, marks, fell, cols, rows, taken, now=now)
    return lambda fell, cols, rows, taken: leaves.panels(
        state['tree'], placing['rings'], fell, named, cols, rows, taken, most=placing.get('panels', leaves.MOST),
        names=placing.get('names'), side=placing.get('side'))


def _middle(state, placing, sight, width, named):
    """The node the panel and the title tell: the flow world's nearest the viewport, the applications' open one, else
    the child nearest it."""
    if state['mirror']:
        return mirror.middle(placing, state['fell'], sight, width)
    return apping(state) and (state['app'] if state['focus'] < 0 else state['focus']) or panel.middle(
        state['fell'], sight, named)


def draw_of(view, state, keys=''):
    """The frame: the scene in the viewport, the panel beside it, the keys under; `keys` comma-separated
    key names typed a frame each first ('.' none: f3, pagedown, a, ...), as the console would type them."""
    script = [k for k in keys.split(',') if k]

    def draw():
        typed = script.pop(0) if script else '.'
        if typed != '.':
            bindings.act_on(PAD, ['\r' if typed == 'enter' else '\x08' if typed == 'bksp' else typed], state)
        state['size'] = (view.size.width or PIPED_COLS, view.size.height or PIPED_ROWS)
        width, height = sized(state)
        turned_over = state['mirror']
        if turned_over and state.get('art') != (width, height):   # the mirror world framed for this drawing
            state['goal']['target'], state['goal']['distance'] = frame(state, state['focus'])
        aim.eased(state, time.monotonic(),
                  lambda: apping(state) and ((state['app'], state['focus']), *frame(state, state['focus'])))
        placing, marks = placed(state), keyed(state)
        # The child nearest the viewport, whichever page of keys holds it: its panel, its mark, its brief.
        named = {n: marks.get(n, '') for n in context(state)}
        found = {scene.shown_of(state['tree'], placing['at'], node)
                 for nodes in hits(state).values() for node, _named in nodes}
        state['flowing'] = (placing['flows_out'], placing['flows_in']) if turned_over else None
        sight, now = scene.view(state['cam'], width, height), time.monotonic()
        rows, state['fell'], state['view'] = scene.picture(
            placing, state['cam'], width, height, marks, found,
            _over(state, placing, sight, marks, named, now))
        state['art'] = (width, height)
        mid = _middle(state, placing, sight, width, named)
        boxes = panel.boxes(state, listing(state, mid), mid, marks, hits(state), placing.get('names'))
        return frame_of(view, state['origin'], TITLE, drawing(rows), boxes, bindings.shown(PAD, state),
                        art_title=titled(state, mid, width))
    return draw


def main(argv=None):
    """The page until ESC or Q: its answer."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT, help="the loader's; the atlas reads no board")
    parser.add_argument('--simulated', action='store_true', help="the loader's; nothing here is simulated")
    parser.add_argument('--frames', type=int, default=0, help='stop after this many - the smoke')
    parser.add_argument('--keys', default='', help="key names a frame each, comma-separated, '.' none")
    args = parser.parse_args(argv)
    view = stage()
    with boot('READING THE TREE', view):
        tree = build()
    state = opened(tree)
    focused(state, -1)
    # What flows between the files, read beside the first frames: M finds it read (`flowing`).
    state['reading'] = threading.Thread(target=flowing, args=(state,), daemon=True)
    state['reading'].start()
    say('ok', 'atlas', '%d files, %d symbols, %d ties at %s' % (
        tree.kind.count(FILE), tree.kind.count(SYMBOL), len(tree.src), atlas.told(atlas.commit())))
    leaving = run_view(view, view.is_terminal, 1.0 / FPS_CAP, args.frames, draw_of(view, state, args.keys),
                       pad=PAD, state=state, **mouse(state))
    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
