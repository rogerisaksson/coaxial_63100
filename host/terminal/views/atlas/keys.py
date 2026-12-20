"""Orbit, pan, zoom, mouse, and keyboard handlers for the SYSTEM ATLAS terminal page."""
import math
import webbrowser
from typing import Any

from terminal.ui import bindings
from terminal.ui.screen import ENTER_KEYS
from terminal.ui.taskbar import room
from terminal.views.atlas import apps, mirror, panel, scene
from tools.dev import atlas
#: What a file's path takes to be a browser's address; the cells the page's path is told in.
FILE_URL, SAID_W = 'file:///', 30


def turned(state, dx, dy):
    """A left drag of (dx, dy) cells, or an arrow's: the tree turned with it, tipped within TIP_DEG - the
    mirror's moved (`moved`)."""
    from terminal.views import show_atlas as sa
    cam = state['cam']
    if state['mirror']:
        return moved(state, dx, dy)
    cam['yaw'] -= dx * sa.DRAG_DEG[0]
    cam['pitch'] = max(sa.TIP_DEG[0], min(sa.TIP_DEG[1], cam['pitch'] + dy * sa.DRAG_DEG[1]))


def moved(state, dx, dy):
    """A right drag of (dx, dy) cells: what was under it stays under it, the target moved in the view's
    plane."""
    v, cam = state['view'], state['cam']
    if v is None:
        return
    m = cam['distance'] / v['focal']
    cam['target'] = tuple(t - v['r'][k] * 2 * dx * m + v['u'][k] * 4 * dy * m for k, t in enumerate(cam['target']))
    state['goal']['target'] = cam['target']


def zoomed(state, k):
    """The camera `k` times nearer, within DISTANCE - in the mirror no farther than its frame -; held."""
    from terminal.views import show_atlas as sa
    cam, far = state['cam'], sa.frame(state, state['focus'])[1] if state['mirror'] else sa.DISTANCE[1]
    cam['distance'] = state['goal']['distance'] = max(sa.DISTANCE[0], min(far, cam['distance'] / k))


def wheeled(state, _keys, moved_by):
    """The wheel's notches in a frame (screen.WHEEL_STEP each, up nearer): the zoom e to their sum, so each
    notch is the same step in and out."""
    if moved_by:
        zoomed(state, math.exp(moved_by))


def mouse(state) -> dict[str, Any]:
    """`run_view`'s mouse for the page, held from its start: a left drag turns the tree, a right drag moves
    it, the wheel brings it near, a left click opens the node under it."""
    return {'mouse': True, 'select': frozenset(),
            'on_input': lambda keys, moved_by: wheeled(state, keys, moved_by),
            'on_click': lambda col, row: clicked(state, col, row) if col < room(state['size'][0]) + 2 else None,
            'on_drag': lambda dx, dy: turned(state, dx, dy), 'on_pan': lambda dx, dy: moved(state, dx, dy)}


def clicked(state, col, row):
    """A left click at the screen's (col, row): the node drawn nearest it opened, within CLICK_DOTS."""
    from terminal.views import show_atlas as sa
    width, height = state['size']
    across, down = state['art']
    x = 2 * (col - 2 - (room(width) - across) // 2) + 1
    y = 4 * (row - 2 - (height - 4 - down) // 2 - 1) + 2
    fell = state['fell']
    near = min(fell, key=lambda n: (fell[n][0] - x) ** 2 + (fell[n][1] - y) ** 2, default=None)
    if near is not None and math.hypot(fell[near][0] - x, fell[near][1] - y) <= sa.CLICK_DOTS:
        sa.opening(state, near)


def keyed(state, key, _now):
    """F1 to F12, 1 to 9 and 0: the node whose name carries the key opened."""
    from terminal.views import show_atlas as sa
    k = (sa.FKEYS.index(key) if key in sa.FKEYS else sa.DIGITS.index(key))
    nodes = list(sa.keyed(state))
    if k < len(nodes):
        sa.opening(state, nodes[k])


def paged(state, key, _now):
    """PGUP PGDN: the keys on the twelve before or after."""
    state['page'] = max(0, state['page'] + (1 if key == 'pagedown' else -1))


def upped(state, _key, _now):
    """BKSP: the node open closed, the one above it open - in the applications up a subtree to the tree, then
    the branch above."""
    from terminal.views import show_atlas as sa
    tree, focus = state['tree'], state['focus']
    if state['find'] is None and focus >= 0:
        sa.focused(state, -1 if sa.apping(state) and apps.anchor(tree, focus) == focus else tree.up[focus])
    elif sa.apping(state) and state['app'] is not None and state['find'] is None:
        sa.opening(state, apps.clades(tree)['up'][state['app']] or 0)


def middled(state, _key, _now):
    """ENTER: the child nearest the viewport opened (`panel.middle`) - in the mirror the node lit."""
    from terminal.views import show_atlas as sa
    v, fell = state['view'], state['fell']
    mid = None if v is None else mirror.middle(sa.placed(state), fell, v, state['art'][0]) if state['mirror'] \
        else panel.middle(fell, v, set(sa.context(state)))
    if mid is not None:
        sa.opening(state, mid)


def arrows_turned(state, key, _now):
    """The arrows: the tree turned and tipped a step."""
    from terminal.views import show_atlas as sa
    turned(state, {'left': -1, 'right': 1}.get(key, 0) * sa.KEY_DEG[0] / sa.DRAG_DEG[0],
           {'up': -1, 'down': 1}.get(key, 0) * sa.KEY_DEG[1] / sa.DRAG_DEG[1])


def homed(state, _key, _now):
    """HOME: the view turned back - the mirror's to face it -, the node open framed."""
    from terminal.views import show_atlas as sa
    home = scene.camera(0.0, 0.0) if state['mirror'] else scene.camera()
    state['cam']['yaw'], state['cam']['pitch'] = home['yaw'], home['pitch']
    state['goal']['target'], state['goal']['distance'] = sa.frame(state, state['focus'])


def finding(state, _key, _now):
    """/: a word to find, typed."""
    state['find'], state['typing'], state['page'] = '', True, 0


def web(state, _key, _now):
    """W: the same atlas as a page (tools/dev/atlas.py --html), opened in the browser."""
    path = atlas.page(state['tree'])
    webbrowser.open(FILE_URL + path.replace('\\', '/'))
    state['said'] = 'page: ' + panel.fit(path, SAID_W, tail=True)


def rows_for(fkeys, digits, zoom_key, on_flowed, on_mirrored, on_apps):
    """Build `show_atlas.ROWS` keybinding table."""
    return (
        ('ATLAS', 'F1-F12', 'the node whose name carries the key opened, 1 to 9 and 0 the same',
         (('F1-F12', 'OPEN'),), dict.fromkeys(fkeys + digits, keyed)),
        ('ATLAS', 'PGUP PGDN', 'the keys on the next twelve or the last', (('PGDN', 'MORE'),),
         dict.fromkeys(('pageup', 'pagedown'), paged)),
        ('ATLAS', 'BKSP', 'the open node closed, the parent node open', (('BKSP', 'UP'),),
         dict.fromkeys(('\x08', '\x7f'), upped)),
        ('ATLAS', 'ENTER', 'the child nearest the viewport opened, or the node clicked',
         (('ENTER', 'NEAREST'),), dict.fromkeys(ENTER_KEYS, middled)),
        ('ATLAS', 'ARROWS', 'the tree turned and tipped; a left drag the same, a right drag moves the tree, the '
         'wheel brings the tree near', (), dict.fromkeys(('left', 'right', 'up', 'down'), arrows_turned)),
        ('ATLAS', '+ -', 'nearer, farther', (), {'+': lambda s, _k, _n: zoomed(s, zoom_key),
                                               '=': lambda s, _k, _n: zoomed(s, zoom_key),
                                               '-': lambda s, _k, _n: zoomed(s, 1.0 / zoom_key)}),
        ('ATLAS', 'HOME', 'the view turned back, the node open framed', (), {'home': homed}),
        ('ATLAS', 'O', 'the tree orbits, or stops', (('O', 'ORBIT'),),
         bindings.cased('o', lambda s, _k, _n: s.update(orbit=not s['orbit']))),
        ('ATLAS', 'D', "a system's dataflow - the page or branch chosen, the robot's where none is -, laid out "
         'the way the data goes; D again the next system', (('D', 'DATAFLOW'),), bindings.cased('d', on_flowed)),
        ('ATLAS', 'M', 'the dataflow, and back to the tree', (), bindings.cased('m', on_mirrored)),
        ('ATLAS', 'A', "the applications' tree at the trunk, a page's folders lit; at the trunk the layers and back",
         (('A', 'APPS'),), bindings.cased('a', on_apps)),
        ('ATLAS', '/', 'a word found in every name, signature, brief and text; the hits on the keys',
         (('/', 'FIND'),), {'/': finding}),
        ('ATLAS', 'W', 'the same atlas as a page, in the browser', (('W', 'WEB'),), bindings.cased('w', web)),
    )
