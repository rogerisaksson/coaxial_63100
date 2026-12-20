"""The applications' tree as the scene the atlas draws: grown, lit by what is open, named, its arrays.

What atlas/apps.py lays (`grove`, `clades`, `served`) and a subtree grown out of it (atlas/subtree.py), put in
the world as `scene.picture` reads a scene (`placed`).
"""
import math
from typing import Any

from terminal.views.atlas import apps, growth, nest, scene, subtree

#: A folder's disc and its growth a page it serves, a page's, a branch's, world units.
DISC, GROWTH, PAGE_DISC, FORK_DISC = 0.04, 0.008, 0.08, 0.06
#: The tree's depth of field, a share of the camera's distance (scene.blur).
FIELD = 2.0
#: The terminal's node, the trunk's: the tree's foot.
TOP = 0


def _branched(tree) -> dict[str, Any]:
    """The branches the pages part along (apps.clades)."""
    return apps.clades(tree)


def _grown(tree, root):
    """The subtree of the node `root` grown out of where the tree holds it (subtree.grown), an empty one of none (-1)."""
    from coaxial.model.blocks import numpy as np
    if root < 0:
        return {}, (np.zeros((0, 3)), np.zeros((0, 3)), np.zeros(0, np.intp), np.zeros(0, bool)), {}, {}, {}, {}
    return subtree.grown(tree, root, apps.grove(tree)[0][root], -2 - len(_branched(tree)['pages']))


def _led(up, chosen):
    """The branches down to `chosen`, itself the last; `up` {a branch or a page: the branch it hangs from}."""
    path, node = [], chosen
    while node is not None:
        path, node = [node] + path, up[node]
    return path


def _under(opened, root, kin, up):
    """(the way from `opened` up to the subtree's `root`, the forks between; all `opened` holds; {node: its depth under
    the root, a fork its stem's}) by `kin` {node: its kids} and `up` {node: what it hangs from}; of no root empty."""
    if root < 0:
        return [], [], {}
    way, walk, mine, level = [opened], [root], [opened], {root: 0}
    while way[-1] != root:
        way.append(up[way[-1]])
    for n in walk:
        level.update((k, level[n] + (k >= 0)) for k in kin.get(n, ()))
        walk += kin.get(n, ())
    for n in mine:
        mine += kin.get(n, ())
    return way, mine, level


def _lit(tree, chosen, path, held):
    """What is lit of the tree itself: the trunk, the way to `chosen`, the pages `held` open, the branches of those
    alone, the folders that serve them where a branch or a page is chosen."""
    return {TOP, *path, *held, *(b for b, ps in _branched(tree)['pages'].items() if ps <= held),
            *(f for f, ps in apps.served(tree).items() if ps & held and chosen is not None)}


def _nearer(place, lit, sight):
    """The zoom key's steps the view `sight` stands nearer than the frame of what is `lit`; to a billionth of a step, as
    a key's 1 / 0.8 is no binary fraction."""
    return round(math.log(apps.spread([place[n] for n in lit])[1] / sight['distance']) / math.log(scene.ZOOM), 9)


def _flat(nodes, place, discs, inks, lit, pieces):
    """The scene's arrays (scene.flat): the `nodes` where they stand, and the `pieces` ((from, to), inks, heavy)."""
    from coaxial.model.blocks import numpy as np
    ends, lights, thick = pieces
    return {'nodes': np.array(nodes, np.intp), 'pos': np.array([place[n] for n in nodes], float).reshape(-1, 3),
            'disc': np.array(discs, float), 'ink': np.array(inks, np.uint8), 'lit': lit, 'from': ends[0],
            'to': ends[1], 'segink': lights.astype(np.uint8), 'thick': thick.astype(bool)}


def _pieces(ways, inner, shown, lit, base):
    """((from, to), inks, heavy) of the boughs' pieces: the tree's `ways`, then those of a subtree (`inner`, its
    arrays, a piece a row) whose node is `shown`; put at `base`."""
    from coaxial.model.blocks import numpy as np
    parts = [(_put(a, base), _put(b, base), scene.EDGE if n in lit else scene.DIM_EDGE, leads) for a, b, n, leads in ways]
    keep = np.isin(inner[2], sorted(shown))
    lights = np.where(np.isin(inner[2][keep], sorted(lit)), scene.EDGE, scene.DIM_EDGE)
    ends = np.concatenate((np.array([s[0] for s in parts] + [s[1] for s in parts], float).reshape(2, -1, 3),
                           np.stack((inner[0][keep], inner[1][keep])) + np.array(base)), axis=1)
    return ends, np.concatenate(([s[2] for s in parts], lights)), np.concatenate(([s[3] for s in parts], inner[3][keep]))


def _put(p, base):
    """The tree's point `p` in the world, its foot at `base`."""
    return tuple(base[k] + p[k] for k in range(3))


def _named(tree, forked):
    """{node: its name}: a folder's, a page's headline, a branch's heaviest folder's, a subtree's forks' (`forked`)."""
    names = {**nest.names(tree, sorted(apps.served(tree))),
             **{page: headline for page, headline, *_said in apps.pages(tree)}}
    names.update((b, names[fs[0]]) for b, fs in _branched(tree)['by'].items())
    names.update(forked)
    return names


def _briefs(tree, names):
    """{node: its brief}: a branch's folders alone, a page's own words."""
    return {**{b: 'theirs alone: ' + ' '.join(names[f] for f in fs) for b, fs in _branched(tree)['by'].items()},
            **{page: what for page, _headline, _key, what in apps.pages(tree) if what}}


def _discs(tree, drawn, grown):
    """{node: its disc}, world units: the terminal's, the branches', the pages', the folders' `drawn` by the pages each
    serves, a subtree's (`grown`) by its kind."""
    users = apps.served(tree)
    return {TOP: scene.DISC[0], **dict.fromkeys(_branched(tree)['pages'], FORK_DISC),
            **dict.fromkeys(apps.ordered(tree), PAGE_DISC), **{f: DISC + GROWTH * len(users[f]) for f in drawn},
            **{n: scene.DISC[tree.kind[n]] if n >= 0 else FORK_DISC for n in grown}}


def _lefts(place, grown, root, right):
    """The nodes named on their left: left, as the view's `right` runs, of the trunk - a subtree's of its own shoot."""
    axis = {n: place[root] if n in grown else place[TOP] for n in place}
    return {n for n, p in place.items() if (p[0] - axis[n][0]) * right[0] + (p[2] - axis[n][2]) * right[2] < 0}


def _told_last(tree, drawn, lit):
    """The nodes named after the keys' and the way's: the lit pages, the lit folders `drawn`, those fewest pages share
    first, the other pages."""
    order, users = apps.ordered(tree), apps.served(tree)
    named = sorted((f for f in drawn if f in lit), key=lambda f: (len(users[f]), f))
    return [n for n in order if n in lit] + named + [n for n in order if n not in lit]


def _inks(nodes, focus, lit):
    """Each of `nodes`' ink: the `focus`'s, a lit one's, a dim one's."""
    return [scene.OPEN if n == focus else scene.NODE if n in lit else scene.DIM_NODE for n in nodes]


def placed(tree, upright, chosen=None, cam=None, opened=-1):
    """The scene the atlas draws by application (scene.picture), the tree's terminal (`upright`'s) its foot,
    `chosen` the branch or page open (None: none), `opened` a node opened in it (-1: none): the tree as it grows
    (apps.grove), in the world - turned, the view goes round it -, the subtree of the node it lies in that the tree
    holds grown out of it (apps.anchor, subtree.grown). Lit: a branch with its pages and their folders, a page with
    its folders, named - in a subtree the way down to the node opened and all it holds, its children, its way and
    the page named -; the folders of none lit grown in a zoom key's step nearer than the frame, a subtree drawn
    two depths under the node opened and a depth more a step nearer. `at`
    {node: where it stands}, `flat`, `rings` {page: its folders, its own first}, `names` - a page its headline, a
    branch its heaviest folder's -, `briefs`, `groups`, `lefts` named on their left - left of the trunk as `cam`
    sees it -, and the trunk's top its `hub`."""
    c, order = _branched(tree), apps.ordered(tree)
    root, sight = apps.anchor(tree, opened) if opened >= 0 else -1, cam or scene.camera()
    grown, inner, kin, up, forked, _boughs = _grown(tree, root)
    laid, ways = apps.grove(tree)
    base = upright['at'][TOP]
    place = {TOP: base, **{n: _put(p, base) for n, p in [*laid.items(), *grown.items()]}}
    path = _led(c['up'], chosen)
    way, mine, level = _under(opened, root, kin, up)
    lit = {*way, *mine} if root >= 0 else _lit(
        tree, chosen, path, c['pages'].get(chosen, frozenset(order) if chosen is None else {chosen}))
    steps = _nearer(place, lit, sight)
    drawn = [f for f in sorted(apps.served(tree)) if f in lit or steps > 0]
    shown = _deep(level, opened, steps)
    focus = opened if root >= 0 else TOP if chosen is None else chosen
    nodes = _standing(tree, drawn, grown, shown)
    disc, names = _discs(tree, drawn, grown), _named(tree, forked)
    rings, keys = _keyed(tree, root, opened, chosen, nodes)
    down = [n for n in way if n >= 0] + [chosen] * (chosen is not None)   # a subtree's forks unnamed: no key
    return {'tree': tree, 'focus': focus, 'at': place, 'out': {}, 'into': {}, 'names': names,
            'lefts': _lefts(place, grown, root, scene.view(sight, 1, 1)['r']),
            'field': FIELD, 'panels': 1, 'upright': upright, 'chosen': chosen, 'opened': opened,
            'hub': _put(growth.along(apps.boughs(tree)[TOP], 1.0)[0], base),
            'faced': (sight['yaw'], sight['pitch'], sight['distance']), 'rings': rings,
            'briefs': _briefs(tree, names),
            'groups': ([focus] + keys + down + path + [TOP],   # the panels between; a fork named on the way open alone
                       [] if root >= 0 else _told_last(tree, drawn, lit)),
            'flat': _flat(nodes, place, [disc[n] for n in nodes], _inks(nodes, focus, lit), lit,
                          _pieces(ways, inner, shown, lit, base))}


def _keyed(tree, root, opened, chosen, nodes):
    """({node: its children as laid}, the nodes the keys take): the node `opened` in a subtree (`root` not -1) its own,
    else each page its folders, those on offer at `chosen` among `nodes`, no branch."""
    if root >= 0:
        ring = scene.children(tree, *subtree.holding(tree), opened)
        return {opened: ring}, ring
    return ({page: apps.offered(tree, page) for page in apps.ordered(tree)},
            [n for n in apps.offered(tree, chosen) if n in nodes and n not in _branched(tree)['pages']])


def _deep(level, opened, steps):
    """The nodes of a subtree drawn by its `level`: two depths under `opened` and a depth more a step nearer (`steps`)."""
    deep = level.get(opened, 0) + 2 + max(0, math.floor(steps))
    return {n for n, d in level.items() if d + (n < 0) <= deep}


def _standing(tree, drawn, grown, shown):
    """The nodes drawn in order: the terminal, the branches, the pages and the folders `drawn` the subtree `grown` has
    not, that subtree's `shown`."""
    return [TOP] + sorted(_branched(tree)['pages'], reverse=True) + [
        n for n in apps.ordered(tree) + drawn if n not in grown] + sorted(n for n in grown if n in shown)


def facing(scene_, cam):
    """The scene (`placed`) facing `cam`, its folders grown to its distance: laid anew where the camera turned or
    came nearer since (a lay a millisecond or two, so it follows a drag, an orbit or a zoom frame by frame)."""
    if scene_['faced'] != (cam['yaw'], cam['pitch'], cam['distance']):
        scene_.update(placed(scene_['tree'], scene_['upright'], scene_['chosen'], cam, scene_['opened']))
    return scene_
