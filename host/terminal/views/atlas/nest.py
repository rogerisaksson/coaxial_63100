"""A mirror node's own parts laid: the data through them, what each uses, in a level of its own.

What atlas/nested.py opens, its head saying how it reads: `nest` lays the parts of a node in columns as the
wire is (schematic.wire), its ports on its frame where the lanes outside meet it.
"""
import functools

from terminal.views.atlas import detail, scene, schematic
from tools.dev import atlas_flow
from tools.dev.atlas_tree import TIES

#: Each kind's ink (atlas_flow.KINDS: the pass, the wire, a call, what comes back); a part's use of another's.
INKS, USES = (scene.TITLE, scene.NOTE, scene.TIE_OUT, scene.HIT), scene.EDGE
#: The ports a lane meets an open node by, on its frame's left, right, top and bottom; the cells kept clear about a
#: frame - a lane outside on its way to a port runs there.
PORTS, CLEAR = {'L': -1, 'R': -2, 'T': -3, 'B': -4}, 1
L, R, T, B = PORTS['L'], PORTS['R'], PORTS['T'], PORTS['B']


def names(tree, nodes):
    """{node: its name}: its own, the folder it is in before it where two share one."""
    own = {n: scene.short(tree, n) for n in nodes}
    shared = {s for s in own.values() if list(own.values()).count(s) > 1}
    return {n: '/'.join(tree.id[n].rstrip('/').split('/')[-2:]) + s[len(s.rstrip('/')):] if s in shared else s
            for n, s in own.items()}


def made(tree, node):
    """Where a word is made, as the tree writes it: its file and its function's name."""
    return '%s \u203a %s' % (scene.short(tree, tree.up[node]), tree.id[node].rpartition('::')[2]) if node >= 0 else ''


@functools.lru_cache(maxsize=2)
def _kids(tree):
    """{node: its children}."""
    out = {}
    for n, up in enumerate(tree.up):
        out.setdefault(up, set()).add(n)
    return out


@functools.lru_cache(maxsize=2)
def _uses(tree):
    """{node: [(user, used)]}: the atlas's ties of use - imports, includes, names - by their two ends' nearest
    common ancestor, the node whose parts they join."""
    out = {}
    for s, d, t in zip(tree.src, tree.dst, tree.tie):
        above, m = set(), s
        while m >= 0:
            above.add(m)
            m = tree.up[m]
        m = d
        while m >= 0 and m not in above:
            m = tree.up[m]
        if TIES[t] != 'wire' and m >= 0 and m not in (s, d):
            out.setdefault(m, []).append((s, d))
    return out


def side(mark, corner):
    """The port (PORTS) a lane meets a node by: from the node's sign (`mark`) to its corner beside it."""
    dx, dy = corner[0] - mark[0], corner[1] - mark[1]
    return (R if dx > 0 else L) if dy == 0 else (B if dy > 0 else T)


def _ports(level, node):
    """{(from, to): the port a flow that way between `node` and one beside it on `level` passes}; a lane's way back
    where no lane goes so."""
    ports = {}
    for a, b, corners, *_rest in level['lanes']:
        if node in (a, b):
            ports[(a, b)] = side(level['marks'][node], corners[0] if a == node else corners[-1])
    for (a, b), g in list(ports.items()):
        ports.setdefault((b, a), g)
    return ports


def _owner(level, node, kids, ports):
    """(a node of the tree, out of `node` or in) -> its part of `node`, else the port its flow passes."""
    tree = level['tree']

    def owner(n, out=True):
        m = n
        while m >= 0 and m not in kids:
            m = tree.up[m]
        far = level['owner'](n, out) if m < 0 else None
        return m if m >= 0 else ports.get((node, far) if out else (far, node))
    return owner


def _data(level, owner):
    """{(from, to, kind): [what passes]} between the parts and the ports of a node, `owner` its `_owner`."""
    data = {}
    for fa, fb, kind, label in level['flow']:
        a, b = owner(fa, False), owner(fb)
        if a is not None and b is not None and a != b and max(a, b) >= 0:
            data.setdefault((a, b, kind), []).append(label)
    return data


def _ties(level, node):
    """[(user, used)] the parts of `node` are joined by, of a page's files alone where the mirror keeps to one
    (`reach`, atlas/apps.py)."""
    kept = level['reach']
    return [(s, d) for s, d in _uses(level['tree']).get(node, ()) if kept is None or s in kept and d in kept]


def _bound(level, owner):
    """{(used, user)} of `level`'s own ties through a port of the node, one end of each in it; none of the mirror's."""
    ends = [(owner(d, False), owner(s)) for s, d in (_ties(level, level['node']) if 'up' in level else ())]
    return {(a, b) for a, b in ends if a is not None and b is not None and (a < 0) != (b < 0)}


def _hung(data, used):
    """([the parts the data passes through, or the one most use], [(a part in, one hung from it)], {the parts}): each
    part of `used` {(used, user)} from the nearest already in."""
    near = {}
    for d, s in used:
        near.setdefault(d, set()).add(s)
        near.setdefault(s, set()).add(d)
    stations = sorted({n for a, b, _k in data for n in (a, b) if n >= 0})
    queue = stations or sorted(near, key=lambda n: (-len(near[n]), n))[:1]
    starts, hung, seen = list(queue), [], set(queue)
    for p in queue:   # the list grows as it is read
        for r in sorted(near.get(p, set()) - seen):
            seen.add(r)
            queue.append(r)
            hung.append((p, r))
    return starts, hung, seen


def _rightward(data):
    """Whether as much passes in from the left and out to the right as the other way."""
    return sum(len(v) for (a, b, _k), v in data.items() if a == L or b == R) \
        >= sum(len(v) for (a, b, _k), v in data.items() if a == R or b == L)


def _run(data, starts):
    """{part or port the data passes: its column}: its depth along the data, the way the most of it goes; the one part
    of `starts` alone where none passes."""
    rightward = _rightward(data)
    depth = schematic.depths(sorted({n for a, b, _k in data for n in (a, b)}), sorted({(a, b) for a, b, _k in data})) \
        if any(n >= 0 for a, b, _k in data for n in (a, b)) else {starts[0]: 0}
    top = max(depth.values())
    return {n: d if rightward else top - d for n, d in depth.items()}


def _columned(data, starts, hung, used, bound):
    """{part or port: its column}: the data's run, a part beside the one it hangs from - before it where its data goes
    into it -, a port used only beside the part it reaches, the top's and the bottom's a column of their own, the
    left's the first, the right's the last."""
    col = _run(data, starts)
    for p, r in hung:
        col[r] = col[p] - 1 if (r, p) in used else col[p] + 1
    for a, b in sorted(bound):
        g, c = (a, b) if a < 0 else (b, a)
        col.setdefault(g, col[c] - 1 if a < 0 else col[c] + 1)
    col = _apart(col, [(a, b) for a, b, _k in data] + sorted(bound))
    low = min(c for n, c in col.items() if n not in (L, R))
    col = {n: c - low + (L in col) for n, c in col.items()}
    col.update({L: 0} if L in col else {})
    col.update({R: max(c for n, c in col.items() if n != R) + 1} if R in col else {})
    return col


def _apart(col, ends):
    """`col` with the top and bottom ports in one column, no part that one of `ends` [(from, to)] joins to them in it."""
    if T in col and B in col:
        col[B] = col[T]
    tb = col.get(T, col.get(B))
    if tb is not None and any(col[n] == tb for a, b in ends if {a, b} & {T, B} for n in (a, b) if n >= 0):
        return {n: c + (c >= tb and n not in (T, B)) for n, c in col.items()}
    return col


def _paired(data, hung, bound, col):
    """{(left, right): ([(kind, from, to)] that way, [...] back)}: the lanes between the columns `col`, those no data
    passes empty."""
    pairs = {}
    for a, b, kind in data:
        u, v = (a, b) if col[a] < col[b] else (b, a)
        pairs.setdefault((u, v), ([], []))[(u, v) != (a, b)].append((kind, a, b))
    for p, r in hung + sorted(bound):
        pairs.setdefault((p, r) if col[p] < col[r] else (r, p), ([], []))
    return pairs


def _framed(col, marks, size, gates):
    """(the frame (x0, y0, x1, y1), the anchor, {port: its cell on the frame}) round a wire of `size` (width, height)
    whose cells are `marks`, every side of `gates` a port."""
    width, tall = size
    x0, x1 = -1 - (L not in col), marks[R][0] + 1 if R in col else width + 1
    y0, y1 = -1, tall
    cx, cy = (x0 + x1) // 2, marks[L if L in col else R][1] if {L, R} & set(col) else (y0 + y1) // 2
    port = {g: (x0, cy) if g == L else (x1, cy) if g == R else (marks[g][0] if g in marks else cx, y0 if g == T else y1)
            for g in gates}
    return (x0, y0, x1, y1), (cx, cy), port


def _inked(way):
    """The ink of what goes one `way` of a lane: what comes back's, else its first kind's; None of nothing."""
    kinds = [kind for kind, _a, _b in way]
    return (INKS[-1] if len(INKS) - 1 in kinds else INKS[kinds[0]]) if kinds else None


def _told(tree, owner, data, maker, way):
    """What one `way` of a lane carries: [(kind, [(word, where it is made, where it is taken)])]."""
    took = atlas_flow.takers(tree)
    return [(kind, [(w, maker[w], detail.took(tree, [t for t in took.get((kind, w), ()) if t >= 0 and owner(t) == b]))
                    if w in maker else (w, None, None) for w in sorted(set(data[(a, b, kind)]))]) for kind, a, b in way]


def _ringed(rings, data, maker, shown, way):
    """Each flow of a lane's `way` told at the two parts it joins, in `rings` {part: its flows}."""
    for kind, a, b in way:
        words = sorted(set(data[(a, b, kind)]))
        arrows = ('\u21ba', '\u21ba') if kind == len(INKS) - 1 else ('\u2192', '\u2190')
        text, by = ', '.join(words), ', '.join(sorted({maker[w] for w in words if maker.get(w)}))
        for end, other, arrow in ((a, b, arrows[0]), (b, a, arrows[1])):
            if end >= 0:
                rings[end].append((arrow, text, shown[other], by))


def _leaning(rings, used, shown, u, v):
    """A lane no data passes, one of `u` and `v` using the other, told at both in `rings`; its two heads: the used
    one's data into its user."""
    for d, s in ((u, v), (v, u)):
        for end, other, arrow in ((s, d, '\u2190'), (d, s, '\u2192')):
            if (d, s) in used and end >= 0:
                rings[end].append((arrow, 'used', shown[other], ''))
    return USES if (u, v) in used else None, USES if (v, u) in used else None


def _laned(level, owner, data, used, routes, *, pairs, parts, shown):
    """(`lanes`, `said`, `dots`, `rings`) of `nest`: each lane of `routes` its flows each way (the pass's heavy) and
    what it carries; a part's use of another's in its ink."""
    tree = level['tree']
    maker = {label: made(tree, n) for label, n in atlas_flow.makers(tree).items()}
    lanes, said, dots, rings = [], [], [], {n: [] for n in parts}
    for u, v, corners, _heavy in routes:
        fore, back = pairs[(u, v)]
        for way in (fore, back):
            _ringed(rings, data, maker, shown, way)
        said.append((_told(tree, owner, data, maker, fore), _told(tree, owner, data, maker, back)))
        dots += [(len(lanes), True)] * len(fore) + [(len(lanes), False)] * len(back)
        if fore or back:
            heavy = any(kind == 0 for kind, _a, _b in fore + back)
            lanes.append((u, v, corners, _inked(fore) or _inked(back), _inked(fore), _inked(back), heavy))
        else:
            lanes.append((u, v, corners, USES, *_leaning(rings, used, shown, u, v), False))
    return lanes, said, dots, rings


def nest(level, node):
    """The node `node` of `level` (the mirror, or a nest) opened, or None where it holds fewer than two parts:
    a level of its own - `marks` {part or port: its cell}, `own` and `named` its parts' names and their
    offsets, `lanes` (as the mirror's) and `said` what each carries, `dots` [(lane, forward)] a flow, `rings`
    {part: its flows}, `owner` (a node of the tree, out of it or in -> the part holding it, or the port its
    flow passes), `frame` (x0, y0, x1, y1), `ports` {(from, to): the port a flow that way between it and a node
    beside it passes} and `port` {port: its cell on the frame}, `anchor` the cell laid where the node is and
    `box` its frame's reach from there - in cells of its own; as it opens (nested.opened) its `scale`, `origin`
    and `unit`: the mirror's cell its anchor is at, its cells a cell of its own."""
    tree, ports = level['tree'], _ports(level, node)
    owner = _owner(level, node, _kids(tree).get(node, set()), ports)
    data = _data(level, owner)
    used = {(owner(d), owner(s)) for s, d in _ties(level, node)}   # the used one's data into its user
    starts, hung, seen = _hung(data, used)
    parts = sorted(seen)
    bound = {(a, b) for a, b in _bound(level, owner) if max(a, b) in seen}
    gates = sorted({n for a, b, _k in data for n in (a, b) if n < 0} | {min(a, b) for a, b in bound})
    if len(parts) < 2:
        return None
    own, col = names(tree, parts), _columned(data, starts, hung, used, bound)
    pairs = _paired(data, hung, bound, col)
    marks, routes, size = schematic.wire(parts + gates, sorted(pairs), (), {**own, **dict.fromkeys(gates, '')},
                                         col, (T if T in col else None, B if B in col else None))
    frame, anchor, port = _framed(col, marks, size, set(ports.values()))   # every side a lane meets it by, a port
    shown = {**own, **{g: _beyond(level, node, ports, g) for g in gates}}
    lanes, said, dots, rings = _laned(level, owner, data, used | bound, routes, pairs=pairs, parts=parts, shown=shown)
    out = {'tree': tree, 'node': node, 'marks': {**{n: marks[n] for n in parts}, **port}, 'own': own,
           'named': {n: (2, 0) for n in parts}, 'lanes': lanes, 'said': said, 'dots': dots, 'rings': rings, 'owner': owner,
           'flow': level['flow'], 'frame': frame, 'ports': ports, 'port': port, 'anchor': anchor, 'nests': {},
           'inks': dict.fromkeys(parts, scene.EDGE), 'up': level, 'reach': level['reach']}
    out['box'] = box(out, anchor[0])
    return out


def _beyond(level, node, ports, gate):
    """The name of what lies through `node`'s port `gate` (`ports` {(from, to): port}) on `level`: a node of
    it, or one of its own ports - what lies beyond that."""
    far = next((a if b == node else b for (a, b), g in ports.items() if g == gate), None)
    if far is None or far >= 0:
        return level['own'].get(far, '')
    return _beyond(level['up'], level['node'], level['ports'], far)


def box(inner, cx):
    """(left, right, up, down): the cells of nest `inner`'s frame, clear about it, from its column `cx`."""
    (x0, y0, x1, y1), cy = inner['frame'], inner['anchor'][1]
    return cx - x0 + CLEAR, x1 - cx + CLEAR, cy - y0 + CLEAR, y1 - cy + CLEAR
