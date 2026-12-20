"""The mirror's schematic in the terminal's cells: laid out, in box-drawing lines, its words over.

What the mirror shows (atlas/mirror.py), knife sharp: no line cut into dots, none between two cells. The
loop is laid round a rectangle in heavy lines (`ring`), the wire in columns whose lanes run square along
tracks between them (`wire`); a lane runs through its corners cell by cell (`walked`); where lanes join one
glyph carries every way out of the cell (a comb's teeth), where one only passes across another the upright
one runs on and the other breaks under it, so a crossing never reads as a join; a head ends a lane where a
flow goes in, pointing at the node it goes into; the words lie over the lines, and each lane's run where
nothing else is is found for what it carries (`laid`), a hung stage's beside its heads (`ring`'s slots).
A word keeps its place beside what it names in the terminal's cells, whatever the zoom spreads between them.
"""
from collections import Counter

#: The ways a line leaves a cell, bits; the glyph each set of them draws, the corners rounded - the loop's
#: heavy -; a lane's head by the way it points, the loop's filled.
UP, DOWN, LEFT, RIGHT = 1, 2, 4, 8
GLYPHS = {UP | DOWN: '\u2502', LEFT | RIGHT: '\u2500', DOWN | RIGHT: '\u256d', DOWN | LEFT: '\u256e', UP | RIGHT: '\u2570',
          UP | LEFT: '\u256f', UP | DOWN | RIGHT: '\u251c', UP | DOWN | LEFT: '\u2524', DOWN | LEFT | RIGHT: '\u252c',
          UP | LEFT | RIGHT: '\u2534', UP | DOWN | LEFT | RIGHT: '\u253c', UP: '\u2502', DOWN: '\u2502', LEFT: '\u2500', RIGHT: '\u2500'}
HEAVY = {UP | DOWN: '\u2503', LEFT | RIGHT: '\u2501', DOWN | RIGHT: '\u250f', DOWN | LEFT: '\u2513', UP | RIGHT: '\u2517',
         UP | LEFT: '\u251b', UP | DOWN | RIGHT: '\u2523', UP | DOWN | LEFT: '\u252b', DOWN | LEFT | RIGHT: '\u2533',
         UP | LEFT | RIGHT: '\u253b', UP | DOWN | LEFT | RIGHT: '\u254b', UP: '\u2503', DOWN: '\u2503', LEFT: '\u2501', RIGHT: '\u2501'}
HEADS, FILLED = {RIGHT: '\u25b8', LEFT: '\u25c2', DOWN: '\u25be', UP: '\u25b4'}, {RIGHT: '\u25b6', LEFT: '\u25c0', DOWN: '\u25bc', UP: '\u25b2'}
#: The seconds a flow's packet takes along its lane, how far apart the flows' packets start, a share of the
#: way (the golden one, so no two run together), its cells; a stage hanging off the loop from the one it
#: hangs from, rows - two line cells between the heads of a lane both ways -; the sweeps that order the
#: wire's columns; the line cells at least before a head on the loop.
TRAVEL_S, PHASE, TRAIL, SPUR, SWEEPS, LEAD = 2.0, 0.618, 3, 5, 4, 3


def looped(stages, edges, back):
    """The loop: of the runs of `edges` {(a, b)} among `stages` back to where they began, the longest - one
    through what comes back (`back`) first among equals -, its stages in order from its earliest in the
    pass; none where no run comes back."""
    after, rank, best = {n: sorted(b for a, b in edges if a == n) for n in stages}, {n: k for k, n in enumerate(stages)}, ()
    for s in stages:   # each run once, from its earliest stage
        todo: list[tuple[int, ...]] = [(s,)]
        while todo:
            path = todo.pop()
            for m in after[path[-1]]:
                if m == s and len(path) > 1:
                    best = max(best, (len(path), any((p, q) in back for p, q in zip(path, path[1:] + (s,))), path))
                elif m not in path and rank[m] > rank[s]:
                    todo.append(path + (m,))
    return list(best[2]) if best else []


def hanging(loop, stages, edges):
    """{stage off `loop`: (the stage it hangs from, its hops out)}, the nearest first: by `edges` {(a, b)}
    either way from the loop out, breadth first; one joined to none hung from the loop's first."""
    near = {n: sorted({b for a, b in edges if a == n} | {a for a, b in edges if b == n}) for n in stages}
    hops, hung, reached = dict.fromkeys(loop, 0), {}, list(loop)
    for n in reached:   # the list grows as it is read
        for m in near[n]:
            if m not in hops:
                hops[m], hung[m] = hops[n] + 1, (n, hops[n] + 1)
                reached.append(m)
    hung.update({m: (loop[0], 1) for m in stages if m not in hops})
    return hung


def _onward(nodes, edges, starts):
    """`edges` (from, to) less those that close a loop: back to a node still being followed, depth first from
    `starts`, then from each node not yet reached, in order."""
    after, seen, back = {n: sorted({b for a, b in edges if a == n}) for n in nodes}, {}, set()
    for root in [*starts, *sorted(nodes)]:
        if root in seen:
            continue
        seen[root], todo = True, [(root, iter(after.get(root, ())))]
        while todo:   # seen: True while followed, False once done
            n, ahead = todo[-1]
            m = next(ahead, None)
            if m is None:
                seen[n] = False
                todo.pop()
            elif seen.get(m):
                back.add((n, m))
            elif m not in seen:
                seen[m] = True
                todo.append((m, iter(after.get(m, ()))))
    return [e for e in edges if e not in back]


def depths(nodes, edges):
    """{node: its column}: the longest run along `edges` (from, to) - less those closing a loop (`_onward`) -
    from a node none reaches."""
    onward = _onward(nodes, edges, sorted(n for n in nodes if not any(b == n for _a, b in edges)))
    left, depth = {n: {a for a, b in onward if b == n} for n in nodes}, {}
    while left:   # no loop is left: some node has every edge in laid
        n = min(m for m in left if not left[m])
        depth[n] = 1 + max((depth[a] for a, b in onward if b == n), default=-1)
        del left[n]
        for into in left.values():
            into.discard(n)
    return depth


def _ordered(columns, near):
    """`columns` [[node]] each sorted in place by its nodes' neighbours' mean places (`near` {node: [node]}),
    SWEEPS sweeps, a column's places about its middle."""
    for _ in range(SWEEPS):
        place = {n: i - (len(c) - 1) / 2 for c in columns for i, n in enumerate(c)}
        for column in columns:
            column.sort(key=lambda n: (sum(place[m] for m in near[n]) / len(near[n]) if near[n] else place[n], n))


def _tracked(hops, key, y):
    """The tracks of a channel's `hops` (from, to), left to right - `key` {hop: its track}, `y` {node: its
    row} -: a lane comes into its track on the left at its maker's row and leaves on the right at its
    taker's, crossing the tracks it passes whose runs hold that row; neighbours swapped while that crosses
    less, from the order of the tracks' nodes' rows."""
    keys = sorted({key[h] for h in hops}, key=lambda k: (y[k[0]], k[1]))
    ins = {k: {y[p] for p, q in hops if key[(p, q)] == k} for k in keys}   # a row's line once, however many lanes
    outs = {k: {y[q] for p, q in hops if key[(p, q)] == k} for k in keys}
    run = {k: (min(ins[k] | outs[k]), max(ins[k] | outs[k])) for k in keys}

    def crossed(a, b):   # a left of b
        return sum(run[a][0] <= r <= run[a][1] for r in ins[b]) + sum(run[b][0] <= r <= run[b][1] for r in outs[a])
    for _ in keys:
        for i in range(len(keys) - 1):
            if crossed(keys[i + 1], keys[i]) < crossed(keys[i], keys[i + 1]):
                keys[i], keys[i + 1] = keys[i + 1], keys[i]
    return keys


def _rooted(hung):
    """({a stage: those hung from it}, {a hung stage: the loop's it hangs from in the end}) of `hung` (`hanging`)."""
    kids, root = {}, {}
    for m, (p, _hops) in hung.items():
        kids.setdefault(p, []).append(m)
        root[m] = root.get(p, p)
    return kids, root


def _beside(loop, hung, root, said, names):
    """({the loop's stage: the cells left of it}, {... right}) what hangs from it is written in."""
    hangs = {s: [m for m in hung if root[m] == s] for s in loop}
    left = {s: max([len(said(hung[m][0], m)[0]) + 2 for m in hangs[s]], default=0) for s in loop}
    right = {s: max([len(said(hung[m][0], m)[1]) + 2 for m in hangs[s]] + [len(names[m]) + 2 for m in hangs[s]],
                    default=0) for s in loop}
    return left, right


def _across(loop, said, names, left, right):
    """(the columns of the loop's dots along the top, those back along the bottom, the right side's) from 0: the dots
    apart by the word in the line, the name, the hung words."""
    n, t = len(loop), (len(loop) + 1) // 2
    top, bottom = loop[:t], loop[t:]
    side, lead = [' \u00b7 '.join(w for w in said(loop[i], loop[(i + 1) % n]) if w) for i in range(n)], 2 * LEAD + 4
    gaps = [max(len(side[i]) + lead, len(names[top[i]]) + 4, right[top[i]] + left[top[i + 1]] + 3) for i in range(t - 1)]
    backs = [max(len(side[t + j]) + lead, len(names[bottom[j + 1]]) + 4, right[bottom[j + 1]] + left[bottom[j]] + 3)
             for j in range(len(bottom) - 1)]
    tl = max(LEAD + 2, left[top[0]] + 2)
    tr = max(LEAD + 2, len(names[top[-1]]) + 4, right[top[-1]] + 2, len(side[t - 1]) + lead)
    bl = max(LEAD + 2, left[bottom[-1]] + 2, len(side[-1]) + lead)
    br = max(LEAD + 2, len(names[bottom[0]]) + 4, right[bottom[0]] + 2)
    inner = max(tl + sum(gaps) + tr, bl + sum(backs) + br)
    xt = [tl + (inner - tl - sum(gaps) - tr) // 2 + sum(gaps[:i]) for i in range(t)]
    xb = [inner - br - (inner - bl - sum(backs) - br) // 2 - sum(backs[:j]) for j in range(len(bottom))]
    return xt, xb, inner


def _round(top, bottom, xt, xb, x1, *, y0, y1):
    """The loop's own routes, heavy: along the top, down the right side, back along the bottom, up the left side."""
    routes = [(top[i], top[i + 1], [(xt[i] + 1, y0), (xt[i + 1] - 1, y0)], True) for i in range(len(top) - 1)]
    routes.append((top[-1], bottom[0], [(xt[-1] + 1, y0), (x1, y0), (x1, y1), (xb[0] + 1, y1)], True))
    routes += [(bottom[j], bottom[j + 1], [(xb[j] - 1, y1), (xb[j + 1] + 1, y1)], True) for j in range(len(bottom) - 1)]
    return routes + [(bottom[-1], top[0], [(xb[-1] - 1, y1), (0, y1), (0, y0), (xt[0] - 1, y0)], True)]


def _spurs(hung, above, marks, said):
    """(the hung stages' routes, the slots beside their heads): straight out from the loop, those of `above` upward."""
    routes, slots = [], []
    for m, (p, _hops) in hung.items():
        (px, py), (mx, my), o = marks[p], marks[m], -1 if m in above else 1
        routes.append((p, m, [(px, py + o), (px, py + 2 * o), (mx, py + 2 * o), (mx, my - o)], False))
        out, back = said(p, m)
        slots += [(mx, my, -2, -o, (p, m), 0, -1)] if out else []
        slots += [(px, py, 2, o, (p, m), 1, 1)] if back else []
    return routes, slots


def _chorded(chords, marks, y0):
    """The routes of `chords` [(a, b)] across the loop, each on a row of its own inside, `y0` the top's."""
    routes = []
    for k, (a, b) in enumerate(chords):
        (ax, ay), (bx, by), row = marks[a], marks[b], y0 + 3 + k
        routes.append((a, b, [(ax, ay + (1 if ay == y0 else -1)), (ax, row), (bx, row), (bx, by + (1 if by == y0 else -1))],
                       False))
    return routes


def ring(loop, hung, chords, said, names):
    """The loop laid in cells from (0, 0): (marks {node: its dot's cell}, named {node: its name's offset from
    its dot}, routes [(a, b, corners, heavy)] - from the cell beside a's dot to the cell beside b's -, slots
    [(x, y, across, down, (a, b), way, grows)] where a hung stage's lane is written each way (0 a to b) - by
    a cell of the layout and its offset from it in the terminal's cells, the side it grows to -, (width,
    height)): its first half along the top left to right in heavy lines, the rest back along the bottom, the
    last up the left side to the first, LEAD line cells at least before a head, a stage's name inside, room
    for what passes in the line on its way - a side's on its run to the corner -; `hung` (`hanging`)
    straight out SPUR rows, what passes beside the head it goes into; `chords` [(a, b)] across it on rows of
    their own inside, a row clear either side; `said` (a, b) -> (what goes a to b, what comes back)."""
    t = (len(loop) + 1) // 2
    top, bottom, (kids, root) = loop[:t], loop[t:], _rooted(hung)
    xt, xb, x1 = _across(loop, said, names, *_beside(loop, hung, root, said, names))
    above = {m for m in hung if root[m] in top}
    y0 = max([hung[m][1] * SPUR for m in above], default=0)
    y1 = y0 + (5 + len(chords) if chords else 3)
    marks = {**{s: (x, y0) for s, x in zip(top, xt)}, **{s: (x, y1) for s, x in zip(bottom, xb)}}
    for m, (p, _hops) in hung.items():   # the nearest first: the stage it hangs from laid before it
        marks[m] = (marks[p][0] + 4 * kids[p].index(m), marks[p][1] + (-SPUR if m in above else SPUR))
    named = {**dict.fromkeys(top, (2, 1)), **dict.fromkeys(bottom, (2, -1)), **dict.fromkeys(hung, (2, 0))}
    out, slots = _spurs(hung, above, marks, said)
    routes = _round(top, bottom, xt, xb, x1, y0=y0, y1=y1) + out + _chorded(chords, marks, y0)
    low = max([h * SPUR for m, (_p, h) in hung.items() if m not in above], default=0)
    return marks, named, routes, slots, (_wide(x1, marks, named, names, slots, said), y1 + 1 + low)


def _wide(x1, marks, named, names, slots, said):
    """The ring's width: its right side's `x1`, its dots, what is written beside them and their names."""
    return max([x1 + 1] + [x + 1 for x, _y in marks.values()]
               + [x + dx + len(said(*lane)[1]) for x, _y, dx, _dy, lane, d, _w in slots if d]
               + [marks[nd][0] + dx + len(names[nd]) for nd, (dx, _dy) in named.items()])


def _chained(lanes, depth, columns):
    """([each lane's way: its ends and its places in the columns between], [(from, to)] their hops, {node or place: its
    column}); the places put in `columns`."""
    col, chains = dict(depth), []
    for u, v in lanes:
        chain = [u]
        for c in range(col[u] + 1, col[v]):
            via = -10 - len(col)
            col[via] = c
            columns[c].append(via)
            chain.append(via)
        chains.append(chain + [v])
    return chains, [(p, q) for chain in chains for p, q in zip(chain, chain[1:])], col


def _channels(columns, hops, y, col):
    """({hop: its track}, [the tracks of the channel after each column, in order]): a fan's lanes one track, by `y` {node
    or place: its row} and `col` {... its column}."""
    outs, ins = Counter(p for p, _q in hops), Counter(q for _p, q in hops)
    key = {(p, q): (p, 0) if outs[p] >= ins[q] else (q, 1) for p, q in hops}
    return key, [_tracked([h for h in hops if col[h[0]] == c], key, y) for c in range(len(columns))]


def _rowed(columns, hops, pinned):
    """({node or place: its row}, the rows): `columns` ordered in place so that `hops` [(from, to)] cross little, each
    about the middle, `pinned` (top, bottom) at their ends."""
    _ordered(columns, {n: [q for p, q in hops if p == n] + [p for p, q in hops if q == n] for c in columns for n in c})
    top, bottom = pinned
    for column in columns:
        column.sort(key=lambda n: (n != top) + (n == bottom))
    tall = max((len(c) for c in columns), default=0)
    y = {n: (tall - len(c)) // 2 + i for c in columns for i, n in enumerate(c)}
    y.update({n: row for n, row in ((top, 0), (bottom, tall - 1)) if n in y})
    return y, tall


def _widths(columns, names, tracks):
    """([each column's left cell], [its last]): a column its dots, its names, a blank, its tracks two apart, a head."""
    xs, ends, x = [], [], 0
    for c, column in enumerate(columns):
        xs.append(x)
        ends.append(x + 3 + max((len(names[n]) for n in column if n in names), default=0))
        x = ends[-1] + 2 * len(tracks[c]) + 2
    return xs, ends


def wire(nodes, lanes, asks, names, depth=None, pinned=(None, None)):
    """The wire laid in cells from (0, 0): (marks {node: its dot's cell}, routes [(u, v, corners, heavy)] - from
    the cell past u's name to the cell before v's dot, light -, (width, height)); `lanes` [(u, v)] each from its left
    node to its right one, the columns `depth` {node: its column} or by `asks` (from, to) (`depths`), each node's
    dot then its name - one of no name (a port) its dot alone, its lanes from it or into it -, `pinned` (top,
    bottom) at the top and the bottom of their columns; a lane past a column straight through it at a place of
    its own, a fan's lanes one track and its teeth."""
    depth = depth or depths(nodes, asks)
    columns = [[n for n in nodes if depth[n] == c] for c in range(max(depth.values(), default=-1) + 1)]
    chains, hops, col = _chained(lanes, depth, columns)
    y, tall = _rowed(columns, hops, pinned)
    key, tracks = _channels(columns, hops, y, col)
    xs, ends = _widths(columns, names, tracks)
    at = {(c, k): ends[c] + 1 + 2 * j for c, ts in enumerate(tracks) for j, k in enumerate(ts)}
    place = {n: (xs[col[n]], y[n]) for c in columns for n in c}
    track = {(p, q): at[(col[p], k)] for (p, q), k in key.items()}
    routes = [_run(chain, names, place, track) for chain in chains]
    return {n: cell for n, cell in place.items() if n in names}, routes, (ends[-1] - 1 if columns else 0, tall)


def _run(chain, names, place, track):
    """A lane's route through its `chain`: from past its first node's name, its tracks' rows, to before its last's dot;
    `place` {node: its cell}, `track` {(from, to): its track's column}."""
    u, v, (x0, y0), (x1, y1) = names[chain[0]], names[chain[-1]], place[chain[0]], place[chain[-1]]
    corners = [(x0 + (3 + len(u) if u else 0), y0)]
    for p, q in zip(chain, chain[1:]):
        corners += [(track[(p, q)], place[p][1]), (track[(p, q)], place[q][1])]
    return chain[0], chain[-1], corners + [(x1 - bool(v), y1)], False


def walked(corners):
    """The cells a lane passes through `corners` in order: straight along a row or a column, along the row
    first and then the column where a corner shares neither with the one before."""
    out = [corners[0]]
    for c, r in corners[1:]:
        for tc, tr in ((c, out[-1][1]), (c, r)):
            pc, pr = out[-1]
            dc, dr = (tc > pc) - (tc < pc), (tr > pr) - (tr < pr)
            out += [(pc + dc * k, pr + dr * k) for k in range(1, max(abs(tc - pc), abs(tr - pr)) + 1)]
    return out


def toward(cell, at):
    """The way from `cell` to the cell `at`: along its longer distance."""
    dc, dr = at[0] - cell[0], at[1] - cell[1]
    return (RIGHT if dc > 0 else LEFT) if abs(dc) >= abs(dr) else (DOWN if dr > 0 else UP)


def _passed(lanes):
    """({cell: [(the ways a lane takes out of it, its ink, heavy)]}, {cell: (a head, its ink)}, [its cells] a lane)."""
    per, heads, paths = {}, {}, []
    for start, end, corners, ink, into, back, heavy in lanes:
        cells, ways, tips = walked(corners), {}, FILLED if heavy else HEADS
        for cell, at in ((cells[0], start), (cells[-1], end)):
            ways[cell] = ways.get(cell, 0) | toward(cell, at)
        for (pc, pr), (qc, qr) in zip(cells, cells[1:]):
            go, come = (RIGHT, LEFT) if qc > pc else (LEFT, RIGHT) if qc < pc else (DOWN, UP) if qr > pr else (UP, DOWN)
            ways[(pc, pr)], ways[(qc, qr)] = ways.get((pc, pr), 0) | go, ways.get((qc, qr), 0) | come
        for cell, bits in ways.items():
            per.setdefault(cell, []).append((bits, ink, heavy))
        heads.update({cells[-1]: (tips[toward(cells[-1], end)], into)} if into is not None else {})
        heads.update({cells[0]: (tips[toward(cells[0], start)], back)} if back is not None else {})
        paths.append(cells)
    return per, heads, paths


def _glyphed(per):
    """{cell: (char, ink)} of the lanes through each cell (`_passed`): one across another, joining none of it, the
    upright on; else every way out of the cell any lane takes."""
    out = {}
    for cell, got in per.items():
        ways, glyphs = {bits for bits, _i, _h in got}, HEAVY if all(h for _b, _i, h in got) else GLYPHS
        if ways == {LEFT | RIGHT, UP | DOWN}:
            out[cell] = (glyphs[UP | DOWN], next(ink for bits, ink, _h in got if bits == UP | DOWN))
        else:
            mask = 0
            for bits in ways:
                mask |= bits
            out[cell] = (glyphs[mask], got[-1][1])
    return out


def _free(paths, per, out, cols, rows):
    """Each of `paths`' longest run along a row of cells it alone passes straight through: one ends where another lane,
    a head, a text, a turn or the drawing's edge is."""
    runs = []
    for cells in paths:
        best, run = [], []
        for cell in cells + [None]:
            if cell in per and len(per[cell]) == 1 and per[cell][0][0] == LEFT | RIGHT and out[cell][0] in '\u2500\u2501' \
                    and 0 <= cell[0] < cols and 0 <= cell[1] < rows:
                run.append(cell)
            else:
                best, run = max(best, run, key=len), []
        runs.append(best)
    return runs


def laid(lanes, texts, cols, rows):
    """({(col, row): (char, ink)}, [cells] a lane, [cells] a lane's run): `lanes` [(from, to, corners, ink,
    head in, head out, heavy)] - each from the cell beside its node `from` through `corners` to the cell
    beside `to`, a head (its ink, or None) where a flow goes into `to` and one where a flow comes back into
    `from` - in lines, heads and the ways they reach their nodes, heavy where every lane through a cell is;
    then `texts` [(col, row, text, ink)] over them; all on a drawing `cols` by `rows` cells, the lanes' cells
    in order besides and each lane's longest run along a row of cells it alone passes straight through, no
    head nor text on one: where what it carries may be written."""
    per, heads, paths = _passed(lanes)
    out = _glyphed(per)
    out.update(heads)
    for col, row, text, ink in texts:
        out.update({(col + k, row): (ch, ink) for k, ch in enumerate(text)})
    return ({cell: v for cell, v in out.items() if 0 <= cell[0] < cols and 0 <= cell[1] < rows}, paths,
            _free(paths, per, out, cols, rows))


def trail(path, forward, now, k):
    """([cells] the `k`th flow's packet lies on at `now`, its head first, TRAIL long; whether it is home, its
    head on the cell before its taker): run along `path` from its first cell to its last - back where not
    `forward` - every TRAVEL_S, the flows' packets PHASE apart."""
    way = path if forward else path[::-1]
    at = int((now / TRAVEL_S + k * PHASE) % 1.0 * len(way))
    return way[max(0, at - TRAIL + 1):at + 1][::-1], at == len(way) - 1


def dot(path, forward, now, k):
    """The cell of `path` the head of the `k`th flow's packet is on at `now` (`trail`)."""
    return trail(path, forward, now, k)[0][0]
