"""Balloons on a drawing: a thing's key and word framed over it, a tail down to it.

    cells = balloons.laid([((row, col), 'F1', 'sit')], width, height, lit=False, shut=docked)

A balloon is three rows - the instruments' frame's top edge, ' key word ', its bottom edge -
centred over its thing's cell; nearest first, one meeting a balloon laid before it rises over it,
its tail longer and behind the balloons it passes. A thing off the drawing or behind the cells
`shut` (a picture docked on it) has its balloon at the cell nearest it on its row, its tip
pointing on to it.
"""
from coaxial.graphics.callouts import FRAME_CORNERS, FRAME_INK, line, packed
from coaxial.graphics.inset import NOTE_INK, PLATE
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y

#: A balloon's word's ink (the instruments' label); its tail, the notch it leaves the frame by,
#: its tip on the thing, and by the side the thing is on where it is out of sight.
WORD_INK, TAIL, NOTCH, TIP, TIPS = (214, 220, 228), '\u2502', '\u252c', '\u25be', {-1: '\u25c2', 1: '\u25b8'}
#: A dock's ring, one the robot may take and the one taken.
RING, TAKEN = '\u25cb', '\u25c9'


def _dotted(a, b, width, height):
    """{(row, col): braille bits} of a line of dots from cell `a` to cell `b` (row, col), centre to centre."""
    import numpy as np
    dots = np.zeros((height * DOTS_Y, width * DOTS_X), bool)
    line(dots, (a[1] * DOTS_X + 1, a[0] * DOTS_Y + 2), (b[1] * DOTS_X + 1, b[0] * DOTS_Y + 2))
    cells, bits = dots.reshape(height, DOTS_Y, width, DOTS_X), np.zeros((height, width), int)
    for x in range(DOTS_X):
        for y in range(DOTS_Y):
            bits += cells[:, y, :, x] * BRAILLE_BITS[x][y]
    return {(int(r), int(c)): int(bits[r, c]) for r, c in zip(*np.nonzero(bits))}


def _middle(rings, centre, size):
    """The middle cell of `rings` - of those seen -, or the projected 3D ring `centre` where one of them leaves the
    viewport `size` (width, height) or clips behind the camera; None with neither."""
    seen = [p for p in rings if p]
    in_view = len(seen) == len(rings) and (
        size is None or all(0 <= p[0] < size[1] and 0 <= p[1] < size[0] for p in seen))
    if centre is not None and not (rings and in_view):
        return centre
    return tuple(round(sum(c) / len(seen)) for c in zip(*seen)) if seen else None


def between(places, verbs, kind, rings, mine=None, centre=None, size=None):
    """(`places` with the balloon of verb `kind` nearest `rings`' middle at it, that middle - falling back
    to the projected 3D ring `centre` when any ring leaves the viewport or clips behind the camera -,
    its index): a thing's balloon between its docks."""
    mid = _middle(rings, centre, size)
    if mine is None:
        near = [(abs(p[0] - mid[0]) + abs(p[1] - mid[1]), i) for i, (p, v) in enumerate(zip(places, verbs))
                if v == kind and p] if mid else []
        mine = min(near)[1] if near else None
    elif not (0 <= mine < len(places)) or verbs[mine] != kind:
        mine = None
    elif mid is None:
        mid = places[mine]
        mine = mine if mid is not None else None
    return [mid if i == mine else p for i, p in enumerate(places)], mid if mine is not None else None, mine


def _trailed(out, trail, width, height, shut):
    """The floor's `trail` [(row, col) or None] into `out` in `FRAME_INK`, dotted from cell to cell, under what is laid
    there and out of `shut`."""
    ink = packed(FRAME_INK)
    seen = [p if p and 0 <= p[0] < height and 0 <= p[1] < width else None for p in trail]
    for a, b in zip(seen, seen[1:]):
        for c, bits in _dotted(a, b, width, height).items() if a and b and a != b else ():
            if c not in out and c not in shut:
                out[c] = (BRAILLE + bits, ink)


def docked(places, tags, docks, width, height, lit=False, shut=frozenset(), *, centres=(), trail=()):
    """`laid`'s balloons of `tags` [(key, verb, word)] at `places`, each of `docks`' rings after them
    ([{'at', 'chosen', 'kind'}] their cells past theirs, in turn), and any floor `trail` cells drawn
    underneath in `FRAME_INK`: a thing's balloon between its own (`between`), a line to each (`spokes`)."""
    n, verbs, spoked = len(tags), [v for _k, v, _w in tags], []
    balloons, at = list(places[:n]), n
    for idx, dock in enumerate(docks):
        rings, at = places[at:at + len(dock['at'])], at + len(dock['at'])
        centre = centres[idx] if idx < len(centres) else None
        balloons, mid, mine = between(balloons, verbs, dock['kind'], rings, dock.get('for'),
                                      centre=centre, size=(width, height))
        if mine is not None:
            verbs[mine] = None
            spoked.append((mid, rings, dock['chosen']))
    ring_cells = frozenset((min(max(p[0], 0), height - 1), min(max(p[1], 0), width - 1))
                           for _mid, rings, _ch in spoked for p in rings if p)
    drawn = laid([(p, key, word) for p, (key, _v, word) in zip(balloons, tags) if p], width, height, lit, shut, ring_cells)
    out = dict(drawn)
    for mid, rings, chosen in spoked:
        out.update(spokes(mid, rings, chosen, width, height, frozenset(drawn)))
    _trailed(out, trail, width, height, shut)
    return out


def spokes(centre, places, chosen, width, height, under=frozenset()):
    """{(row, col): (codepoint, key)}: a ring on each of `places` [(row, col) or None] - one off the
    drawing at its edge -, a line of dots to it from `centre` (row, col), a balloon's tip, None for
    none, out of `under` (the balloons' cells); the `chosen`th's filled in the key's ink, laid last,
    the rest in the word's - the frame's was lost in a bed's dots."""
    inks = (packed(WORD_INK), packed(NOTE_INK))
    seen = sorted((i == chosen, i, (min(max(p[0], 0), height - 1), min(max(p[1], 0), width - 1)))
                  for i, p in enumerate(places) if p)
    out = {}
    for taken, _i, at in seen * (centre is not None):
        out.update({c: (BRAILLE + bits, inks[taken]) for c, bits in _dotted(centre, at, width, height).items()
                    if c not in under and c != tuple(centre)})
    out.update({at: (ord(TAKEN if taken else RING), inks[taken]) for taken, _i, at in seen})
    return out


def _seen_at(row, col, width, height, shut):
    """(row, col, tip): the cell on the drawing and out of `shut` nearest (`row`, `col`) along its
    row - a docked picture stands at the drawing's right -, its tip pointing on to the thing."""
    row, at = min(row, height - 1), max(0, min(width - 1, col))
    while (row, at) in shut and at > 0:
        at -= 1
    return row, at, TIPS.get((col > at) - (col < at), TIP)


def _risen(bottom, left, right, taken, rings=frozenset()):
    """The lowest bottom edge at `bottom` or over it whose balloon meets none of `taken`
    [(bottom, left, right, ..)] nor `rings` {(row, col)}."""
    met = ([low - 2 for low, a, b, *_rest in taken if low - 2 <= bottom and bottom - 2 <= low and a <= right and left <= b]
           + [rr for rr, cc in rings if bottom - 2 <= rr <= bottom and left <= cc <= right])
    return _risen(min(met) - 1, left, right, taken, rings) if met else bottom


def _placed(tags, width, height, shut, rings=frozenset()):
    """[(bottom, left, right, (row, col), text, key, tip)]: where each of `tags` stands - risen
    over those before it and any dock `rings`, left of `shut` -, those with room."""
    taken = []
    for (row, col), key, word in tags:
        (row, col, tip), text = _seen_at(row, col, width, height, shut), ' %s %s ' % (key, word)
        wide = len(text) + 2
        left = max(0, min(width - wide, col - wide // 2))
        bottom = _risen(row - 1, left, left + wide - 1, taken, rings)
        edge = min([c for r in range(bottom - 2, bottom + 1) for c in range(left, left + wide) if (r, c) in shut],
                   default=width)
        left = min(left, edge - wide)
        bottom = _risen(row - 1, left, left + wide - 1, taken, rings)
        if bottom >= 2 and left >= 0 and row < height:
            taken.append((bottom, left, left + wide - 1, (row, col), text, key, tip))
    return taken


def laid(tags, width, height, lit=False, shut=frozenset(), rings=frozenset()):
    """{(row, col): (codepoint, key)}: each of `tags` [((row, col), key, word)], nearest first, a
    balloon over its cell (`_placed`), its tail down to it; dropped where the drawing has no room.
    `lit`, framed in the key's ink: a choice is open."""
    frame, inks = packed(NOTE_INK if lit else FRAME_INK), (packed(NOTE_INK, PLATE), packed(WORD_INK, PLATE))
    placed, out = _placed(tags, width, height, shut, rings), {}
    for bottom, _left, _right, (row, col), _text, _key, tip in placed:
        out.update({(r, col): (ord(TAIL), frame) for r in range(bottom + 1, row)})
        out[(row, col)] = (ord(tip), frame)
    for bottom, left, right, (_row, col), text, key, _tip in placed:
        edges = ((bottom - 2, FRAME_CORNERS[:2], '\u2500' * len(text)),
                 (bottom, FRAME_CORNERS[2:], ''.join(NOTCH if left + 1 + c == col else '\u2500' for c in range(len(text)))))
        for r, corners, edge in edges:
            out.update({(r, left + c): (ord(ch), frame) for c, ch in enumerate(corners[0] + edge + corners[1])})
        out[(bottom - 1, left)] = out[(bottom - 1, right)] = (ord('\u2502'), frame)
        out.update({(bottom - 1, left + 1 + c): (ord(ch), inks[not 0 < c <= len(key)]) for c, ch in enumerate(text)})
    return out
