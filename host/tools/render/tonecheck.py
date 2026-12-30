#!/usr/bin/env python3
"""The exporter's lit screenshots against our colour render, in numbers.

tests/renders/ascii-<pose>.png is a screenshot of the exporter's
render of ascii-<pose>.txt with its lighting on. Each fixture cell
maps onto the PNG (bounding boxes aligned) and yields the Rec.709
luma of its ink; our render's cells yield the luma of their glow
colour. Luma, not the peak channel: the exporter's cyan-blue and
the console's cyan differ in hue, and peak-channel matching landed
two tones bright. Per class and pose: mean, spread within the class,
and the spread between thirds of the picture - a gradient the
exporter does not have.

    python tools/render/tonecheck.py            # measure both, side by side
    python tools/render/tonecheck.py --fit      # tune the glow constants
                                         # toward the targets until the error
                                         # stops falling; prints what to bake

The fit's objective: class mean and within-class spread at the two
photographed poses, a cap on the thirds spread (a soft lamp), and
the class means held still across five more rotations - a turn must
not swing the light.

Pure Python: the PNG reader is zlib and the five filters, the statistics
are means, deviations and percentiles over a few hundred cells.
"""
import argparse
import io
import os
import re
import struct
import sys
import zlib

from rich.console import Console
from rich.text import Text

from coaxial.graphics import engine, shading, wireframe
from tools.render import facecheck

#: A PNG's bits a channel and its kinds of colour, those read here (its IHDR's).
PNG_BITS, PNG_RGB, PNG_RGBA = 8, 2, 6

PHOTOS = ('x0y45z0', 'x45y45z45')
TURNS = ('x0y0z0', 'x0y15z0', 'x0y30z0', 'x0y60z0', 'x30y0z0')

#: Per class off the screenshots: (mean, sd, mean |luma
#: step| to the right-hand neighbour of the same class). '.' 93-99 /
#: 24 / 21 - texture, its neighbour correlation only 0.22; ':' 128-130
#: / 18-23 / 8-10 - smooth blocks. Flat across the picture. The means
#: sit a shade under his: the room was asked darker.
TARGET = {'.': (90.0, 24.0, 21.0), ':': (125.0, 20.0, 9.0)}
SPREAD_CAP = 20.0
#: The fixture of a pose and the screenshot of it, in `facecheck.RENDERS`; the share of a cell's peak from which a pixel
#: is its ink; a step between two neighbours of a class from which it is a hard line, luma.
GLYPHS, SCREENSHOT, INK, HARD = 'ascii-%s.txt', 'ascii-%s.png', 0.6, 25


#: Where a held face's cells (`wireframe`'s: depth, coverage, reached, classes, levels, bare, seed) keep their classes.
CLASSES = 3
TOK = re.compile(r'\x1b\[([0-9;]*)m|(.)')
TRUE_RGB = re.compile(r'38;2;(\d+);(\d+);(\d+)$')
PALETTE = re.compile(r'38;5;(\d+)$')


def _raw_reset(code):
    """An SGR code that drops the tone in the engine's own output."""
    return code in ('0', '')


def _console_reset(code):
    """...and in rich's: a reset, the default foreground, or any of the
    sixteen basic foregrounds."""
    return code in ('0', '39') or (code.startswith('3') and len(code) == 2)


def _tone(code, lum, reset):
    """The luma an SGR code leaves: a truecolour or palette foreground
    sets it, a code `reset` recognises clears it, anything else keeps
    what it was."""
    true = TRUE_RGB.match(code)
    pal = PALETTE.match(code)
    if true:
        return luma(tuple(int(v) for v in true.groups()))
    if pal:
        return luma(xterm_rgb(int(pal.group(1))))
    return None if reset(code) else lum


def xterm_rgb(code):
    """The bytes of a palette's colour `code`: known(xterm's 256 colours, a cube of 6 by 6 by 6 from 16, its steps 0 and
    55 + 40 k, and from 232 a ramp of greys 8 + 10 k)."""
    if code < 16:
        return (0, 0, 0)
    if code < 232:
        c = code - 16
        return tuple(0 if v == 0 else 55 + 40 * v
                     for v in (c // 36, (c // 6) % 6, c % 6))
    grey = 8 + 10 * (code - 232)
    return (grey, grey, grey)


def luma(rgb):
    return 0.2126 * rgb[0] + 0.7152 * rgb[1] + 0.0722 * rgb[2]


def rotation(pose):
    got = re.match(r'x(-?\d+)y(-?\d+)z(-?\d+)$', pose)
    if got is None:
        raise ValueError('a pose is x<deg>y<deg>z<deg>, not %r' % pose)
    x, y, z = (int(v) for v in got.groups())
    return x, y, z


def _blocks(data):
    """(tag, body) of each block of a PNG's bytes, up to its end's."""
    at = 8
    while at < len(data):
        size, tag = struct.unpack('>I4s', data[at:at + 8])
        if tag == b'IEND':
            return
        yield tag, data[at + 8:at + 8 + size]
        at += 12 + size


def _paeth(a, b, c):
    """Which of the byte to the left, over and over to the left a PNG's fourth filter adds: the one nearest their sum."""
    p = a + b - c
    pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
    return a if pa <= pb and pa <= pc else (b if pb <= pc else c)


#: What each of a PNG's filters adds to a byte, of the byte to its left, the one over it and the one left of that.
FILTERS = {1: lambda a, b, c: a, 2: lambda a, b, c: b, 3: lambda a, b, c: (a + b) // 2, 4: _paeth}


def _unfiltered(kind, line, prior, step):
    """A PNG's row of bytes `line`, its filter `kind` undone by the row over it, `step` bytes a dot."""
    added = FILTERS.get(kind)
    if added is None:                           # the first: the bytes as they are
        return line
    for i in range(len(line)):
        left = line[i - step] if i >= step else 0
        line[i] = (line[i] + added(left, prior[i], prior[i - step] if i >= step else 0)) & 255
    return line


def png(path):
    """(width, height, rows) of an 8-bit RGB/RGBA PNG, each row a list of
    (r, g, b).
    """
    with open(path, 'rb') as f:
        data = f.read()
    if data[:8] != b'\x89PNG\r\n\x1a\n':
        raise ValueError('%s is not a PNG' % path)
    width = height = depth = kind = lace = 0
    idat = []
    for tag, body in _blocks(data):
        if tag == b'IHDR':
            width, height, depth, kind, _c, _f, lace = struct.unpack('>IIBBBBB', body)
        elif tag == b'IDAT':
            idat.append(body)
    if depth != PNG_BITS or kind not in (PNG_RGB, PNG_RGBA) or lace:
        raise ValueError('%s: only 8-bit RGB/RGBA, not interlaced' % path)
    raw = zlib.decompress(b''.join(idat))
    step = 3 if kind == PNG_RGB else 4
    stride = width * step
    rows, prior = [], bytearray(stride)
    for r in range(height):
        start = r * (stride + 1)
        prior = _unfiltered(raw[start], bytearray(raw[start + 1:start + 1 + stride]), prior, step)
        rows.append([(prior[i], prior[i + 1], prior[i + 2]) for i in range(0, stride, step)])
    return width, height, rows


def _bounds(points):
    """(the least x, one past the most, the least y, one past the most) of `points` [(x, y)]."""
    return (min(x for x, _ in points), max(x for x, _ in points) + 1,
            min(y for _, y in points), max(y for _, y in points) + 1)


def _ink(img, x, y, cw, chh):
    """The mean colour of the ink in a cell `cw` by `chh` dots at (x, y) of `img` (width, height, rows): the dots near its
    own peak; None where the cell holds none."""
    width, height, rows = img
    box = [rows[yy][xx]
           for yy in range(int(y), min(height, int(y + chh) + 1))
           for xx in range(int(x), min(width, int(x + cw) + 1))]
    peak = max((max(p) for p in box), default=0)
    if peak <= 24:
        return None
    ink = [p for p in box if max(p) >= max(24, peak * INK)]
    return tuple(sum(p[k] for p in ink) / len(ink) for k in range(3))


def exporter_cells(pose):
    """[(glyph, x01, y01, luma, row, col)] off the screenshot, one per
    ink cell - the fixture's grid mapped onto the image by their
    bounding boxes, each cell's ink the pixels near its own peak."""
    with open(os.path.join(facecheck.RENDERS, GLYPHS % pose),
              encoding='ascii') as f:
        rows = f.read().splitlines()
    wide = max(len(r) for r in rows)
    rows = [r.ljust(wide) for r in rows]
    img = png(os.path.join(facecheck.RENDERS, SCREENSHOT % pose))
    px0, px1, py0, py1 = _bounds([(x, y) for y in range(img[1]) for x in range(img[0]) if max(img[2][y][x]) > 24])
    filled = [(c, r) for r, line in enumerate(rows) for c, ch in enumerate(line) if ch != ' ']
    c0, c1, r0, r1 = _bounds(filled)
    cw, chh = (px1 - px0) / (c1 - c0), (py1 - py0) / (r1 - r0)
    out = []
    for c, r in filled:
        mean = _ink(img, px0 + (c - c0) * cw, py0 + (r - r0) * chh, cw, chh)
        if mean is not None:                    # else the grid map missed the dot
            out.append((rows[r][c], (c - c0) / (c1 - c0), (r - r0) / (r1 - r0),
                        luma(mean), r, c))
    return out


def _rendered(pose, width, height):
    """(our colour render of `pose`, its cells' classes as the engine shaded them, `engine.shade`): the glyphs are braille,
    each cell's class told by none of them."""
    shading.SHADOWS.clear()
    held = {}
    art = wireframe.render(facecheck.euler(*rotation(pose), order='xyz'),
                           width, height, colour=True, horizon=False, tip=0.0, persist=held)
    return art, held['face']['raw'][CLASSES]


def _toned(lines, classes, width, reset):
    """[(row, column, its class's glyph, its luma)] of the cells of `lines`, a colour render's, that are inked and classed."""
    got = []
    for py, line in enumerate(lines):
        lum, col = None, 0
        for m in TOK.finditer(line):
            if m.group(2) is None:
                lum = _tone(m.group(1), lum, reset)
                continue
            cls = classes[py * width + col] if col < width and (py + 1) * width <= len(classes) else 0
            if m.group(2) != ' ' and cls and lum is not None:
                got.append((py, col, engine.RAMP[cls], lum))
            col += 1
    return got


def our_cells(pose, width=52, height=34):
    """The same tuple off our colour render."""
    art, classes = _rendered(pose, width, height)
    got = _toned(art.splitlines(), classes, width, _raw_reset)
    xs, ys = [g[1] for g in got], [g[0] for g in got]
    x0, x1, y0, y1 = min(xs), max(xs) + 1, min(ys), max(ys) + 1
    return [(ch, (col - x0) / (x1 - x0), (py - y0) / (y1 - y0), lum, py, col)
            for py, col, ch, lum in got]


def mean(values):
    return sum(values) / len(values)


def deviation(values):
    m = mean(values)
    return (sum((v - m) ** 2 for v in values) / len(values)) ** 0.5


def stats(cells):
    """{glyph: (mean, sd, thirds spread)} over the ink cells."""
    out = {}
    for glyph in '.:':
        sel = [c for c in cells if c[0] == glyph]
        if len(sel) < 8:
            continue
        lum = [c[3] for c in sel]
        thirds = []
        for ry in range(3):
            for rx in range(3):
                pick = [c[3] for c in sel
                        if ry / 3 <= c[2] < (ry + 1) / 3
                        and rx / 3 <= c[1] < (rx + 1) / 3]
                if len(pick) >= 4:
                    thirds.append(mean(pick))
        out[glyph] = (mean(lum), deviation(lum),
                      max(thirds) - min(thirds) if thirds else 0.0)
    return out


def neighbours(cells):
    """{glyph: mean |luma step| to the right-hand same-class neighbour}
    - the per-dot texture the exporter has and a flat wash lacks."""
    grid = {(c[4], c[5]): (c[0], c[3]) for c in cells}
    out = {}
    for glyph in '.:':
        d = [abs(nb[1] - lum) for (r, col), (ch, lum) in grid.items()
             for nb in (grid.get((r, col + 1)),)
             if ch == glyph and nb and nb[0] == glyph]
        if len(d) >= 8:
            out[glyph] = mean(d)
    return out


def objective():
    err = 0.0
    for pose in PHOTOS:
        cells = our_cells(pose)
        near = neighbours(cells)
        for glyph, (mean, sd, spread) in stats(cells).items():
            want, want_sd, want_step = TARGET[glyph]
            err += ((mean - want) / 8.0) ** 2
            err += ((sd - want_sd) / 6.0) ** 2
            err += (max(0.0, spread - SPREAD_CAP) / 8.0) ** 2
            if glyph in near:
                err += ((near[glyph] - want_step) / 4.0) ** 2
    for pose in TURNS:
        for glyph, (mean, _sd, spread) in stats(our_cells(pose)).items():
            err += ((mean - TARGET[glyph][0]) / 10.0) ** 2
            err += (max(0.0, spread - SPREAD_CAP) / 8.0) ** 2
    return err


#: Each knob of the tones: its module, name, step, least and greatest.
KNOBS = (
    (shading, 'DUSK', 0.03, -0.3, 0.6),
    (shading, 'SPOT', 0.03, 0.0, 0.8),
    (shading, 'SPOT_R', 0.2, 1.2, 3.5),
    (shading, 'TONE_LO', 0.05, -1.5, 1.5),
    (shading, 'TONE_SPAN', 0.2, 1.0, 8.0),
    (shading, 'EDGE', 0.1, 0.8, 3.0),
    (shading, 'RELIEF_CAP', 0.02, 0.1, 0.26),
    (shading, 'GRAIN_DOT', 0.2, 0.0, 4.0),
    (shading, 'GRAIN_COLON', 0.1, 0.0, 2.0),
    (engine, 'TONE_DEPTH', 0.1, 0.0, 1.0),
)


#: The step scale under which a round that moved nothing ends the fit.
FINEST = 0.3


def fit(rounds=16):
    best = objective()
    print('start: error %.2f' % best)
    scale = 1.0
    for _ in range(rounds):
        moved = False
        for mod, name, step, lo, hi in KNOBS:
            base = getattr(mod, name)
            for cand in (base + step * scale, base - step * scale):
                if cand < lo or cand > hi:
                    continue
                setattr(mod, name, cand)
                got = objective()
                if got < best - 1e-6:
                    best, base, moved = got, cand, True
                    print('  %s = %.2f  error %.2f' % (name, cand, got))
                    break
                setattr(mod, name, base)
        if not moved and scale < FINEST:
            break
        if not moved:
            scale *= 0.5                # nothing moved: finer steps
    print('done: error %.2f - bake in:' % best)
    for mod, name, *_ in KNOBS:
        print('  %s.%s = %.2f' % (mod.__name__.split('.')[-1], name,
                                  getattr(mod, name)))


def show():
    print('%-10s     %-38s %-38s' % ('pose', 'exporter mean sd span neighbour',
                                    'ours mean sd span neighbour'))
    for pose in PHOTOS:
        his, mine = exporter_cells(pose), our_cells(pose)
        theirs, ours = stats(his), stats(mine)
        his_near, my_near = neighbours(his), neighbours(mine)
        for glyph in '.:':
            print("%-10s '%s'  %5.1f %4.1f %5.1f  granne %4.1f   %5.1f %4.1f %5.1f  granne %4.1f"
                  % (pose, glyph, *theirs[glyph], his_near.get(glyph, 0.0),
                     *ours[glyph], my_near.get(glyph, 0.0)))
    for pose in TURNS:
        print("%-10s      %-26s " % (pose, '') + '  '.join(
            "'%s' %5.1f sd %4.1f spann %4.1f" % (g, *v)
            for g, v in stats(our_cells(pose)).items()))


def staged_cells(pose, color_system, width=94, height=36):
    """Our render as the terminal receives it: through a rich Console of the
    given colour depth into a buffer, then parsed back.
    """
    art, classes = _rendered(pose, width, height)
    sink = io.StringIO()
    court = Console(file=sink, force_terminal=True, width=width + 4,
                    color_system=color_system, highlight=False)
    court.print(Text.from_ansi(art), end='')
    return [(glyph, 0.0, 0.0, lum, py, col)
            for py, col, glyph, lum in _toned(sink.getvalue().splitlines(), classes, width, _console_reset)]


def lines(cells):
    """The longest iso-line: hard steps (>25 luma) between same-class
    horizontal neighbours, chained where one sits above another.
    """
    grid = {(c[4], c[5]): (c[0], c[3]) for c in cells}
    edges = set()
    for (r, col), (ch, lum) in grid.items():
        nb = grid.get((r, col + 1))
        if nb and nb[0] == ch and abs(nb[1] - lum) > HARD:
            edges.add((r, col))
    longest, seen = 0, set()
    for start in edges:
        if start in seen:
            continue
        run, stack = 0, [start]
        seen.add(start)
        while stack:
            r, col = stack.pop()
            run += 1
            for step in ((r + 1, col - 1), (r + 1, col), (r + 1, col + 1),
                         (r - 1, col - 1), (r - 1, col), (r - 1, col + 1)):
                if step in edges and step not in seen:
                    seen.add(step)
                    stack.append(step)
        longest = max(longest, run)
    return len(edges), longest


def stage_report():
    """Every pose through both colour depths: the LOD line, measured."""
    print('%-10s %-11s %-12s %s' % ('pose', 'colour depth', 'hard steps',
                                   'longest line'))
    grain = shading.GRAIN_DOT, shading.GRAIN_COLON
    shading.GRAIN_DOT = shading.GRAIN_COLON = 0.0
    try:
        for pose in PHOTOS + TURNS[1:]:
            for depth in ('256', 'truecolor'):
                hard, longest = lines(staged_cells(pose, depth))
                print('%-10s %-11s %-12d %d' % (pose, depth, hard, longest))
    finally:
        shading.GRAIN_DOT, shading.GRAIN_COLON = grain


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--fit', action='store_true')
    parser.add_argument('--stage', action='store_true',
                        help='the render through rich at 256 colours and '
                             'truecolor: hard steps and the longest '
                             'iso-line each way')
    args = parser.parse_args(argv)
    if args.stage:
        stage_report()
        return 0
    show()
    if args.fit:
        fit()
        show()
    return 0


if __name__ == '__main__':
    sys.exit(main())
