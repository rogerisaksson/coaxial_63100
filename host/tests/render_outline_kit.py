"""Wireframe outline loops, coverage silhouette edge, ink floor and art-disc checks."""
import math
import re

from coaxial.draw import orientation
from coaxial.draw.orientation import qmul
from coaxial.graphics import (
    creases, engine, lines, mesh, paint, raster, solids, stereotype, strokes,
    wireframe,
)
from coaxial.model.blocks import numpy as np


def test_outline(report):
    """The wireframe overlay's edge choice on a synthetic solid, exactly."""
    pos, idx, nrm = [], [], []

    def vertex(p):
        pos.extend(p)
        return len(pos) // 3 - 1

    def quad(a, b, c, d):
        for tri in ((a, b, c), (a, c, d)):
            idx.extend(tri)
            n = mesh.face_normal(pos[3 * tri[0]:3 * tri[0] + 3],
                                 pos[3 * tri[1]:3 * tri[1] + 3],
                                 pos[3 * tri[2]:3 * tri[2] + 3],
                                 (0.0, 0.0, 1.0))
            if n is not None:
                nrm.extend(n)

    s = [vertex(p) for p in ((-1, -1, 0), (1, -1, 0), (1, 1, 0), (-1, 1, 0))]
    quad(*s)                                             # the slab
    lo = [vertex(p) for p in ((-.2, -.2, 0), (.2, -.2, 0),
                              (.2, .2, 0), (-.2, .2, 0))]
    hi = [vertex(p) for p in ((-.2, -.2, .1), (.2, -.2, .1),
                              (.2, .2, .1), (-.2, .2, .1))]
    quad(*hi)                                            # the lid
    for i in range(4):                                   # the walls
        j = (i + 1) % 4
        quad(lo[i], lo[j], hi[j], hi[i])
    solid = (pos, idx, nrm)

    report.check('outline: the slab top is measured, not assumed',
                 abs(solids.slab_top(pos)) < 1e-9,
                 '%.4f' % solids.slab_top(pos))
    edges = {tuple(sorted(e))
             for e in creases.features(solid, min_rise=0.02)}
    want = {tuple(sorted((hi[i], hi[(i + 1) % 4]))) for i in range(4)}
    want |= {tuple(sorted((lo[i], hi[i]))) for i in range(4)}
    report.check('outline: a box on a slab is its lid and its corners',
                 edges == want,
                 'extra %s, missing %s' % (sorted(edges - want),
                                           sorted(want - edges)))
    loops = creases.outline_loops(solid)
    shape = sorted((round(e, 3), len(m)) for e, m in loops)
    report.check("outline: the box's lid and corners alone - its footprint "
                 "and the slab's rim are the raster's silhouette, not loops",
                 shape == [(0.4, 8)], str(shape))
    report.check('outline: a slab with one face has no bottom',
                 solids.slab_bottom(pos, solids.slab_top(pos)) is None)
    # The same slab given its bottom face, a millimetre and a half down, and a
    # box hanging under it: the bottom is found and the hanging box drawn, its
    # lid and corners like the one on top.
    both, both_idx, both_nrm = list(pos), list(idx), list(nrm)
    under = [vertex(p) for p in ((-1, -1, -.05), (1, -1, -.05),
                                 (1, 1, -.05), (-1, 1, -.05))]
    quad(under[0], under[3], under[2], under[1])          # facing down
    lo2 = [vertex(p) for p in ((.5, .5, -.05), (.7, .5, -.05),
                               (.7, .7, -.05), (.5, .7, -.05))]
    # A tenth tall, not more: the density gate (OUTLINE_DENSITY) takes a 0.2
    # box's lid and corners up to 1.2 units of edge, exactly.
    hi2 = [vertex(p) for p in ((.5, .5, -.1), (.7, .5, -.1),
                               (.7, .7, -.1), (.5, .7, -.1))]
    quad(hi2[0], hi2[3], hi2[2], hi2[1])
    for i in range(4):
        j = (i + 1) % 4
        quad(lo2[i], hi2[i], hi2[j], lo2[j])
    two = (pos, idx, nrm)
    shape = sorted((round(e, 3), len(m)) for e, m in creases.outline_loops(two))
    report.check('outline: with a bottom face the top is still the top, the '
                 'bottom is found, and a box under the slab is a loop too',
                 shape == [(0.2, 8), (0.4, 8)]
                 and abs(solids.slab_top(pos)) < 1e-9
                 and (bottom := solids.slab_bottom(pos, 0.0)) is not None
                 and abs(bottom + 0.05) < 1e-9,
                 str(shape))
    del pos[len(both):]
    del idx[len(both_idx):]
    del nrm[len(both_nrm):]
    loops = creases.outline_loops(solid)
    loops = [l for l in loops if len(l[1]) == 8]         # the box alone below

    # The size filter: at a camera where 0.4 units is under OUTLINE_CELLS the
    # loop is skipped; where it spans the frame it draws.
    def drawn_at(zoom):
        cam = engine.camera(40, 12, 1.5, distance=3.2, zoom=zoom)
        m = (1, 0, 0, 0, 1, 0, 0, 0, 1)
        grid = [[' '] * 40 for _ in range(12)]
        tone = [[None] * 40 for _ in range(12)]
        # A depth buffer the lines always pass: nothing in front.
        buf = [0.0] * (40 * 12)
        real = stereotype.outline_source
        stereotype.outline_source = lambda: (solid, loops)
        try:
            n = lines.outline(grid, tone, buf, cam, m, False)
        finally:
            stereotype.outline_source = real
        return n, grid

    # At zoom 0.6 this camera puts 3.9 cells on a unit, so the 0.4 box is 1.6
    # cells - under OUTLINE_CELLS, filtered; at zoom 3 it is 7.8.
    report.check('outline: a loop under OUTLINE_CELLS is not drawn',
                 drawn_at(0.6)[0] == 0, str(drawn_at(0.6)[0]))
    n, grid = drawn_at(3.0)
    braille = [g for row in grid for g in row if 0x2800 <= ord(g) < 0x2900]
    report.check('outline: past the cells it draws, in braille dots',
                 n > 0 and len(braille) == n,
                 '%d cells, %d braille' % (n, len(braille)))


def test_the_edge_is_the_rasters_silhouette(report):
    """The slab's edge and its holes are drawn from the coverage the fold
    reported, dot by dot, so they cannot sit beside what the face drew -
    the bench saw the mesh's ring beside the raster's hole.
    """
    width, height = 20, 10
    reached = bytearray(width * height)
    for r in range(2, 8):
        for c in range(3, 17):
            reached[r * width + c] = 0xFF
    for r, c in ((4, 8), (4, 9), (5, 8), (5, 9)):     # the hole
        reached[r * width + c] = 0
    reached[6 * width + 13] = 0                        # the pinhole
    cam = {'width': width, 'height': height}

    def drawn():
        grid = [[' '] * width for _ in range(height)]
        tone = [[None] * width for _ in range(height)]
        n = lines.edge(grid, tone, (None, None, reached), cam, False)
        return n, {(r, c) for r in range(height) for c in range(width)
                   if grid[r][c] != ' '}
    n, cells = drawn()
    perimeter = {(r, c) for r in range(2, 8) for c in range(3, 17)
                 if r in (2, 7) or c in (3, 16)}
    ring = {(3, 8), (3, 9), (6, 8), (6, 9), (4, 7), (5, 7), (4, 10), (5, 10)}
    report.check("edge: the rectangle's perimeter and the hole's "
                 "four-neighbours, %d cells" % n,
                 cells == perimeter | ring and n == len(cells),
                 'extra %s, missing %s' % (sorted(cells - perimeter - ring),
                                           sorted((perimeter | ring) - cells)))
    report.check("edge: the pinhole's neighbours are not edges",
                 not ({(6, 12), (6, 14), (5, 13), (7, 13)} & cells
                      - perimeter))
    # The same rectangle against the frame's left edge: no line there.
    reached = bytearray(width * height)
    for r in range(2, 8):
        for c in range(0, 14):
            reached[r * width + c] = 0xFF
    n, cells = drawn()
    report.check("edge: the frame's own edge is not an edge - a board cut "
                 "by the frame has no line there",
                 (3, 0) not in cells and (4, 0) not in cells
                 and (2, 0) in cells and (7, 0) in cells, sorted(cells)[:6])
    left = drawn()
    reached[2 * width + 0] = 0x40 | 0x80                 # only the bottom row of dots
    n, cells = drawn()
    report.check('edge: the dots are the coverage\'s own - a cell with '
                 'its lower row alone draws that row',
                 (2, 0) in cells and n == left[0], str(n))
    # With the light given, a covered cell the light left at zero - a wall
    # seen edge-on, drawn blank - counts as empty, so the line goes round what
    # is drawn.
    reached = bytearray(width * height)
    for r in range(2, 8):
        for c in range(3, 17):
            reached[r * width + c] = 0xFF
    heat = [1.0] * (width * height)
    for r in range(2, 8):
        for c in range(14, 17):
            heat[r * width + c] = 0.0
    heat[5 * width + 6] = 0.0
    grid = [[' '] * width for _ in range(height)]
    tone = [[None] * width for _ in range(height)]
    lines.edge(grid, tone, (None, None, reached), cam, False, heat=heat)
    cells = {(r, c) for r in range(height) for c in range(width)
             if grid[r][c] != ' '}
    lit = {(r, c) for r in range(2, 8) for c in range(3, 14)
           if r in (2, 7) or c in (3, 13)}
    report.check('edge: with the light given the line goes round the lit '
                 'coverage - a dark wall band lies outside it',
                 cells == lit,
                 'extra %s, missing %s' % (sorted(cells - lit),
                                           sorted(lit - cells)))


def test_ink_never_leans_below_the_floor(report):
    """An inked art cell floors at the bare geometry's floor: lean dimming
    alone takes every cell of the art to class 0 at a steep tilt - 599 of
    653 blank cells at 73 degrees, the face gone and the parts' walls left
    standing as a thick block.
    """
    q = (-0.600, 0.264, -0.257, 0.710)
    keep = {}
    real = wireframe.cell_stages

    def hook(*a, **k):
        got = real(*a, **k)
        keep['reached'] = got[2]
        return got
    wireframe.cell_stages = hook
    try:
        art = wireframe.render(q, 108, 44, zoom=1.2672, colour=True,
                               horizon=False, triad=False,
                               lift=orientation.LIFT,
                               least=wireframe.CREW_LEAST, persist={})
    finally:
        wireframe.cell_stages = real
    rows = [re.sub(r'\x1b\[[0-9;]*m', '', r) for r in art.split('\n')]
    reached = keep['reached']
    covered = blank = 0
    for r in range(44):
        for c in range(108):
            if not reached[r * 108 + c]:
                continue
            covered += 1
            g = rows[r][c] if c < len(rows[r]) else ' '
            if g == ' ' or g == chr(raster.BRAILLE):
                blank += 1
    share = blank / covered if covered else 1.0
    report.check('ink floor: at 73 degrees under a tenth of the covered '
                 'cells draw blank', 0 < covered and share < 0.10,
                 '%d of %d blank, %.0f%%' % (blank, covered, 100 * share))


def test_the_art_stops_at_its_disc(report):
    """A surface point past ART_DISC of the span takes no ink: the art's own
    ink reaches 0.94 to 1.00 by direction, and a rim cell landing on its
    blank outside drew nothing, pulling the edge a cell in.
    """
    identity = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
    distance, w, h = 3.2, 106, 54
    inside = engine.art_hit(identity, 0.90 / distance, 0.0, distance, 0.0,
                             False, w, art_h=h)
    outside = engine.art_hit(identity, 0.98 / distance, 0.0, distance, 0.0,
                              False, w, art_h=h)
    report.check('art: a point at 0.90 of the span hits the art, at 0.98 '
                 'it does not', bool(inside[3]) and not outside[3],
                 '%s / %s' % (inside, outside))
    centre = engine.art_hit(identity, 0.0, 0.0, distance, 0.0, False, w, art_h=h)
    report.check('art: the origin lands on the middle cell, %d of %d and '
                 '%d of %d' % (w // 2, w, h // 2, h),
                 bool(centre[3]) and (int(centre[0]), int(centre[1])) == (w // 2, h // 2),
                 str(centre))


def test_the_outline_holds_together(report):
    """The outline's hidden-line grace follows the cell's own depth span, so
    a lid's edge does not lose to the lid's near corner in the same cell:
    at the component side 65 degrees off face-on, the parts' loops drawn
    alone at 108x44 fall into pieces whose largest is over a hundred
    cells (163 measured; 45 with the fixed grace).
    """
    q = _diagonal_pose(65.0)
    keep = {}
    real = strokes.outline

    def hook(glyph, tone, buf, cam, m, colour, heat):
        keep['args'] = (buf, cam, m, heat)
    strokes.outline = hook
    try:
        wireframe.render(q, 108, 44, zoom=1.2672, colour=True, horizon=False,
                         triad=False, lift=orientation.LIFT,
                         least=wireframe.CREW_LEAST, persist={})
    finally:
        strokes.outline = real
    buf, cam, m, heat = keep['args']
    drawn, inks = np.full(108 * 44, paint.BLANK), np.full(108 * 44, -1)
    strokes.outline(drawn, inks, buf, cam, m, True, heat)
    cells = {divmod(int(at), 108) for at in np.flatnonzero(drawn != paint.BLANK)}
    seen, largest = set(), 0
    for start in cells:
        if start in seen:
            continue
        stack, size = [start], 0
        seen.add(start)
        while stack:
            r, c = stack.pop()
            size += 1
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nb = (r + dr, c + dc)
                    if nb in cells and nb not in seen:
                        seen.add(nb)
                        stack.append(nb)
        largest = max(largest, size)
    report.check('outline: at 65 degrees the largest connected piece is '
                 'over a hundred cells', largest >= 100,
                 '%d cells in the largest piece of %d' % (largest, len(cells)))


def _diagonal_pose(off_deg):
    """The component side `off_deg` off face-on with the normal leaning
    equally in x and y, searched over two tilts in 5-degree steps."""
    want = math.cos(math.radians(off_deg))
    cam = engine.camera(108, 44, 1.5, distance=3.2, zoom=1.2672,
                        tip=wireframe.CAMERA_TIP, lift=orientation.LIFT)

    def scored(a, b):
        q = qmul((math.sin(math.radians(a) / 2), 0.0, 0.0, math.cos(math.radians(a) / 2)),
                  (0.0, math.sin(math.radians(b) / 2), 0.0, math.cos(math.radians(b) / 2)))
        m = engine.multiply(cam['view'], orientation.matrix(q))
        nx, ny, nz = m[2], m[5], m[8]
        return (abs(nz - want) + abs(abs(nx) - abs(ny)) + 0.2 * (nx < 0) + 0.2 * (ny > 0)), q

    return min((scored(a, b) for a in range(0, 360, 5) for b in range(0, 360, 5)),
               key=lambda s: s[0])[1]
