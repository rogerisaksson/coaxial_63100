"""three.js AsciiEffect, ported to run without a browser."""
import math

from machine.rig import ansi

#: AsciiEffect's default ramp, darkest first.
CHARACTERS = ' .:-+*=%@#'

#: The key light's direction, in the board's own frame.
#:
#: `updateLightPosition` puts it at `(cos45 * bbox.max.z * 2, (bbox.max.y -
#: bbox.min.y) * 2, sin45 * bbox.max.z * 2)`, which for this model - 100 x
#: 100 x 51 mm - is world (35.9, 200, 35.9). Undoing the reference's own
#: `rotation.x = -90`, which it applies to every STL, puts it here.
LIGHT_DIRECTION = (35.9, -35.9, 200.0)

#: How far along it the light sits, in board radii: 206 mm over a 50 mm
#: radius, from the same position.
LIGHT_DISTANCE = 4.12

#: How much taller a character cell is than it is wide, in the font the
#: drawing will be read in. The renderer works in square pixels and folds
#: this in at the end, so a round board comes out round.
#:
#: 2.0 is the usual terminal monospace - Consolas, Cascadia Mono, DejaVu Sans
#: Mono and Menlo are all within a few percent of it at any size. Getting it
#: wrong does not blur the picture, it stretches it: at 1.6 a disc is drawn
#: 25% wide of round, which reads as the board being turned when it is not.
CELL_ASPECT = 2.0

#: Framebuffer samples per character cell edge. The GPU hands AsciiEffect an
#: already-rasterised canvas and it reads one pixel per cell; this has to do
#: the rasterising too, so it can render finer and average down.
#:
#: 1, because spending the pixels on CHARACTERS beats spending them inside
#: one. Measured, same board and light: 140x40 at 2 costs 284 ms for 5,600
#: characters; 200x56 at 1 costs 243 ms for 11,200. Supersampling smooths a
#: cell that a smaller font would have drawn properly.
SUPERSAMPLE = 1

#: The reference camera's field of view, in degrees.
FOV_DEGREES = 45.0

#: Why back-face culling is off, though it is worth 40% of a frame: this
#: board's STL is a CAD assembly, not a solid. Measured, 49% of its faces
#: have their normal pointing back toward the middle, and culling changed 39%
#: of the characters - it leaves no holes, it just shows whatever is behind
#: an inside-out face instead of the face itself. DoubleSide cannot be wrong
#: that way, which is why the reference uses it. Pass cull=True for a mesh
#: you know is closed and consistently wound.
CULLING = False

#: Bisection steps for the camera fit. Twenty halvings settle it well inside
#: one character.
FIT_HALVINGS = 20

#: One vertex in this many is enough to fit the camera to the model.
FIT_STEP = 12

#: Past every coordinate a drawing has: where a running least, or its negative a running most, starts.
FAR = 1e30


def _unit(vector):
    x, y, z = vector
    length = math.sqrt(x * x + y * y + z * z) or 1.0
    return (x / length, y / length, z / length)


def light_position():
    """Where the key light sits, in the model's own units."""
    x, y, z = _unit(LIGHT_DIRECTION)
    return (x * LIGHT_DISTANCE, y * LIGHT_DISTANCE, z * LIGHT_DISTANCE)


def brightness_char(brightness, ramp=CHARACTERS, invert=True):
    """AsciiEffect's mapping, including its inversion for dark mode."""
    index = int((1.0 - max(0.0, min(1.0, brightness))) * (len(ramp) - 1))

    if invert:
        index = len(ramp) - 1 - index
    return ramp[index]


def grid(width, height, supersample=SUPERSAMPLE, aspect=CELL_ASPECT):
    """(framebuffer columns, rows, rows per character cell) for a character
    grid.
    """
    cell_rows = max(1, int(round(aspect * supersample)))
    return width * supersample, height * cell_rows, cell_rows


def shade_of(normal, point, light, eye):
    """Lambert from a point light with no falloff, clamped at zero."""
    nx, ny, nz = normal
    ex, ey, ez = _unit((eye[0] - point[0], eye[1] - point[1],
                        eye[2] - point[2]))
    if nx * ex + ny * ey + nz * ez < 0.0:
        nx, ny, nz = -nx, -ny, -nz

    lx, ly, lz = _unit((light[0] - point[0], light[1] - point[1],
                        light[2] - point[2]))
    lambert = nx * lx + ny * ly + nz * lz
    return lambert if lambert > 0.0 else 0.0


def fit(verts, matrix, cols, rows, step=FIT_STEP, zoom=1.0):
    """(distance, x offset, y offset) that put the model in frame, filling
    it.
    """
    m0, m1, m2, m3, m4, m5, m6, m7, m8 = matrix
    scale = (rows / 2.0) / math.tan(math.radians(FOV_DEGREES) / 2.0)

    turned = []
    for i in range(0, len(verts) - 2, 3 * step):
        px, py, pz = verts[i], verts[i + 1], verts[i + 2]
        turned.append((m0 * px + m1 * py + m2 * pz,
                       m3 * px + m4 * py + m5 * pz,
                       m6 * px + m7 * py + m8 * pz))

    if not turned:
        return 3.0, 0.0, 0.0

    near = max(z for _x, _y, z in turned)
    reach = max(abs(x) for x, _y, _z in turned) or 1.0
    wide, tall = cols * zoom, rows * zoom

    def frame(distance):
        low_x = low_y = FAR
        high_x = high_y = -FAR
        for x, y, z in turned:
            ooz = 1.0 / (distance - z)
            sx, sy = scale * ooz * x, scale * ooz * y
            if sx < low_x:
                low_x = sx
            if sx > high_x:
                high_x = sx
            if sy < low_y:
                low_y = sy
            if sy > high_y:
                high_y = sy
        return (max((high_x - low_x) / wide, (high_y - low_y) / tall),
                (high_x + low_x) / 2.0, (high_y + low_y) / 2.0)

    low, high = near + 1e-3, near + scale * reach * 4.0
    for _ in range(FIT_HALVINGS):
        middle = (low + high) / 2.0
        if frame(middle)[0] > 1.0:
            low = middle                 # too big for the frame: stand back
        else:
            high = middle

    _over, mid_x, mid_y = frame(high)
    return high, -mid_x, -mid_y


def setup(model, matrix, width, height, distance, zoom, supersample,
           *, aspect, centre):
    """Everything render() settles before it starts filling pixels."""
    cols, rows, cell_rows = grid(width, height, supersample, aspect)

    if distance is None:
        distance = fit(model[0], matrix, cols, rows, zoom=zoom)[0]

    scale = (rows / 2.0) / math.tan(math.radians(FOV_DEGREES) / 2.0)
    cx, cy = (cols - 1) / 2.0, (rows - 1) / 2.0
    if centre:
        cx, cy = cx + centre[0], cy - centre[1]

    return cols, rows, cell_rows, distance, scale, cx, cy


def _project(positions, matrix, distance, scale, cx, cy):
    """Every distinct vertex, turned and projected, once."""
    m0, m1, m2, m3, m4, m5, m6, m7, m8 = matrix
    count = len(positions) // 3
    sx = [0.0] * count
    sy = [0.0] * count
    ooz = [0.0] * count
    vx = [0.0] * count
    vy = [0.0] * count
    vz = [0.0] * count

    for v in range(count):
        i = v + v + v
        px, py, pz = positions[i], positions[i + 1], positions[i + 2]
        z = m6 * px + m7 * py + m8 * pz
        behind = distance - z
        if behind <= 1e-6:
            continue                    # through the camera, or past it

        x = m0 * px + m1 * py + m2 * pz
        y = m3 * px + m4 * py + m5 * pz
        near = 1.0 / behind
        ooz[v], vx[v], vy[v], vz[v] = near, x, y, z
        sx[v] = cx + scale * near * x
        sy[v] = cy - scale * near * y

    # The view-space positions come back too: the light is a point light, so
    # its direction changes across the model, and a face has to be shaded where
    # it actually is.
    return sx, sy, ooz, vx, vy, vz


def _bounds(a, b, c):
    """(the least, the greatest) of three."""
    low, high = (a, b) if a < b else (b, a)
    return (c if c < low else low), (c if c > high else high)


def _cornered(face, sx, sy, ooz, cull):
    """((x0, y0, x1, y1, x2, y2, oa, ob, og), area) of the corners `face` on the screen, wound one way, or
    None: one of them behind the eye, no area, or turned away under `cull`."""
    a, b, c = face
    oa, ob, og = ooz[a], ooz[b], ooz[c]
    if not (oa and ob and og):
        return None
    x0, y0, x1, y1, x2, y2 = sx[a], sy[a], sx[b], sy[b], sx[c], sy[c]
    area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
    if not area <= 0.0:
        return (x0, y0, x1, y1, x2, y2, oa, ob, og), area
    if cull or area == 0.0:
        return None
    # DoubleSide: turn the winding rather than dropping the face, so the
    # barycentric signs hold either way round.
    return (x0, y0, x2, y2, x1, y1, oa, og, ob), -area


def _face_light(matrix, normal, face, view, lamp, distance):
    """How lit the face `face` is: its `normal` turned, its middle among the turned corners `view`."""
    m0, m1, m2, m3, m4, m5, m6, m7, m8 = matrix
    n0, n1, n2 = normal
    (a, b, c), (vx, vy, vz) = face, view
    return shade_of((m0 * n0 + m1 * n1 + m2 * n2,
                     m3 * n0 + m4 * n1 + m5 * n2,
                     m6 * n0 + m7 * n1 + m8 * n2),
                    ((vx[a] + vx[b] + vx[c]) / 3.0,
                     (vy[a] + vy[b] + vy[c]) / 3.0,
                     (vz[a] + vz[b] + vz[c]) / 3.0), lamp, (0.0, 0.0, distance))


def rasterise(model, matrix, distance, scale, cx, cy, cols, *, top, bottom,
              lamp, cull=CULLING, tints=None, who=None):
    """(depth, value) for framebuffer rows `top` up to `bottom`."""
    from tools.cores import raster_draw
    got = raster_draw.ascii3d_raster(model, matrix, distance, scale, cx, cy, cols, top=top, bottom=bottom,
                                     lamp=lamp, cull=cull, tints=tints, who=who)
    if got is not None:
        return got[0], got[1]
    positions, indices, normals = model
    sx, sy, ooz, *view = _project(positions, matrix, distance, scale, cx, cy)
    depth, value = [0.0] * ((bottom - top) * cols), [0.0] * ((bottom - top) * cols)

    for t in range(0, len(indices) // 3 * 3, 3):
        face = a, b, c = indices[t], indices[t + 1], indices[t + 2]
        low, high = _bounds(sy[a], sy[b], sy[c])         # the band first: most of a mesh is out of it
        first, last = int(low), int(high) + 1
        if first >= bottom or last <= top:
            continue
        placed = _cornered(face, sx, sy, ooz, cull)
        if placed is None:
            continue
        tri, area = placed
        low, high = _bounds(tri[0], tri[2], tri[4])
        left, right = int(low), int(high) + 1
        if right <= 0 or left >= cols:
            continue
        # Whether the triangle is sub-pixel is a fact about the TRIANGLE, so it
        # is decided before the band and the frame clip it.
        tiny = right - left == 1 and last - first == 1
        first, last, left, right = max(first, top), min(last, bottom), max(left, 0), min(right, cols)
        lit = _face_light(matrix, normals[t:t + 3], face, view, lamp, distance)
        wear = None if who is None or tints is None else tints[t // 3] + 1
        if not tiny:
            _fill(depth, value, who, wear, lit, tri, area,
                  first=first, last=last, left=left, right=right, top=top, cols=cols)
            continue
        # A triangle inside one pixel needs no weights, and 74% of what this
        # mesh draws at a terminal's size is that small.
        at, near = (first - top) * cols + left, max(tri[6:])
        if not near > depth[at]:
            continue
        depth[at], value[at] = near, lit
        if who is not None and wear is not None:
            who[at] = wear

    return depth, value


def _fill(depth, value, who, wear, lit, tri, area,
          *, first, last, left, right, top, cols):
    """One non-tiny triangle into the band's buffers."""
    x0, y0, x1, y1, x2, y2, oa, ob, og = tri
    inv = 1.0 / area
    e0x, e0y = x2 - x1, y2 - y1
    e1x, e1y = x0 - x2, y0 - y2
    e2x, e2y = x1 - x0, y1 - y0

    for py in range(first, last):
        row = (py - top) * cols
        dy1, dy2, dy0 = py - y1, py - y2, py - y0
        for px in range(left, right):
            w0 = (e0x * dy1 - e0y * (px - x1)) * inv
            if w0 < 0.0:
                continue
            w1 = (e1x * dy2 - e1y * (px - x2)) * inv
            if w1 < 0.0:
                continue
            w2 = (e2x * dy0 - e2y * (px - x0)) * inv
            if w2 < 0.0:
                continue
            # 1/z is linear in screen space, so this interpolation is exact
            # rather than the usual affine approximation.
            here = w0 * oa + w1 * ob + w2 * og
            if here <= depth[row + px]:
                continue
            depth[row + px] = here
            value[row + px] = lit
            if who is not None:
                who[row + px] = wear


def render(model, matrix, width, height, distance=None, ramp=CHARACTERS,
           invert=True, *, supersample=SUPERSAMPLE, zoom=1.0, centre=None,
           light=None, aspect=CELL_ASPECT, cull=CULLING, ink=None,
           tints=None, ink_colour=None, shades=None, wire=False):
    """`model` under `matrix`, as `height` lines of `width` characters."""
    cols, rows, cell_rows, distance, scale, cx, cy = setup(
        model, matrix, width, height, distance, zoom, supersample, aspect=aspect,
        centre=centre)
    lamp = light if light else light_position()
    from tools.cores import raster_draw
    ras = raster_draw.ascii3d_raster(model, matrix, distance, scale, cx, cy, cols, top=0, bottom=rows,
                                     lamp=lamp, cull=cull, tints=tints, who=True if tints is not None else None)
    if ras is not None:
        res = raster_draw.ascii3d_resolve(ras[0], ras[1], width, height, cols, cell_rows,
                                          supersample, ramp=ramp, invert=invert, ink=ink, who=ras[2],
                                          ink_colour=ink_colour, shades=shades, wire=wire)
    if ras is not None and res is not None:
        return res

    who = [0] * (rows * cols) if tints is not None else None
    depth, value = rasterise(model, matrix, distance, scale, cx, cy, cols,
                             top=0, bottom=rows, lamp=lamp, cull=cull, tints=tints, who=who)
    return resolve(depth, value, width, height, cols, cell_rows,
                    supersample, ramp=ramp, invert=invert, ink=ink, who=who,
                    ink_colour=ink_colour, shades=shades, wire=wire)


#: Relative 1/z step between neighbouring CELLS that reads as an edge.
#: Tuned by eye on the 28-cell toon mesh: at 0.03 nearly every cell of the
#: snapped geometry bordered a step and the picture was all outline; 0.10
#: keeps the silhouette and the tall parts and lets the faces be faces.
INK_STEP = 0.10

#: The wire mode's own, far finer depth threshold: a part stands 2-8 mm
#: off a 100 mm board, a 1-4 %% step in 1/z - INK_STEP was tuned against
#: cluster noise in the FILLED look and swallowed every component outline
#: when the fill went away.
WIRE_STEP = 0.018


def _averaged(depth, value, who, width, height, *, cols, cell_rows, supersample):
    """Each cell's mean shade, nearest depth and what that wears (None without `who`), and the least and the most
    of the depths: the ink test is cell against cell rather than pixel against pixel."""
    cells = width * height
    shade, near = [0.0] * cells, [0.0] * cells
    paintbox = [0] * cells if who is not None else None
    z_lo, z_hi = FAR, 0.0
    spread = [dr * cols + dc for dr in range(cell_rows) for dc in range(supersample)]
    for at in range(cells):
        base = at // width * cell_rows * cols + at % width * supersample
        seen = [base + off for off in spread if depth[base + off]]
        if not seen:
            continue
        total = 0
        for px in seen:
            total += value[px]
        front = max(seen, key=depth.__getitem__)         # the first of the nearest
        shade[at], near[at] = total / len(seen), depth[front]
        z_lo, z_hi = min(z_lo, depth[front]), max(z_hi, depth[front])
        if paintbox is not None:
            paintbox[at] = who[front] if who is not None else 0
    return shade, near, paintbox, z_lo, z_hi


def _bands(shade, near, steps, invert):
    """The posterised band per cell, for the crease test: a component's side is 2+ bands from its lit top whatever
    the depth noise says, which is what lets the ink find parts the z-buffer cannot separate."""
    lit = [1.0 - v for v in shade] if invert else shade
    return [int((1.0 - v) * steps) if deep else 0 for v, deep in zip(lit, near)]


def resolve(depth, value, width, height, cols, cell_rows, supersample,
             *, ramp, invert, ink=None, who=None, ink_colour=None,
             shades=None, wire=False):
    """The framebuffer down to characters, averaging each cell."""
    from tools.cores import raster_draw
    res = raster_draw.ascii3d_resolve(depth, value, width, height, cols, cell_rows, supersample,
                                      ramp=ramp, invert=invert, ink=ink, who=who, ink_colour=ink_colour,
                                      shades=shades, wire=wire)
    if res is not None:
        return res
    background = (ramp[0] if invert else ramp[-1], None)
    shade, near, paintbox, z_lo, z_hi = _averaged(depth, value, who, width, height, cols=cols,
                                                  cell_rows=cell_rows, supersample=supersample)
    steps = len(ramp) - 1
    band = _bands(shade, near, steps, invert) if ink is not None else [0] * len(near)

    def cell(at, c, r):
        """(the character, its colour) of the cell `at`, column `c` of row `r`."""
        if not near[at]:
            return background
        if wire:
            return _wire_cell(near, paintbox, shades, ink_colour, at, c, r, width=width,
                              height=height, z_lo=z_lo, z_hi=z_hi)
        if ink is not None and _inked(near, band, at, c, r, width, height):
            return ink, ink_colour
        wear = paintbox[at] - 1 if paintbox is not None and paintbox[at] else None
        return brightness_char(shade[at], ramp, invert), _deepened(wear, shades, band[at], steps)

    lines = []
    for r in range(height):
        cells = [cell(r * width + c, c, r) for c in range(width)]
        while cells and cells[-1] == background:
            cells.pop()
        lines.append(''.join(ch for ch, _ in cells) if paintbox is None else ansi.run(cells))
    return '\n'.join(lines)


def _wire_cell(near, paintbox, shades, ink_colour, at, c, r, *, width, height,
               z_lo, z_hi):
    """THE VECTOR LOOK: interiors dark, edges only, each with the stroke of
    its own direction.
    """
    sides = _edge_sides(near, None, at, c, r, width, height, step=WIRE_STEP)
    if sides is None:
        return (' ', None)
    horiz, vert = sides
    glyph = '+' if horiz and vert else '|' if horiz else '-'
    wearing = (paintbox[at] - 1 if paintbox is not None and paintbox[at]
               else ink_colour)
    if wearing is not None and shades is not None:
        span = (z_hi - z_lo) or 1.0
        third = min(2, int(3.0 * (near[at] - z_lo) / span))
        wearing = shades.get(wearing, (wearing,) * 3)[third]
    return (glyph, wearing)


def _deepened(wear, shades, band_at, steps):
    """The zone's colour, DEEPENED where the light falls away: the same
    face reads as one part with a lit top and a dark flank instead of one
    flat sticker."""
    if wear is None or shades is None:
        return wear
    third = min(2, band_at * 3 // max(1, steps))
    return shades.get(wear, (wear,) * 3)[third]


def _around(at, c, r, width, height):
    """[(a neighbour of the cell `at`, whether beside it)] in the frame: the frame clips; that is not an edge."""
    return [(other, sideways) for other, sideways, held in (
        (at - 1, True, c > 0), (at + 1, True, c + 1 < width),
        (at - width, False, r > 0), (at + width, False, r + 1 < height)) if held]


def _edge_sides(near, band, at, c, r, width, height, *, step=INK_STEP):
    """(horizontal, vertical) edge triggers for the wire mode, or None."""
    here, sides = near[at], set()
    for other, sideways in _around(at, c, r, width, height):
        there = near[other]
        if (not there or here - there > step * here
                or band is not None and abs(band[at] - band[other]) >= 2):
            sides.add(sideways)
    return (True in sides, False in sides) if sides else None


def _inked(near, band, at, c, r, width, height):
    """Whether the covered cell at `at` sits on an edge worth inking."""
    here = near[at]
    mine = band[at]
    for other in ((at - 1) if c > 0 else -1,
                  (at + 1) if c + 1 < width else -1,
                  (at - width) if r > 0 else -1,
                  (at + width) if r + 1 < height else -1):
        if other < 0:
            continue                   # the frame clips; that is not an edge
        there = near[other]
        if not there:
            return True                # silhouette against background
        # One-sided on purpose: only the NEARER cell of a step carries the
        # line, so an outline is one cell wide instead of two.
        if here - there > INK_STEP * here:
            return True
        jump = mine - band[other]
        if jump >= 2 or jump <= -2:
            return True
    return False
