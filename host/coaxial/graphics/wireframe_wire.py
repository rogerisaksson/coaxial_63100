"""Wire-cage fallback geometry, packed-ink encoder, and row unpacker for wireframe."""
import functools
import math

from coaxial.draw import orientation
from machine.rig import ansi

#: The board's half thickness in model units, its diameter 2.
THICK = 0.05

#: Struts between the two rim rings, and segments per ring.
RIM_SEGMENTS = 36
RIM_STRUTS = 12
#: The bore's rim's segments; how near an edge's depth to what is drawn there still shows, a share of it.
BORE_SEGMENTS, GRACE = 18, 0.98

#: The same palette orientation's toon uses, so both drawings agree about
#: what a part is. (dark, mid, bright) per zone, picked by depth.
SHADES = {
    'board': (17, 23, 37),
    'connector': (94, 166, 208),
    'fet': (130, 208, 214),
    'micro': (24, 38, 51),
    'passive': (22, 65, 114),
}

_PACKED_SGR: dict = {}


def _ring(radius, z, segments=RIM_SEGMENTS):
    """Closed ring of edges at height `z`, as [(a, b), ...] vertex pairs."""
    ring = [(radius * math.cos(2 * math.pi * i / segments),
             radius * math.sin(2 * math.pi * i / segments), z)
            for i in range(segments)]
    return [(ring[i], ring[(i + 1) % segments]) for i in range(segments)]


def _cage(phi_deg, radius, half_r, half_phi_deg, height, relief=1.5):
    """A part as its polar box's edges: top rectangle plus four posts."""
    half_phi = math.radians(half_phi_deg)
    phi0 = math.radians(phi_deg)
    top, base = THICK + height * relief, THICK

    def at(ri, pi, z):
        r = radius + (half_r if ri else -half_r)
        phi = phi0 + (half_phi if pi else -half_phi)
        return (r * math.cos(phi), r * math.sin(phi), z)

    corners = [(0, 0), (1, 0), (1, 1), (0, 1)]
    edges = []
    for i in range(4):
        a, b = corners[i], corners[(i + 1) % 4]
        edges.append((at(*a, top), at(*b, top)))       # the lid
        edges.append((at(*a, base), at(*a, top)))      # the post
    return edges


def _build():
    """[(a, b, zone)] - the whole board as chosen edges, built once."""
    edges = []
    for z in (THICK, -THICK):
        edges += [(a, b, 'board') for a, b in _ring(orientation.OUTER, z)]
    for i in range(RIM_STRUTS):
        phi = 2 * math.pi * i / RIM_STRUTS
        outer = orientation.OUTER
        a = (outer * math.cos(phi), outer * math.sin(phi), THICK)
        b = (outer * math.cos(phi), outer * math.sin(phi), -THICK)
        edges.append((a, b, 'board'))
    edges += [(a, b, 'board') for a, b in _ring(orientation.BORE, THICK, BORE_SEGMENTS)]

    for part in orientation.COMPONENTS:
        zone = part[0]
        edges += [(a, b, zone) for a, b in _cage(*part[1:])]
    return edges


@functools.cache
def _edges():
    """The wire model, built once a process."""
    return _build()


def _glyph(dx, dy):
    """The stroke of a screen direction. dy is in cell rows (half-height)."""
    if dx == 0.0 and dy == 0.0:
        return '+'
    steep = abs(dy) * 2.0
    if steep > 2.0 * abs(dx):
        return '|'
    if abs(dx) > 2.0 * steep:
        return '-'
    return '/' if (dx > 0) != (dy > 0) else '\\'


def _escaped(k):
    """The escape of the packed ink `k`, kept for the next cell of it."""
    if len(_PACKED_SGR) >= 1024:
        _PACKED_SGR.pop(next(iter(_PACKED_SGR)), None)
    esc = _PACKED_SGR[k] = '\033[38;2;%d;%d;%dm' % (k >> 16, (k >> 8) & 255, k & 255)
    return esc


def fast_packed_ansi(codes, inks, width: int, height: int) -> str:
    """Encode packed 24-bit `inks` and `codes` directly into ANSI lines without `np.unique`."""
    cs, ks = codes.tolist(), inks.tolist()
    sgr, chr_, reset = _PACKED_SGR, chr, ansi.RESET
    lines = []
    for r in range(height):
        base = r * width
        out, cur = [], -1
        for i in range(base, base + width):
            k = ks[i]
            if k >= 0 and k != cur:
                out.append(sgr.get(k) or _escaped(k))
                cur = k
            out.append(chr_(cs[i]))
        if cur >= 0:
            out.append(reset)
            lines.append(''.join(out))
        else:
            lines.append(''.join(out).rstrip())
    return '\n'.join(lines)


def rows(codes, inks, width, height):
    """The frame's codepoints and packed tones as the writers after the face take them: rows of
    characters, and of (r, g, b) or None."""
    from coaxial.model.blocks import numpy as np
    chars = list(map(chr, codes.tolist()))
    kinds, which = np.unique(inks, return_inverse=True)
    tuples = [None if v < 0 else (v >> 16, (v >> 8) & 0xFF, v & 0xFF) for v in kinds.tolist()]
    tones = [tuples[k] for k in which.ravel().tolist()]
    return ([chars[r * width:(r + 1) * width] for r in range(height)],
            [tones[r * width:(r + 1) * width] for r in range(height)])


def wire(grid, tone, edges, buf, m, cam, colour):
    """The chosen edges as strokes, hidden by the solid with a 2 % grace, cued by depth: the
    drawing with no face."""
    width, height = cam['width'], cam['height']
    scale, cx, cy, distance = cam['scale'], cam['cx'], cam['cy'], cam['distance']
    z_lo = min((v for v in buf if v), default=0.0)
    z_hi = max(buf, default=1.0) or 1.0
    span = (z_hi - z_lo) or 1.0
    m0, m1, m2, m3, m4, m5, m6, m7, m8 = m
    for a, b, zone in edges:
        ax = m0 * a[0] + m1 * a[1] + m2 * a[2]
        ay = m3 * a[0] + m4 * a[1] + m5 * a[2]
        az = m6 * a[0] + m7 * a[1] + m8 * a[2]
        bx = m0 * b[0] + m1 * b[1] + m2 * b[2]
        by = m3 * b[0] + m4 * b[1] + m5 * b[2]
        bz = m6 * b[0] + m7 * b[1] + m8 * b[2]
        wa, wb = 1.0 / (distance - az), 1.0 / (distance - bz)
        x0, y0 = cx + scale * wa * ax, cy - scale * 0.5 * wa * ay
        x1, y1 = cx + scale * wb * bx, cy - scale * 0.5 * wb * by
        steps = max(1, int(max(abs(x1 - x0), 2.0 * abs(y1 - y0))))
        glyph = _glyph(x1 - x0, y1 - y0)
        shades = SHADES.get(zone, SHADES['board'])
        for i in range(steps + 1):
            t = i / steps
            px, py = int(x0 + (x1 - x0) * t), int(y0 + (y1 - y0) * t)
            if not (0 <= px < width and 0 <= py < height):
                continue
            here = wa + (wb - wa) * t
            if here < buf[py * width + px] * GRACE:
                continue
            third = min(2, int(3.0 * (here - z_lo) / span))
            grid[py][px] = glyph
            tone[py][px] = shades[third] if colour else None
