"""The rings of a shaped plate as a table may hold them: evened out, a corner only where they turn.

    ring = topo_rings.eased(topo_rings.smooth(ring))      # [(u, v) mm] of an outline off voxels (`topo_outline.runs`)
"""
import math

#: How far off the line past it a corner of a ring lies that is told, mm, and to how many decimals; how long the wiggles are that are evened out of a ring, mm; the fewest
#: corners a ring is told in.
OFF_MM, DIGITS, SMOOTH_MM, CORNERS = 0.12, 1, 5.0, 16


def area(ring):
    """What a closed `ring` holds, mm2, less than nought where it goes round by the right."""
    return 0.5 * sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(ring, (*ring[1:], ring[0])))


def holds(ring, at):
    """Whether the place `at` lies within the closed `ring`: known(form: a ray's crossings, an odd count of them)."""
    odd = False
    for (a, b), (c, d) in zip(ring, (*ring[1:], ring[0])):
        odd ^= (b > at[1]) != (d > at[1]) and at[0] < a + (at[1] - b) / (d - b) * (c - a)
    return odd


def smooth(ring):
    """The `ring` a point a mm with what turns within SMOOTH_MM of it evened out, and as wide as it was: the grid's steps along a slant
    are no edge to print."""
    import numpy as np
    p = np.array([*ring, ring[0]])
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    n = max(CORNERS, round(along[-1]))
    at = np.arange(n) * along[-1] / n
    q = np.stack([np.interp(at, along, p[:, k]) for k in range(2)], 1)
    keeps = np.exp(-2.0 * (np.pi * SMOOTH_MM * np.fft.fftfreq(n, along[-1] / n)) ** 2)
    keeps = keeps * (2.0 - keeps)                                # once more what the first pass took: a small pocket keeps its size
    return list(map(tuple, np.fft.ifft(np.fft.fft(q, axis=0) * keeps[:, None], axis=0).real))


def eased(ring):
    """The `ring` without the corners that lie within OFF_MM of the line past them (Douglas and Peucker's), from its two farthest apart."""
    import numpy as np
    p = np.array(ring)
    far = int(np.argmax(np.hypot(*(p - p[0]).T)))

    def kept(a, b):
        if b - a < 2:
            return []
        way = p[b % len(p)] - p[a]
        off = np.abs(way[0] * (p[a + 1:b, 1] - p[a, 1]) - way[1] * (p[a + 1:b, 0] - p[a, 0])) / max(math.hypot(*way), 10.0 ** -DIGITS)
        k = a + 1 + int(np.argmax(off))
        return [*kept(a, k), k, *kept(k, b)] if off.max() > OFF_MM else []
    told = [(round(float(p[k, 0]), DIGITS), round(float(p[k, 1]), DIGITS)) for k in (0, *kept(0, far), far, *kept(far, len(p)))]
    return [a for a, b in zip(told, told[1:] + told[:1]) if a != b]
