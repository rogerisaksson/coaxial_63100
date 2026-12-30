"""The analytic oracle: the exporter's cube as rays against its slabs, no raster."""
import functools
import os

from coaxial.graphics import solids
from tools import REPO

CUBE_STL = os.path.join(REPO, 'render', 'models', 'cube.stl')
#: The camera's distance, the cube's units.
DISTANCE = 3.2
#: How many faces the exporter's cube is decimated to.
FACES = 400


def _met(eye, way, half):
    """How far along a ray from `eye` its `way` meets a box `half` a side from its middle on each axis, None past it."""
    t0, t1 = 0.0, 1e9
    for e, d, h in zip(eye, way, half):
        along = abs(d) < 1e-12
        if along and abs(e) > h:
            return None
        if along:
            continue
        ta, tb = sorted(((-h - e) / d, (h - e) / d))
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return None
    return t0


def oracle(q_m, cam, half, pivot, slope, floor):
    """The expected picture: rays against the cube's slabs, no raster."""
    m = q_m
    eye = (m[6] * cam['distance'], m[7] * cam['distance'], m[8] * cam['distance'])
    rows = []
    for py in range(cam['height']):
        v = (cam['cy'] - (py + 0.5)) / (cam['scale'] * 0.5)
        line = []
        for px in range(cam['width']):
            u = (px + 0.5 - cam['cx']) / cam['scale']
            met = _met(eye, (m[0] * u + m[3] * v - m[6], m[1] * u + m[4] * v - m[7], m[2] * u + m[5] * v - m[8]), half)
            if met is None:
                line.append(0)
                continue
            level = max(pivot + slope * (cam['distance'] - met) / cam['reach'], floor)
            line.append(int(min(max(level, 0.0), 2.0) + 0.5))
        rows.append(line)
    return rows


@functools.cache
def cube():
    """(solid, half extents): the exporter's cube decimated at FACES, once a
    process."""
    got = solids.decimated(CUBE_STL, FACES)
    pos = got[0]
    half = tuple(max(abs(pos[3 * i + k]) for i in range(len(pos) // 3))
                 for k in range(3))
    return got, half
