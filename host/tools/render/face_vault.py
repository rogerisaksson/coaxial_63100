"""The crown's fitted tables: seam rows, plate bands, occipital edges and the dome's offset field.

`face_cranium` lays the crown plates on its dome law through these tables, and lifts every dome point radially by the
offset field, so a fit against robot_face_1 changes data here and never the law. `FACE_VAULT_JSON` (keys of `spec()`)
overrides them for a candidate; `bake` writes a fitted spec back into this file.
"""
import json
import math
import os
import pathlib
import re
from typing import Any

# --- crown tables: written by face_vault.bake ---
#: Seam rows `(a, b)`: row r runs along dome latitude s = a + b c^2 (row 0: robot_face_1's tiara gap).
SEAMS = (
    (0.593, 0.051),
    (0.111, -0.091),
    (0.067, -0.091),
    (-0.419, -0.130),
    (-0.465, -0.130),
    (-1.097, 0.180),
    (-1.143, 0.180),
    (-1.509, 0.050),
    (-1.567, 0.050),
    (-1.919, -0.128),
)
#: Plate bands front, mid, rear: upper row, lower row, sagittal plate half-width c, parietal plate start c.
BANDS = (
    (1, 0, 0.264, 0.320),
    (3, 2, 0.265, 0.324),
    (5, 4, 0.262, 0.319),
)
#: Occipital plates' inner edge c on the upper and lower rows (robot_face_1's X-truss window).
OCC = (0.230, 0.235)
#: Radial offset (mm) of the dome, rows over latitude `VAULT_S`, columns over |c| in `VAULT_C`.
VAULT_DR = (
    (1.002, 1.053, 1.350, 1.350, 1.350, 1.350, 1.262, 0.748),
    (-1.008, -0.780, 0.123, 0.716, 0.697, 0.765, 0.735, 0.600),
    (-1.350, -1.246, -0.466, -0.113, -0.178, 0.171, 0.341, 0.337),
    (-1.019, -0.771, 0.002, 0.559, 0.512, 0.303, 0.109, -0.073),
    (-0.108, 0.084, 0.786, 1.285, 1.142, 0.481, -0.071, -0.500),
    (0.187, 0.194, 1.035, 1.247, 0.959, 0.291, -0.306, -0.823),
    (-0.021, -0.029, 0.511, 0.446, 0.280, -0.121, -0.565, -1.026),
    (-0.129, -0.120, -0.063, -0.024, 0.183, -0.194, -0.681, -1.153),
    (-0.056, -0.046, 0.449, 0.661, 0.434, -0.135, -0.730, -1.157),
    (-0.208, -0.204, 0.402, 0.646, 0.452, -0.000, -0.515, -0.988),
    (0.456, 0.641, 0.688, 0.630, 0.427, 0.095, -0.300, -0.711),
    (1.136, 1.112, 0.928, 0.670, 0.415, 0.164, -0.106, -0.397),
)
# --- end of crown tables ---

#: Latitude and |coronal angle| spans of the offset field; the field holds its edge values beyond them.
VAULT_S, VAULT_C = (-2.0, 0.85), (0.0, 1.0)
#: Centre (height over the head centre, depth; canonical mm) the dome is lifted away from.
LIFT_Y, LIFT_Z = 0.0, -8.0
_KEYS = {'seams': 'SEAMS', 'bands': 'BANDS', 'occ': 'OCC', 'dr': 'VAULT_DR'}
_DOCS = {'SEAMS': "Seam rows `(a, b)`: row r runs along dome latitude s = a + b c^2 (row 0: robot_face_1's tiara gap).",
         'BANDS': 'Plate bands front, mid, rear: upper row, lower row, sagittal plate half-width c, parietal plate start c.',
         'OCC': "Occipital plates' inner edge c on the upper and lower rows (robot_face_1's X-truss window).",
         'VAULT_DR': 'Radial offset (mm) of the dome, rows over latitude `VAULT_S`, columns over |c| in `VAULT_C`.'}
_CACHE: dict[str, Any] = {'raw': None, 'spec': {}}


def _tup(v):
    return tuple(_tup(x) for x in v) if isinstance(v, (list, tuple)) else (v if isinstance(v, int) else float(v))


def spec() -> dict[str, Any]:
    """The active tables: baked values merged with `FACE_VAULT_JSON` when set."""
    raw = os.environ.get('FACE_VAULT_JSON') or ''
    if _CACHE['raw'] != raw:
        d = json.loads(raw) if raw else {}
        _CACHE.update(raw=raw, spec={k: _tup(d.get(k, globals()[n])) for k, n in _KEYS.items()})
    return _CACHE['spec']


def sig():
    """Cache signature of the active tables."""
    return (os.environ.get('FACE_VAULT_JSON') or '', SEAMS, BANDS, OCC, VAULT_DR)


def _cr(p0, p1, p2, p3, t):
    return p1 + 0.5 * t * (p2 - p0 + t * (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3 + t * (3.0 * (p1 - p2) + p3 - p0)))


def dr_mm(s, c):
    """Radial offset (mm) of the active field at dome latitude `s`, coronal angle `c`."""
    return dr_grid(spec()['dr'], s, c)


def dr_grid(g, s, c):
    """Field `g` at latitude `s`, coronal angle `c`: Catmull-Rom, mirrored across the midline, held past the edges."""
    nr, nc = len(g), len(g[0])
    fv = max(0.0, min(1.0, (float(s) - VAULT_S[0]) / (VAULT_S[1] - VAULT_S[0]))) * (nr - 1)
    fu = max(0.0, min(1.0, (abs(float(c)) - VAULT_C[0]) / (VAULT_C[1] - VAULT_C[0]))) * (nc - 1)
    iv, iu = min(nr - 2, int(fv)), min(nc - 2, int(fu))
    rows = [max(0, min(nr - 1, r)) for r in (iv - 1, iv, iv + 1, iv + 2)]
    cols = [abs(k) if k < nc else nc - 1 for k in (iu - 1, iu, iu + 1, iu + 2)]
    rv = [_cr(g[r][cols[0]], g[r][cols[1]], g[r][cols[2]], g[r][cols[3]], fu - iu) for r in rows]
    return _cr(rv[0], rv[1], rv[2], rv[3], fv - iv)


def lift(p, s, c, ref_y):
    """Dome point `p` (canonical mm) moved away from the lift centre by `dr_mm(s, c)`; `ref_y` is the head centre."""
    d = dr_mm(s, c)
    if not d:
        return p
    x, y, z = (float(v) for v in p)
    oy = ref_y + LIFT_Y
    k = 1.0 + d / max(1e-6, math.sqrt(x * x + (y - oy) ** 2 + (z - LIFT_Z) ** 2))
    return (x * k, oy + (y - oy) * k, LIFT_Z + (z - LIFT_Z) * k)


def _fmt(name, v):
    num = lambda x: str(x) if isinstance(x, int) else f'{x:.3f}'
    if not isinstance(v[0], tuple):
        return f'{name} = (' + ', '.join(num(x) for x in v) + ')'
    return f'{name} = (\n' + ''.join('    (' + ', '.join(num(x) for x in r) + '),\n' for r in v) + ')'


def bake(new):
    """Write the tables in `new` (any keys of `spec()`; the rest stay) into this file's marked block."""
    cur = {**spec(), **{k: _tup(v) for k, v in new.items()}}
    cur['bands'] = tuple((int(r[0]), int(r[1]), float(r[2]), float(r[3])) for r in cur['bands'])
    block = ''.join(f'#: {_DOCS[n]}\n{_fmt(n, cur[k])}\n' for k, n in _KEYS.items())
    p = pathlib.Path(__file__)
    src = re.sub(r'(# --- crown tables: written by face_vault\.bake ---\n).*?(# --- end of crown tables ---)',
                 lambda m: m.group(1) + block + m.group(2), p.read_text(encoding='utf-8'), count=1, flags=re.S)
    p.write_text(src, encoding='utf-8', newline='\n')
    globals().update({n: cur[k] for k, n in _KEYS.items()})
    _CACHE['raw'] = None
