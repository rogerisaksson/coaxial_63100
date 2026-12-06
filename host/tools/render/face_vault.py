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
    (0.587, -0.074),
    (0.111, -0.091),
    (0.067, -0.091),
    (-0.420, -0.122),
    (-0.464, -0.122),
    (-1.097, 0.135),
    (-1.143, 0.135),
    (-1.500, 0.005),
    (-1.560, 0.005),
    (-1.811, -0.728),
)
#: Plate bands front, mid, rear: upper row, lower row, sagittal plate half-width c, parietal plate start c.
BANDS = (
    (1, 0, 0.261, 0.317),
    (3, 2, 0.238, 0.297),
    (5, 4, 0.259, 0.316),
)
#: Occipital plates' inner edge c on the upper and lower rows (robot_face_1's X-truss window).
OCC = (0.235, 0.275)
#: Radial offset (mm) of the dome, rows over latitude `VAULT_S`, columns over |c| in `VAULT_C`.
VAULT_DR = (
    (4.303, 4.607, 5.369, 5.386, 4.976, 4.085, 2.418, 0.735),
    (-2.974, -2.827, -0.779, 1.524, 1.478, 0.973, 1.454, 1.422),
    (-6.082, -6.158, -3.769, -0.664, -0.777, 0.526, 1.271, 1.584),
    (-4.223, -3.857, -1.602, 0.830, 1.236, 1.756, 1.416, 1.157),
    (-0.080, 0.364, 1.593, 2.952, 3.122, 2.062, 1.163, 0.460),
    (0.201, 0.181, 2.341, 2.568, 2.077, 1.167, 0.375, -0.307),
    (-0.416, -0.434, 0.744, 1.180, 0.101, -0.113, -0.876, -1.154),
    (-0.243, -0.227, -0.280, -0.562, 0.545, -0.551, -1.472, -2.280),
    (-0.130, -0.138, 1.029, 1.534, 0.598, -0.504, -2.091, -3.956),
    (-0.414, -0.420, 0.908, 0.635, -0.708, -3.010, -4.392, -5.254),
    (0.017, 0.138, -0.838, -1.901, -3.453, -5.073, -5.287, -5.533),
    (-4.329, -4.620, -4.064, -3.845, -4.793, -5.248, -5.263, -5.287),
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
