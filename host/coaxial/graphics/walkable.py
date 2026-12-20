"""The height and the normal of the floor and what may be walked on it, at a place."""
import math

#: A walkable surface: how upright its normal must stand, the thickest a bed may be, half, m, what its reach is widened
#: by, how far past its edge it still carries, and how far over it a drawn thing is laid, m.
UPRIGHT, BED_HALF_M, AROUND_M, EDGE_M, OVER_M = 0.2, 0.20, 0.05, 0.02, 0.004
_SURF_KINDS = {'slope', 'stairs', 'snow', 'ice', 'rug', 'slip', 'sill', 'board', 'brick'}


class _SurfCache(list):
    """Pre-filtered walkable/hole surface planes `(kind, cx, cy, cz, hx, hy, hz, r_bound, inv_ny, r00..r22)`."""


def compile_surfaces(props, include_furniture=False):
    """Pre-filter `props` once into compact float tuples for fast O(k) `surface_at` queries."""
    if isinstance(props, _SurfCache):
        return props
    kinds = _SURF_KINDS | ({'chair', 'bed'} if include_furniture else set())
    out = _SurfCache()
    for prop in (props or ()):
        if len(prop) < 4:
            continue
        kind = prop[0]
        if kind != 'hole' and kind not in kinds:
            continue
        (cx, cy, cz), (hx, hy, hz), ((r00, r01, r02), (r10, r11, r12), (r20, r21, r22)) = prop[1:4]
        ny = float(r11)
        if abs(ny) < UPRIGHT:
            continue
        hx, hy, hz = float(hx), float(hy), float(hz)
        if kind == 'chair' and hy > 0.10:
            continue
        if kind == 'bed' and hy > BED_HALF_M:
            continue
        r_bound = math.hypot(hx, hz) + hy + AROUND_M
        out.append((kind, float(cx), float(cy), float(cz), hx, hy, hz, r_bound, 1.0 / ny,
                    float(r00), float(r01), float(r02), float(r10), ny, float(r12),
                    float(r20), float(r21), float(r22)))
    return out


def surface_at(x, z, props=(), include_furniture=False):
    """(y, normal_xyz) of the walkable surface at world (x, z), conforming to props."""
    best_y, best_n = 0.0, (0.0, 1.0, 0.0)
    if not props:
        return best_y + OVER_M, best_n
    table = props if isinstance(props, _SurfCache) else compile_surfaces(props, include_furniture)
    for (kind, cx, cy, cz, hx, hy, hz, r_bound, inv_ny,
         r00, nx, r02, r10, ny, r12, r20, nz, r22) in table:
        dx, dz = x - cx, z - cz
        if abs(dx) > r_bound or abs(dz) > r_bound:
            continue
        py = cy + hy * ny - (nx * (dx - hy * nx) + nz * (dz - hy * nz)) * inv_ny
        uy = py - cy
        if abs(dx * r00 + uy * r10 + dz * r20) > hx + EDGE_M or abs(dx * r02 + uy * r12 + dz * r22) > hz + EDGE_M:
            continue
        if kind == 'hole':
            best_y, best_n = min(best_y, cy - hy), (0.0, 1.0, 0.0)
        elif py >= best_y - 1e-4:
            best_y, best_n = py, (nx, ny, nz)
    return best_y + OVER_M, best_n
