"""Cached Gaussian patch and heat-spot basis evaluation for PCB thermal maps (`thermalmap.py`)."""

_BASIS_CACHE: dict = {}
_BASIS_MAX = 16


def _grid_cache_key(np, x_mm, y_mm):
    if (isinstance(x_mm, np.ndarray) and isinstance(y_mm, np.ndarray)
            and x_mm.shape == y_mm.shape and 16 <= x_mm.size <= 65536):
        if not x_mm.flags.writeable and not y_mm.flags.writeable:
            return ('ro', id(x_mm), id(y_mm)), (x_mm, y_mm)
        x64 = np.ascontiguousarray(x_mm, dtype=np.float64)
        y64 = np.ascontiguousarray(y_mm, dtype=np.float64)
        return ('val', x64.shape, x64.tobytes(), y64.tobytes()), None
    return None, None


def _cached_basis(kind: str, key_pair, make):
    key, refs = key_pair
    if key is None:
        return make()
    full_key = (kind, key)
    got = _BASIS_CACHE.get(full_key)
    if got is None or (refs is not None and got[0] != refs):
        if len(_BASIS_CACHE) >= _BASIS_MAX:
            try:
                _BASIS_CACHE.pop(next(iter(_BASIS_CACHE)), None)
            except (StopIteration, RuntimeError, KeyError):
                pass
        got = _BASIS_CACHE[full_key] = (refs, make())
    return got[1]


def eval_laminate(x_mm, y_mm, nodes, board_c, patch_centre: dict, patch_blend_mm: float):
    """Evaluate Gaussian-blended PCB copper laminate temperature across `(x_mm, y_mm)`."""
    from coaxial.model.blocks import numpy as np
    weight, total = 0.0, 0.0
    two_sigma_sq = 2.0 * patch_blend_mm * patch_blend_mm
    key = _grid_cache_key(np, x_mm, y_mm)
    if key[0] is not None:
        weights = _cached_basis(
            'patch', key,
            lambda: tuple(
                (name, np.exp(-(((x_mm - cx) ** 2 + (y_mm - cy) ** 2) / two_sigma_sq)))
                for name, (cx, cy) in patch_centre.items()
            ),
        )
        for name, w in weights:
            value = nodes.get(name)
            if value is None:
                continue
            weight = weight + w
            total = total + w * value
    else:
        for name, (cx, cy) in patch_centre.items():
            value = nodes.get(name)
            if value is None:
                continue
            d2 = (x_mm - cx) ** 2 + (y_mm - cy) ** 2
            w = np.exp(-d2 / two_sigma_sq)
            weight = weight + w
            total = total + w * value
    return np.where(np.greater(weight, 1e-9), total / np.maximum(weight, 1e-300), board_c)


def eval_field(x_mm, y_mm, board_c, nodes, layout, default_layout, patch_centre: dict, *, patch_blend_mm: float):
    """Evaluate composite PCB + component heat-source temperature field across `(x_mm, y_mm)`."""
    from coaxial.model.blocks import numpy as np
    chosen = default_layout if layout is None else layout
    got = eval_laminate(x_mm, y_mm, nodes, board_c, patch_centre, patch_blend_mm)
    key = _grid_cache_key(np, x_mm, y_mm) if chosen is default_layout else (None, None)
    if key[0] is not None:
        def _build_spots():
            built = []
            for name, spots in default_layout.items():
                near = 0.0
                for sx, sy, sigma in spots:
                    d2 = (x_mm - sx) ** 2 + (y_mm - sy) ** 2
                    near = np.maximum(near, np.exp(-d2 / (2.0 * sigma * sigma)))
                built.append((name, near))
            return tuple(built)

        for name, near in _cached_basis('spots', key, _build_spots):
            value = nodes.get(name)
            if value is None:
                continue
            over = value - got
            got = np.where(abs(over) < 1e-6, got, got + over * near)
        return got
    for name, spots in chosen.items():
        value = nodes.get(name)
        if value is None:
            continue
        over = value - got
        near = 0.0
        for sx, sy, sigma in spots:
            d2 = (x_mm - sx) ** 2 + (y_mm - sy) ** 2
            near = np.maximum(near, np.exp(-d2 / (2.0 * sigma * sigma)))
        got = np.where(abs(over) < 1e-6, got, got + over * near)
    return got
