"""Cached Gaussian patch and heat-spot basis evaluation for PCB thermal maps (`thermalmap.py`)."""

_BASIS_CACHE: dict = {}
_BASIS_MAX = 16


def _grid_key(x_mm, y_mm, np):
    """A grid's key and what must live as long as it: read-only arrays by themselves, others by their values."""
    if not x_mm.flags.writeable and not y_mm.flags.writeable:
        return ('ro', id(x_mm), id(y_mm)), (x_mm, y_mm)
    x64 = np.ascontiguousarray(x_mm, dtype=np.float64)
    y64 = np.ascontiguousarray(y_mm, dtype=np.float64)
    return ('val', x64.shape, x64.tobytes(), y64.tobytes()), None


def _grid_cache_key(np, x_mm, y_mm):
    if (isinstance(x_mm, np.ndarray) and isinstance(y_mm, np.ndarray)
            and x_mm.shape == y_mm.shape and 16 <= x_mm.size <= 65536):
        return _grid_key(x_mm, y_mm, np)
    return None, None


def _cached_basis(kind: str, key_pair, make):
    key, refs = key_pair
    if key is None:
        return make()
    full_key = (kind, key)
    got = _BASIS_CACHE.get(full_key)
    if got is not None and (refs is None or got[0] == refs):
        return got[1]
    if len(_BASIS_CACHE) >= _BASIS_MAX:
        try:
            _BASIS_CACHE.pop(next(iter(_BASIS_CACHE)), None)
        except (StopIteration, RuntimeError, KeyError):
            pass
    got = _BASIS_CACHE[full_key] = (refs, make())
    return got[1]


def _patches(np, x_mm, y_mm, patch_centre, two_sigma_sq):
    """(name, each point's weight) of each patch: a Gaussian of the way to the patch's centre."""
    return tuple((name, np.exp(-(((x_mm - cx) ** 2 + (y_mm - cy) ** 2) / two_sigma_sq)))
                 for name, (cx, cy) in patch_centre.items())


def eval_laminate(x_mm, y_mm, nodes, board_c, patch_centre: dict, patch_blend_mm: float):
    """Evaluate Gaussian-blended PCB copper laminate temperature across `(x_mm, y_mm)`."""
    from coaxial.model.blocks import numpy as np
    weight, total = 0.0, 0.0
    two_sigma_sq = 2.0 * patch_blend_mm * patch_blend_mm
    key = _grid_cache_key(np, x_mm, y_mm)
    told = {name: at for name, at in patch_centre.items() if nodes.get(name) is not None}
    # a grid with a key keeps every patch's weights, whichever of them this call has a temperature of
    weights = (_patches(np, x_mm, y_mm, told, two_sigma_sq) if key[0] is None else
               _cached_basis('patch', key, lambda: _patches(np, x_mm, y_mm, patch_centre, two_sigma_sq)))
    for name, w in weights:
        if name in told:
            weight, total = weight + w, total + w * nodes[name]
    return np.where(np.greater(weight, 1e-9), total / np.maximum(weight, 1e-300), board_c)


def _field_kept(default_layout, x_mm, y_mm, np, key, nodes, got):
    """The field with each spot's heat drawn over it, off the basis kept for the grid of this key."""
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


def eval_field(x_mm, y_mm, board_c, nodes, layout, default_layout, patch_centre: dict, *, patch_blend_mm: float):
    """Evaluate composite PCB + component heat-source temperature field across `(x_mm, y_mm)`."""
    from coaxial.model.blocks import numpy as np
    chosen = default_layout if layout is None else layout
    got = eval_laminate(x_mm, y_mm, nodes, board_c, patch_centre, patch_blend_mm)
    key = _grid_cache_key(np, x_mm, y_mm) if chosen is default_layout else (None, None)
    if key[0] is not None:
        return _field_kept(default_layout, x_mm, y_mm, np, key, nodes, got)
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
