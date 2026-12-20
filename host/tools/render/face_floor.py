"""A floored plate's kink where its facets meet the eye's clearance shell, as front px creases."""
import functools

from tools.render import face_facets as ff


#: What a point over no clearance shell reads (mm): further than any facet stands.
NO_SHELL_MM = 50.0


@functools.lru_cache(maxsize=8)
def gap(pid, base_fn, cache_tok, seams):
    """(xs, ys, apart): how far a floored plate's facets stand over the eye's clearance shell, on a 0.25 mm grid over
    the plate, 50 where there is no shell; both are even in x, so it is either side's. The facets are measured only
    over the shell (the whole grid measured, 77 000 points a side, found no kink in 19 s)."""
    from tools.render import face_surfaces as fsurf
    np = ff.fh.np_mod()
    _abs_x, pts3, _tris, _t = ff.poly_data(pid, base_fn, cache_tok, seams)
    p3 = np.asarray(pts3, float)
    xs = np.arange(float(p3[:, 0].min()) - 2.0, float(p3[:, 0].max()) + 2.0, 0.25)
    ys = np.arange(float(p3[:, 1].min()) - 2.0, float(p3[:, 1].max()) + 2.0, 0.25)
    floor = np.array([[fsurf.eye_floor_z(x, y, fsurf.ICHEEK_EYE_CLEAR) for x in xs] for y in ys])
    apart = np.full(floor.shape, NO_SHELL_MM)
    for i, j in zip(*np.nonzero(np.isfinite(floor))):
        g = ff.facet_only(pid, xs[j], ys[i], base_fn, cache_tok, seams) - floor[i, j]
        apart[i, j] = g if np.isfinite(g) else NO_SHELL_MM
    return xs, ys, apart


def kinks(pid, side, base_fn, project_uv_batch, cache_tok, seams):
    """The kink where a floored plate's facets meet the eye's clearance shell, as front px segments."""
    import contourpy
    np = ff.fh.np_mod()
    abs_x = ff.poly_data(pid, base_fn, cache_tok, seams)[0]
    xs, ys, gaps = gap(pid, base_fn, cache_tok, seams)
    sgn = float(side) if abs_x else 1.0
    out = []
    for raw_line in contourpy.contour_generator(xs, ys, gaps).lines(0.0):
        line = np.asarray(raw_line, float)
        arc = np.r_[0.0, np.cumsum(np.hypot(*np.diff(line, axis=0).T))]
        if arc[-1] < 1.5:
            continue
        s = np.linspace(0.0, arc[-1], int(arc[-1] // 1.5) + 2)
        q = np.c_[np.interp(s, arc, line[:, 0]), np.interp(s, arc, line[:, 1])]
        z = np.array([ff.eval_faceted_z(pid, sgn * a, b, base_fn, cache_tok, seams) for a, b in q])
        us, vs, _w, _h = project_uv_batch(np.c_[sgn * q[:, 0], q[:, 1], z], 'front')
        out += [((float(us[i]), -float(vs[i])), (float(us[i + 1]), -float(vs[i + 1]))) for i in range(len(q) - 1)]
    return tuple(out)
