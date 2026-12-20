"""A mesh's motion blur told by its corners in two or three frames: the views, the surge, the uniform."""
from coaxial.graphics.gpu_motion_state import CUT_DIST_M, CUT_M_NORM, CUT_SCALE_FRAC, DT_LEAST_S, MAX_DT_S, MIN_DT_S
from coaxial.graphics.lit_cells import KEY

#: Stratified GPU shutter slices accumulated for 3D meshes, the share of a frame's way they span, and a streak's clamp, dots.
MESH_SLICES, MESH_SPAN_SCALE, MESH_MAX_DISP_PX = 16, 1.82, 13.0
#: The chase camera's matrix crossover band (prevents 1-frame blur pops).
CHASE_BLEND_FLOOR, CHASE_BLEND_SHARE = 0.35, 0.25
#: A point's way on the screen: the nearest it is seen from, m, and what its depth's own change counts, a share.
NEAR_M, DEPTH_OF = 0.12, 0.72
#: A launch's or a brake's surge: where it starts, m/s2, how far on it is whole, its curve and the most of it; and the
#: speed the craft is under way from, m/s.
SURGE_FROM, SURGE_SPAN, SURGE_POW, SURGE_MOST, SURGE_MS = 10.0, 22.0, 1.25, 0.88, 3.5
#: The height a craft's blur is measured by: the least share of the frame's and the times its own span, chased and not;
#: and the speed and its change below which it is still, heights a second and a second each second.
REF_CHASED, REF_FREE, STILL_V, STILL_A = (0.28, 2.25), (0.50, 2.55), 0.25, 1.65


def pad3x4(m3):
    from coaxial.model.blocks import numpy as np
    mf = tuple(np.asarray(m3, np.float32).ravel())
    return np.asarray(mf[0:3] + (0.0,) + mf[3:6] + (0.0,) + mf[6:9] + (0.0,), np.float32)


def _mesh_cut(m_a, c_a, cam_a, m_b, c_b, cam_b):
    from coaxial.model.blocks import numpy as np
    if float(np.linalg.norm(c_a - c_b)) > CUT_DIST_M or float(np.linalg.norm(m_a - m_b)) > CUT_M_NORM:
        return True
    s_a, s_b = float(cam_a[2]), float(cam_b[2])
    return s_a > 0.0 and s_b > 0.0 and abs(s_a / s_b - 1.0) > CUT_SCALE_FRAC


def _vp_pts(pts, m, c, cam):
    from coaxial.model.blocks import numpy as np
    q = (pts - c) @ np.asarray(m, float).reshape(3, 3).T
    cw = np.maximum(cam[4] - q[:, 2], NEAR_M)
    k = cam[2] / cw
    return np.stack([cam[0] + k * q[:, 0], cam[1] - k * cam[3] * q[:, 1], q[:, 2] * k * DEPTH_OF], axis=1)


def _blend_mat(m_a, m_b, u: float, np):
    """Orthonormalized linear blend from 3x3 view basis `m_a` toward `m_b` by `u` in `0..1`."""
    if u <= 0.0:
        return m_a
    if u >= 1.0:
        return m_b
    a = np.asarray(m_a, float).reshape(3, 3)
    b = np.asarray(m_b, float).reshape(3, 3)
    mix = a + u * (b - a)
    r2 = mix[2]
    n2 = float(np.linalg.norm(r2))
    r2 = b[2] if n2 < 1e-6 else (r2 / n2)
    r0 = np.cross(mix[1], r2)
    n0 = float(np.linalg.norm(r0))
    r0 = b[0] if n0 < 1e-6 else (r0 / n0)
    r1 = np.cross(r2, r0)
    return np.vstack((r0, r1, r2)).ravel()


def _follows(s, after, object_only):
    """Whether the frame `after` follows `s` (`gpu_lit.LitRaster`'s history): a frame's time on, no cut of the camera."""
    return MIN_DT_S < after[9] - s[9] < MAX_DT_S and (object_only or not _mesh_cut(*after[6:9], *s[6:9]))


def _chase_share(s0, s1):
    """How much of the chase camera's own turn since `s1` is kept, 0..1: the more the less the mesh moves by it than by the
    camera of `s0` held still."""
    from coaxial.model.blocks import numpy as np
    (m0, c0, cam0, _t0, smp0), (m1, c1, _cam1, _t1, smp1) = s0[6:], s1[6:]
    if not len(smp0) or len(smp1) != len(smp0):
        return 0.0
    vp0 = _vp_pts(smp0, m0, c0, cam0)
    d_tr = float(np.linalg.norm(vp0 - _vp_pts(smp1, m1, c1, cam0), axis=1).max())
    d_m0 = float(np.linalg.norm(vp0 - _vp_pts(smp1, m0, c1, cam0), axis=1).max())
    if not d_tr < d_m0:
        return 0.0
    x_u = min(1.0, (d_m0 - d_tr) / max(CHASE_BLEND_FLOOR, CHASE_BLEND_SHARE * d_m0))
    return x_u * x_u * (3.0 - 2.0 * x_u)


def _seen_by(s, s0, object_only, chased, u_chase):
    """(view, centre, camera) the mesh of the frame `s` is seen by: the camera of `s0` as it is now, or the one `s` had -
    `chased`, the share `u_chase` of its turn."""
    from coaxial.model.blocks import numpy as np
    if object_only:
        return s0[6:9]
    return _blend_mat(s0[6], s[6], u_chase, np) if chased else s[6], s[7], s0[8]


def _surged(view1, view2, now, smps, dts):
    """The two earlier views drawn toward the one `now` (view, centre) as the mesh launches or brakes - `smps` its points in
    the three frames, `dts` the times between, s -: the tangential surge (|d|v|/dt|), hard on a rocket launch and a burn,
    strictly 0 on a steady flight, a wide turn and the mouse's orbit."""
    from coaxial.model.blocks import numpy as np
    (m1, c1, cam1), (m2, c2, cam2), (m0, c0) = view1, view2, now
    ctr0, ctr1, ctr2 = (smp.mean(axis=0) for smp in smps)
    w_spd0 = float(np.linalg.norm(ctr0 - ctr1)) / dts[0]
    w_spd1 = float(np.linalg.norm(ctr1 - ctr2)) / dts[1]
    a_lin = abs(w_spd0 - w_spd1) / max(0.5 * (dts[0] + dts[1]), DT_LEAST_S)
    surge = (min(SURGE_MOST, max(0.0, min(1.0, (a_lin - SURGE_FROM) / SURGE_SPAN)) ** SURGE_POW)
             if w_spd0 > SURGE_MS else 0.0)
    if surge > 0.01:
        return (_blend_mat(m1, m0, surge, np), c1 + surge * (c0 - c1), cam1), (
            _blend_mat(m2, m0, surge, np), c2 + surge * (c0 - c2), cam2)
    return view1, view2


def _height_of(vp0, cam_h, object_only, chased):
    """The height a speed is told in, dots: the frame's, but a compact craft's of its own span - gently, so a close-up stunt
    is not amplified."""
    if object_only or len(vp0) < 2:
        return cam_h
    span_px = max(float(vp0[:, 0].max() - vp0[:, 0].min()), float(vp0[:, 1].max() - vp0[:, 1].min()))
    floor_k, span_k = REF_CHASED if chased else REF_FREE
    return min(cam_h, max(cam_h * floor_k, span_k * span_px))


def _still(vps, dts, inv_h):
    """Whether the mesh, its points `vps` in two frames or three, the times `dts` between, neither moves nor speeds up to be
    blurred."""
    from coaxial.model.blocks import numpy as np
    v0 = (vps[0] - vps[1]) / dts[0]
    max_v, max_a = (float(np.linalg.norm(v0, axis=1).max()) * inv_h) if len(v0) else 0.0, 0.0
    if len(vps) > 2:
        v1 = (vps[1] - vps[2]) / dts[1]
        max_a = float(np.linalg.norm((v0 - v1) / max(0.5 * (dts[0] + dts[1]), DT_LEAST_S), axis=1).max()) * inv_h
    return max_v < STILL_V and max_a < STILL_A


def _umesh(views, dts, has_p2, inv_h):
    """WGSL's UMesh: the three `views` (view, centre, camera), the times between them, the light, the streak's clamps."""
    from coaxial.model.blocks import numpy as np
    (m0, c0, cam0), (m1, c1, cam1), (m2, c2, cam2) = views
    kv = np.asarray(KEY, np.float32)
    kv = kv / max(float(np.linalg.norm(kv)), 1e-6)
    return np.concatenate([
        pad3x4(m0), pad3x4(m1), pad3x4(m2),
        [c0[0], c0[1], c0[2], 0.0, c1[0], c1[1], c1[2], 0.0, c2[0], c2[1], c2[2], 0.0],
        [cam0[0], cam0[1], cam0[2], cam0[3], cam0[4], cam0[5], cam0[6], dts[0]],
        [cam1[0], cam1[1], cam1[2], cam1[3], cam1[4], dts[1], float(MESH_SLICES), MESH_SPAN_SCALE],
        [cam2[0], cam2[1], cam2[2], cam2[3], kv[0], kv[1], kv[2], MESH_MAX_DISP_PX],
        [cam2[4], has_p2, inv_h, 0.0],
    ]).astype(np.float32)


def _history(lit, w_px, h_px, object_only):
    """The raster `lit`'s last frames (now, the one before, the one before that or None) that follow one another in the same
    mesh at `w_px` x `h_px`; None where two do not."""
    hist = getattr(lit, '_mesh_hist', None)
    if not hist or len(hist) < 2:
        return None
    s0, s1 = hist[-1], hist[-2]
    count, nv0, cam0 = s0[4], s0[5], s0[8]
    if nv0 != s1[5] or count != s1[4] or count <= 0 or int(cam0[5]) != w_px or int(cam0[6]) != h_px:
        return None
    if not _follows(s1, s0, object_only):
        return None
    s2 = hist[-3] if len(hist) >= 3 else None
    return s0, s1, s2 if s2 and s2[5] == nv0 and s2[4] == count and _follows(s2, s1, object_only) else None


def mesh_spec(lit, w_px: int, h_px: int, object_only: bool = False, chased: bool = False):
    """Validate 2-to-3-frame GPU vertex history on `lit` and pack `UMesh` uniform + vertex bindings.

    With `object_only=True` (humanoid / turntable inspection), prior vertices are projected through
    the current camera so mouse orbit, scroll zoom, and pan never create spurious motion blur.
    With `chased=True` (obstacle-course chase camera), zoom stays matched to `cam0` so takeoff
    reach pull never blurs a straight craft, and the prior view basis picks the smaller of the true
    chase camera (`m1`) and `m0` so smooth camera-tracked gate turns never whip the tail fin while
    idle camera yaw settling behind a straight craft stays strictly sharp.
    """
    got = _history(lit, w_px, h_px, object_only)
    if got is None:
        return None
    s0, s1, s2 = got
    p0, n0, mat0, idx0, count, _nv0, m0, c0, cam0, t0, smp0 = s0
    u_chase = _chase_share(s0, s1) if chased and not object_only else 0.0
    view1, dts = _seen_by(s1, s0, object_only, chased, u_chase), (t0 - s1[9], t0 - s1[9])
    p2, view2, smps = s1[0], view1, [smp0, s1[10]]
    if s2 is not None:
        p2, view2, dts = s2[0], _seen_by(s2, s0, object_only, chased, u_chase), (dts[0], s1[9] - s2[9])
        smps.append(s2[10])
    steps = max(dts[0], DT_LEAST_S), max(dts[1], DT_LEAST_S)
    if s2 is not None and not object_only and len(smp0) and len(smps[1]) == len(smp0) == len(smps[2]):
        view1, view2 = _surged(view1, view2, (m0, c0), smps, steps)
    vps = [_vp_pts(smp, *view) for smp, view in zip(smps, ((m0, c0, cam0), view1, view2)) if len(smp) == len(smp0)]
    inv_h = 1.0 / max(_height_of(vps[0], max(float(cam0[6]), 32.0), object_only, chased), 32.0)
    if _still(vps, steps, inv_h):
        return None
    return _umesh(((m0, c0, cam0), view1, view2), dts, float(s2 is not None), inv_h), (p0, s1[0], p2, n0, mat0, idx0, count)
