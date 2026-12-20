"""Symbolic parts, clothes, livery, seat nets and skin neck for Robot 2.0.

    parts = robot_worn.neck_skin(nod=0.0, head_yaw=0.0, like=likeness.FOUND)
    mesh = robot_worn.lit_mesh(roll=0.0, dressed=True, like=likeness.FOUND)
"""
import functools
import math
import os
import sys

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.render import robot_drape as _rd  # noqa: E402
from tools.render import elbow_mount as em  # noqa: E402
from tools.render.face_laid import np_mod as _np  # noqa: E402

#: The neck's rings, m: height, half width, half depth, ahead; the neck's span in the world, m, and the skin's colour.
NECK_RINGS = ((-0.040, 0.074, 0.058, -0.002), (-0.024, 0.065, 0.054, -0.002), (-0.010, 0.055, 0.049, -0.002),
              (-0.004, 0.049, 0.045, -0.002), (0.004, 0.045, 0.043, -0.001), (0.016, 0.043, 0.041, -0.001),
              (0.022, 0.046, 0.044, 0.000), (0.028, 0.042, 0.040, 0.001), (0.036, 0.044, 0.041, 0.004),
              (0.044, 0.040, 0.036, 0.007), (0.052, 0.040, 0.036, 0.009), (0.060, 0.035, 0.031, 0.011),
              (0.074, 0.030, 0.026, 0.012))
NECK_Y, SKIN_TONED = (0.339, 0.462), (172, 138, 121)
HEAD_LIKED = ('like_head', 'like_hair', 'like_fall')
HEAD_SYM = ('head', 'jaw', 'nose', 'lips', 'left_ear', 'right_ear', 'left_eye', 'right_eye', 'hair', 'hair_fall')
CLOTH_LIKE, CLOTH_SYM = _rd.CLOTH_LIKE, _rd.CLOTH_SYM
SEAT_STACK = tuple('roll ' + s for s in ('still', 'guard', 'lid', 'leads', 'ring'))
_step, _unit, _accum, _body_cached = _rd.drape_step, _rd.drape_unit, _rd.drape_accum, _rd.body_cached
draped_clothes = _rd.draped_clothes
#: The shoes' inks undressed: their trim, their laces, their counters.
BARE_TRIM, BARE_LACE, BARE_COUNTER = (44, 46, 52), (54, 56, 62), (50, 52, 58)
#: What of a leg a shoe leaves seen: dressed, what stands from and to over the sole and no farther ahead; undressed, what
#: rises past the keel, m.
SHOE_Y0, SHOE_Y1, SHOE_Z, KEEL_Y = 0.006, 0.028, 0.015, 0.002
#: The roll's drive's triangles the seat's net lies on, those that start behind this, z m; the net's pad's ink.
NET_Z, PAD = 0.005, (234, 238, 244)
#: The upper arm's tube's drawn part, up from the elbow, m: over it the guard hides the tube.
TUBE_Y = 0.245
#: The livery's inks: a frame's, a servo's, a gearbox's, a light plate's; and the parts' inks they cover that no module
#: names: a bought unit's body, a polymer bush's, a tinned terminal's, a brass.
DUSK, MAGENTA, PLUM, ASH = (72, 76, 86), (255, 48, 200), (196, 36, 152), (118, 124, 134)
GREY, BUSH, LIGHT, YELLOW = (154, 154, 154), (226, 222, 206), (206, 208, 212), (255, 217, 102)
#: How far a board's green stands over its red and its blue; the least red and green and the most blue of a brass, bytes.
GREEN_OVER, BRASS_R, BRASS_G, BRASS_B = 40, 220, 190, 130
#: The honeycomb's black, that shines not.
MATT = (24, 24, 26)
#: From this crease angle every corner is smoothed; the seat's and the other parts' own, deg.
SMOOTH_DEG, SEAT_DEG, CREASE_DEG = 179.0, 54.0, 38.0
#: The nods the sheath is checked at besides upright, back and ahead, deg; what of the clothes is a sleeve: farther out
#: and higher than these, m.
NOD_BACK, NOD_AHEAD, SLEEVE_X, SLEEVE_Y = -45.0, 60.0, 0.08, 0.30


def _skin_colour(like):
    from tools.render import face_honeycomb as fh
    _ = like
    return fh.NECK_SKIN


@functools.lru_cache(maxsize=8)
def _neck_skin_cached(robot, nod, head_yaw):
    """Cached tuple of `(tri, rgb)` for the closed cervical sheath at `(nod, head_yaw)`: known(form: the sheath's ends, its
    rings' spacing and the heights its turn and its nod spread over, m)."""
    from coaxial.graphics import lit
    from coaxial.graphics.shapes import finer, loft
    from tools.render import face_honeycomb as fh
    _ = robot
    np, (_b, nm, fr, _p), rgb = _np(), _body_cached(False, None), _skin_colour(None)
    nat = fr[nm.index('neck')][1]
    hrel = fr[nm.index('head')][1] - nat
    c, tris, _u, _m = loft(finer(NECK_RINGS, -0.040, 0.074, 0.004), lit.paint(rgb), poles=(-0.044, 0.076))
    yn = c[:, 1].copy()
    if head_yaw:
        a = np.radians(head_yaw * _step((yn - 0.040) / 0.034))
        ca, sa, dx, dz = np.cos(a), np.sin(a), c[:, 0] - hrel[0], c[:, 2] - hrel[2]
        c[:, 0], c[:, 2] = hrel[0] + ca * dx + sa * dz, hrel[2] - sa * dx + ca * dz
    if nod:
        a = np.radians(nod * _step((yn + 0.036) / 0.061))
        ca, sa, cy, cz = np.cos(a), np.sin(a), c[:, 1].copy(), c[:, 2].copy()
        c[:, 1], c[:, 2] = ca * cy - sa * cz, sa * cy + ca * cz
    return tuple(((c + nat)[t], fh.neck_band(yn, t)) for t in tris)


def neck_skin(nod=0.0, head_yaw=0.0, like=None):
    """Smooth closed articulated cervical sheath and clavicle gorget in root frame."""
    from machine.body import mechatronics
    _ = like
    return list(_neck_skin_cached(mechatronics.ROBOT, float(nod), float(head_yaw)))


def trim_neck(nm_dict, nod=0.0):
    """Keep torso hardware below `NECK_Y[0]`, dropping the internal neck drive."""
    from tools.render import knee_mount as km, neck_mount as nm
    drop = {'neck drive', 'neck ring', 'neck plate', 'cheek', 'shoe', 'neck hose', 'floor pipe',
            'neck leads', 'crown', 'head drive', 'head ring', 'carrier'}
    (_b, ns, fr, _p), rx = _body_cached(False, None), km.rx(-nod) if nod else None
    piv = _np().array([0.0, float(fr[ns.index('neck')][1][1] - fr[ns.index('torso')][1][1]), float(fr[ns.index('neck')][1][2])])
    lim = {'block', 'pipes', 'head hose'}
    return [(t, c) for n, ts in nm_dict.items() if not n.endswith(' shoulder') and n not in drop for t, c in ts
            if n not in lim or float(((t - piv) @ rx.T + piv if (rx is not None and n in nm.NODS) else t)[:, 1].max()) < NECK_Y[0]]


def _extract_root(body, names, pos, wanted, norm=None):
    from tools.render import leg_worn as lw
    np, out_tris, meshes, idx = _np(), [], [], body.index.astype(int)
    owner = np.repeat(np.arange(len(names)), [len(p[5][1]) for p in body.parts])
    for n in wanted:
        if n not in names:
            continue
        k = names.index(n)
        lo, hi = body.spans[k]
        tl, c, m, uv = idx[owner == k] - lo, pos[lo:hi].copy(), body.materials[lo:hi].copy(), body.uv[lo:hi].copy()
        out_tris += lw.tris(c, tl, m)
        meshes.append((c, tl, uv, m, None if norm is None else _unit(norm[lo:hi])))
    return out_tris, meshes


@functools.lru_cache(maxsize=8)
def _symbolic_head_cached(robot, nod, head_yaw, raw):
    """Cached mecha-gynoid head and cervical carrier in root frame."""
    from tools.render import face_built as fb
    _ = robot
    np = _np()
    _b, names, fr, _p = _body_cached(False, None)
    torso_at = fr[names.index('torso')][1]
    parts = {k: v for k, v in fb.posed('neutral', nod=nod, head_yaw=head_yaw, plates=True, include_neck=True).items()
             if k != 'neck_skin'}
    if not raw:
        return tuple((t + torso_at, c) for ts in parts.values() for t, c in ts)
    pos, nrm, uv, mat, idx = fb.lit_mesh(parts)
    return ((pos + torso_at.astype(np.float32), idx.astype(int), uv, mat, nrm),)


def symbolic_head(nod=0.0, head_yaw=0.0, like=None, raw=False):
    """Mecha-gynoid head and cervical carrier in root frame."""
    from machine.body import mechatronics
    _ = like
    return list(_symbolic_head_cached(mechatronics.ROBOT, float(nod), float(head_yaw), bool(raw)))


def _shoulder_xform(pts, shoulder, turn, roll):
    from tools.render import knee_mount as km
    np = _np()
    if turn:
        pts = (pts - shoulder) @ km.rx(-turn).T + shoulder
    if roll:
        from tools.render import shoulder_rolled as sr
        pa = shoulder + np.array([-sr.X_ABD, 0.0, 0.0])
        c, s = math.cos(math.radians(roll)), math.sin(math.radians(roll))
        pts = (pts - pa) @ np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]).T + pa
    return pts


def symbolic_hands(roll=0.0, turn=0.0, flex=0.0, like=None):
    """Left and right 5-fingered carbon hands in root frame."""
    from coaxial.graphics import livery
    from tools.render import arm_worn as aw, knee_mount as km, leg_worn as lw
    np, (bd, nm, fr, pos) = _np(), _body_cached(False, like)
    (tfa, sfa), (tp, sp, bp), tua = fr[nm.index('left_forearm')], aw.placing(), fr[nm.index('left_upper_arm')][0]
    off = np.array([float(sp[0] * tp[0, 0]), 0.010, 0.0])
    (_b0, n0, f0, _p0), sh = _body_cached(False, None), aw.laid(False, ())[1]
    sput = f0[n0.index('left_forearm')][1]
    pns = ('form_left_hand',) if (like and 'form_left_hand' in nm) else ('left_hand', 'left_fingers')
    mv = lambda q: _shoulder_xform(((q - sfa) @ tfa + off) @ (km.rx(bp * flex).T if flex else np.eye(3)), sh, turn, roll) @ tua.T + sput
    col = lw.rgb(livery.TUBE)
    left = [(tri, col) for c, it, *_ in _extract_root(bd, nm, pos, pns)[1] for tri in mv(c)[it]]
    return left + [((t * (-1.0, 1.0, 1.0))[::-1], col) for t, _c in left]


@functools.lru_cache(maxsize=8)
def _symbolic_shoes_cached(robot, dressed):
    """Cached tuple of `(tri, col)` for Robot 1.0 symbolic shoes in root frame."""
    from coaxial.graphics import livery, sneaker
    from tools.render import leg_worn as lw
    _ = robot
    np, (_b, nm, fr, _p) = _np(), _body_cached(False, None)
    out, up = [], lw.rgb(livery.TUBE)
    trim, lace, cnt = (sneaker.GUM, sneaker.LACE, sneaker.COUNTER) if dressed else (BARE_TRIM, BARE_LACE, BARE_COUNTER)
    for s in ('left', 'right'):
        for seg, ms in sneaker.feet(s).items():
            rot, at = fr[nm.index(seg)]
            out += [((ms[0] @ rot.T + at)[t], up) for t in ms[1]]
        for sn, par, off, ms in sneaker.soles(s):
            rot, at = fr[nm.index(par)]
            c, col = (ms[0] + np.asarray(off, float)) @ rot.T + at, lace if 'lace' in sn else (cnt if 'counter' in sn else trim)
            out += [(c[t], col) for t in ms[1]]
    return tuple(out)


def symbolic_shoes(dressed=False):
    """Robot 1.0 symbolic shoes in root frame."""
    from machine.body import mechatronics
    return list(_symbolic_shoes_cached(mechatronics.ROBOT, bool(dressed)))


def trim_leg(leg_tris, foot_y, dressed=False):
    """Trim foot keel and hose triangles enclosed by `symbolic_shoes`."""
    return [(t, col) for t, col in leg_tris if (
        foot_y + SHOE_Y0 <= float(t[:, 1].min()) < foot_y + SHOE_Y1 and float(t[:, 2].max()) < SHOE_Z if dressed
        else float(t[:, 1].max()) >= foot_y + KEEL_Y)]


def _seat_round(links):
    """(the roll's drive's parts the net lies on [(name, corners, triangles)], the pelvis's [(corners, triangles)]) of the
    hip's `links` (`hip_clamped`) and the trunk's, the pelvis's frame."""
    from machine.body.figure import HIP_DROP, HIP_HALF
    from tools.render import trunk_clamped as tc, trunk_laid as tl
    np = _np()
    hip_spot, at_tr = np.array([HIP_HALF, -HIP_DROP, 0.0]), np.asarray(tl.joint()[0], float)

    def meshed(tris, off):
        points = np.array(tris).reshape(-1, 3) + off
        return points, np.arange(len(points)).reshape(-1, 3)
    drives = []
    for k in SEAT_STACK:
        tris = [t for t, _c in (links['yaw'].get(k) or ()) if float(t[:, 2].min()) < NET_Z]
        drives += [('drive_' + k.replace(' ', '_'), *meshed(tris, hip_spot))] if tris else []
    hips = [t for ts in links['pelvis'].values() for t, _c in ts]
    trunk = [t + at_tr for (lk, _n), ts in tc.posed().items() if lk == 'pelvis' for t, _c in ts]
    return drives, [meshed(ts, off) for ts, off in ((hips, hip_spot), (trunk, 0.0)) if ts]


def _yaw_up():
    """The middle of the yaw drive's stack over the pelvis's, m, as its build hangs it (`skeleton.cans`)."""
    from machine.body import skeleton
    cans = [(float(c[1]), h) for joint, _rides, c, _ax, _r, h in skeleton.cans() if joint == 'left_hip_yaw']
    return 0.5 * (min(y - h for y, h in cans) + max(y + h for y, h in cans))


@functools.lru_cache(maxsize=8)
def _seat_nets_cached(robot):
    """Cached tuple of `(tri, col)` for bilateral buttock honeycomb nets and white rims."""
    from coaxial.graphics import livery, seat
    from coaxial.graphics.lit import PAINTED
    from machine.body.figure import HIP_HALF
    from tools.render import hip_clamped as hc, leg_worn as lw
    _ = robot
    yaw_spot = _np().array([HIP_HALF, _yaw_up(), 0.0])
    drives, pelvis = _seat_round(hc.links())
    c_l, t_l, _u, _m = seat.plate(1.0, (drives, yaw_spot), pelvis)
    rc_l, rt_l, _ru, rm = seat.rim(1.0, (drives, yaw_spot), pelvis)
    c_r, t_r, rc_r, rt_r = c_l * (-1.0, 1.0, 1.0), t_l[:, ::-1], rc_l * (-1.0, 1.0, 1.0), rt_l[:, ::-1]
    ink = lw.rgb(livery.VOID)
    cols = [lw.rgb(rm[t[0]]) if int(rm[t[0]]) >= PAINTED else PAD for t in rt_l]
    return tuple([(c_l[t], ink) for t in t_l] + [(c_r[t], ink) for t in t_r]
                 + [(rc_l[t], col) for t, col in zip(rt_l, cols)] + [(rc_r[t], col) for t, col in zip(rt_r, cols)])


def seat_nets():
    """Bilateral buttock honeycomb nets and white rims over `hip_clamped`."""
    from machine.body import mechatronics
    return list(_seat_nets_cached(mechatronics.ROBOT))


def arm_parts_dressed(flex=0.0, turn=0.0, roll=0.0):
    """Left arm CAD in elbow frame keeping complete upper-arm and forearm guards."""
    from tools.render import arm_worn as aw, knee_mount as km
    sh, ad, gd = aw.laid(False, ())[1], aw.arm(flex, roll, turn), aw.guarded()
    low = [t for k in ('elbow', 'hose', 'forearm tube') for t in ad[k]] + [(t, c) for t, c in ad['upper arm tube'] if float(t[:, 1].min()) < TUBE_Y]
    gf = km.turn(gd['left_forearm'], aw.placing()[2] * flex) if flex else gd['left_forearm']
    g_all = gd['left_upper_arm'] + gf
    ga = [(_shoulder_xform(t, sh, turn, roll), col) for t, col in g_all] if (turn or roll) else g_all
    return low + ga, [t for p in ad.values() for t in p] + ga


def apply_livery(tris):
    s, b = DUSK, em.BOARD
    m = {em.SERVO: MAGENTA, em.GEAR: PLUM, GREY: s, em.OUTPUT: s, BUSH: s, LIGHT: ASH, YELLOW: b}
    return [(t, m.get(c, b if c[0] + GREEN_OVER < c[1] > c[2] + GREEN_OVER else s if c[0] > BRASS_R and c[1] > BRASS_G and c[2] < BRASS_B else c))
            for t, c in tris]


def _smooth_normals(corners, tris, crease_deg=35.0):
    np = _np()
    v = corners.reshape(-1, 3)
    fn = np.cross(v[tris[:, 1]] - v[tris[:, 0]], v[tris[:, 2]] - v[tris[:, 0]])
    fu, fc, ft = _unit(fn), v[tris].reshape(-1, 3), np.arange(3 * len(tris)).reshape(-1, 3)
    if crease_deg >= SMOOTH_DEG:
        return fc, ft, _unit(_accum(len(v), tris, fn))[tris].reshape(-1, 3)
    cv = tris.ravel()
    order = np.argsort(cv, kind='mergesort')
    counts = np.bincount(cv[order], minlength=len(v))
    starts, st = np.r_[0, np.cumsum(counts[:-1])], order // 3
    cos_t, v_n = math.cos(math.radians(crease_deg)), np.repeat(fu, 3, 0).copy()
    for d in np.unique(counts[counts > 1]):
        idx = starts[counts == d, None] + np.arange(int(d))
        ug, fg = fu[st[idx]], fn[st[idx]]
        acc = np.einsum('mij,mjk->mik', (np.einsum('mik,mjk->mij', ug, ug) >= cos_t).astype(float), fg)
        v_n[order[idx]] = np.where((nl := np.linalg.norm(acc, axis=-1, keepdims=True)) > 1e-12, acc / np.maximum(nl, 1e-12), ug)
    return fc, ft, v_n


def _part_mat(key, ca):
    from coaxial.graphics import lit
    from tools.render import face_honeycomb as fh
    np = _np()
    u32 = np.uint32
    hm = np.where((ca == fh.SHELL_CF).all(1), u32(lit.HARD), u32(0)) if key == 'neck skin' else np.where((ca == MATT).all(1), u32(0), u32(lit.HARD))
    return u32(lit.PAINTED) | hm | np.where((ca == em.CARBON).all(1), u32(lit.TWILL), u32(0)) | (ca[:, 0] << 16) | (ca[:, 1] << 8) | ca[:, 2]


def lit_mesh(roll=0.0, dressed=False, turn=0.0, flex=0.0, nod=0.0, head_yaw=0.0, like=None):
    from tools.render import robot_built as rb
    np = _np()
    u32, whole = np.uint32, rb.whole(roll, dressed, turn, flex, nod=nod, head_yaw=head_yaw, like=like)
    pl, nl, ul, ml, il, base = [], [], [], [], [], [0]

    def _push(c, t, u, m, n):
        pl.append(c)
        nl.append(n)
        ul.append(u)
        ml.append(m)
        il.append(t + base[0])
        base[0] += len(c)

    for mesh in symbolic_head(nod=nod, head_yaw=head_yaw, like=like, raw=True):
        _push(*mesh)
    if dressed:
        wb = rb.whole(roll, False, turn, flex, nod=nod, head_yaw=head_yaw, like=like)
        obs = [t for k in ('pectoral', 'seat', 'left leg', 'right leg', 'left arm', 'right arm', 'trunk', 'trunk guards') for t in wb.get(k, ())]
        for mesh in draped_clothes(roll=roll, turn=turn, flex=flex, obs_tris=obs, like=like, raw=True):
            _push(*mesh)
    for key, part_tris in whole.items():
        if not part_tris or key in ('head', 'garments'):
            continue
        raw = np.array([t for t, _c in part_tris], float)
        cu, iu = np.unique(np.round(raw.reshape(-1, 3), 6), axis=0, return_inverse=True)
        vn = _smooth_normals(cu, iu.reshape(-1, 3), 180.0 if key in ('hands', 'shoes', 'neck skin') else (SEAT_DEG if key == 'seat' else CREASE_DEG))[2]
        tm = _part_mat(key, np.asarray([c for _t, c in part_tris], u32))
        _push(raw.reshape(-1, 3), np.arange(3 * len(raw)).reshape(-1, 3), np.zeros((3 * len(raw), 2), 'f4'), np.repeat(tm, 3), vn)
    return np.vstack(pl).astype('f4'), np.vstack(nl).astype('f4'), np.vstack(ul).astype('f4'), np.concatenate(ml).astype(u32), np.vstack(il).astype(u32)


def _sleeve_gap(like):
    """How far the likeness's tee's sleeve ends over the left arm's top, mm: none without a likeness."""
    from tools.render import robot_built as rb
    if not like:
        return 0.0
    worn = rb.whole(0.0, True, 0.0, 0.0, like=like)
    arm_y = max(float(t[:, 1].max()) for t, _c in worn['left arm'])
    sleeve_y = min(float(t[:, 1].min()) for t, _c in worn['garments']
                   if float(t[:, 0].mean()) > SLEEVE_X and float(t[:, 1].mean()) > SLEEVE_Y)
    return round(1e3 * max(0.0, sleeve_y - arm_y), 2)


def checked():
    """Verify neck manifold, clearance, seat nets, sleeve continuity and builds."""
    from coaxial.graphics import gynoid, likeness
    from tools.render import clips, robot_built as rb, solids
    lk = likeness.FOUND
    skin0 = neck_skin(0.0, 0.0, lk)
    pr_n = solids.printable([1e3 * t for t, _c in skin0])
    wb = rb.whole(0.0, False, 0.0, 0.0, nod=0.0, head_yaw=0.0, like=lk)
    nc = sum(clips.crossed(skin0 if nd == 0.0 else neck_skin(nd, 0.0, lk), wb['neck']) for nd in (NOD_BACK, 0.0, NOD_AHEAD))
    sc = clips.crossed(wb['seat'], wb['left leg'] + wb['right leg'] + wb['trunk'])
    wsd = rb.whole(0.0, True, 0.0, 0.0, like=None)
    ns = {p[0]: len(p[5][1]) for p in gynoid.body(False, None, lk, True).parts}
    gap_mm = _sleeve_gap(lk)
    ok = all((not int(pr_n['open']), not int(nc), not int(sc), len(wb['seat']) >= 1000, gap_mm <= 0.0,
              ns.get('skin_neck', 0) > 0, ns.get('drive_neck', -1) == 0, 'shoes' in wb,
              {'garments', 'neck skin', 'shoes'} <= set(wsd)))
    return {'ok': ok, 'neck_open': int(pr_n['open']), 'neck_cross': int(nc), 'seat_cross': int(sc), 'seat_tris': len(wb['seat']),
            'skin': ns.get('skin_neck', 0), 'drive': ns.get('drive_neck', -1), 'bare': sorted(wb.keys()), 'sym': sorted(wsd.keys()), 'gap_mm': gap_mm}
