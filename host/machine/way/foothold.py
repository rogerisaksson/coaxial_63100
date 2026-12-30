"""Crural foothold guard over swing phase 0.05-0.38 for sub-tarsal obstacles.

    dx, dz = foothold.guard_offset(aim_xz, bars, along_xz, left_xz, limb_sign, stance_xz, crural)
    foothold.step_foothold(g, s, out, ask, dt)    # active over swing 0.05-0.38, latched past 0.38
"""
import functools
import math

from machine import libm
from machine.body import figure
from machine.texts import kernel

_FOOT = kernel.node('snap-foothold-to-plantar-gradient', 'foothold')
#: Swing phase window for active foothold updates, planar shift cap (m), and repulsion/clearance gains.
SWING_LO, SWING_HI = float(_FOOT['active-phase-window'][0]), float(_FOOT['active-phase-window'][1])
MAX_XY_M = 1e-3 * float(_FOOT['max-xy-adjustment-mm'])
EDGE_GAIN = float(_FOOT['surface-cost-functional']['local-convexity-penalty'])
CRURAL_GAIN = float(_FOOT['crural-capsule-fk-guard']['pullback-gain'])
MIN_SHIN_M = float(_FOOT['crural-capsule-fk-guard']['min-shin-clearance-m'])
BRIDGE_CLEAR_M = 1e-3 * float(_FOOT['dynamic-bridge-clearance']['clearance-law'].args['add'])

_SUB_Z = kernel.node('configure-foliated-sdf-bands', 'sdf-bands')['slabs'][0].args['z-window-mm']
#: Sub-tarsal SDF slab vertical window over the floor, m.
SUB_SLAB = (1e-3 * float(_SUB_Z[0]), 1e-3 * float(_SUB_Z[1]))

#: Sub-tarsal hazard height gates (m), horizontal crural normal floor, stride spring numerator, and tiny floor.
_GROUND_EPS_M, _STEP_MIN_M, _CRURAL_HORIZ_MIN = 0.015, 0.03, 0.5
_SPRING_NUM, _TINY, _MIN_THING_LEN = 6.0, 1e-9, 4
#: Trailing-foot bar-crossing stance gate (m) and forward-step planar shift cap multiple.
_STANCE_PAST_M, _FWD_CAP_X = 0.02, 1.5
#: The pendulum's growth `omega t` a landing is foretold over, at most: past a swing's own, a stopped rhythm's no overflow.
_GROWN_MOST = 3.0
#: Total forward toe-box extent past the ball (toe length plus physical contact box depth), m.
_TOE_EXT_M = figure.TOE_M + 2.0 * float(next(h[1] for p, _k, h, _a in figure.CONTACTS if p == 'toes'))
_WALK_KINDS = frozenset({'rug', 'deck', 'floor', 'ground', 'slope', 'door', 'stairs', 'step', 'platform'})


def _rot_parts(rot):
    """Return `(r00, r02, r10, r11, r12, r20, r22)` from a 3x3 or flat-9 rotation without numpy ops."""
    if len(rot) == 3:
        r0, r1, r2 = rot[0], rot[1], rot[2]
        return (float(r0[0]), float(r0[2]), float(r1[0]), float(r1[1]), float(r1[2]), float(r2[0]), float(r2[2]))
    return (float(rot[0]), float(rot[2]), float(rot[3]), float(rot[4]), float(rot[5]), float(rot[6]), float(rot[8]))


def _sub_bars(g, things, floor: float):
    """Cached tuple of sub-tarsal hazard bars `(cx, cz, hx, hz, r00, r02, r20, r22, yhi_rel)`."""
    cached = g.get('_sub_bars')
    if cached is not None and cached[0] is things and abs(cached[1] - floor) < _TINY:
        return cached[2]
    bars = []
    for t in things or ():
        if len(t) < _MIN_THING_LEN or t[0] in _WALK_KINDS:
            continue
        c, h = t[1], t[2]
        r00, r02, r10, r11, r12, r20, r22 = _rot_parts(t[3])
        hx, hy, hz = float(h[0]), float(h[1]), float(h[2])
        ry = abs(r10) * hx + abs(r11) * hy + abs(r12) * hz
        ylo, yhi = float(c[1]) - ry - floor, float(c[1]) + ry - floor
        if _STEP_MIN_M < yhi <= SUB_SLAB[1] and (ylo > _GROUND_EPS_M or min(hx, hz) < figure.SOLE_HALF):
            bars.append((float(c[0]), float(c[2]), hx, hz, r00, r02, r20, r22, yhi))
    res = tuple(bars)
    g['_sub_bars'] = (things, floor, res)
    return res


def _axis_escape(p: float, bound: float, axis_dot: float, r0: float, r2: float, fwd_over: bool):
    """Planar `(dx, dz)` along `(r0, r2)` clearing `[-bound, +bound]` (forward along `axis_dot` when `fwd_over`)."""
    if fwd_over and abs(axis_dot) > _CRURAL_HORIZ_MIN:
        sgn = 1.0 if axis_dot >= 0.0 else -1.0
        return sgn * (bound - sgn * p) * r0, sgn * (bound - sgn * p) * r2
    sgn = math.copysign(1.0, p) if abs(p) > _TINY else (1.0 if axis_dot >= 0.0 else -1.0)
    return sgn * (bound - abs(p)) * r0, sgn * (bound - abs(p)) * r2


def _escape_bar(aim_xz, bar, along_xz, left_xz, fwd_over: bool = False):
    """Planar `(dx, dz)` pushing `aim_xz` (heel to toe tip) off `bar` by `MIN_SHIN_M` (`+ yhi` when `fwd_over`)."""
    from machine.law import poise
    cx, cz, hx, hz, r00, r02, r20, r22, yhi = bar
    ux, uz, lx, lz = along_xz[0], along_xz[1], left_xz[0], left_xz[1]
    half_len, toe_off = poise.HALF_M + 0.5 * _TOE_EXT_M, 0.5 * _TOE_EXT_M
    sx = abs(r00 * ux + r20 * uz) * half_len + abs(r00 * lx + r20 * lz) * figure.SOLE_HALF
    sz = abs(r02 * ux + r22 * uz) * half_len + abs(r02 * lx + r22 * lz) * figure.SOLE_HALF
    ox, oz = (aim_xz[0] + toe_off * ux) - cx, (aim_xz[1] + toe_off * uz) - cz
    px, pz = r00 * ox + r20 * oz, r02 * ox + r22 * oz
    clr = MIN_SHIN_M + (yhi if fwd_over else 0.0)
    bx, bz = hx + sx + clr, hz + sz + clr
    if bx <= abs(px) or bz <= abs(pz):
        return 0.0, 0.0
    if bx - abs(px) <= bz - abs(pz):
        return _axis_escape(px, bx, r00 * ux + r20 * uz, r00, r20, fwd_over)
    return _axis_escape(pz, bz, r02 * ux + r22 * uz, r02, r22, fwd_over)


def _crossed(bar, along_xz, stance_xz) -> bool:
    """Whether a sole standing at `stance_xz` is past `bar`'s middle along the robot's way, by `_STANCE_PAST_M`."""
    (cx, cz, *_box), (ux, uz), (sx, sz) = bar, along_xz, stance_xz
    return (sx - cx) * ux + (sz - cz) * uz > _STANCE_PAST_M


def _slab_hit(p0: float, d: float, bound: float, t_lo: float, t_hi: float):
    """Clip `[t_lo, t_hi]` against `[-bound, +bound]` for 1D ray `p0 + t d`."""
    if abs(d) < _TINY:
        return (t_lo, t_hi) if abs(p0) <= bound else (1.0, 0.0)
    a, b = (-bound - p0) / d, (bound - p0) / d
    return max(t_lo, min(a, b)), min(t_hi, max(a, b))


def _chord_hits_bar(p0, p1, bar) -> bool:
    """Whether horizontal segment `p0 -> p1` crosses sub-tarsal `bar` padded by `SOLE_HALF`."""
    cx, cz, hx, hz, r00, r02, r20, r22, _yhi = bar
    a0x, a0z = r00 * (p0[0] - cx) + r20 * (p0[1] - cz), r02 * (p0[0] - cx) + r22 * (p0[1] - cz)
    a1x, a1z = r00 * (p1[0] - cx) + r20 * (p1[1] - cz), r02 * (p1[0] - cx) + r22 * (p1[1] - cz)
    t0, t1 = _slab_hit(a0x, a1x - a0x, hx + figure.SOLE_HALF, 0.0, 1.0)
    t0, t1 = _slab_hit(a0z, a1z - a0z, hz + figure.SOLE_HALF, t0, t1)
    return t0 <= t1


def _bridge_need(sole_xz, target_xz, bars) -> float:
    """Required swing lift height over any sub-tarsal bar crossed by `sole_xz -> target_xz`."""
    need, cap = 0.0, SUB_SLAB[1] + BRIDGE_CLEAR_M
    for bar in bars:
        _cx, _cz, _hx, _hz, _r00, _r02, _r20, _r22, yhi = bar
        if _chord_hits_bar(sole_xz, target_xz, bar):
            need = max(need, min(cap, yhi + BRIDGE_CLEAR_M))
    return need


def _cap_planar(dx: float, dz: float, cap: float):
    """Scale planar vector `(dx, dz)` to length at most `cap`."""
    mag = math.hypot(dx, dz)
    return (dx * (cap / mag), dz * (cap / mag)) if mag > cap and mag >= _TINY else (dx, dz)


def _crural_push(crural):
    """Planar `(dx, dz)` pullback summed over crural capsules closer than `MIN_SHIN_M`."""
    if crural is None:
        return 0.0, 0.0
    dx, dz = 0.0, 0.0
    c_d, c_n = crural
    for clr_v, n_row in zip(c_d, c_n):
        clr = float(clr_v)
        nx, nz = float(n_row[0]), float(n_row[2])
        hn = math.hypot(nx, nz)
        if clr >= MIN_SHIN_M or hn < _CRURAL_HORIZ_MIN:
            continue
        push = CRURAL_GAIN * (MIN_SHIN_M - clr)
        dx, dz = dx + push * (nx / hn), dz + push * (nz / hn)
    return dx, dz


def guard_offset(aim_xz, bars, along_xz, left_xz, limb_sign: float, stance_xz, crural=None):
    """Bounded `(dx, dz)` moving a swing foothold off sub-tarsal `bars` and crural hazards: on past a bar the stance
    sole has crossed (`<= _FWD_CAP_X * MAX_XY_M`), else to its nearer side (`<= MAX_XY_M`)."""
    from machine.law import stride
    dx, dz, cap, cur_x, cur_z = 0.0, 0.0, MAX_XY_M, float(aim_xz[0]), float(aim_xz[1])
    for bar in bars:
        fwd = _crossed(bar, along_xz, stance_xz)
        cap = _FWD_CAP_X * MAX_XY_M if fwd else cap
        ex, ez = _escape_bar((cur_x + dx, cur_z + dz), bar, along_xz, left_xz, fwd_over=fwd)
        dx, dz = dx + ex, dz + ez
    cdx, cdz = _crural_push(crural)
    dx, dz = _cap_planar(dx + cdx, dz + cdz, cap)
    if dx == 0.0 and dz == 0.0:
        return 0.0, 0.0
    lx, lz = left_xz
    lat = limb_sign * ((cur_x + dx - stance_xz[0]) * lx + (cur_z + dz - stance_xz[1]) * lz)
    if lat < stride.APART_M:
        need = stride.APART_M - lat
        dx, dz = _cap_planar(dx + limb_sign * need * lx, dz + limb_sign * need * lz, cap)
    return dx, dz


@functools.cache
def _step_mods():
    """Modules used by `step_foothold`, imported once on first swing pass."""
    from machine.law import latent, modal, se2, stride
    from machine.way import furniture
    return furniture, latent, modal, se2, stride


def _swing_phase(a, out, stride, modal, latent, limb: int) -> float:
    """Swing progress `u` in `[0, 1]` for `limb` matching `stride.beat`."""
    turns, sway, psi = float(out[latent.TURNS]), out[latent.SWAY], out[latent.PSI]
    drive, psi_d, psi_l = float(sway[modal.DRIVE]), float(psi[modal.DRIVE]), float(psi[modal.LATERAL])
    phi_w = max(float(stride.swings(sway[modal.DRIVE], turns, a[modal.GOING])), _TINY)
    way_s = 1.0 - 2.0 * float(libm.sin(psi_l - psi_d) * math.copysign(1.0, float(sway[modal.LATERAL])) < -stride.BACK)
    side_i = (-1.0 if limb == 0 else 1.0) * math.copysign(1.0, drive) * way_s
    sp = float(a[modal.SPLIT][limb])
    sv = libm.sin(psi_d) * libm.cos(sp) + libm.cos(psi_d) * libm.sin(sp)
    cv = libm.cos(psi_d) * libm.cos(sp) - libm.sin(psi_d) * libm.sin(sp)
    beg = float(a[modal.BEGUN][limb])
    u = (0.5 * (libm.arctan2(side_i * sv, side_i * cv) / phi_w + 1.0) - beg) / max(1.0 - beg, _TINY) + float(a[modal.LEAD][limb])
    return max(0.0, min(1.0, u))


def _crural_for_limb(g, er, ref_p, se2, limb: int):
    """Live crural `(d, n)` slice for `limb` when clear of dock placement, else None."""
    sh = g.get('_room_shield')
    if not sh:
        return None
    if er is not None and (er.get('phase') not in ('walk', 'door')
                           or ('x_dock' in er and math.hypot(float(ref_p[0]) - float(er['x_dock']),
                                                             float(ref_p[2]) - float(er['z_dock'])) <= se2.STOP_M)):
        return None
    return sh['crural_d'][limb::2], sh['crural_n'][limb::2]


def _apply_shift(g, out, ask, rot, limb: int, u_i: float, shift):
    """Add planar foothold `shift` `(dx, dz)` to `ask['swing'][limb][2]` matching `stride.goes` gain."""
    _furn, latent, modal, _se2, stride = _step_mods()
    a, fr, (dx, dz) = g['a'], g['fr'], shift
    turns, sway = float(out[latent.TURNS]), out[latent.SWAY]
    phi_w = max(float(stride.swings(sway[modal.DRIVE], turns, a[modal.GOING])), _TINY)
    to_go = max((stride.ARRIVE_U - u_i) * 2.0 * phi_w / max(turns / max(1.0 - float(a[modal.BEGUN][limb]), _TINY), _TINY),
                stride.SOON_S)
    k_raw = _SPRING_NUM / (to_go * to_go)
    kp_a = float(out[latent.KS][modal.DRIVE]) / max(float(fr[modal.MASS][modal.DRIVE]), _TINY)
    kp_l = float(out[latent.KS][modal.WIDTH]) / max(float(fr[modal.MASS][modal.WIDTH]), _TINY)
    gain_w = float(a[modal.STRODE][limb]) * float(stride.eased(u_i, 1.0))
    acc_a = gain_w * min(k_raw, kp_a) * (dx * float(rot[0, 0]) + dz * float(rot[0, 2]))
    acc_l = gain_w * min(k_raw, kp_l) * (dx * float(rot[1, 0]) + dz * float(rot[1, 2]))
    sw_acc = ask['swing'][limb][2]
    sw_acc[0] += acc_a * float(rot[0, 0]) + acc_l * float(rot[1, 0])
    sw_acc[2] += acc_a * float(rot[0, 2]) + acc_l * float(rot[1, 2])


def _scalar_cruise(a, out, stride, modal, latent) -> float:
    """Scalar steady gait cruise speed matching `stride.cruises` without calling numpy."""
    turns, sway, psi = float(out[latent.TURNS]), out[latent.SWAY], out[latent.PSI]
    drive, going = float(sway[modal.DRIVE]), float(a[modal.GOING])
    phi_w = max(float(stride.swings(sway[modal.DRIVE], turns, a[modal.GOING])), _TINY)
    way_s = 1.0 - 2.0 * float(libm.sin(float(psi[modal.LATERAL]) - float(psi[modal.DRIVE]))
                              * math.copysign(1.0, float(sway[modal.LATERAL])) < -stride.BACK)
    raw = way_s * 2.0 / math.pi * stride.STRIDE_M * abs(drive) * libm.sin(phi_w) * turns
    return max(going - stride.AHEAD_M_S, min(going + stride.AHEAD_M_S, raw))


def _swing_left_s(a, out, limb: int, u_i: float) -> float:
    """What is left of `limb`'s swing at its share `u_i`, s: a swing lasts `stride.swings` either side of its middle,
    not the whole step between two landings."""
    _furn, latent, modal, _se2, stride = _step_mods()
    turns = float(out[latent.TURNS])
    phi_w = float(stride.swings(out[latent.SWAY][modal.DRIVE], turns, a[modal.GOING]))
    return 2.0 * phi_w * (1.0 - float(a[modal.BEGUN][limb])) / max(turns, _TINY) * max(0.0, 1.0 - u_i)


def _carried(y, fr, along_xz, stance, cruise: float, left_s: float) -> float:
    """How far on along the robot's way a landing's aim still goes in the swing's `left_s`, m: what the `cruise` makes of
    it, and no more than the linear inverted pendulum about the `stance` sole, (xi - p) (e^(omega t) - 1) - by the cruise
    alone a braked robot's trailing sole was foretold 0.19 to 0.27 m past where it came down, on the bar."""
    from machine.law import impedance
    _furn, _latent, modal, _se2, _stride = _step_mods()
    c, v = y[modal.COM], y[modal.VCOM]
    om = math.sqrt(modal.G / max(float(c[1]) - float(fr[modal.FLOOR]), impedance.LOW_M))
    ahead = ((float(c[0]) + float(v[0]) / om - float(stance[0])) * along_xz[0]
             + (float(c[2]) + float(v[2]) / om - float(stance[2])) * along_xz[1])
    way = math.copysign(1.0, cruise)
    return way * min(way * cruise * left_s, way * ahead * (float(libm.exp(min(om * left_s, _GROWN_MOST))) - 1.0))


def _update_window(g, s, bars, ctx, limb: int, left_s: float):
    """Evaluate sub-tarsal guard inside `[SWING_LO, SWING_HI]` with `left_s` of the swing to go, the last shift kept in
    `state[limb]`, and bridge lift.
    The largest shift of the window kept instead, the leading sole came down 71 mm past its need, ahead of the robot's
    capture point, and braked the walk."""
    _furn, _latent, modal, se2, _stride = _step_mods()
    along_xz, left_xz, ox, oz, cruise, aim_all, ref_p, er, _rot = ctx
    a, state, feet = g['a'], g['_foothold'], s['feet']
    on = _carried(g['y'], g['fr'], along_xz, feet[1 - limb]['sole'], cruise, left_s)
    px = float(aim_all[limb, 0]) * along_xz[0] + float(aim_all[limb, 1]) * left_xz[0] + ox + along_xz[0] * on
    pz = float(aim_all[limb, 0]) * along_xz[1] + float(aim_all[limb, 1]) * left_xz[1] + oz + along_xz[1] * on
    sole_xz = (float(feet[limb]['sole'][0]) + ox, float(feet[limb]['sole'][2]) + oz)
    stance_xz = (float(feet[1 - limb]['sole'][0]) + ox, float(feet[1 - limb]['sole'][2]) + oz)
    dx, dz = guard_offset((px, pz), bars, along_xz, left_xz, 1.0 if limb == 0 else -1.0,
                          stance_xz, _crural_for_limb(g, er, ref_p, se2, limb))
    state[limb][:] = [dx, dz, (dx != 0.0 or dz != 0.0)]
    need = _bridge_need(sole_xz, (px + dx, pz + dz), bars)
    if need > float(a[modal.RAISE]):
        a[modal.RAISE] = need


def _step_limb(g, s, out, ask, bars, ctx, limb: int):
    """Run crural foothold guard for one `limb` (`0` left, `1` right)."""
    _furn, latent, modal, _se2, stride = _step_mods()
    a, state, last = g['a'], g['_foothold'], g['_foothold_last']
    if limb not in (ask.get('swing') or {}) or float(a[modal.SWINGS][limb]) < 0.5 or float(a[modal.STRODE][limb]) < 0.5:
        state[limb][:] = [0.0, 0.0, False]
        return
    u_i = _swing_phase(a, out, stride, modal, latent, limb)
    if u_i < SWING_LO:
        state[limb][:] = [0.0, 0.0, False]
        return
    if u_i <= SWING_HI:
        _update_window(g, s, bars, ctx, limb, _swing_left_s(a, out, limb, u_i))
    dx, dz, on = float(state[limb][0]), float(state[limb][1]), bool(state[limb][2])
    last[limb] = (dx, dz, u_i)
    if on:
        _apply_shift(g, out, ask, ctx[8], limb, u_i, (dx, dz))


def step_foothold(g, s, out, ask, _dt: float):
    """Crural foothold guard in `motion._somatic`: active over swing `[0.05, 0.38]`, latched past `0.38`."""
    furniture, latent, modal, _se2, stride = _step_mods()
    a, fr = g['a'], g['fr']
    state = g.setdefault('_foothold', [[0.0, 0.0, False], [0.0, 0.0, False]])
    if not (ask.get('swing') or {}) or float(a[modal.BORNE]) >= 0.5 or float(fr[modal.MAP_N]) > 0.0:
        state[0][:], state[1][:] = [0.0, 0.0, False], [0.0, 0.0, False]
        return
    est_p = g['est']['pos']
    use_ekf = bool(g.get('eyes')) or ('world' not in g)
    ref_p = g['inekf']['p'] if (use_ekf and 'inekf' in g) else (furniture.where(g) if 'world' in g else est_p)
    ox, oz = float(ref_p[0]) - float(est_p[0]), float(ref_p[2]) - float(est_p[2])
    fy = float(fr[modal.FLOOR]) - float(est_p[1]) + float(ref_p[1])
    bars = _sub_bars(g, g.get('things') or (), fy)
    if not bars:
        state[0][:], state[1][:] = [0.0, 0.0, False], [0.0, 0.0, False]
        return
    rot = fr[modal.ROT].reshape(3, 3)
    ctx = ((float(rot[0, 0]), float(rot[0, 2])), (float(rot[1, 0]), float(rot[1, 2])), ox, oz,
           _scalar_cruise(a, out, stride, modal, latent),
           a[modal.AIM].reshape(2, 2), ref_p, g.get('_errand'), rot)
    g.setdefault('_foothold_last', [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)])
    _step_limb(g, s, out, ask, bars, ctx, 0)
    _step_limb(g, s, out, ask, bars, ctx, 1)
