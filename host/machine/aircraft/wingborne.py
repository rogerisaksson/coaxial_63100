"""A plane's wing and tail in the air, its run on its wheels and its law wing-borne.

    wing = Wing(MASS_KG, GRAVITY, RHO, WING_AREA, CL_ALPHA, WING_SPAN, STAB_AREA, FIN_AREA, TAIL_ARM, SIDE_AREA)
    lift = wing.lift(u, turn)                      # N, the wing's and the side's, the air `u` through it
    pitch, roll, yaw = wing.moments(u, turn, qv)   # N m about its axes
    tau = wing.trimmed(tau, u, turn, spin)         # less its own moments, as it turns
    r_des, w_ff, f_des = run(wing, core, v_fwd, h, yaw, rate)    # the takeoff run
    r_des, want_up = plane(wing, turn, acc_des, u, w, want_up, knife)   # nose on the air
    r = toward(r_hover, r_des, whole(w))                         # the wing's share of it
    yaw = lined(runway, heading, vel, at, h, wing.rotate)        # low, onto the runway's line

The run, at RUN_G of gravity: the wing bears the weight at ALPHA_RAD, so fast (`Wing.rotate`);
the tail comes up at TAIL_UP of it, the nose to CLIMB_RAD over ALPHA_RAD once the wheels are
off, the climb on the wing until the plane is airborne at AIRBORNE_M, the hover's brake from there
(`Wing.runway`). Wing-borne - nose first through the air at the wing's speed - the nose goes
on the air and over it by the angle the wing needs for what is asked across the path, no more
than ALPHA_MAX, its back rolled to that; leant against the air as a hover, the wing's 1.5 g
turned a vertical line into a 45 deg tumble.
"""
import math
from typing import Any

from machine import libm

from machine.aircraft import compile as aircraft_compile
from machine.aircraft.aerobatics import BAND_LO, BAND_SPAN, ease
from machine.aircraft.helicopter.kit import SO3, allowed_rate, jerked, mat_mul, rot_x, rot_y, so3_error
from machine.body.figure import cross

WB = aircraft_compile.part('wingborne')

ALPHA_RAD, TAIL_UP, CLIMB_RAD, AIRBORNE_M, RUN_G, CLIMB_V = (
    WB['alpha_rad'], WB['tail_up'], WB['climb_rad'], WB['airborne_m'], WB['run_g'], WB['climb_v'])
ALPHA_MAX = WB['alpha_max']
STALL_RAD, STALL_BLEND, CD_LIFT = WB['stall_rad'], WB['stall_blend'], WB['cd_lift']
PITCH_REST, HARRIER_RAD = WB['pitch_rest'], WB['harrier_rad']
RUN_EASE = WB['run_ease']
WHOLE = WB['whole']
_C45, _ROLL_REF = 0.5 ** 0.5, math.tau * WB['plane_roll_hz']


def whole(w):
    """How much of the attitude is the wing's, wing-borne `w`: none to WHOLE[0], all from WHOLE[1]."""
    return ease((w - WHOLE[0]) / (WHOLE[1] - WHOLE[0]))


#: Smallest squared rotation angle, rad^2, kept before the Rodrigues small-angle expansion in `toward`.
_A2_MIN = 1e-18


def toward(r, to, k):
    """The attitude `k` of the way from `r` to `to` along SO(3)'s geodesic."""
    e0, e1, e2 = so3_error(r, to)
    x, y, z = k * e0, k * e1, k * e2
    a2 = (x * x + y * y) + z * z
    a = math.sqrt(a2)
    big = float(a > 1e-9)
    s = big * (libm.sin(a) / max(a, 1e-12)) + (1.0 - big)
    c = big * ((1.0 - libm.cos(a)) / max(a2, _A2_MIN)) + (1.0 - big) * 0.5
    k_ = ((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0))
    k2 = mat_mul(k_, k_)
    turn = tuple(tuple(float(i == j) + s * k_[i][j] + c * k2[i][j] for j in (0, 1, 2)) for i in (0, 1, 2))
    return mat_mul(r, turn)


class Wing:

    """The wing, the stabiliser and the fin of a plane of `mass` kg: the air's `rho`, the wing's
    `area` m^2, `cl_alpha` a radian, its `span`; the stabiliser's and the fin's areas at
    `tail_arm` behind the middle; `side_area`, what the fuselage and the fin show the air
    across the span; `stance`, how far from the middle its wheels bear it, m."""

    def __init__(self, mass, gravity, rho, area, cl_alpha, span, stab_area, *, fin_area, tail_arm, side_area, stance=0.0):
        self.mass, self.gravity, self.q = mass, gravity, 0.5 * rho * cl_alpha
        self.rho, self.cl_alpha = rho, cl_alpha
        self.area, self.span, self.stab, self.fin, self.arm = area, span, stab_area, fin_area, tail_arm
        self.side, self.stance = side_area, stance
        #: The speed the wing bears the weight at ALPHA_RAD, m/s.
        self.rotate = math.sqrt(2.0 * mass * gravity / (rho * area * cl_alpha * ALPHA_RAD))

    def runway(self, lean):
        """The run, the climb and a hover's brake at `lean` m/s^2 laid end to end, m."""
        v2 = self.rotate ** 2
        return v2 / (2.0 * RUN_G * self.gravity) + AIRBORNE_M / math.tan(CLIMB_RAD) + v2 / (2.0 * lean)

    def lift(self, u, turn):
        """The airframe's force, N, in the world, through the air `u`. The wing's, nose first (none
        tail first): its lift across the air in the plane of the nose and the back, rising with
        the angle to the stall at STALL_RAD and falling to a flat plate's past it, its drag along
        the air. Along the back the lift was a drag of L sin a: at 12 m/s, 9 deg, the thrust
        bore 39 % of the weight. The side's, a flat plate across the span, `rho S |u| u_x`
        against the slip: with the wings vertical, what holds a knife-edge up beside the thrust."""
        span = [float(turn[a][0]) for a in range(3)]
        slip = -self.rho * self.side * math.sqrt(sum(x * x for x in u)) * sum(u[a] * span[a] for a in range(3))
        uy = max(0.0, sum(u[a] * float(turn[a][1]) for a in range(3)))
        uz = sum(u[a] * float(turn[a][2]) for a in range(3))
        v2 = uy * uy + uz * uz
        on = float(uy > 0.0) * float(v2 >= 1e-6)
        alpha = libm.arctan2(uz, uy)
        a_abs = abs(alpha)
        # The plate's normal force past the stall, the airfoil's lift before it, blended over
        # STALL_BLEND; the airfoil's drag a share of its lift squared.
        flat = min(1.0, max(0.0, (a_abs - STALL_RAD) / STALL_BLEND))
        sa, ca = libm.sincos(alpha)
        c_lin = self.cl_alpha * alpha
        c_l = (1.0 - flat) * c_lin + flat * 2.0 * sa * ca
        c_d = (1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sa * sa
        q = on * 0.5 * self.rho * self.area * v2
        f_l, f_d = q * c_l, q * c_d
        speed = on * math.sqrt(v2) + (1.0 - on)
        nose, back = [float(turn[a][1]) for a in range(3)], [-float(turn[a][2]) for a in range(3)]
        air = [(uy * nose[a] - uz * back[a]) / speed for a in range(3)]
        up = [(uz * nose[a] + uy * back[a]) / speed for a in range(3)]
        return tuple(slip * span[a] + f_l * up[a] - f_d * air[a] for a in range(3))

    def jacobian(self, u, turn):
        """Finite-difference Jacobian of `-lift / mass` over `u` as a 3x3 list."""
        h_fd = WB['fd_step']
        ends = [[self.lift([u[k] + d * (k == b) for k in range(3)], turn) for d in (h_fd, -h_fd)]
                for b in range(3)]
        return [[(ends[b][1][a] - ends[b][0][a]) / (2.0 * h_fd * self.mass) for b in range(3)]
                for a in range(3)]

    def trimmed(self, tau, u, turn, spin):
        """The law's torques `tau` less the airframe's own moments in the air `u` turning at `spin`:
        on its side the fin's, 4.5 N m at 12 m/s, held the slip 8 deg short and the plane sank;
        on its wing the stabiliser's, 1.9 N m at 9 deg, held the angle 2.6 deg short; the 1.6 m
        wing's damping, 3.5 N m a rad/s at 17 m/s, rolled it onto its side at 15 deg/s."""
        m0, m1, m2 = self.moments(u, turn, (0.0, 0.0, 0.0, spin[0], spin[1], spin[2]))
        return (tau[0] - m0, tau[1] - m1, tau[2] - m2)

    def moments(self, u, turn, qv):
        """The airframe's own moments about its axes, N m: the stabiliser's and the fin's lift
        at the arm turning the nose into the air it flies through and against its rates, the
        wing's against its roll - a tail slide's turn it over, the propwash's surfaces hold it."""
        ux, uy, uz = (sum(u[a] * float(turn[a][k]) for a in range(3)) for k in range(3))
        wx, wy, wz = float(qv[3]), float(qv[4]), float(qv[5])
        q, qd = self.q * uy, self.q * abs(uy)
        return (self.arm * self.stab * (q * uz - qd * self.arm * wx),
                -qd * self.area * (0.25 * self.span) ** 2 * wy,
                -self.arm * self.fin * (q * ux + qd * self.arm * wz))


#: The plane on its wheels, WHEELS_M of its rest and its belly so far down, a share, rolls along them and grips across them: GRIP of its
#: load at the most, its slip across taken back over GRIP_S; ROLLS of that holds it back as it rolls, over ROLLS_S as it stands.
GRIP, GRIP_S, WHEELS_M, ROLLS, ROLLS_S = WB['grip'], WB['grip_s'], WB['wheels_m'], aircraft_compile.part('mujoco')['wheel_mu'], WB['rolls_s']
BELLY_DOWN = 0.5


def wing_substep(sky, lift, wx, wy, wz, dk, ab0, ab1, ab2, share, aside, push):
    """One STEP_S MuJoCo substep on `sky` with `sky.wing`'s lift, side force and moments, and
    its wheels' grip across them and what holds them back along; of that wing it has a `share`,
    whose middle is `aside` of its own, m, and an aileron's `push` along its belly, N."""
    from machine.aircraft.quad import substep
    np, xm, qv, sp, w = sky._np, sky._xmat, sky._vel, sky._spin, sky.wing
    vx, vy, vz = qv[0] - wx, qv[1] - wy, qv[2] - wz
    ux = vx * xm[0] + vy * xm[3] + vz * xm[6]
    uy0 = vx * xm[1] + vy * xm[4] + vz * xm[7]
    uz = vx * xm[2] + vy * xm[5] + vz * xm[8]
    slip = -w.rho * w.side * np.sqrt(vx * vx + vy * vy + vz * vz) * ux
    uy = np.maximum(0.0, uy0)
    v2 = uy * uy + uz * uz
    on = (uy > 0.0) & (v2 >= 1e-6)
    alpha = np.arctan2(uz, uy)
    flat = np.minimum(1.0, np.maximum(0.0, (np.abs(alpha) - STALL_RAD) / STALL_BLEND))
    sa, ca, c_lin = np.sin(alpha), np.cos(alpha), w.cl_alpha * alpha
    q_w = np.where(on, 0.5 * w.rho * (w.area * share) * v2, 0.0)
    f_l = q_w * ((1.0 - flat) * c_lin + flat * 2.0 * sa * ca)
    f_d = q_w * ((1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sa * sa)
    speed = np.where(on, np.sqrt(v2), 1.0)
    n0, n1, n2, b0, b1, b2 = xm[1], xm[4], xm[7], -xm[2], -xm[5], -xm[8]
    lx = slip * xm[0] + np.where(on, f_l * ((uz * n0 + uy * b0) / speed) - f_d * ((uy * n0 - uz * b0) / speed), 0.0) + push * xm[2]
    ly = slip * xm[3] + np.where(on, f_l * ((uz * n1 + uy * b1) / speed) - f_d * ((uy * n1 - uz * b1) / speed), 0.0) + push * xm[5]
    lz = slip * xm[6] + np.where(on, f_l * ((uz * n2 + uy * b2) / speed) - f_d * ((uy * n2 - uz * b2) / speed), 0.0) + push * xm[8]
    rolls, yaws = aside * ((f_l * uy + f_d * uz) / speed), aside * ((f_l * uz - f_d * uy) / speed)
    flat = np.sqrt(xm[0] * xm[0] + xm[6] * xm[6]) + 1e-9
    load = np.where((sky._at[1] - sky.rest < WHEELS_M) & (xm[5] < -BELLY_DOWN), np.maximum(0.0, w.mass * w.gravity - ly), 0.0)
    grip = -np.minimum(GRIP * load, np.maximum(-GRIP * load, w.mass * (qv[0] * xm[0] + qv[2] * xm[6]) / (flat * GRIP_S)))
    nose = np.sqrt(n0 * n0 + n2 * n2) + 1e-9
    roll = -np.minimum(ROLLS * load, np.maximum(-ROLLS * load, w.mass * (qv[0] * n0 + qv[2] * n2) / (nose * ROLLS_S)))
    rx, rz = roll * n0 / nose, roll * n2 / nose
    held, spun = ROLLS * load * w.stance, xm[3] * sp[0] + xm[4] * sp[1] + xm[5] * sp[2]
    ry = -np.minimum(held, np.maximum(-held, w.mass * w.stance * w.stance * spun / GRIP_S))
    lx, lz = lx + grip * xm[0] / flat + rx, lz + grip * xm[6] / flat + rz
    q, qd = w.q * uy0, w.q * np.abs(uy0)
    a0 = w.arm * w.stab * (q * uz - qd * w.arm * sp[0])
    a1 = -qd * (w.area * share) * (0.25 * w.span) ** 2 * sp[1] + rolls
    a2 = -w.arm * w.fin * (q * ux + qd * w.arm * sp[2]) + yaws
    substep(sky, (0.0, lift, wx, wy, wz, dk, ab0 + a0, ab1 + a1, ab2 + a2, lx, ly, lz, -sky.rest * rz, ry, sky.rest * rx))


def run(wing, core, v_fwd, h, yaw, rate, up=math.inf):
    """The plane's run on its wheels: `(r_des, w_ff, f_des)` for `core` going `v_fwd` m/s along `yaw`,
    `h` m over its rest; rotated by the wing's speed it asks the climb - CLIMB_RAD, `up` m/s at
    the most - and stays rotated, its tail wheel holding it at its rest till it lifts; the tail
    clear of the floor before."""
    v = v_fwd / wing.rotate
    core.rotated = max(core.rotated, ease((v - 1.0 + RUN_EASE) / RUN_EASE))
    climb = min(CLIMB_RAD, math.asin(max(-1.0, min(1.0, up / max(1.0, v_fwd)))))
    pitch = (PITCH_REST + (0.5 * math.pi - PITCH_REST) * ease((v - TAIL_UP) / RUN_EASE)
             - (climb + ALPHA_RAD) * core.rotated)
    r_des = mat_mul(rot_y(yaw), rot_x(pitch))
    core.r_prev, core.w_ff = r_des, (0.0, rate, 0.0)
    g = wing.gravity
    f_run = wing.mass * max(WB['run_min_g'] * g, min(RUN_G * g, WB['run_kp'] * (CLIMB_V * wing.rotate - v_fwd)
                                                      + g * math.sin(0.5 * math.pi - pitch)))
    return r_des, (0.0, rate, 0.0), f_run


#: The flare's sink asked: the plane's height over FLARE_S, TOUCH_M_S at the least.
FLARE_S, TOUCH_M_S = WB['flare_s'], WB['touch_m_s']


def flare(wing, v_fwd, h, v, yaw, rate, r11, *, lat_err=0.0, w_ac=0.0, landed=0.0, rolls=math.inf):
    """The flare and roll-out at `v_fwd` through the air along the plane's heading:
    `(r_des, w_ff, f_des)` pitching up as `1 / v_fwd^2` to HARRIER_RAD, its sink as its height
    asks (FLARE_S, TOUCH_M_S); on its wheels its tail up as the run has it at its speed, its wing
    off them: three-point at 10.5 m/s the wing bore it 34-55 m; and down by the time it `rolls`, m/s
    over the ground, no more, whatever wind it has on its nose."""
    g, m = wing.gravity, wing.mass
    # The lift a radian, `q` its lift slope's already: counted twice, and the path's angle added
    # to the nose where it is the wing's own, the plane touched at 0.64 m/s at 7-10 deg.
    q_fl = wing.q * wing.area * max(1.0, v_fwd * v_fwd)
    sink = max(TOUCH_M_S, h / FLARE_S)
    a_min = -WB['flare_neg_rad'] * ease((h - WB['flare_neg_h']) / WB['flare_neg_h_span'])
    a_fl = min(HARRIER_RAD, max(a_min, m * (g - WB['flare_sink_kp'] * (sink + v)) / q_fl
                                + math.atan2(v, max(1.0, v_fwd))))
    rolled = PITCH_REST + (0.5 * math.pi - PITCH_REST) * (ease((v_fwd / wing.rotate - WB['flare_tail_lets']) / WB['flare_tail_lets_span'])
                                                          * ease((rolls - WB['flare_tail_last_v']) / WB['flare_tail_last_v_span']))
    on_gnd = ease(landed)
    air = (1.0 - on_gnd) * ease((v_fwd - WB['flare_air_v']) / WB['flare_air_v_span'])
    bmax = WB['flare_bank_max']
    bank_ff = (wing.rho * wing.side * max(0.0, v_fwd) / (m * g)) * w_ac
    bank = ((1.0 - on_gnd) * max(-bmax, min(bmax, bank_ff + WB['flare_bank_kp'] * lat_err))
            * ease((h - WB['flare_bank_h']) / WB['flare_bank_h_span'])
            * ease((v_fwd - WB['flare_bank_v']) / WB['flare_bank_v_span']))
    r0 = mat_mul(rot_y(yaw), rot_x(rolled + air * (0.5 * math.pi - a_fl - rolled)))
    r_des = mat_mul(r0, rot_y(bank)) if bank != 0.0 else r0
    idle_on = float(v_fwd <= WB['flare_idle_v']) * float(r11 > WB['flare_idle_r11']) * float(h > WB['flare_idle_h'])
    f_des = idle_on * m * max(0.0, g - WB['flare_idle_kp'] * (WB['flare_idle_sink'] + v)) * r11
    return r_des, (0.0, rate, 0.0), f_des


#: How high its nose stands as its tail wheel bears it, a share of the whole way up.
NOSE_RESTS = libm.cos(PITCH_REST)


def stick_back(rotate, across, nose):
    """How far its elevator is held up as it rolls out, a share: `across` m/s through the air, where it flies from `rotate`, and
    its `nose` so high: its tail is let down first, for the stick slams it on the ground."""
    return (ease(((WB['flare_tail_up'] + RUN_EASE) * rotate - across) / (RUN_EASE * rotate))
            * ease((nose / NOSE_RESTS - WB['flare_tail_rests']) / WB['flare_tail_rests_span']))


def _dot(a, b):
    return sum(a[k] * b[k] for k in range(3))


def _size(v):
    return math.sqrt((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2])


def _unit(v):
    """`v` at length 1, as it is where it has none."""
    n = _size(v) or 1.0
    return [x / n for x in v]


def _less(a, k, b):
    """`a` less `k` of `b`."""
    return [a[i] - k * b[i] for i in range(3)]


def _mixed(p, a, q, b):
    """`p` of `a` and `q` of `b`."""
    return [p * a[i] + q * b[i] for i in range(3)]


def _polar(wing, k, angle, s, c):
    """The wing's pull across and against the air at `angle`, its sine `s` and cosine `c`, `k` its lift's a radian over its
    slope: the airfoil's to the stall, a flat plate's past it."""
    flat = min(1.0, max(0.0, (angle - STALL_RAD) / STALL_BLEND))
    c_lin = wing.cl_alpha * angle
    return k * ((1.0 - flat) * c_lin + flat * 2.0 * s * c), k * ((1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * s * s)


def _attack(wing, k_w, k_plate, al_pos, need_w, k_r):
    """rad of the wing's angle on the air that bears `need_w` across the path (m/s^2), bisected and blended by `k_r`."""
    lo, hi = 0.0, ALPHA_MAX + k_r * (WB['plane_roll_alpha_max'] - ALPHA_MAX)
    for _ in range(int(WB['plane_bisect_iters'])):
        mid = 0.5 * (lo + hi)
        sm, cm = libm.sincos(mid)
        a_w, d_w = _polar(wing, k_w / wing.cl_alpha, mid, sm, cm)
        a45 = libm.arctan2(_C45 * sm, cm)
        v2_45 = cm * cm + 0.5 * sm * sm
        s45, c45 = libm.sincos(a45)
        aw45, dw45 = _polar(wing, k_w / wing.cl_alpha, a45, s45, c45)
        a_r = 0.25 * a_w + 0.5 * _C45 * v2_45 * aw45 + 0.5 * k_plate * sm * cm
        d_r = 0.25 * d_w + 0.5 * v2_45 * dw45 + 0.5 * k_plate * sm * sm
        a_w += k_r * (a_r - a_w)
        d_w += k_r * (d_r - d_w)
        above = float(need_w - (al_pos + d_w) * libm.tan(mid) > a_w)
        lo = above * mid + (1.0 - above) * lo
        hi = above * hi + (1.0 - above) * mid
    return 0.5 * (lo + hi)


def plane(wing, turn, acc, u, w, want_up, knife=0.0, *, roll=0.0):
    """Wing-borne `w` (0 a hover, 1 at the wing's speed) through the air `u` asked `acc`."""
    fast = _size(u)
    ok = float(w > 0.0) * float(fast > 1e-3)
    fast_s = ok * fast + (1.0 - ok)
    v_hat = [u[a] / fast_s for a in range(3)]
    along = _dot(acc, v_hat)
    perp = _less(acc, along, v_hat)
    size = _size(perp)
    sr, cr = libm.sincos(0.5 * math.pi * knife)
    back = [sr * turn[a][0] - cr * turn[a][2] for a in range(3)]
    back = _unit(_less(back, _dot(back, v_hat), v_hat))
    ka = abs(sr)
    upp = _unit(_less((0.0, 1.0, 0.0), v_hat[1], v_hat))
    up_ask = _dot(perp, upp)
    across = _less(perp, up_ask, upp)
    across_n = _size(across)
    under = _dot(perp, back)
    d_pos = _unit(_mixed(1.0, perp, max(0.0, WB['plane_back_boost'] - size), back))
    is_under = float(under < 0.0) * float(up_ask < 0.0)
    d0 = _mixed(is_under, back, 1.0 - is_under, d_pos)
    sign = 1.0 - 2.0 * is_under
    need = is_under * (-under) + (1.0 - is_under) * size
    k_r = ease(abs(roll) / _ROLL_REF)
    kh = max(ka, k_r)
    d = _unit(_mixed(1.0 - kh, d0, kh, upp))
    k_w = wing.q * wing.area * fast * fast / wing.mass
    al_pos = max(0.0, along)
    need_w = (1.0 - kh) * need + kh * max(0.0, up_ask)
    sign_w = max(float(kh > 0.5), sign)
    k_plate = wing.rho * wing.side * fast * fast / wing.mass
    k_side = k_plate + al_pos
    a_pre = _attack(wing, k_w, k_plate, al_pos, need_w, k_r)
    a_post = libm.arctan2(need_w, al_pos + 2.0 * k_w / wing.cl_alpha)
    s_st = ease((need_w / max(k_w * ALPHA_MAX, 1e-9) - WB['plane_post_start']) / WB['plane_post_span'])
    a_pre += float(sign_w > 0.0) * (1.0 - k_r) * s_st * max(0.0, a_post - a_pre)
    alpha = sign_w * a_pre
    c_kn = libm.cos(libm.arctan2(up_ask, k_side))
    a_knife = libm.arctan2(up_ask, max(1e-6, (k_plate * c_kn + al_pos) * c_kn))
    alpha += (1.0 - k_r) * ka * (a_knife - alpha)
    k_lat_r = WB['plane_roll_klat_w'] * k_w + WB['plane_roll_klat_side'] * k_side
    k_lat = k_w + k_r * (k_lat_r - k_w)
    lat_sc = 1.0 + k_r * (WB['plane_roll_lat_share'] - 1.0)
    a_cross = lat_sc * min(ALPHA_MAX, across_n / max(k_lat, 1e-9)) / (across_n or 1.0)
    brake_up = ease((up_ask / wing.gravity - WB['plane_brake_up_lo']) / WB['plane_brake_up_span'])
    alpha = max(alpha, (1.0 - kh) * brake_up * ALPHA_MAX * min(1.0, max(0.0, -sign_w * along) / wing.gravity))
    sa, ca = libm.sincos(alpha)
    nose = [ca * v_hat[a] + sa * d[a] + kh * a_cross * across[a] for a in range(3)]
    y = _unit(_mixed(1.0 - w, want_up, w, nose))
    z = [-b for b in _unit(_less(d, _dot(d, y), y))]
    x = cross(y, z)
    x, z = _mixed(cr, x, -sr, z), _mixed(sr, x, cr, z)
    r_wing = tuple((x[a], y[a], z[a]) for a in range(3))
    return (None, r_wing)[int(ok)], (want_up, y)[int(ok)]


def lined(runway, heading, vel, at, h, rotate):
    """The heading low flight comes round to: along `runway` (rad) the way nearer `heading`
    (cos, sin), up it without one, crabbed onto its line over a second of flight from 0.1 m up."""
    way = math.copysign(1.0, heading[0] * math.cos(runway) + heading[1] * math.sin(runway)) if heading else 1.0
    rc, rs = way * math.cos(runway), way * math.sin(runway)
    v_al = rs * vel[0] + rc * vel[2]
    kp = WB['lined_pos_kp']
    crab = math.atan2(rc * (vel[0] + kp * at[0]) - rs * (vel[2] + kp * at[2]), max(rotate, v_al))
    on = max(min(1.0, max(0.0, WB['lined_h_slope'] * (h - WB['lined_h']))),
             ease((v_al - WB['lined_v']) / WB['lined_v_span']))
    return runway + 0.5 * math.pi * (1.0 - way) - crab * on


def align_rate(heading, vel, on, row, roll_ang, dt, cfg):
    """Continuous wing-borne heading alignment rate toward the ground velocity vector, rad/s."""
    vh, kp, vm = libm.hypot(vel[0], vel[2]), cfg['align_kp'], cfg['align_vh_min']
    kh = max(min(1.0, abs(float(row.get('knife', 0.0)))),
             min(1.0, abs(float(row.get('roll', 0.0))) * WB['plane_roll_kh_x']),
             min(1.0, abs(roll_ang)))
    share = (on * (1.0 - float(row.get('home', 0.0))) * (1.0 - kh)
             * (1.0 - ease(abs(float(row.get('slide', 0.0))) / SO3['course_slide_m_s']))
             * (1.0 - float(row.get('rail', 0.0))) * ease((vh - BAND_LO * vm) / (BAND_SPAN * vm)))
    v_err = (libm.arctan2(vel[0], vel[2]) - libm.arctan2(heading[1], heading[0]) + math.pi) % math.tau - math.pi
    return float(row['height'] >= 0.0) * min(max(0.0, kp), cfg['align_dt_cap'] / max(dt, 1e-6)) * share * v_err


def wing_roll_filter(r_prev, r_out, w_ff_prev, rate, dt, cfg, *, jerk=None, a_wb_was=None):
    """Critically damped roll-axis jerk-limited wing-borne filter: `(r_filt, w_ff, a_ff, a_fed)`."""
    pole, wmax, amax = cfg['wing_roll_pole'], cfg['wing_roll_wmax'], cfg['wing_roll_amax']
    wt = (rate * r_out[1][0], rate * r_out[1][1], rate * r_out[1][2])
    er1 = so3_error(r_prev, r_out)[1]
    kd_s, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    a1_cmd = max(-amax, min(amax, kd_s * (allowed_rate(er1, a_p, pole) + wt[1] - w_ff_prev[1])))
    a_cmd = (0.0, a1_cmd, 0.0)
    a_fed = a_cmd if jerk is None else jerked(a_wb_was, a_cmd, jerk, dt)
    w1 = max(-wmax, min(wmax, w_ff_prev[1] + a_fed[1] * dt))
    w_wf = (wt[0], w1, wt[2])
    return (mat_mul(r_out, rot_y(w1 * dt - er1)), w_wf,
            (0.0, (w1 - w_ff_prev[1]) / max(dt, 1e-6), 0.0), a_fed)


def wing_blend(core, r_prev_b, w_ff_b, r_des, w_ff, r_wing, k, *, w_roll, rate, dt, cfg, jerk=None, a_wb_was=None) -> Any:
    """Blend hover and wing-borne attitude with continuous roll-axis jerk-limited filter share."""
    r_raw = toward(r_des, r_wing or r_des, k)
    k_r = ease(max(abs(w_roll) / _ROLL_REF, min(1.0, abs(core.roll_ang))))
    wt_f = (rate * r_raw[1][0], rate * r_raw[1][1], rate * r_raw[1][2])
    wt = ((1.0 - k_r) * wt_f[0], (1.0 - k_r) * wt_f[1] + k_r * w_roll, (1.0 - k_r) * wt_f[2])
    mk = 1.0 - k
    w_blend = (mk * w_ff[0] + k * wt[0], mk * w_ff[1] + k * wt[1], mk * w_ff[2] + k * wt[2])
    on_wf = float(bool(core.airborne and r_prev_b is not None)) * float(dt > 1e-6)
    k_wf = on_wf * k * (1.0 - k_r)
    rp_safe = r_raw if r_prev_b is None else r_prev_b
    _rf, w_wf, a_wf, a_fed = wing_roll_filter(rp_safe, r_raw, w_ff_b, rate, dt, cfg, jerk=jerk, a_wb_was=a_wb_was)
    er1 = so3_error(rp_safe, r_raw)[1]
    r_out = mat_mul(r_raw, rot_y(k_wf * (w_wf[1] * dt - er1)))
    mw = 1.0 - k_wf
    w_out = (mw * w_blend[0] + k_wf * w_wf[0], mw * w_blend[1] + k_wf * w_wf[1], mw * w_blend[2] + k_wf * w_wf[2])
    w_mem = (mw * w_ff[0] + k_wf * w_wf[0], mw * w_ff[1] + k_wf * w_wf[1], mw * w_ff[2] + k_wf * w_wf[2])
    a_out = (0.0, k_wf * a_wf[1], 0.0)
    if core.airborne and core.r_prev is not None:
        core.r_prev = toward(r_des, r_out, k)
    core.w_ff = w_mem
    if jerk is None:
        return r_out, w_out, a_out
    return r_out, w_out, a_out, (None, a_fed)[int(k_wf > 0.0)]
