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

from machine import libm

from machine.aircraft import compile as aircraft_compile
from machine.aircraft.aerobatics import ease
from machine.aircraft.helicopter.kit import SO3, _allowed_rate, _mat_mul, _rot_x, _rot_y, _so3_error
from machine.body.figure import cross

_WB = aircraft_compile.part('wingborne')

ALPHA_RAD, TAIL_UP, CLIMB_RAD, AIRBORNE_M, RUN_G, CLIMB_V = (
    _WB['alpha_rad'], _WB['tail_up'], _WB['climb_rad'], _WB['airborne_m'], _WB['run_g'], _WB['climb_v'])
ALPHA_MAX = _WB['alpha_max']
STALL_RAD, STALL_BLEND, CD_LIFT = _WB['stall_rad'], _WB['stall_blend'], _WB['cd_lift']
PITCH_REST, HARRIER_RAD = _WB['pitch_rest'], _WB['harrier_rad']
RUN_EASE = _WB['run_ease']
WHOLE = _WB['whole']
_C45 = 0.5 ** 0.5


def whole(w):
    """How much of the attitude is the wing's, wing-borne `w`: none to WHOLE[0], all from WHOLE[1]."""
    return ease((w - WHOLE[0]) / (WHOLE[1] - WHOLE[0]))


def toward(r, to, k):
    """The attitude `k` of the way from `r` to `to` along SO(3)'s geodesic."""
    e0, e1, e2 = _so3_error(r, to)
    x, y, z = k * e0, k * e1, k * e2
    a = math.sqrt((x * x + y * y) + z * z)
    s, c = (math.sin(a) / a, (1.0 - math.cos(a)) / (a * a)) if a > 1e-9 else (1.0, 0.5)
    k_ = ((0.0, -z, y), (z, 0.0, -x), (-y, x, 0.0))
    k2 = _mat_mul(k_, k_)
    turn = tuple(tuple(float(i == j) + s * k_[i][j] + c * k2[i][j] for j in (0, 1, 2)) for i in (0, 1, 2))
    return _mat_mul(r, turn)


class Wing:

    """The wing, the stabiliser and the fin of a plane of `mass` kg: the air's `rho`, the wing's
    `area` m^2, `cl_alpha` a radian, its `span`; the stabiliser's and the fin's areas at
    `tail_arm` behind the middle; `side_area`, what the fuselage and the fin show the air
    across the span."""

    def __init__(self, mass, gravity, rho, area, cl_alpha, span, stab_area, fin_area, tail_arm, side_area):
        self.mass, self.gravity, self.q = mass, gravity, 0.5 * rho * cl_alpha
        self.rho, self.cl_alpha = rho, cl_alpha
        self.area, self.span, self.stab, self.fin, self.arm = area, span, stab_area, fin_area, tail_arm
        self.side = side_area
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
        if uy <= 0.0 or v2 < 1e-6:
            return tuple(slip * span[a] for a in range(3))
        alpha = math.atan2(uz, uy)
        a_abs = abs(alpha)
        # The plate's normal force past the stall, the airfoil's lift before it, blended over
        # STALL_BLEND; the airfoil's drag a share of its lift squared.
        flat = min(1.0, max(0.0, (a_abs - STALL_RAD) / STALL_BLEND))
        sa, ca = math.sin(alpha), math.cos(alpha)
        c_lin = self.cl_alpha * alpha
        c_l = (1.0 - flat) * c_lin + flat * 2.0 * sa * ca
        c_d = (1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sa * sa
        q = 0.5 * self.rho * self.area * v2
        f_l, f_d = q * c_l, q * c_d
        speed = math.sqrt(v2)
        nose, back = [float(turn[a][1]) for a in range(3)], [-float(turn[a][2]) for a in range(3)]
        air = [(uy * nose[a] - uz * back[a]) / speed for a in range(3)]
        up = [(uz * nose[a] + uy * back[a]) / speed for a in range(3)]
        return tuple(slip * span[a] + f_l * up[a] - f_d * air[a] for a in range(3))

    def jacobian(self, u, turn):
        """Finite-difference Jacobian of `-lift / mass` over `u` as a 3x3 list."""
        h_fd = _WB['fd_step']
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


#: The plane on its wheels, WHEELS_M of its rest, rolls along them and grips across them: GRIP of its
#: load at the most, its slip across taken back over GRIP_S.
GRIP, GRIP_S, WHEELS_M = _WB['grip'], _WB['grip_s'], _WB['wheels_m']


def wing_substep(sky, lift, wx, wy, wz, dk, ab0, ab1, ab2):
    """One STEP_S MuJoCo substep on `sky` with `sky.wing`'s lift, side force and moments, and
    its wheels' grip across them."""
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
    q_w = np.where(on, 0.5 * w.rho * w.area * v2, 0.0)
    f_l = q_w * ((1.0 - flat) * c_lin + flat * 2.0 * sa * ca)
    f_d = q_w * ((1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sa * sa)
    speed = np.where(on, np.sqrt(v2), 1.0)
    n0, n1, n2, b0, b1, b2 = xm[1], xm[4], xm[7], -xm[2], -xm[5], -xm[8]
    lx = slip * xm[0] + np.where(on, f_l * ((uz * n0 + uy * b0) / speed) - f_d * ((uy * n0 - uz * b0) / speed), 0.0)
    ly = slip * xm[3] + np.where(on, f_l * ((uz * n1 + uy * b1) / speed) - f_d * ((uy * n1 - uz * b1) / speed), 0.0)
    lz = slip * xm[6] + np.where(on, f_l * ((uz * n2 + uy * b2) / speed) - f_d * ((uy * n2 - uz * b2) / speed), 0.0)
    flat = np.sqrt(xm[0] * xm[0] + xm[6] * xm[6]) + 1e-9
    load = np.where(sky._at[1] - sky.rest < WHEELS_M, np.maximum(0.0, w.mass * w.gravity - ly), 0.0)
    grip = -np.minimum(GRIP * load, np.maximum(-GRIP * load, w.mass * (qv[0] * xm[0] + qv[2] * xm[6]) / (flat * GRIP_S)))
    lx, lz = lx + grip * xm[0] / flat, lz + grip * xm[6] / flat
    q, qd = w.q * uy0, w.q * np.abs(uy0)
    a0 = w.arm * w.stab * (q * uz - qd * w.arm * sp[0])
    a1 = -qd * w.area * (0.25 * w.span) ** 2 * sp[1]
    a2 = -w.arm * w.fin * (q * ux + qd * w.arm * sp[2])
    substep(sky, 0.0, lift, wx, wy, wz, dk, ab0 + a0, ab1 + a1, ab2 + a2, lx, ly, lz, 0.0, 0.0, 0.0)


def run(wing, core, v_fwd, h, yaw, rate, up=math.inf):
    """The plane's run on its wheels: `(r_des, w_ff, f_des)` for `core` going `v_fwd` m/s along `yaw`,
    `h` m over its rest; rotated by the wing's speed it asks the climb - CLIMB_RAD, `up` m/s at
    the most - and stays rotated, its tail wheel holding it at its rest till it lifts; the tail
    clear of the floor before."""
    v = v_fwd / wing.rotate
    core.rotated = max(core.rotated, ease((v - 1.0 + RUN_EASE) / RUN_EASE))
    climb = min(CLIMB_RAD, math.asin(min(1.0, up / max(1.0, v_fwd))))
    pitch = (PITCH_REST + (0.5 * math.pi - PITCH_REST) * ease((v - TAIL_UP) / RUN_EASE)
             - (climb + ALPHA_RAD) * core.rotated)
    r_des = _mat_mul(_rot_y(yaw), _rot_x(pitch))
    core.r_prev, core.w_ff = r_des, (0.0, rate, 0.0)
    g = wing.gravity
    f_run = wing.mass * max(_WB['run_min_g'] * g, min(RUN_G * g, _WB['run_kp'] * (CLIMB_V * wing.rotate - v_fwd)
                                                      + g * math.sin(0.5 * math.pi - pitch)))
    return r_des, (0.0, rate, 0.0), f_run


#: The flare's sink asked: the plane's height over FLARE_S, TOUCH_M_S at the least.
FLARE_S, TOUCH_M_S = _WB['flare_s'], _WB['touch_m_s']


def flare(wing, v_fwd, h, v, yaw, rate, r11, lat_err=0.0, w_ac=0.0, landed=0.0):
    """The flare and roll-out at `v_fwd` through the air along the plane's heading:
    `(r_des, w_ff, f_des)` pitching up as `1 / v_fwd^2` to HARRIER_RAD, its sink as its height
    asks (FLARE_S, TOUCH_M_S); on its wheels its tail up as the run has it at its speed, its wing
    off them: three-point at 10.5 m/s the wing bore it 34-55 m."""
    g, m = wing.gravity, wing.mass
    # The lift a radian, `q` its lift slope's already: counted twice, and the path's angle added
    # to the nose where it is the wing's own, the plane touched at 0.64 m/s at 7-10 deg.
    q_fl = wing.q * wing.area * max(1.0, v_fwd * v_fwd)
    sink = max(TOUCH_M_S, h / FLARE_S)
    a_min = -_WB['flare_neg_rad'] * ease((h - _WB['flare_neg_h']) / _WB['flare_neg_h_span'])
    a_fl = min(HARRIER_RAD, max(a_min, m * (g - _WB['flare_sink_kp'] * (sink + v)) / q_fl
                                + math.atan2(v, max(1.0, v_fwd))))
    rolled = PITCH_REST + (0.5 * math.pi - PITCH_REST) * ease((v_fwd / wing.rotate - _WB['flare_tail_up']) / RUN_EASE)
    on_gnd = landed * ease((v + _WB['flare_gnd_v']) / _WB['flare_gnd_v'])
    air = ((1.0 - on_gnd) * ease((h - _WB['flare_air_h']) / _WB['flare_air_h_span'])
           * ease((v_fwd - _WB['flare_air_v']) / _WB['flare_air_v_span']))
    bmax = _WB['flare_bank_max']
    bank_ff = (wing.rho * wing.side * max(0.0, v_fwd) / (m * g)) * w_ac
    bank = ((1.0 - on_gnd) * max(-bmax, min(bmax, bank_ff + _WB['flare_bank_kp'] * lat_err))
            * ease((h - _WB['flare_bank_h']) / _WB['flare_bank_h_span'])
            * ease((v_fwd - _WB['flare_bank_v']) / _WB['flare_bank_v_span']))
    r0 = _mat_mul(_rot_y(yaw), _rot_x(rolled + air * (0.5 * math.pi - a_fl - rolled)))
    r_des = _mat_mul(r0, _rot_y(bank)) if bank != 0.0 else r0
    f_des = (m * max(0.0, g - _WB['flare_idle_kp'] * (_WB['flare_idle_sink'] + v)) * r11
             if v_fwd <= _WB['flare_idle_v'] and r11 > _WB['flare_idle_r11'] and h > _WB['flare_idle_h'] else 0.0)
    return r_des, (0.0, rate, 0.0), f_des


def plane(wing, turn, acc, u, w, want_up, knife=0.0, roll=0.0):
    """Wing-borne `w` (0 a hover, 1 at the wing's speed) through the air `u` asked `acc`: the
    nose `want_up` blended onto the air and over it by the wing's angle, and the wing's whole
    attitude `r_des`, its back to what is asked across the path - little asked, where it is.
    `knife` 1 (-1) rolls the plane a quarter turn about the nose, its left (right) wing where its back
    was: a knife-edge, its span up, the side's plate at the slip `rho S v^2 sin b = need cos b -
    along sin b` bearing what is asked up, the wing what is asked across - the span rolled to
    all of it, a gusty course's asks across rocked its belly 0.07-0.86 in a second; `roll` rad/s
    locks the reference frame to vertical (`upp`) during a continuous rolling harrier."""
    fast = math.sqrt((u[0] * u[0] + u[1] * u[1]) + u[2] * u[2])
    if w <= 0.0 or fast <= 1e-3:
        return None, want_up
    v_hat = [u[a] / fast for a in range(3)]
    along = sum(acc[a] * v_hat[a] for a in range(3))
    perp = [acc[a] - along * v_hat[a] for a in range(3)]
    size = math.sqrt((perp[0] * perp[0] + perp[1] * perp[1]) + perp[2] * perp[2])
    # The plane's back across the path as it is; asked under it, it pushes - a plane does not roll
    # onto its back to go down - else its back comes round to what is asked.
    cr, sr = math.cos(0.5 * math.pi * knife), math.sin(0.5 * math.pi * knife)
    back = [sr * turn[a][0] - cr * turn[a][2] for a in range(3)]
    bv = sum(back[a] * v_hat[a] for a in range(3))
    back = [back[a] - bv * v_hat[a] for a in range(3)]
    n = math.sqrt((back[0] * back[0] + back[1] * back[1]) + back[2] * back[2]) or 1.0
    back = [x / n for x in back]
    ka = abs(sr)
    upp = [float(a == 1) - v_hat[1] * v_hat[a] for a in range(3)]
    n = math.sqrt((upp[0] * upp[0] + upp[1] * upp[1]) + upp[2] * upp[2]) or 1.0
    upp = [x / n for x in upp]
    up_ask = sum(perp[a] * upp[a] for a in range(3))
    across = [perp[a] - up_ask * upp[a] for a in range(3)]
    across_n = math.sqrt((across[0] * across[0] + across[1] * across[1]) + across[2] * across[2])
    under = sum(perp[a] * back[a] for a in range(3))
    if under < 0.0 and up_ask < 0.0:
        d, sign, need = back, -1.0, -under
    else:
        d = [perp[a] + max(0.0, _WB['plane_back_boost'] - size) * back[a] for a in range(3)]
        n = math.sqrt((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]) or 1.0
        d, sign, need = [x / n for x in d], 1.0, size
    kh = max(ka, min(1.0, abs(roll) * _WB['plane_roll_kh_x']))
    d = [(1.0 - kh) * d[a] + kh * upp[a] for a in range(3)]
    n = math.sqrt((d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]) or 1.0
    d = [x / n for x in d]
    k_w = wing.q * wing.area * fast * fast / wing.mass
    al_pos = max(0.0, along)
    need_w = (1.0 - kh) * need + kh * max(0.0, up_ask)
    sign_w = 1.0 if kh > 0.5 else sign
    k_plate = wing.rho * wing.side * fast * fast / wing.mass
    k_side = k_plate + al_pos
    rolling = abs(roll) > 1e-6
    hi = _WB['plane_roll_alpha_max'] if rolling else ALPHA_MAX
    lo = 0.0
    for _ in range(int(_WB['plane_bisect_iters'])):
        mid = 0.5 * (lo + hi)
        flat = min(1.0, max(0.0, (mid - STALL_RAD) / STALL_BLEND))
        c_lin = wing.cl_alpha * mid
        sm, cm = math.sin(mid), math.cos(mid)
        a_w = (k_w / wing.cl_alpha) * ((1.0 - flat) * c_lin + flat * 2.0 * sm * cm)
        d_w = (k_w / wing.cl_alpha) * ((1.0 - flat) * CD_LIFT * c_lin * c_lin + flat * 2.0 * sm * sm)
        if rolling:
            a45 = libm.arctan2(_C45 * sm, cm)
            f45 = min(1.0, max(0.0, (a45 - STALL_RAD) / STALL_BLEND))
            c45_l = wing.cl_alpha * a45
            s45, c45_v = libm.sin(a45), libm.cos(a45)
            v2_45 = cm * cm + 0.5 * sm * sm
            aw45 = (k_w / wing.cl_alpha) * ((1.0 - f45) * c45_l + f45 * 2.0 * s45 * c45_v)
            dw45 = (k_w / wing.cl_alpha) * ((1.0 - f45) * CD_LIFT * c45_l * c45_l + f45 * 2.0 * s45 * s45)
            a_w = 0.25 * a_w + 0.5 * _C45 * v2_45 * aw45 + 0.5 * k_plate * sm * cm
            d_w = 0.25 * d_w + 0.5 * v2_45 * dw45 + 0.5 * k_plate * sm * sm
        if need_w - (al_pos + d_w) * math.tan(mid) > a_w:
            lo = mid
        else:
            hi = mid
    a_pre = 0.5 * (lo + hi)
    if sign_w > 0.0 and not rolling:
        a_post = math.atan2(need_w, al_pos + 2.0 * k_w / wing.cl_alpha)
        s_st = ease((need_w / max(k_w * ALPHA_MAX, 1e-9) - _WB['plane_post_start']) / _WB['plane_post_span'])
        a_pre += s_st * max(0.0, a_post - a_pre)
    alpha = sign_w * a_pre
    c_kn = libm.cos(libm.arctan2(up_ask, k_side))
    a_knife = libm.arctan2(up_ask, max(1e-6, (k_plate * c_kn + al_pos) * c_kn))
    if not rolling:
        alpha += ka * (a_knife - alpha)
    k_lat = (_WB['plane_roll_klat_w'] * k_w + _WB['plane_roll_klat_side'] * k_side
             if rolling else k_w)
    lat_sc = _WB['plane_roll_lat_share'] if rolling else 1.0
    a_cross = lat_sc * min(ALPHA_MAX, across_n / max(k_lat, 1e-9)) / (across_n or 1.0)
    # Asked to slow, a propeller pulling one way, the plane pulls up: its speed goes into height until
    # the hover's law has it; gated off when descending so final approach tracks the glide slope.
    brake_up = ease((up_ask / wing.gravity - _WB['plane_brake_up_lo']) / _WB['plane_brake_up_span'])
    alpha = max(alpha, (1.0 - kh) * brake_up * ALPHA_MAX * min(1.0, max(0.0, -sign_w * along) / wing.gravity))
    nose = [math.cos(alpha) * v_hat[a] + math.sin(alpha) * d[a] + kh * a_cross * across[a] for a in range(3)]
    want_up = [(1.0 - w) * want_up[a] + w * nose[a] for a in range(3)]
    n = math.sqrt((want_up[0] * want_up[0] + want_up[1] * want_up[1]) + want_up[2] * want_up[2]) or 1.0
    y = [x / n for x in want_up]
    dy = sum(d[a] * y[a] for a in range(3))
    back = [d[a] - dy * y[a] for a in range(3)]
    n = math.sqrt((back[0] * back[0] + back[1] * back[1]) + back[2] * back[2]) or 1.0
    z = [-b / n for b in back]
    x = cross(y, z)
    x, z = [cr * x[a] - sr * z[a] for a in range(3)], [sr * x[a] + cr * z[a] for a in range(3)]
    return tuple((x[a], y[a], z[a]) for a in range(3)), y


def lined(runway, heading, vel, at, h, rotate):
    """The heading low flight comes round to: along `runway` (rad) the way nearer `heading`
    (cos, sin), up it without one, crabbed onto its line over a second of flight from 0.1 m up."""
    way = math.copysign(1.0, heading[0] * math.cos(runway) + heading[1] * math.sin(runway)) if heading else 1.0
    rc, rs = way * math.cos(runway), way * math.sin(runway)
    v_al = rs * vel[0] + rc * vel[2]
    kp = _WB['lined_pos_kp']
    crab = math.atan2(rc * (vel[0] + kp * at[0]) - rs * (vel[2] + kp * at[2]), max(rotate, v_al))
    on = max(min(1.0, max(0.0, _WB['lined_h_slope'] * (h - _WB['lined_h']))),
             ease((v_al - _WB['lined_v']) / _WB['lined_v_span']))
    return runway + 0.5 * math.pi * (1.0 - way) - crab * on


def align_rate(heading, vel, on, row, roll_ang, dt, cfg):
    """Continuous wing-borne heading alignment rate toward the ground velocity vector, rad/s: none on a
    row on its rail, a laid line whose follower turns the heading onto it - the two pulling one heading,
    the aerobat slowed into its harrier 4.4 m off its line in a 3.2 m/s crosswind, 1.7 m with the line's
    alone."""
    vh, kp = libm.hypot(vel[0], vel[2]), cfg['align_kp']
    if kp <= 0.0 or vh <= cfg['align_vh_min'] or row['height'] < 0.0:
        return 0.0
    kh = max(abs(float(row.get('knife', 0.0))), min(1.0, abs(float(row.get('roll', 0.0))) * _WB['plane_roll_kh_x']),
             min(1.0, abs(roll_ang)))
    share = (on * (1.0 - float(row.get('home', 0.0))) * (1.0 - kh) * float(abs(row.get('slide', 0.0)) < 1e-6)
             * (1.0 - float(row.get('rail', 0.0))))
    if share <= 0.0:
        return 0.0
    v_err = (libm.arctan2(vel[0], vel[2]) - libm.arctan2(heading[1], heading[0]) + math.pi) % math.tau - math.pi
    return min(kp, cfg['align_dt_cap'] / max(dt, 1e-6)) * share * v_err


def wing_roll_filter(r_prev, r_out, w_ff_prev, rate, dt, cfg):
    """Critically damped wing-borne roll filter with coordinated-turn rates: `(r_filt, w_ff, a_ff)`."""
    pole, wmax, amax = cfg['wing_roll_pole'], cfg['wing_roll_wmax'], cfg['wing_roll_amax']
    wt = (rate * r_out[1][0], rate * r_out[1][1], rate * r_out[1][2])
    er1 = _so3_error(r_prev, r_out)[1]
    kd_s, a_p = SO3['smooth_kd_x'] * pole, pole * pole
    a1 = max(-amax, min(amax, kd_s * (_allowed_rate(er1, a_p, pole) + wt[1] - w_ff_prev[1])))
    w1 = max(-wmax, min(wmax, w_ff_prev[1] + a1 * dt))
    return _mat_mul(r_out, _rot_y(w1 * dt - er1)), (wt[0], w1, wt[2]), (0.0, (w1 - w_ff_prev[1]) / dt, 0.0)


def wing_blend(core, r_prev_b, w_ff_b, r_des, w_ff, r_wing, k, rolls, w_roll, rate, dt, cfg):
    """Blend hover and wing-borne attitude, applying the roll filter at full wing-borne authority."""
    r_out = toward(r_des, r_wing or r_des, k)
    rolling = abs(rolls) >= 1e-6 or core.roll_ang != 0.0
    if core.airborne and r_prev_b is not None and dt > 1e-6 and k >= SO3['sat_bound'] and not rolling:
        r_out, w_out, a_ff = wing_roll_filter(r_prev_b, r_out, w_ff_b, rate, dt, cfg)
        core.r_prev, core.w_ff = r_out, w_out
        return r_out, w_out, a_ff
    if core.airborne and core.r_prev is not None and k >= SO3['sat_bound']:
        core.r_prev = r_out
    wt = (0.0, w_roll, 0.0) if rolling else (rate * r_out[1][0], rate * r_out[1][1], rate * r_out[1][2])
    w_out = ((1.0 - k) * w_ff[0] + k * wt[0], (1.0 - k) * w_ff[1] + k * wt[1], (1.0 - k) * w_ff[2] + k * wt[2])
    return r_out, w_out, (0.0, 0.0, 0.0)
