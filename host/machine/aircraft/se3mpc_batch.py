"""SE(3) airframe dynamics, floor contact geometry, and NumPy/CuPy rollout twin."""
import importlib
import math
import os

from machine.aircraft import compile as aircraft_compile
from machine.solver import contacts
from tools.cores import defaults

MPC = aircraft_compile.part('mpc')
#: The tail's lowest point a row's `skim` asks, m over the floor (`crafts.toml`).
SKIM_M = MPC['skim_m']
#: Numerical sentinels generated into `mppi.h` (`MPPI_*`).
POS_SLOPE, V2_EPS, SP_EPS, LOW_INIT, COST_CAP = defaults.SENTINELS


def observed(state):
    """(p, v, R, w) of a sky's `state`: world place and speed, body to world, body rates."""
    import numpy as np
    return (np.array(state['at'], float), np.array(state['vel'], float),
            np.array(state['turn'], float).reshape(3, 3), np.array(state['spin'], float))


def constants(craft):
    """`craft`'s model constants by name, its floor penalty solved of its own mass and gravity."""
    from machine.aircraft import wingborne
    w = craft.WING
    ix, iy, iz = craft.INERTIA
    m_c, g_c = float(craft.MASS_KG), float(craft.GRAVITY)
    sag_m, zeta, dt_s, pts = MPC['sag_m'], MPC['zeta'], MPC['dt_s'], int(MPC['points'])
    kf_raw, _ = contacts.penalty(m_c, g_c, sag_m, zeta, dt_s, pts)
    kf = float(round(kf_raw, -1))
    _, cf_raw = contacts.penalty(m_c, g_c, m_c * g_c / kf, zeta, 0.0, pts)
    cf = float(round(cf_raw))
    touch = round(contacts.touch(m_c, g_c, kf, MPC['touch_g']), 2)
    return dict(m=craft.MASS_KG, g=craft.GRAVITY, kt=craft.K_THRUST, kp=craft.K_PITCH_Q, kr=craft.K_ROLL_Q,
                ky=craft.K_YAW_Q, kd=craft.K_DRAG, rho=w.rho, area=w.area, cla=w.cl_alpha, span=w.span,
                stab=w.stab, fin=w.fin, arm=w.arm, wq=w.q, stall=wingborne.STALL_RAD,
                blend=wingborne.STALL_BLEND, cdl=wingborne.CD_LIFT, j0=craft.INFLOW_J0, pitch=craft.BLADE_PITCH,
                r=craft.PROP_R, cla_a=craft.CL_ALPHA, cda=craft.BODY_CDA, area_a=craft.WING_AREA,
                cd0=craft.CD0, cdi=craft.CD_INDUCED, share=craft.PROPWASH_SHARE, ix=ix, iy=iy, iz=iz,
                kf=kf, cf=cf, side=w.side, adisc=craft.A_DISC, pb=craft.PROP_BASE,
                pl=craft.PROP_LOAD, ps=craft.PROP_SURF, ifloor=craft.INFLOW_FLOOR,
                wfloor=craft.WAKE_FLOOR_M_S, touch=touch, skim=getattr(craft, 'TOUCH_M', SKIM_M),
                inflow_gain=MPC['inflow_gain'], cle_gain=MPC['cle_gain'],
                slip_reg_sq=MPC['slip_reg_sq'], reserve_lim=MPC['reserve_lim'])


def points(craft):
    """(contacts (N, 5), tail, rest (M, 3)): body points that may bear on the floor with their
    radius and friction - the tail's `tail` corners first, then the wheels, as `aerobat.mjcf`
    lays them - and those that must not: the wingtips and the propeller's rim."""
    import numpy as np
    r, z = craft.PROP_R, craft.PROP_Z
    tail = [tuple(p) + (0.0, craft.TAIL_MU) for p in craft.FORM['tail']]
    wheels = [(x_sc * sx, by, bz, craft.FOOT_M, craft.ROLL_MU) for sx in (-craft.SKID_X, craft.SKID_X)
              for by, bz, x_sc in ((craft.STRUT_Z[0], craft.GEAR_TAIL_Z, MPC['tailwheel_x_share']),
                                   (craft.STRUT_Z[1], craft.GEAR_MAIN_Z, 1.0))]
    rest = [tuple(p) for p in craft.FORM['tips']] + [(r, z, 0.0), (-r, z, 0.0), (0.0, z, r), (0.0, z, -r)]
    return np.array(tail + wheels, float), len(tail), np.array(rest, float)


def backend():
    """cupy on a CUDA card, numpy without one - CI, a bench PC - or under COAXIAL_GPU=0."""
    from machine.eyes.stereo import ENV
    if os.environ.get(ENV, '1') == '0':
        return importlib.import_module('numpy')
    try:
        cupy = importlib.import_module('cupy')
        if cupy.cuda.runtime.getDeviceCount() > 0:
            return cupy
    except Exception:    # no cupy, no card, no driver: the CPU
        pass
    return importlib.import_module('numpy')


class Batch:

    """`craft`'s rollouts over a batch of states on `xp`: mppi_plane.c's numpy twin."""

    def __init__(self, craft, xp):
        self.xp, self.k = xp, constants(craft)
        self.inertia = xp.asarray(craft.INERTIA, dtype=xp.float64)

    def pos(self, x):
        """mppi_plane.c's POS: 1 over 0, 0 at or under it, a ramp below 1 / POS_SLOPE."""
        return self.xp.minimum(1.0, self.xp.maximum(0.0, x * POS_SLOPE))

    def forces(self, v, r, w, u, w_p, wind):
        """(force (K, 3) world, torque (K, 3) body) of states (v, r, w) under controls `u` (K, 4)."""
        xp, k = self.xp, self.k
        elev, ail, rud = u[:, 1], u[:, 2], u[:, 3]
        air = v - wind
        span, nose, belly = r[:, :, 0], r[:, :, 1], r[:, :, 2]
        along, speed = (air * nose).sum(1), xp.sqrt((air * air).sum(1))
        vh = xp.hypot(air[:, 0], air[:, 2])
        j = xp.maximum(0.0, 1.0 - along / (k['j0'] * max(1.0, k['pitch'] * abs(w_p) / math.tau)))
        share = j * (1.0 + k['inflow_gain'] * k['cla_a']
                     * xp.minimum(k['ifloor'], vh / max(w_p * k['r'], k['wfloor'])))
        lift = k['kt'] * w_p * w_p * share
        uy, uz = xp.maximum(0.0, along), (air * belly).sum(1)
        v2 = uy * uy + uz * uz
        on = self.pos(uy) * self.pos(v2 - V2_EPS)
        alpha = xp.arctan2(uz, on * uy + (1.0 - on))
        flat = xp.clip((xp.abs(alpha) - k['stall']) / k['blend'], 0.0, 1.0)
        sa, ca, c_lin = xp.sin(alpha), xp.cos(alpha), k['cla'] * alpha
        c_l = (1.0 - flat) * c_lin + flat * 2.0 * sa * ca
        c_d = (1.0 - flat) * k['cdl'] * c_lin * c_lin + flat * 2.0 * sa * sa
        q = on * 0.5 * k['rho'] * k['area'] * v2
        sp = xp.sqrt(xp.maximum(v2, SP_EPS))[:, None]
        dirn, up = (uy[:, None] * nose + uz[:, None] * belly) / sp, (uz[:, None] * nose - uy[:, None] * belly) / sp
        ux = (air * span).sum(1)
        slip = -k['rho'] * k['side'] * speed * ux
        cl_eff = k['cle_gain'] * k['cla_a'] * k['share'] * xp.hypot(elev, ail)
        cda = k['cda'] + k['area_a'] * (k['cd0'] + k['cdi'] * cl_eff * cl_eff)
        drag = (0.5 * k['rho'] * cda * speed)[:, None] * air
        force = (lift[:, None] * nose + (q * c_l)[:, None] * up - (q * c_d)[:, None] * dirn
                 + slip[:, None] * span - drag)
        force[:, 1] -= k['m'] * k['g']
        qw, qd = k['wq'] * along, k['wq'] * xp.abs(along)
        prop = (k['pb'] + k['pl'] * share + k['ps'] * (elev * elev + ail * ail)) * k['kd'] * w_p * w_p
        q_s = 0.5 * k['rho'] * uy * uy + xp.maximum(0.0, lift) / k['adisc']
        torque = xp.stack((k['kp'] * q_s * elev + k['arm'] * k['stab'] * (qw * uz - qd * k['arm'] * w[:, 0]),
                           k['kr'] * q_s * ail - prop - qd * k['area'] * (0.25 * k['span']) ** 2 * w[:, 1],
                           k['ky'] * q_s * rud - k['arm'] * k['fin'] * (qw * ux + qd * k['arm'] * w[:, 2])), 1)
        return force, torque

    def floor(self, p, v, r, w, contacts):
        """(force (K, 3), torque (K, 3) body) of the floor on `contacts` (`points`) under it: a spring
        and a damper up, friction against the slip."""
        xp, k = self.xp, self.k
        arm = xp.einsum('kij,nj->kni', r, contacts[:, :3])
        pen = xp.maximum(0.0, contacts[:, 3] - p[:, 1, None] - arm[:, :, 1])
        vp = v[:, None, :] + xp.cross(xp.einsum('kij,kj->ki', r, w)[:, None, :], arm)
        n = self.pos(pen) * xp.maximum(0.0, k['kf'] * pen - k['cf'] * vp[:, :, 1])
        slip = vp.copy()
        slip[:, :, 1] = 0.0
        f = -(contacts[:, 4] * n)[:, :, None] * slip / xp.sqrt((slip * slip).sum(2) + k['slip_reg_sq'])[:, :, None]
        f[:, :, 1] += n
        return f.sum(1), xp.einsum('kji,kj->ki', r, xp.cross(arm, f).sum(1))

    def stepped(self, p, v, r, w, u, w_p, dt, *, wind, contacts):
        """The batch `dt` s on, on the floor at `contacts`."""
        xp = self.xp
        force, torque = self.forces(v, r, w, u, w_p, wind)
        ff, ft = self.floor(p, v, r, w, contacts)
        v1 = v + dt * (force + ff) / self.k['m']
        w1 = w + dt * (torque + ft - xp.cross(w, self.inertia * w)) / self.inertia
        th = xp.sqrt((w1 * w1).sum(1)) * dt
        e = w1 * dt / xp.maximum(th, SP_EPS)[:, None]
        kx = xp.zeros(r.shape)
        kx[:, 0, 1], kx[:, 0, 2], kx[:, 1, 2] = -e[:, 2], e[:, 1], -e[:, 0]
        kx[:, 1, 0], kx[:, 2, 0], kx[:, 2, 1] = e[:, 2], -e[:, 1], e[:, 0]
        inc = xp.sin(th)[:, None, None] * kx + (1.0 - xp.cos(th))[:, None, None] * (kx @ kx) + xp.eye(3)[None]
        return p + dt * v1, v1, r @ inc, w1
