"""Compliant penalty contact stiffness, damping, MuJoCo solref/friction, and Bryson MPC weights.

    kf, cf = contacts.penalty(mass, gravity, sag_m, zeta, dt, points)
    touch_m = contacts.touch(mass, gravity, kf, points)
    t_s = contacts.solref_period(sag_m, gravity, floor_s)
    sag_m = contacts.blade_sag(weight_n, inertia, speed, radius_m)
    mu_t, mu_r = contacts.rolling_arms(foot_r_m, mu, rolling)
    weights = contacts.bryson_mpc(sag_m, spot_m, exc_rad, skim_m)

A soft floor contact of `points` bearing points holds a machine of `mass` kg under `gravity` m/s^2
within a static sag `sag_m`, bounded above by the explicit symplectic step ceiling `4 m / (n dt^2)`,
and damped at ratio `zeta` across the `points` dampers in parallel. Bryson's inverse-square rule
turns physical position, attitude, and clearance tolerances into predictive rollout cost weights.
"""
import math

#: Hertzian rolling-contact torsional friction divisor and rolling-resistance arm divisor.
ROLLING_TORSION_DIV, ROLLING_ARM_DIV = 2.25, 150.0
#: Newton's steps to a cube root from 1: a third off it each while far, so down to 1e-11 of it before the last few close in.
ROOTED = 64


def penalty(mass, gravity, sag_m, zeta, dt=0.0, points=1):
    """`(stiffness N/m, damping N s/m)` per contact point for `mass` under `gravity` sagging `sag_m`,
    damped at system ratio `zeta` across `points` parallel contacts, under `dt`'s step ceiling."""
    ceiling = math.inf if dt <= 0.0 else 4.0 * mass / (points * dt * dt)
    kp = min(mass * gravity / sag_m, ceiling)
    kd = 2.0 * zeta * math.sqrt(mass * kp / points)
    return kp, kd


def touch(mass, gravity, stiffness, points=1.0):
    """Static contact deflection, m, of `mass` under `gravity` shared over `points` contacts of `stiffness`."""
    return mass * gravity / (points * stiffness)


def solref_period(sag_m, gravity, floor_s=0.0):
    """MuJoCo `solref` oscillation period `2 pi sqrt(sag_m / g)`, s, bounded below by `floor_s`."""
    return max(float(floor_s), round(math.tau * math.sqrt(float(sag_m) / float(gravity)), 2))


def blade_borne(depth_m, inertia, speed, radius_m, leant=1.0):
    """What the tips of a rotor's two blades bear `depth_m` into a floor, N, the disc on edge, or `leant` to the floor by an angle of that
    sine: a tip pushed up `d` is pulled back by what its blade is flung out with, `inertia * speed^2 / (2 radius^2)` N a metre - the rotor's, kg m^2
    at rad/s, a blade its half -, over the share of a turn it is down for, sqrt(2 d / (radius leant)) / pi each."""
    k = inertia * speed * speed / (2.0 * radius_m * radius_m)
    return 4.0 / (3.0 * math.pi) * math.sqrt(2.0 / (radius_m * leant)) * k * depth_m * math.sqrt(depth_m)


def blade_sag(weight_n, inertia, speed, radius_m):
    """How deep, m, the tips of a rotor's two blades go into a floor that bears `weight_n` on them, the disc on edge (`blade_borne`)."""
    borne, root = weight_n / blade_borne(1.0, inertia, speed, radius_m), 1.0
    for _ in range(ROOTED):                 # sqrt(d), whose cube is what is borne: Newton's, no power of the platform's
        root -= (root * root * root - borne) / (3.0 * root * root)
    return root * root


def rolling_arms(foot_r_m, mu, rolling=False):
    """`(torsional_m, rolling_m)` Hertzian contact friction arms from sphere/wheel radius `foot_r_m`."""
    r = float(foot_r_m)
    torsion = round((float(mu) * r / ROLLING_TORSION_DIV) if rolling else (r / 3.0), 3)
    return torsion, round(r / ROLLING_ARM_DIV, 4)


def bryson_mpc(sag_m, spot_m, exc_rad, skim_m):
    """SE(3) MPPI cost weights `{x, y, z, speed, belly, nose, spin, reserve, touch, crash, ease,
    thrust, skim}` in `mppi.h`'s order via Bryson's inverse-square tolerance rule."""
    w_xz = round(1.0 / (float(spot_m) * float(spot_m)), 1)
    w_y = round(1.0 / (float(sag_m) * float(sag_m)), 1)
    w_att = float(round(1.0 / (float(exc_rad) * float(exc_rad))))
    sk = float(skim_m)
    w_skim = float(round(4.0 / (sk * sk), -3))
    return {
        'x': w_xz, 'y': w_y, 'z': w_xz, 'speed': 1.0,
        'belly': w_att, 'nose': w_att, 'spin': round(float(sag_m), 2),
        'reserve': round(15.0 * w_xz, 1),
        'touch': 100.0 * w_y, 'crash': 1000.0 * w_y,
        'ease': 2.0, 'thrust': 1.0, 'skim': w_skim,
    }
