"""Gate-crossing waypoints, line projection, and acceleration-sphere kinematics for course.py."""
import math

from machine import libm
from machine.aircraft import aerokin, pull, quad, weather

#: Tuned gate crossings `(turn_deg, tension_scale, across_m, up_m)` for the quad race line:
#: laid by flight on its derived headroom sphere (`quad_pull_share`, 4.63 g) across 0.75x,
#: 1.0x and 1.5x frames, 0 strikes across 49 winds and 20 board runs.
WAYS = ((3.8, 0.988, 0.12, 0.04), (-20.5, 1.163, 0.21, -0.02), (-8.8, 1.036, -0.12, -0.06),
        (1.6, 1.042, 0.10, 0.01), (-10.3, 0.722, -0.01, -0.08), (-6.4, 0.709, -0.15, 0.16),
        (2.9, 1.348, -0.01, -0.17), (2.0, 0.741, -0.28, 0.18), (3.1, 0.767, -0.08, 0.17),
        (-2.9, 0.780, -0.01, -0.02), (-6.3, 0.735, -0.08, 0.04), (-13.6, 0.936, -0.25, -0.04),
        (-4.3, 1.209, -0.16, 0.13), (1.3, 0.818, -0.55, -0.03), (12.3, 1.091, 0.06, 0.03),
        (3.1, 1.041, 0.04, 0.10))
#: The sphere WAYS were laid on, g: past it the crossings fly lines they were never laid for - a
#: quad of more pull struck gate 1 and the house at 5.4 g, missed a gate in eight flights at 4.9 g.
WAYS_G = 4.63
#: The spheres the helicopter's and the ornithopter's crossings hold on, g (`craft_sphere`'s most), by flight
#: (`craft_laps.py`). The helicopter's: 8 g whole in 24 airs of 24, gusty and turbulent, two laps in 20.5 s;
#: 9 g struck gate 14 in two turbulent airs of twelve, 10 g in every one. The ornithopter's, its drives
#: governed to the empty pack's link: 9 g whole in 24 of 24, two laps in 21.3 s where 3.05 g lapped 38.
HELI_WAYS_G, ORNI_WAYS_G = 8.0, 9.0
#: The helicopter's own crossings, rows as WAYS' - its line no other craft's moves:
#: laid by flight on a 2.70 g sphere with its own inflow, drag, attitude swing and prefilter lead.
HELI_WAYS = ((3.8, 0.988, -0.08, 0.00), (-20.5, 1.163, 0.21, 0.01), (-8.8, 1.036, -0.55, -0.03),
             (1.6, 1.042, 0.53, 0.02), (-10.3, 0.722, -0.55, 0.02), (-6.4, 0.709, 0.00, 0.06),
             (2.9, 1.348, 0.02, -0.05), (2.0, 0.741, -0.17, -0.28), (3.1, 0.767, 0.09, 0.10),
             (-2.9, 0.780, 0.01, 0.00), (-6.3, 0.735, -0.01, 0.02), (-13.6, 0.936, -0.18, -0.07),
             (-4.3, 1.209, 0.38, 0.03), (1.3, 0.818, -0.55, 0.04), (12.3, 1.091, 0.19, -0.09),
             (3.1, 1.041, 0.02, 0.18))
#: The ornithopter's own crossings, rows as WAYS' - its line no other craft's moves:
#: laid by flight on its derived headroom sphere (`craft_sphere`, 3.05 g) with its own inflow,
#: wing drag, attitude swing and prefilter lead, 0.01 m rms.
ORNI_WAYS = ((3.8, 0.988, -0.05, -0.05), (-20.5, 1.163, 0.23, 0.02), (-8.8, 1.036, -0.49, -0.04),
             (1.6, 1.042, 0.52, 0.01), (-10.3, 0.722, -0.54, -0.01), (-6.4, 0.709, 0.00, 0.06),
             (2.9, 1.348, 0.02, -0.04), (2.0, 0.741, -0.14, -0.31), (3.1, 0.767, 0.11, 0.12),
             (-2.9, 0.780, 0.02, 0.00), (-6.3, 0.735, -0.01, 0.02), (-13.6, 0.936, -0.15, -0.07),
             (-4.3, 1.209, 0.40, 0.03), (1.3, 0.818, -0.55, 0.01), (12.3, 1.091, 0.19, -0.09),
             (3.1, 1.041, 0.04, 0.20))


def swing_of(kp, kd):
    """How long a pull takes from one side to the other at the fastest, s: half a turn of an
    attitude loop `(kp, kd)`, where its step stands at the far side."""
    return math.pi / math.sqrt(max(0.5 * kp, kp - 0.25 * kd * kd))


def lag_of(kp, kd, smooth_pole=0.0):
    """Extra attitude lead over the quad's tilt loop (`course.trailed`), s: the SO(3)
    prefilter's time constant (`1 / smooth_pole`) plus the difference in PD attitude damping
    over stiffness, less the quad's fixed-pitch rotor spin lag (`0.25 * quad.SPIN_S`)."""
    return ((1.0 / smooth_pole if smooth_pole > 0.0 else 0.0)
            + kd / kp - aerokin.TILT_D / aerokin.TILT_K - 0.25 * quad.SPIN_S)


def correction_reserve(mass, cda, rho, inertia=None, rotor_at=(), tilt_k=0.0):
    """Thrust acceleration reserve, m/s^2, held back from a course's plan for the law's
    corrections: peak weather drag across `weather.AIR`, outer horizontal and vertical tracking
    inside `aerokin.HELD_*`, and for shared-actuator multirotors (`rotor_at`) the differential
    thrust needed to hold attitude torque at the `aerokin.AHEAD` tilt clamp."""
    v_gust = max(m + gs + 2.0 * r for m, _v, _vs, gs, _e, r in weather.AIR.values())
    a_wind = 0.5 * rho * cda / mass * v_gust * v_gust
    a_h = aerokin.SPOT_KP * aerokin.HELD_SPOT_M + aerokin.SPOT_KD * aerokin.HELD_M_S
    pole = 0.5 * aerokin.KD
    a_v = pole * pole * aerokin.HELD_M + aerokin.KD * aerokin.HELD_M_S
    a_att = 0.0
    if rotor_at and inertia is not None and tilt_k > 0.0:
        arm_x = sum(abs(x) for x, _z in rotor_at) / len(rotor_at)
        arm_z = sum(abs(z) for _x, z in rotor_at) / len(rotor_at)
        a_att = (inertia[0] / arm_z + inertia[2] / arm_x) * tilt_k * libm.arccos(aerokin.AHEAD[0]) / mass
    return a_wind + libm.hypot(a_h, a_v) + a_att


def quad_full():
    """The quad's flight-clamp headroom, m/s^2: `aerokin.HEADROOM` of its four's top's thrust a kg."""
    return aerokin.HEADROOM * pull.thrust(pull.TOP / quad.scales()[0]) / quad.MASS_KG


#: The share of the built frame's headroom WAYS_G is: every frame's plan no larger a share.
WAYS_SHARE = WAYS_G * quad.GRAVITY / quad_full()


def quad_pull_share():
    """Share of the quad's flight-clamp headroom (`quad_full`) left for the course's plan after
    its attitude-torque and outer-loop correction reserve (`correction_reserve`), no more than
    the share its line was laid on (`WAYS_SHARE`): the rest kept in reserve."""
    full = quad_full()
    reserve = correction_reserve(quad.MASS_KG, quad.BODY_CDA, quad.RHO,
                                 quad.INERTIA, quad.ROTOR_AT, aerokin.TILT_K)
    return max(0.0, min((full - reserve) / full, WAYS_SHARE))


def craft_sphere(craft, floor_g, have=None, laid_g=math.inf):
    """Course acceleration sphere, m/s^2, for a decoupled-torque craft (`helicopter`,
    `ornithopter`): what its boards and governor have (`have`, defaulting to its bench
    envelope) less its law's wind and outer-loop correction reserve, at least `floor_g` g, at
    the most the sphere its crossings were laid on, `laid_g` g."""
    if have is None:
        w_top = getattr(craft, 'W_TOP', pull.TOP)
        top = craft.K_THRUST * w_top * w_top / craft.MASS_KG
        have = aerokin.HEADROOM * min(craft.PULL_MAX, top)
    cda = craft.wing_cda() if hasattr(craft, 'wing_cda') else craft.BODY_CDA
    reserve = correction_reserve(craft.MASS_KG, cda, craft.RHO)
    return max(floor_g * craft.GRAVITY, min(have - reserve, laid_g * craft.GRAVITY))


def even(fine, ds):
    """(points, m along `fine` each of its own lies, its length): a sample every `ds` m round the closed line through
    `fine`."""
    run = [0.0]
    for p, q in zip(fine, fine[1:] + fine[:1]):
        run.append(run[-1] + math.dist(p, q))
    length, n = run[-1], int(run[-1] / ds)
    at, k = [], 0
    for j in range(n):
        s = j * length / n
        while run[k + 1] < s:
            k += 1
        share = (s - run[k]) / max(1e-9, run[k + 1] - run[k])
        p, q = fine[k], fine[(k + 1) % len(fine)]
        at.append(tuple(a + (b - a) * share for a, b in zip(p, q)))
    return at, run, length


def bent(at, step):
    """(unit tangents, (curvature, its slope's, its bearing's turn), the tangent's turn a vector, 1/m, what that changes by
    a metre, 1/m^2) of each point of the closed line `at`, a point every `step` m."""
    n, way = len(at), []
    for j in range(n):
        d = [b - a for a, b in zip(at[j - 1], at[(j + 1) % n])]
        size = math.sqrt(sum(x * x for x in d))
        way.append(tuple(x / size for x in d))
    bends = [(math.dist(a, b) / (4.0 * step), (b[1] - a[1]) / (4.0 * step),
              ((math.atan2(b[0], b[2]) - math.atan2(a[0], a[2]) + math.pi) % math.tau - math.pi)
              / (4.0 * step)) for j in range(n) for a, b in [(way[j - 2], way[(j + 2) % n])]]
    curve = [tuple((b - a) / (4.0 * step) for a, b in zip(way[j - 2], way[(j + 2) % n]))
             for j in range(n)]
    swings = [math.dist(curve[(j + 2) % n], curve[j - 2]) / (4.0 * step) for j in range(n)]
    return way, bends, curve, swings


def on(row, s):
    """A row of the line - its points, tangents or bends - `s` samples along it, between
    two."""
    n = len(row)
    k, share = int(math.floor(s)) % n, s - math.floor(s)
    return tuple(a + (b - a) * share for a, b in zip(row[k], row[(k + 1) % n]))


def nearest(line_, point, low, high):
    """How many samples along the line - between two, whole laps counted - its point nearest
    the (x, y, z) `point` over the floor is, of those from `low` to `high`: from the nearest
    sample onto the line as it lies between two, twice. By that sample's own tangent, half a
    step either way, a frame off its line in a bend jumped at every sample, and its asked
    speed's change with it: 4.3 m/s^2 rms rough a pass to the next where 3.0, a rotor's
    spool on the boards 8.5 A rms where 7.6."""
    n, step = len(line_['at']), line_['step']
    k = min(range(low, high + 1), key=lambda j: (
        (line_['at'][j % n][0] - point[0]) ** 2 + (line_['at'][j % n][2] - point[2]) ** 2))
    s = float(k)
    for _ in range(2):
        here, way = on(line_['at'], s), on(line_['way'], s)
        past = (point[0] - here[0]) * way[0] + (point[2] - here[2]) * way[2]
        s = max(k - 1.0, min(k + 1.0, s + past / (way[0] * way[0] + way[2] * way[2]) / step))
    return s


def across(square, curve, rise):
    """The pull across its way a bend `curve` asks at v^2 = `square`, m/s^2, the way rising
    `rise` a metre: |v^2 k + g (up - rise way)|."""
    turn = sum(c * c for c in curve)
    return math.sqrt(max(0.0, square * square * turn + 2.0 * square * quad.GRAVITY * curve[1]
                         + quad.GRAVITY ** 2 * (1.0 - rise * rise)))


def fastest(curve, rise, sphere):
    """v^2 at which a bend `curve`'s pull across fills the `sphere`, m/s^2 (`across`): over a
    crest gravity bends it the first g, under it the frame's thrust down the rest; any, where
    the line does not bend."""
    turn = sum(c * c for c in curve)
    lift = quad.GRAVITY * curve[1]
    free = quad.GRAVITY ** 2 * (1.0 - rise * rise) - sphere * sphere
    return ((math.sqrt(max(0.0, lift * lift - turn * free)) - lift) / max(turn, 1e-300),
            math.inf)[int(turn < 1e-12)]


def along(speed, across, sphere, pitch):
    """The pull along its way the `sphere` leaves beside `across`, m/s^2, at `speed`, m/s: the
    air through the discs takes their thrust - none at `pitch`, m/s, along their axis - as much
    as the thrust points along the way, and the pull is most where it points half way there."""
    low, high = 0.0, 1.0
    for _ in range(16):
        share = 0.5 * (low + high)
        fits = int(sphere * (1.0 - speed * share / pitch) * math.sqrt(1.0 - share * share)
                   >= across)
        low, high = (low, share)[fits], (share, high)[fits]
    share = min(low, (1.0, 0.5 * pitch / max(speed, 1e-300))[int(speed > 0.0)])
    return float(across < sphere) * sphere * (1.0 - speed * share / pitch) * share
