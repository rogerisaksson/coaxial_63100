"""Gate-crossing waypoints, line projection, and acceleration-sphere kinematics for course.py."""
import math

from machine.aircraft import quad

#: Tuned gate crossings `(turn_deg, tension_scale, across_m, up_m)` for the quad race line.
WAYS = ((3.8, 0.988, -0.24, 0.16), (-20.5, 1.163, 0.27, 0.00), (-8.8, 1.036, 0.01, -0.21),
        (1.6, 1.042, 0.30, 0.15), (-10.3, 0.722, 0.11, -0.15), (-6.4, 0.709, -0.44, -0.05),
        (2.9, 1.348, 0.18, 0.34), (2.0, 0.741, -0.46, -0.18), (3.1, 0.767, -0.07, -0.10),
        (-2.9, 0.780, -0.08, 0.07), (-6.3, 0.735, -0.12, -0.03), (-13.6, 0.936, 0.14, 0.00),
        (-4.3, 1.209, -0.32, -0.03), (1.3, 0.818, -0.57, 0.16), (12.3, 1.091, 0.14, 0.06),
        (3.1, 1.041, 0.24, 0.06))
#: Where the two-drive crafts cross each gate on WAYS' tangents, (across, up) m off its middle:
#: laid by flight as WAYS, the helicopter on TWIN_SPHERE, its law on all it has, its misses 0.02-
#: 0.03 m rms from the fifth pass; through the middles at 2.5 g it struck in five gusty airs of nine.
TWIN_WAYS = ((0.07, -0.16), (0.29, -0.08), (0.05, -0.12), (0.03, -0.10), (-0.10, -0.18),
             (0.05, -0.07), (-0.01, -0.18), (-0.04, 0.01), (0.00, -0.06), (-0.01, -0.13),
             (-0.03, -0.10), (0.00, -0.12), (0.07, -0.06), (-0.19, -0.06), (0.01, -0.13),
             (0.09, -0.05))


def _on(row, s):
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
        here, way = _on(line_['at'], s), _on(line_['way'], s)
        past = (point[0] - here[0]) * way[0] + (point[2] - here[2]) * way[2]
        s = max(k - 1.0, min(k + 1.0, s + past / (way[0] * way[0] + way[2] * way[2]) / step))
    return s


def _across(square, curve, rise):
    """The pull across its way a bend `curve` asks at v^2 = `square`, m/s^2, the way rising
    `rise` a metre: |v^2 k + g (up - rise way)|."""
    turn = sum(c * c for c in curve)
    return math.sqrt(max(0.0, square * square * turn + 2.0 * square * quad.GRAVITY * curve[1]
                         + quad.GRAVITY ** 2 * (1.0 - rise * rise)))


def _fastest(curve, rise, sphere):
    """v^2 at which a bend `curve`'s pull across fills the `sphere`, m/s^2 (`_across`): over a
    crest gravity bends it the first g, under it the frame's thrust down the rest; any, where
    the line does not bend."""
    turn = sum(c * c for c in curve)
    lift = quad.GRAVITY * curve[1]
    free = quad.GRAVITY ** 2 * (1.0 - rise * rise) - sphere * sphere
    return ((math.sqrt(max(0.0, lift * lift - turn * free)) - lift) / max(turn, 1e-300),
            math.inf)[int(turn < 1e-12)]


def _along(speed, across, sphere, pitch):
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
