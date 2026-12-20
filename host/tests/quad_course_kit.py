"""Derived quad headroom scale-invariance and turbulent gate checks for `test_quad_course`."""
import math

from machine.aircraft import course, course_line, grounds


def check_quad_headroom(report, race):
    """Quad `PULL` matches `course_line.quad_pull_share()` and stays invariant under frame scaling."""
    derived = course_line.quad_pull_share()
    try:
        scaled = [race.sized(s) or course_line.quad_pull_share() for s in (0.75, 1.5)]
    finally:
        race.sized(1.0)
    report.check('quad PULL derived from headroom reserve and scale-invariant',
                 abs(course.PULL - derived) < 1e-12 and 0.40 < course.PULL < 0.55
                 and all(abs(x - derived) < 1e-9 for x in scaled),
                 'PULL=%.4f, scaled=%s' % (course.PULL, [round(x, 4) for x in scaled]))


def check_turbulent_gates(report, lapped, passes, worst):
    """Turbulent wind holds every course gate inside its opening with zero strikes."""
    turb = lapped(air=(22, 'turbulent'))
    tg = passes(turb)
    tc = [len(tg[g]) for g in range(1, len(grounds.GATES))]
    report.check('turbulent wind keeps every gate inside its opening with zero strikes',
                 tc == [course.LAPS] * len(tc) and worst(tg) <= 0.0 and not any(r['hit'] for r in turb),
                 'worst %+.3f m, hits %s' % (worst(tg), next((r['hit'] for r in turb if r['hit']), None)))


def circled(points):
    """The middle (x, z) of the circle nearest `points` (x, z): least squares about their mean."""
    n = len(points)
    mx, mz = sum(x for x, _z in points) / n, sum(z for _x, z in points) / n
    d = [(x - mx, z - mz) for x, z in points]
    uu, uv, vv = (sum(u * u for u, _v in d), sum(u * v for u, v in d), sum(v * v for _u, v in d))
    ru, rv = (0.5 * sum(u * (u * u + v * v) for u, v in d), 0.5 * sum(v * (u * u + v * v) for u, v in d))
    det = uu * vv - uv * uv
    return mx + (ru * vv - rv * uv) / det, mz + (rv * uu - ru * uv) / det


def leant(orbit, radius, gravity):
    """The bank, degrees, an `orbit` row's slide asks round `radius`, m."""
    return math.degrees(math.atan(orbit['slide'] ** 2 / radius / gravity))


def midway(card, name):
    """Seconds into `card` at the middle of its figure `name`, by the figures' own seconds before it."""
    names = [figure[0] for figure in card]
    return sum(figure[2] for figure in card[:names.index(name)]) + 0.5 * card[names.index(name)][2]


def as_asked(turning, bank, speed):
    """Whether the quad's pirouette turned at `turning`, rad/s, and its orbit banked `bank`, degrees, at `speed`, m/s, as
    their rows ask: the turn within -15 % and +25 %, the bank within 10 degrees, the speed within -17 % and +20 %."""
    from machine.aircraft import aerobatics, quad
    turn, slide = math.radians(aerobatics.PIROUETTE['turn']), abs(aerobatics.ORBIT['slide'])
    asked = leant(aerobatics.ORBIT, aerobatics.ORBIT_M, quad.GRAVITY)
    return (0.85 * turn < turning < 1.25 * turn and abs(bank - asked) < 10.0
            and 0.83 * slide < speed < 1.2 * slide)
