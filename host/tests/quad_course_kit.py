"""Derived quad headroom scale-invariance and turbulent gate checks for `test_quad_course`."""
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
