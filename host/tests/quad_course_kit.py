"""Turbulent gate checks and the drawn world for `test_quad_course`; what a flight is measured by."""
from machine.aircraft import course, grounds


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


def midway(card, stages, name):
    """Seconds into `card` at the middle of its line's figure `name`: the seconds of the rows before the line, and of the
    line's own `stages` [(a figure's name, when it ends)]."""
    names = [figure for figure, _end in stages]
    k = names.index(name)
    before = sum(row[2] for row in card[:[row[0] for row in card].index(names[0])])
    return before + 0.5 * ((stages[k - 1][1] if k else 0.0) + stages[k][1])


def test_its_world_is_drawn(report):
    """coaxial.graphics.scenery from behind the grid, the slalom's first gate ahead: the gates
    stood only where one is named, that one in its own ink; an eye flown through the first two
    gates past the trees draws no line across the view; far off nothing; the ground a grid."""
    from coaxial.graphics import engine, quadcopter, scenery, shapes
    from coaxial.model.blocks import numpy as np
    m, reach_m = shapes.view(180.0, 18.0), 4.0
    cam = engine.fine(engine.camera(100, 36, reach_m, distance=quadcopter.SIGHT * reach_m))

    def lit(dots, ink, name):
        """The cells of `ink`'s hue among those with dots."""
        want = np.asarray(scenery.INKS[name], float)
        cells = dots.reshape(36, 4, 100, 2).any(axis=(1, 3))
        size = np.linalg.norm(ink, axis=2)
        like = (ink @ want) / np.maximum(1e-9, size * np.linalg.norm(want))
        return int((cells & (size > 0.0) & (like > 0.9995)).sum())
    (bare, bare_ink), = scenery.props(m, cam, (0.0, 2.0, 5.0))
    (stood, ink), = scenery.props(m, cam, (0.0, 2.0, 5.0), 1)
    report.check('the gates stood only where one is named, the one flown to next in its ink',
                 stood.sum() > bare.sum() + 200 and lit(stood, ink, 'next') >= 20
                 and lit(bare, bare_ink, 'next') == 0 and lit(bare, bare_ink, 'gate') == 0
                 and lit(stood, ink, 'gate') >= 20 and lit(bare, bare_ink, 'tree') >= 20,
                 '%d dots for %d bare; %d cells of the next gate\'s ink, %d of the others\', %d '
                 'of the trees\'' % (stood.sum(), bare.sum(), lit(stood, ink, 'next'),
                                    lit(stood, ink, 'gate'), lit(bare, bare_ink, 'tree')))
    most = 0.0
    for z in np.arange(-4.0, 16.0, 0.5):
        (dots, _ink), = scenery.props(m, cam, (0.18 * float(z), 1.7 + 0.03 * float(z), float(z)), 1)
        most = max(most, float(dots.mean()))
    (far, _ink), = scenery.props(m, cam, (0.0, 2.0, 400.0), 1)
    report.check('an eye flown through the gates\' frames and past the trees draws under a '
                 'tenth of the view; 400 m off, nothing',
                 0.0 < most <= 0.1 and far.sum() == 0,
                 '%.1f %% of the dots at the most, %d far off' % (100.0 * most, far.sum()))
    floor = scenery.ground(m, cam, (0.0, 2.0, 5.0))
    report.check('the ground its grid, dimmer the further off',
                 floor.shape == (cam['height'], cam['width']) and 0.0 < floor.max() <= 1.0
                 and 200 <= (floor > 0.0).sum() and floor[floor > 0.0].min() >= 0.2,
                 '%d dots, %.2f-%.2f bright' % ((floor > 0.0).sum(), floor[floor > 0.0].min(),
                                               floor.max()))
