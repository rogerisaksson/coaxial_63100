"""The air's marks, a craft's speed's lines and the wind's gusts (`coaxial.graphics.air_marks`)."""
import sys

from tools.dev.focus import chosen
from views_kit import Report


def _view(size=(150, 44), reach=2.0):
    """(m, cam, centre), the reach: a spectator's camera on a point over the field."""
    from coaxial.graphics import engine, shapes
    centre = (4.0, 3.0, -7.0)
    return (shapes.view(30.0, 18.0), engine.fine(engine.camera(size[0], size[1], reach, distance=22.0, zoom=1.0)), centre), reach


def _marked(wind, vel, clock, anew=True, **how):
    """(each plane's dots, the planes' bytes) of the air's marks at `clock`: after a `reset` unless `anew` is off."""
    from coaxial.graphics import air_marks
    view, reach = _view()
    if anew:
        air_marks.reset()
    got = air_marks.marks(wind, vel, clock, view[2], reach, view, **how)
    return ((0, 0, 0, 0), b'') if got is None else (got[1], got[0].tobytes())


def test_the_air_marks_tell_speed_from_wind(report):
    """The craft's own speed's lines and the wind's gusts (`coaxial.graphics.air_marks`): each none at rest, more a step
    at a time, in its own ink; a gust carried by the summed wind, swelling and passing."""
    from coaxial.graphics import air_marks
    lines = [sum(_marked(None, (v, 0.0, 0.0), 0.0)[0][1:]) for v in (0.0, 1.9, 3.0, 6.0, 10.0, 15.0)]
    report.check("the speed's lines: none at rest nor at a creep, more at every step of speed",
                 lines[0] == lines[1] == 0 and 0 < lines[2] < lines[3] < lines[4] < lines[5], str(lines))
    over = [_marked((w, 0.0, 0.0), None, k * 0.4)[0][0] for w in (0.0, 1.4, 2.0, 4.0, 6.0, 9.0) for k in range(8)]
    most = [max(over[i:i + 8]) for i in range(0, len(over), 8)]
    report.check("the wind's gusts: none in still air nor a breath, longer at every step of wind",
                 most[0] == most[1] == 0 and 0 < most[2] < most[3] < most[4] < most[5], str(most))
    report.check('a gust swells and passes: its dots come and go over its period',
                 min(over[32:40]) < max(over[32:40]) // 2, str(over[32:40]))
    blown = _marked((5.0, 0.0, 0.0), None, 600.0)
    report.check('a frame is drawn the same again, and a change of the wind within its step moves no gust',
                 blown == _marked((5.0, 0.0, 0.0), None, 600.0) == _marked((5.6, 0.0, 0.0), None, 600.0)
                 and blown[0][0] > 0, str(blown[0]))
    on = _marked((5.0, 0.0, 0.0), None, 600.1, anew=False)
    report.check('the air carries its gusts: a step of the clock moves them with the wind',
                 on[0][0] > 0 and on != _marked((5.0, 0.0, 0.0), None, 600.1), str(on[0]))
    air_marks.reset()
    view, reach = _view()
    both = air_marks.props((8.0, 0.0, 0.0), (0.0, 0.0, 12.0), 0.8, view[2], reach, *view[:2])
    wind_only = air_marks.props((8.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.8, view[2], reach, *view[:2])
    inks = [ink for _dots, ink in both]
    report.check('speed and wind are drawn apart: the gusts in one ink, the lines in three of another over them',
                 len(wind_only) == 1 and len(both) == 4 and inks[0] == wind_only[0][1] == air_marks.WIND_INK
                 and inks[-1] == air_marks.SPEED_INK and len(set(inks)) == 4, str(inks))
    air_marks.reset()


def test_the_c_lays_the_marks_as_its_twin_does(report):
    """`raster_air.c` against `air_marks_twin`: the same dots in the same planes, frame for frame."""
    import math
    from tools.cores import raster_air
    if raster_air.library() is None:
        report.skip('the C against its twin', 'no C compiler here')
        return
    unlike, frames = [], 0
    for k in range(48):
        wind = (8.0 * math.sin(k), 0.3 * math.cos(2.0 * k), 8.0 * math.cos(1.7 * k))
        vel = (16.0 * math.cos(0.9 * k), 3.0 * math.sin(k), 16.0 * math.sin(1.3 * k))
        for case in ((wind, vel), (wind, None), (None, vel)):
            frames += 1
            if _marked(*case, 0.37 * k) != _marked(*case, 0.37 * k, twin=True):
                unlike.append((k, case))
    report.check('the C and its NumPy twin stamp the same dots in every plane', not unlike,
                 '%d of %d unlike %s' % (len(unlike), frames, unlike[:2]))


def test_a_scrape_throws_sparks(report):
    """Sparks off a place a craft rubs: none without one; the same drawn twice; thrown on the way the part went, over the
    floor; out before the plant forgets the place, and as many places drawn as it keeps."""
    from coaxial.graphics import engine, shapes, sparks
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import touched
    m, cam, centre = shapes.view(30.0, 18.0), engine.fine(engine.camera(60, 24, 1.0, distance=3.0)), (0.0, 0.2, 0.0)
    fresh, gone = ((0.03, 0.0, 0.0, 9.0, 0.0),), ((touched.SPARKS_S, 0.0, 0.0, 9.0, 0.0),)
    drawn = [sparks.props(fresh, m, cam, centre) for _ in range(2)]
    (ends, inks, air), (_e, _i, out) = (sparks.flying(np.array(told + (sparks.OUT,) * (sparks.MOST - 1))) for told in (fresh, gone))
    heads = ends[1::2][air[1::2] > 0.5]
    report.check('no scrape, no spark; a fresh one a few, alike each time, ahead of it and over the floor; none when it is told '
                 'no more',
                 sparks.props((), m, cam, centre) == sparks.props(None, m, cam, centre) == [] and bool(drawn[0])
                 and all((p == q).all() for a, b in zip(*drawn) for p, q in zip(a[:2], b[:2])) and len(heads) == sparks.EACH
                 and float(heads[:, 0].min()) > 0.0 and float(heads[:, 1].min()) >= 0.0 and not out.any()
                 and sparks.MOST == int(touched.SPARKS_S / touched.RUB_S) and set(map(tuple, inks.tolist())) <= set(sparks.INKS),
                 '%d sparks, %d dots' % (len(heads), int(drawn[0][0][0].sum())))


def test_the_world_is_brought_up_and_no_menu(report):
    """The 3D world's inks brought up, the darkest the most, black and white as they are; a menu's picture drawn as lit."""
    from coaxial.graphics import lit
    from coaxial.graphics.lit_cells import exposed
    from coaxial.model.blocks import numpy as np
    was = np.arange(256)
    now = exposed(was)
    share = now[1:] / was[1:]
    depth, rgb = np.zeros((16, 16)), np.zeros((16, 16, 3), np.uint8)
    depth[4:12, 4:12], rgb[4:12, 4:12] = 1.0, 60
    world, menu = (''.join(lit.braille(depth, rgb, np.zeros((16, 16)), 8, 4, world=w)) for w in (True, False))
    tones = [max(int(t) for t in text.replace('m', ';').split(';') if t.isdigit() and int(t) not in (38, 48, 2)) for text in (world, menu)]
    report.check('black and white as lit, between them brighter, the darker the more; the world past the menu',
                 now[0] == 0.0 and now[255] == 255.0 and bool((np.diff(share) <= 1e-12).all()) and bool((share >= 1.0).all())
                 and tones[0] > tones[1], '%.0f of 40, %.0f of 130; %s' % (now[40], now[130], tones))


ROSTER = (test_the_air_marks_tell_speed_from_wind, test_the_c_lays_the_marks_as_its_twin_does, test_a_scrape_throws_sparks,
          test_the_world_is_brought_up_and_no_menu)


def main(argv=None):
    """Every test, or those the command line's words name (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
