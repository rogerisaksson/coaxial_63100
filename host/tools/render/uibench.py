#!/usr/bin/env python3
"""Frame-cost benchmark for the stage: what each surface costs to draw.

Two numbers per surface, measured separately because they bound different
things: compose is building the renderable (data formatting, the 3D
raster), print is rich rendering it to a styled 110x40 terminal buffer.
Their sum is the frame floor; the achievable rate is 1/sum.

    python tools/render/uibench.py            # everything
    python tools/render/uibench.py menu       # one surface
"""
import io
import sys
import time

from rich.console import Console

from coaxial.draw import dial, orientation, thermalmap
from coaxial.graphics import wireframe
from machine.rig import links
from terminal import menu
from terminal.ui.stage import THEME

#: What each surface is asked to draw: a pose (x, y, z, w), the dial's hand, deg, a warm machine's parts, deg C.
POSE, HAND_DEG, WARM_C = (0.1, 0.2, 0.05, 0.97), 215.0, 40.0
#: The size each is asked for: the attitude's, the dial's and the stage's columns and rows.
POSE_COLS, POSE_ROWS, DIAL_COLS, DIAL_ROWS, STAGE_COLS, STAGE_ROWS = 58, 18, 64, 23, 62, 22


def timed(fn, seconds=1.0):
    """(mean milliseconds per call over `seconds` of calling it - hot -, the first call's - cold, out of the mean)."""
    began = time.perf_counter()
    fn()
    cold = 1000.0 * (time.perf_counter() - began)
    began = time.perf_counter()
    calls = 0
    while time.perf_counter() - began < seconds:
        fn()
        calls += 1
    return 1000.0 * (time.perf_counter() - began) / calls, cold


def surface_menu():
    view = {}
    return lambda: menu.compose(links.PORT, 1, view)


def surface_attitude():
    q = POSE
    return lambda: orientation.render(q, POSE_COLS, POSE_ROWS, toon=True, colour=True)


def surface_protractor():
    return lambda: dial.render(HAND_DEG, DIAL_COLS, DIAL_ROWS, field=380, colour=True)


def surface_thermalmap():
    hot = dict((n, WARM_C) for n in
               ('driver_u', 'driver_v', 'driver_w', 'phase_u', 'phase_v',
                'phase_w', 'mcu', 'regulators', 'afe'))
    return lambda: thermalmap.render(hot, board_c=30.0, colour=True,
                                     reserve=12, margin=38)


def surface_wireframe():
    q = POSE
    return lambda: wireframe.render(q, STAGE_COLS, STAGE_ROWS)


SURFACES = {
    'menu': surface_menu,
    'wireframe': surface_wireframe,
    'attitude': surface_attitude,
    'protractor': surface_protractor,
    'thermalmap': surface_thermalmap,
}


def main(argv=None):
    from machine.process import placed
    # timed where its loop is (`placed`): a cache group of its own, this thread on one core, not moved among them
    placed.placed(True)
    wanted = [a for a in (argv or sys.argv[1:]) if not a.startswith('-')]
    court = Console(theme=THEME, width=110, height=40, file=io.StringIO(),
                    force_terminal=True, highlight=False)

    print('%-12s %9s %9s %9s %7s %10s' % ('surface', 'compose', 'print',
                                          'frame', 'fps', 'cold'))
    for name, build in SURFACES.items():
        if wanted and name not in wanted:
            continue
        fn = build()
        compose, compose_cold = timed(fn)
        made = fn()
        spend, spend_cold = timed(lambda: court.print(made))
        frame = compose + spend
        print('%-12s %7.1f ms %7.1f ms %7.1f ms %7.0f %7.1f ms'
              % (name, compose, spend, frame, 1000.0 / frame, compose_cold + spend_cold))
    return 0


if __name__ == '__main__':
    sys.exit(main())
