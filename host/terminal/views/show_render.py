#!/usr/bin/env python3
"""The engine watched live: the cube - or the board - under your hands.

The same staged engine the attitude view flies, on the exporter's own
cube testbed, drawn on the house stage. Grab it with the left mouse
button to turn it in the room; x/y/z add five degrees about the room's
axes and X/Y/Z take them back, SPACE spins, R resets, M
swaps cube and board, the wheel zooms, Q leaves.
The HUD shows the pose, the mesh budget and what the frame cost.

    python terminal/views/show_render.py
    python terminal/views/show_render.py --model board
"""
import argparse
import math
import sys
import time
from typing import Any


from rich.console import Group

from coaxial.draw.orientation import qmul, matrix, normalise
from coaxial.errors import RigError
from coaxial.graphics import card, gpu, shading, wireframe
from coaxial.graphics.crew import Crew
from terminal.loader import answer
from terminal.ui import bindings, phosphor, screen as _screen
from terminal.ui.laid import Laid
from terminal.ui.console import Keys
from terminal.ui.console_mouse import WHEEL_STEP
from terminal.ui.rate import rate_of
from terminal.ui.screen import paced
from terminal.ui.stage import band_of, curtain, hud, stage, viewport
from terminal.ui.taskbar import bar_of, column, footer, help_panel, rail, room
from tools.render import facecheck

_screen.CHATTER = False

#: Degrees per keypress, and per second under SPACE.
STEP = 5.0
SPIN_DPS = 25.0

#: Degrees per dragged cell. Terminals batch drag reports (a burst
#: landing as one turn read as a 40-degree jump), so the deltas go into
#: a carry that eases out at half per frame: the same total rotation,
#: spread smooth.
DRAG_DEG = 2.0
#: How far the camera and the light's raster reach, of the mesh's own reach.
CAMERA_REACH, LIT_REACH = 0.88, 1.35
#: The zoom's ends.
ZOOM_LEAST, ZOOM_MOST = 0.3, 4.0
#: The light: a key's step, the ends of its dusk, the spot's most.
LIGHT_STEP, DUSK_LEAST, DUSK_MOST, SPOT_MOST = 0.03, -0.30, 0.60, 0.80
#: The axis SPACE spins the mesh about, in the room; how long a frame waits for a key, s.
SPIN_AXIS, FRAME_S = (0.4, 0.3, 1.0), 0.06


def solid_of(model):
    return facecheck.solid_for('cube-' if model == 'cube' else '')


def turn(view, axis, deg):
    """One rotation in the room: about the screen's own axis, whatever
    the pose. Pre-multiplied, so a drag grabs the object instead of
    twisting its body frame."""
    h = math.radians(deg) / 2.0
    s = math.sin(h)
    spin_q = (axis[0] * s, axis[1] * s, axis[2] * s, math.cos(h))
    view['pose'] = normalise(qmul(spin_q, view['pose']))
    phosphor.hold_trail()


def shown_angles(pose):
    """The pose as display degrees, decomposed Rz*Ry*Rx - HUD only."""
    m = matrix(pose)
    return (math.degrees(math.atan2(m[7], m[8])),
            math.degrees(math.asin(max(-1.0, min(1.0, -m[6])))),
            math.degrees(math.atan2(m[3], m[0])))


def engine(view, tris, cost_ms):
    """The column's instrument: the pose, the mesh budget, what the frame cost (`stage.hud`)."""
    shown = shown_angles(view['pose'])
    return hud('ENGINE', (('MODEL', view['model'].upper()),
                          ('X', '%+7.1f' % shown[0]),
                          ('Y', '%+7.1f' % shown[1]),
                          ('Z', '%+7.1f' % shown[2]),
                          ('SPIN', 'ON' if view['spin'] else 'off'),
                          ('ZOOM', '%.2f' % view['zoom']),
                          ('TRIS', '%d' % tris),
                          ('FRAME', '%.1f ms' % cost_ms),
                          ('LIGHT', '%.2f' % -shading.DUSK),
                          ('SPOT', '%.2f' % shading.SPOT)))


_ROBOT_MESH: dict = {}


def _robot_laid(who, figure, np, key):
    """The robot standing at rest as the picture takes it, about its own middle, four of them kept."""
    if len(_ROBOT_MESH) >= 4:
        _ROBOT_MESH.clear()
    pos, nrm = who.pose(figure.stand(), root=figure.rest())
    ctr = 0.5 * (pos.min(axis=0) + pos.max(axis=0))
    pos_c = (pos - ctr).astype(np.float32)
    reach = float(np.linalg.norm(pos_c, axis=1).max())
    got = _ROBOT_MESH[key] = (who, pos_c, nrm.astype(np.float32), who.uv.astype(np.float32),
                              who.materials.astype(np.uint32), who.index.astype(np.uint32), reach)
    return got


def _render_robot(pose, width, height, zoom=1.0, colour=True, lit_r=None):
    """Render the full coaxial Robot 2.0 body in truecolor Braille using `gynoid` + `mecha_coax`."""
    from coaxial.graphics import engine, gpu_motion, gynoid, likeness, lit
    from coaxial.graphics.lit_cells import brought_up
    from coaxial.model.blocks import numpy as np
    from machine.body import figure
    who = gynoid.body(dressed=False, see=None, like=likeness.FOUND, plates=True, own_head=True, built=True)
    key = id(who)
    got = _ROBOT_MESH.get(key)
    if got is None or got[0] is not who:
        got = _robot_laid(who, figure, np, key)
    _who, pos_c, nrm, uv, mat, idx, reach = got
    m = matrix(pose)
    fine = engine.fine(engine.camera(width, height, reach * CAMERA_REACH, distance=2.6, zoom=zoom))
    c0 = np.zeros(3, dtype=np.float32)
    mb = []
    if lit_r is not None:
        depth, rgba = lit_r.raster(pos_c, nrm, uv, mat, idx, m, fine, centre=c0, reach=reach * LIT_REACH, clock=time.monotonic())
        mb = gpu_motion.mesh_blur_props(lit_r, width, height, depth)
    else:
        depth, rgba = lit.splat((pos_c, nrm, mat, uv), m, fine, c0)
    return '\n'.join(lit.braille(depth, rgba, np.zeros_like(depth), width, height, colour, props=brought_up(mb))), int(len(idx))


def _solid_drawn(view, q, wide, tall):
    """The cube or the board drawn, and how many triangles it has."""
    cube = view['model'] == 'cube'
    override = solid_of('cube') if cube else None
    if cube and override is None:
        raise RigError('no cube to draw')
    solid = override if override is not None else wireframe.model()[1]
    tris = len(solid[1]) // 3
    art = wireframe.render(q, wide, tall, zoom=view['zoom'], colour=True,
                           horizon=False, tip=0.0,
                           solid=override, crew=view.get('crew'))
    return tris, art


def compose(view, size, rate=''):
    t_now = time.monotonic()
    keys, help = bar_of(PAD, t_now)
    panel, rows = help_panel(*help, width=size.width) if help else (None, 0)
    bar = footer(keys, now=t_now)
    ftr_h = bar.row_count + rows
    wide = max(24, room(size.width))
    tall = max(10, size.height - 3 - ftr_h)
    q = view['pose']
    began = time.perf_counter()
    if view['model'] == 'head':
        from tools.render import face_terminal
        art, tris = face_terminal.render_terminal_head(q, wide, tall, zoom=view['zoom'], colour=True, lit_r=view.get('lit'))
    elif view['model'] == 'robot':
        art, tris = _render_robot(q, wide, tall, zoom=view['zoom'], colour=True, lit_r=view.get('lit'))
    else:
        tris, art = _solid_drawn(view, q, wide, tall)
    cost = 1000.0 * (time.perf_counter() - began)

    body = Laid()
    body.split_row(Laid(viewport('RENDER', art, rate, 'RENDER', now=t_now), name='view'),
                   Laid(engine(view, tris, cost) if bindings.UX['column'] else rail(), name='hud',
                          size=column()))

    whole = Laid()
    whole.split_column(
        Laid(band_of('RENDER', 'ENGINE TESTBED', now=t_now), size=1),
        Laid(body, name='body'),
        Laid(Group(panel, bar) if panel is not None else bar, size=ftr_h))
    return whole


AXES3 = ((1, 0, 0), (0, 1, 0), (0, 0, 1))


def _zoomed(view, key, _now):
    """+ -: nearer, farther, a wheel's step."""
    view['zoom'] = max(ZOOM_LEAST, min(ZOOM_MOST, view['zoom'] * (1.0 + (WHEEL_STEP if key in '+=' else -WHEEL_STEP))))
    phosphor.hold_trail()


def _lit(_view, key, _now):
    """UP DOWN: the light's dusk lower, higher."""
    shading.DUSK = min(DUSK_MOST, max(DUSK_LEAST, shading.DUSK + (-LIGHT_STEP if key == 'up' else LIGHT_STEP)))


def _spot(_view, key, _now):
    """LEFT RIGHT: the spot less, more."""
    shading.SPOT = min(SPOT_MOST, max(0.0, shading.SPOT + (LIGHT_STEP if key == 'right' else -LIGHT_STEP)))


def _turned(view, key, _now):
    """x y z: STEP deg about the axis, X Y Z back."""
    turn(view, AXES3['xyz'.index(key.lower())], STEP if key.islower() else -STEP)


#: The page's keys, rows of the terminal's one table (`terminal.ui.bindings`); F lends the mouse
#: to the view, the console's own (`console.SELECT_KEYS`).
PAD = bindings.page((
    ('VIEW', 'F', "the mouse the view's, or the terminal's", (('F', 'MOUSE'),), {}),
    ('VIEW', 'WHEEL / + -', 'nearer, farther', (('+ -', 'ZOOM'),), dict.fromkeys('+=-_', _zoomed)),
    ('LIGHT', 'UP DOWN', "the light's dusk lower, higher", (('UP DN', 'LIGHT'),), dict.fromkeys(('up', 'down'), _lit)),
    ('LIGHT', 'LEFT RIGHT', 'the spot less, more', (('LT RT', 'SPOT'),), dict.fromkeys(('left', 'right'), _spot)),
    ('POSE', 'x/X y/Y z/Z', '%.0f deg about an axis, each way' % STEP, (('x/X y/Y z/Z', 'DEG'),), dict.fromkeys('xyzXYZ', _turned)),
    ('POSE', 'SPACE', 'the idle tumble, or still', (('SPACE', 'SPIN'),), {' ': bindings.did(lambda v: v.update(spin=not v['spin']))}),
    ('POSE', 'R', 'the pose square again', (('R', 'RESET'),),
     bindings.cased('r', bindings.did(lambda v: v.update(pose=(0.0, 0.0, 0.0, 1.0))))),
    ('POSE', 'M', 'the cube, the board, the head, or the robot', (('M', 'MODEL'),),
     bindings.cased('m', bindings.did(lambda v: v.update(
         model=('cube', 'board', 'head', 'robot')[(('cube', 'board', 'head', 'robot').index(v['model']) + 1) % 4])))),
))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--model', choices=('cube', 'board', 'head', 'robot'),
                        default='cube')
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--pitch', type=float, default=0.0)
    parser.add_argument('--zoom', type=float, default=1.0)
    parser.add_argument('--frames', type=int, default=0,
                        help='draw this many and exit 0 - the smoke test')
    parser.add_argument('--simulated', action='store_true',
                        help='accepted for the view suite; nothing here '
                             'opens a session either way')
    parser.add_argument('--workers', type=int, default=0,
                        help='raster the board as row bands in this many '
                             'processes (0: the GPU where a card answers, else '
                             'this one). Measured at 220x60: 14.8 ms to 5.8 '
                             'with eight')
    args = parser.parse_args(argv)

    page = stage()
    # Spin is off at start; SPACE starts the idle tumble.
    view: dict[str, Any] = {'model': args.model, 'pose': (0.0, 0.0, 0.0, 1.0),
            'spin': False, 'zoom': float(args.zoom),
            'carry': (0.0, 0.0)}
    if args.yaw:
        turn(view, (0, 1, 0), float(args.yaw))
    if args.pitch:
        turn(view, (1, 0, 0), float(args.pitch))
    was_dusk, was_spot = shading.DUSK, shading.SPOT
    try:
        found = card.adapter()
        if found is not None:
            view['lit'] = gpu.LitRaster(found=found)
        if args.workers > 0:
            view['crew'] = Crew(wireframe.lods(), art=shading.face_art(),
                                workers=args.workers)
        elif found is not None:
            view['crew'] = gpu.GpuCrew(wireframe.lods(), art=shading.face_art(), found=found)
        frame, last = 0, time.monotonic()
        return loop(args, page, view, frame, last)
    finally:
        shading.DUSK, shading.SPOT = was_dusk, was_spot
        if view.get('crew'):
            view['crew'].close()
        if view.get('lit'):
            view['lit'].close()


def loop(args, page, view, frame, last):
    with curtain(page) as live, Keys(page.is_terminal, mouse=True, quits=frozenset(), menus=frozenset()) as keys:
        while True:
            now = time.monotonic()
            if view['spin']:
                step = SPIN_DPS * (now - last)
                turn(view, SPIN_AXIS, step)
            last = now

            frame += 1
            live.update(compose(view, page.size, rate_of(page).label()),
                        refresh=True)
            rate_of(page).tick(now)
            if args.frames and frame >= args.frames:
                return 0

            leave, moved, typed = paced(keys, FRAME_S)
            leave = leave or bindings.act_on(PAD, typed, view)[0]
            if leave:
                return answer(leave)
            if moved:
                view['zoom'] = max(ZOOM_LEAST, min(ZOOM_MOST,
                                            view['zoom'] * (1.0 + moved)))
                phosphor.hold_trail()
            view['reports'] = keys.reports
            dx, dy = keys.dragged()
            if dx or dy:
                view['spin'] = False
            carry(view, dx, dy)


def carry(view, dx, dy):
    """A drag into the pose, eased: half the carry each frame, and rows are
    half-height cells, so the vertical gesture doubles."""
    cx, cy = view['carry']
    cx, cy = cx + dx, cy + dy
    if abs(cx) > 0.01 or abs(cy) > 0.01:
        ax, ay = cx * 0.5, cy * 0.5
        turn(view, (0, 1, 0), ax * DRAG_DEG)
        turn(view, (1, 0, 0), ay * DRAG_DEG * 2.0)
        cx, cy = cx - ax, cy - ay
    view['carry'] = (cx, cy)


if __name__ == '__main__':
    sys.exit(main())
