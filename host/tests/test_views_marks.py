"""Screens carbon and a hard shell are drawn through; a body beside the figure, its guards' surface."""
import os
import sys
import tempfile

from test_views_likeness import _figure, _tube
from tools.dev.focus import chosen
from views_kit import Report


def _drawn(lines, ink):
    """The dots of each braille cell of `lines` (`gynoid.render`'s) drawn in `ink` as the fold steps it."""
    from coaxial.graphics import lit
    from machine.rig import ansi
    stepped = tuple(c // lit.INK_STEP * lit.INK_STEP for c in ink)
    return [bin(ord(ch) - 0x2800).count('1') for row in ansi.parse('\n'.join(lines)) for ch, fg, _bg in row
            if fg == stepped and 0x2800 < ord(ch) < 0x2900]


def test_carbon_and_hard_shells_drawn_through_their_screens(report):
    """A carbon fibre's paint (`lit.TWILL`): glossy, its dots through a twill's screen, either hand by the side a
    surface faces. A hard shell (`lit.HARD`), a plate's, every dot. A mark over them alone in its cells
    (`lit.ALONE`)."""
    import numpy as np
    from coaxial.graphics import lit, livery, panels, raster
    half = np.array([lit.KEY]) + (0.0, 0.0, float(np.linalg.norm(lit.KEY)))
    plain, carbon, other, hard = (lit._light(at, np.array([ink]), np.zeros((1, 2)))[0].astype(int) for at, ink in (
        (half, lit.paint((60, 60, 60))), (half, lit.paint((60, 60, 60), twill=True)),
        (half * (-1.0, 1.0, 1.0), lit.paint((60, 60, 60), twill=True)), (half, lit.paint((60, 60, 60), hard=True))))
    tube, turned = (lit._light(at, np.array([livery.TUBE]), np.zeros((1, 2)))[0].astype(int) for at in (half, half * (-1.0, 1.0, 1.0)))
    report.check("carbon fibre gleams under its clear coat and tells its twill's hand by the side it faces, a paint the "
                 "blue noise, a hard shell none; the shell under clothes is carbon; the livery's tube carbon as a "
                 "hard shell - its hand a quarter over -, its rims, its foam and its drives hard shells' paints",
                 carbon[1] > plain[1] + 40 and (plain[3], carbon[3], other[3], hard[3]) == (255, 128, 0, 224)
                 and bool(panels.SHELL & lit.TWILL) and bool(livery.TUBE & lit.HARD) and bool(livery.TUBE & lit.TWILL)
                 and all(bool(ink & lit.HARD) and not ink & lit.TWILL for ink in (
                     livery.FRAME, livery.PAD, livery.FOAM, livery.STEEL, livery.BOLT, livery.SERVO, livery.GEAR))
                 and not livery.VOID & lit.HARD and (tube[3], turned[3]) == (192, 64),
                 '%s a paint, %s carbon, %s faced the other way, %s a tube' % (plain.tolist(), carbon.tolist(), other.tolist(), tube.tolist()))
    high, wide = 6, 8
    depth = np.ones((high * raster.DOTS_Y, wide * raster.DOTS_X))
    y, x = np.mgrid[:depth.shape[0], :depth.shape[1]]

    def folded(shade, hand, props=()):
        """The dots `lit.braille` draws of a raster covered whole in `shade`, its dots' screen `hand`."""
        rgb = np.full(depth.shape + (4,), shade, np.uint8)
        rgb[..., 3] = hand
        lines = lit.braille(depth, rgb, np.zeros(depth.shape), wide, high, colour=False, props=props)
        bits, out = np.array([[max(ord(ch) - 0x2800, 0) for ch in line] for line in lines]), np.zeros(depth.shape, bool)
        for lane in range(raster.DOTS_X):
            for row in range(raster.DOTS_Y):
                out[row::raster.DOTS_Y, lane::raster.DOTS_X] = (bits & raster.BRAILLE_BITS[lane][row]) > 0
        return out
    inner = (slice(1, -1), slice(1, -1))                # a raster's rim is its silhouette, always drawn
    right, left, bright, noise = folded(40, 0), folded(40, 128), folded(255, 0), folded(40, 255)
    report.check("a twill's dots: two of four along a row and a dot aside a row down, either hand; a highlight fills "
                 'its rib; a paint keeps the blue noise',
                 bool((right == ((x + y) % lit.RIB < 2))[inner].all()) and bool((left == ((x - y) % lit.RIB < 2))[inner].all())
                 and bool(bright.all()) and not bool((noise == right)[inner].all()),
                 '%d and %d of %d dots, %d in the noise' % (right[inner].sum(), left[inner].sum(), right[inner].size, noise[inner].sum()))
    report.check('a hard shell is drawn every dot, dark as it may be', bool(folded(40, 224).all()),
                 '%d of %d dots' % (folded(40, 224).sum(), depth.size))
    solid, mirror = folded(40, 64), folded(40, 192)
    report.check("a carbon plate's dots: every dot but its rib's - one of four along a row, a dot aside a row down, "
                 'either hand -, and a highlight fills that',
                 bool((solid == ((x + y) % lit.RIB < lit.RIB - 1))[inner].all())
                 and bool((mirror == ((x - y) % lit.RIB < lit.RIB - 1))[inner].all()) and bool(folded(255, 64).all()),
                 '%d and %d of %d dots' % (solid[inner].sum(), mirror[inner].sum(), solid[inner].size))
    plain3 = lit.braille(depth, np.full(depth.shape + (3,), 40, np.uint8), np.zeros(depth.shape), wide, high, colour=False)
    plain4 = lit.braille(depth, np.full(depth.shape + (4,), (40, 40, 40, 255), np.uint8), np.zeros(depth.shape), wide, high, colour=False)
    report.check('a colour of three a dot, no screen told, is drawn as one of four in the blue noise', plain3 == plain4)
    mark = np.zeros(depth.shape, bool)
    mark[9, 5] = True
    alone, over = (int(folded(255, 255, [(mark, (0, 255, 0), how)])[8:12, 4:6].sum()) for how in (lit.ALONE, True))
    report.check('a mark is alone in its cell: of a lit cell its one dot drawn; a prop over all leaves the cell lit',
                 (alone, over) == (1, 8), '%d dot alone, %d over' % (alone, over))
    share = np.zeros(depth.shape)
    share[4:8, 2:4] = 0.5                              # the cell at row 1, column 1, all its dots half
    rgb = np.full(depth.shape + (4,), 96, np.uint8)
    rgb[..., 3] = 224
    plain, tinted = (lit.braille(depth, rgb, np.zeros(depth.shape), wide, high, props=props) for props in ([], [(share, (232, 232, 232), lit.TINT)]))
    inks = [[fg for _ch, fg, _bg in row] for row in lit.ansi.parse('\n'.join(tinted))]
    base = [[fg for _ch, fg, _bg in row] for row in lit.ansi.parse('\n'.join(plain))]
    dots = [[ch for ch, _fg, _bg in row] for row in lit.ansi.parse('\n'.join(tinted))] == [[ch for ch, _fg, _bg in row] for row in lit.ansi.parse('\n'.join(plain))]
    report.check("a TINT prop lights no dot and draws its cells toward its ink by its mean over them: half of each dot, "
                 "half the way; a cell it covers not, as it was",
                 dots and abs(inks[1][1][0] - (base[1][1][0] + 0.5 * (232 - base[1][1][0]))) <= lit.INK_STEP
                 and inks[1][1][0] > base[1][1][0] and inks[3][5] == base[3][5],
                 '%s tinted, %s plain' % (inks[1][1], base[1][1]))


def _mannequin(path, crown=1.75):
    """A body stood arms down, laid as its maker lays it - its height along z, its face toward -y, a hundredth its
    size -, then stood, thinned and written to `path` (`tools.sim.sewn`): legs to 0.9 m, hips, a waist, a chest with
    a bust, sloping shoulders, a neck and a head; an arm a side hung from 1.4 m out past its hips, clear of its trunk
    under 1.3."""
    import numpy as np
    from coaxial.graphics.shapes import ellipsoid
    from tools.sim import sewn
    made = [_tube((x, 0.0, 0.0), 0.0, 0.9, ((0.04, 0.05), (0.075, 0.085))) for x in (0.085, -0.085)]
    made += [ellipsoid((x, 0.03, 0.07), (0.04, 0.03, 0.11), 0)[:2] for x in (0.085, -0.085)]
    made += [_tube(0.0, 0.84, 1.1, ((0.16, 0.1), (0.1, 0.075))), _tube(0.0, 1.1, 1.4, ((0.1, 0.075), (0.17, 0.085))),
             _tube(0.0, 1.4, 1.46, ((0.17, 0.085), (0.05, 0.05))), _tube(0.0, 1.46, 1.56, (0.045, 0.045)),
             ellipsoid((0.0, 1.65, 0.01), (0.075, 0.1, 0.09), 0)[:2]]
    made += [ellipsoid((x, 1.27, 0.06), (0.06, 0.06, 0.06), 0)[:2] for x in (0.065, -0.065)]
    for side in (1.0, -1.0):
        c, t = _tube(0.0, 0.76, 1.4, ((0.03, 0.03), (0.042, 0.042)))
        made.append((c + np.outer(side * (0.195 + 0.13 * (1.4 - c[:, 1])), (1.0, 0.0, 0.0)), t))
    base = np.cumsum([0] + [len(c) for c, _t in made[:-1]])
    corners, triangles = np.vstack([c for c, _t in made]), np.vstack([t + k for (_c, t), k in zip(made, base)])
    laid = corners @ np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]) * 0.01
    sewn.wrote(path, [sewn.thinned(sewn.stood(laid, crown), triangles, np.zeros(len(triangles), int), 0.012)])


def test_a_body_beside_the_figure_is_the_guards_surface(report):
    """A mannequin's body beside the figure the robot wears (`form`): its joints found on it as it stands arms down;
    laid on the robot's skeleton it is the surface the robot's guards lie on, and its hands the robot's - nothing
    else of it is drawn, no shell; dressed, its guards are under its clothes."""
    import numpy as np
    from coaxial.graphics import form, gynoid, livery, plated, wavefront
    from machine.body import figure
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'models', 'figure', 'figure.obj')
        os.makedirs(os.path.dirname(path))
        _figure(path)
        _mannequin(os.path.join(folder, 'models', 'mannequin', 'formed', 'body.obj'))
        found = form.beside(path) or ''
        v, groups, _at = wavefront.read(found)
        j = form.joints(v, np.vstack([t for _names, t in groups]))
        parts = {name: mesh for name, _parent, *_rest, mesh in form.worn(path)}
        body, worn = gynoid.body(dressed=False, like=path), gynoid.body(like=path)
    shoulder = j['arm'][0]
    report.check('the body beside the figure is found, stood upright, and its joints on it: its legs meet at its '
                 'crotch, an arm and its trunk at its armpit, its shoulder over that on its arm, its bust under it',
                 os.path.basename(found) == 'body.obj' and abs(float(v[:, 1].max()) - 1.75) < 0.01 and abs(j['crotch'] - 0.86) < 0.05
                 and 1.26 < j['armpit'] < 1.4 and j['armpit'] < shoulder[1] < 1.48 and 0.14 < shoulder[0] < 0.24
                 and 1.18 < j['bust'] < 1.34 and int(j['arms'].sum()) > 100,
                 'crotch %.3f, armpit %.3f, shoulder (%.3f, %.3f), bust %.3f' % (
                     j['crotch'], j['armpit'], shoulder[0], shoulder[1], j['bust']))
    sides = ('left_', 'right_')
    drawn = {p[0] for p in body.parts if len(p[5][1])}
    names = [p[0] for p in body.parts]
    hand = body.parts[names.index('form_left_hand')][5][3]
    report.check("of the body its hands alone are drawn, carbon, in the mechanism's hands' place; the robot's own "
                 "shoes, the figure's head and hair, a drive at each joint - no shell of a trunk or a limb",
                 {n for n in drawn if n.startswith(('form_', 'like_', 'shell_'))} - {'like_fall'} == {
                     'form_left_hand', 'form_right_hand', 'like_head', 'like_hair'} | {
                         'shell_' + s + n for s in sides for n in ('foot', 'toes')}
                 and not drawn & set(plated.HANDS) and {'drive_left_elbow', 'drive_right_knee', 'drive_waist'} <= drawn
                 and bool((hand == livery.TUBE).all()), sorted(n for n in drawn if n.startswith(('form_', 'like_'))))
    guard, ink = body.parts[names.index('guard_left_thigh')][5][0], body.parts[names.index('guard_left_thigh')][5][3]
    thigh = parts['form_left_thigh'][0]
    face = guard[ink == livery.VOID]                     # its honeycomb's bars, the face outermost
    level = np.abs(thigh[:, 1] - float(face[:, 1].mean())) < 0.03
    girth, stands = float(np.hypot(thigh[level, 0], thigh[level, 2]).max()), float(np.hypot(face[:, 0], face[:, 2]).max())
    report.check("its guards lie on the body's surface: a thigh's pad stands where the body's thigh is, no further "
                 'in than its girth there and no more than a guard\'s clearance out',
                 girth - 0.01 < stands < girth + 0.04, 'a pad %.3f m off its axis, the thigh %.3f' % (stands, girth))
    far = dict(figure.stand(), spine=40.0, left_knee=90.0, left_elbow=100.0, right_shoulder=-60.0)
    report.check('bent at its joints it is whole', bool(np.isfinite(body.pose(far)[0]).all()))
    dressed = {p[0] for p in worn.parts if len(p[5][1])}
    report.check('dressed, what its clothes gird is not drawn - a thigh\'s guard, its trunk\'s -; a forearm\'s past '
                 'its sleeve and its hands are',
                 not dressed & {'guard_left_thigh', 'guard_right_thigh', 'guard_torso'}
                 and {'guard_left_forearm', 'form_left_hand', 'form_right_hand'} <= dressed,
                 sorted(n for n in dressed if n.startswith(('form_', 'guard_'))))


def test_global_3d_per_vertex_motion_blur(report):
    """Global 3D per-vertex GPU motion blur works across aircraft torque rolls and articulated robot limbs,
    staying strictly silent when stationary or moving slowly and never overwriting live mesh cells."""
    import math
    from coaxial.graphics import aerobat as aero_gfx, card, engine, gpu, gpu_motion, gynoid, shapes
    from machine.body import figure

    gpu_motion.reset_motion()
    m0 = shapes.view(30.0, 12.0)
    fine = engine.fine(engine.camera(72, 24, 2.0, distance=7.5, zoom=1.0))
    p0 = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1))}
    gpu_motion.step_motion(p0, fine, m0, (0.0, 2.0, 0.0), 30.0, 1.0, gate=1)
    gpu_motion.step_motion(p0, fine, m0, (0.04, 2.0, 0.0), 30.0, 1.033, gate=1)
    _, (_, _, ws_slow) = gpu_motion.step_motion(p0, fine, m0, (0.08, 2.0, 0.0), 30.0, 1.066, gate=1)
    _, (_, _, ws_snap) = gpu_motion.step_motion(p0, fine, shapes.view(34.5, 12.0), (0.36, 2.0, 0.0), 34.5, 1.099, gate=1)
    report.check('world motion blur stays silent on slow drift and activates on fast viewport acceleration',
                 ws_slow == 0.0 and ws_snap > 0.35, f'ws_slow={ws_slow:.2f} ws_snap={ws_snap:.2f}')

    found = card.adapter()
    if found is None:
        return
    r2 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 2
    nose_up = shapes.turn_about('x', 90.0)
    with gpu.LitRaster(found=found) as lr:
        wb = gpu_motion.world_blur_for(lr)
        assert wb is not None
        counts = []
        for rate_dps in (0.0, 8.0, 260.0):
            gpu_motion.reset_motion()
            for k in range(3):
                t = 2.0 + k * 0.033
                turn = nose_up @ shapes.turn_about('y', rate_dps * (k * 0.033))
                pose = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'turn': turn,
                        'controls': (0.5, 0.0, 0.0, 0.0)}
                pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
                depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, (0.0, 2.0, 0.0), 2.5, clock=t)
            out = wb.render_mesh(72, 24, lr, gpu_motion.mask_vacated(depth))
            dots = sum(int(d[0].sum()) for d in out)
            overlap = sum(int((d[0] & (depth > 0.0)).sum()) for d in out)
            counts.append((dots, overlap))
        report.check('torque-roll pure rotation blurs wingtips in vacated cells with zero slow/static blur',
                     counts[0] == (0, 0) and counts[1] == (0, 0) and counts[2][0] > 0 and counts[2][1] == 0,
                     str(counts))

        g_counts = []
        for amp_deg in (0.0, 95.0):
            gpu_motion.reset_motion()
            who = gynoid.body(dressed=True, see=None, like=None, plates=False, own_head=False, built=False)
            gm, gfine, gcen = gynoid._looked(72, 24, 50.0, 8.0, 1.0, (0.0, 0.0))
            for k in range(4):
                tk = k * 0.033
                ang = dict(figure.stand(), right_shoulder=amp_deg * math.sin(2.0 * math.pi * 2.4 * tk))
                pos, nrm = who.pose(ang)
                depth, _ = lr.raster(pos, nrm, who.uv, who.materials, who.index, gm, gfine, gcen,
                                     gynoid.REACH * 1.4, clock=5.0 + tk)
            out = wb.render_mesh(72, 24, lr, gpu_motion.mask_vacated(depth))
            g_counts.append((sum(int(d[0].sum()) for d in out),
                             sum(int((d[0] & (depth > 0.0)).sum()) for d in out)))
        report.check('global 3D mesh blur tracks fast humanoid limb swings while staying silent when standing',
                     g_counts[0] == (0, 0) and g_counts[1][0] > 0 and g_counts[1][1] == 0, str(g_counts))

        # Orbiting, zooming, and panning with the mouse around a standing humanoid must emit zero blur.
        gpu_motion.reset_motion()
        who = gynoid.body(dressed=True, see=None, like=None, plates=False, own_head=False, built=False)
        pos, nrm = who.pose(figure.stand())
        for k in range(4):
            om, ofine, ocen = gynoid._looked(72, 24, 50.0 + k * 14.0, 8.0 + k * 4.0, 1.0 + k * 0.14, (k * 0.08, 0.0))
            depth, _ = lr.raster(pos, nrm, who.uv, who.materials, who.index, om, ofine, ocen,
                                 gynoid.REACH * 1.4, clock=6.0 + k * 0.033)
        orbit_dots = sum(int(d[0].sum()) for d in gpu_motion.mesh_blur_props(lr, 72, 24, depth))
        report.check('mouse orbit, scroll zoom, and pan around standing humanoid produce zero motion blur',
                     orbit_dots == 0, f'orbit_dots={orbit_dots}')


def test_ux_motion_blur_hard_accel_safety(report):
    """Hard accelerations, near-plane history, zero normals, and peak world shutter stay bounded without glitches."""
    from coaxial.graphics import aerobat as aero_gfx, card, engine, gpu, gpu_motion, gpu_motion_state, shapes
    from coaxial.model.blocks import numpy as np
    from machine.aircraft import grounds

    found = card.adapter()
    if found is None:
        return
    w, h = 96, 32
    m0 = shapes.view(0.0, 10.0)
    fine = engine.fine(engine.camera(w, h, 2.2, distance=10.0, zoom=1.0))
    r2 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 2
    with gpu.LitRaster(found=found) as lr:
        wb = gpu_motion.world_blur_for(lr)
        assert wb is not None
        gpu_motion.reset_motion()
        for k, at in enumerate(((0.0, 2.0, 0.0), (0.0, 2.0, 0.0), (0.14, 2.0, 0.45))):
            pose = {'at': at, 'vel': (4.2, 0.0, 13.5), 'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                    'controls': (1.0, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
            depth, _ = lr.raster(pos, nrm, uv, mat, idx, m0, fine, (0.0, 2.0, 0.0), 3.0, clock=1.0 + k * 0.033)
        out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth))
        cy, cx = np.nonzero(np.asarray(depth) > 0.0)
        bx = np.nonzero(np.asarray(out[0][0]))[1] if out else np.array([], int)
        by = np.nonzero(np.asarray(out[0][0]))[0] if out else np.array([], int)
        pad = int(gpu_motion_state.MESH_MAX_DISP_PX) + 2
        bounded = (len(bx) == 0 or (int(bx.min()) >= int(cx.min()) - pad and int(bx.max()) <= int(cx.max()) + 2
                                    and int(by.min()) >= int(cy.min()) - pad and int(by.max()) <= int(cy.max()) + pad))
        report.check('hard Z+X acceleration trails strictly behind craft without parabolic forward glitches',
                     bounded, f'cx=[{int(cx.min())},{int(cx.max())}] bx={[int(bx.min()), int(bx.max())] if len(bx) else []}')

        gpu_motion.reset_motion()
        fine_near = engine.fine(engine.camera(w, h, 1.0, distance=1.2, zoom=1.0))
        for k, z in enumerate((0.5, 1.35, 0.2)):
            pose = {'at': (0.0, 2.0, z), 'vel': (0.0, 0.0, -30.0),
                    'turn': ((1, 0, 0), (0, 1, 0), (0, 0, 1)), 'controls': (1.0, 0.0, 0.0, 0.0)}
            pos, nrm, uv, mat, idx = aero_gfx._posed(pose, r2, False)
            depth, _ = lr.raster(pos, np.zeros_like(nrm), uv, mat, idx, m0, fine_near,
                                 (0.0, 2.0, 0.0), 3.0, clock=3.0 + k * 0.033)
        near_out = wb.render_mesh(w, h, lr, gpu_motion.mask_vacated(depth))
        near_dots = sum(int(d[0].sum()) for d in near_out)
        report.check('near-plane previous-frame vertices and zero normals never explode across screen',
                     near_dots == 0, f'near_dots={near_dots}')

        m_prev = shapes.view(22.0, 10.0)
        w_out = wb.render(m0, np.array([0.0, 2.0, 0.0]), m_prev, np.array([0.8, 2.0, 0.0]),
                          fine, w, h, gate=2, line_=True, field=grounds, shutter=1.25, lit=lr,
                          blocked_cells=gpu_motion.mask_vacated(depth), mesh_blur=False)
        ok_rgb = all(bool(np.isfinite(p[1]).all()) for p in w_out)
        report.check('world motion blur stays finite and bounded under peak shutter and sharp turn',
                     ok_rgb and len(w_out) <= 2, f'layers={len(w_out)}')


def test_ux_pages_and_cache_poison_guard(report):
    """All 3D UX pages load cleanly and `mechatronics.compiled` refuses disk writes after live `.py` edits."""
    import importlib
    import os
    import tempfile
    from machine.aircraft import compile as aircraft_compile
    from machine.body import mechatronics

    names = ('aerobat', 'helicopter', 'ornithopter', 'quad', 'humanoid')
    loaded = []
    for name in names:
        importlib.import_module('terminal.pages.' + name)
        importlib.import_module('terminal.views.show_' + name)
        loaded.append(name)
    mj = aircraft_compile.part('mujoco')
    report.check('every 3D UX page and view imports cleanly with required compiled mujoco entries',
                 loaded == list(names) and 'helicopter' in mj and 'ornithopter' in mj,
                 f'loaded={loaded} mj_has={("helicopter" in mj, "ornithopter" in mj)}')

    with tempfile.TemporaryDirectory() as tmp:
        py_src = os.path.join(tmp, 'live_mod.py')
        with open(py_src, 'w', encoding='utf-8') as fh:
            fh.write('X = 1\n')
        future_ns = mechatronics._START_NS + 5_000_000_000
        os.utime(py_src, ns=(future_ns, future_ns))
        key = '_test_poison_guard_%d' % os.getpid()
        cache_path = os.path.join(mechatronics.CACHE, key + '.json')
        try:
            got = mechatronics.compiled(key, (py_src,), lambda: {'stale': True})
            report.check('mechatronics.compiled skips disk write when a .py source post-dates process start',
                         got == {'stale': True} and not os.path.exists(cache_path),
                         f'exists={os.path.exists(cache_path)}')
        finally:
            mechatronics._COMPILED.pop(key, None)
            if os.path.exists(cache_path):
                os.unlink(cache_path)


ROSTER = (test_carbon_and_hard_shells_drawn_through_their_screens, test_a_body_beside_the_figure_is_the_guards_surface,
          test_global_3d_per_vertex_motion_blur, test_ux_motion_blur_hard_accel_safety,
          test_ux_pages_and_cache_poison_guard)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
