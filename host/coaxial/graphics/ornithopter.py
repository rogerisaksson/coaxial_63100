"""The Dune-style 4-wing flapping ornithopter drawn: carapace, V-tail, 63100 drives and wings.

    lines = render(pose, rotors, 96, 40, lit=gpu.LitRaster())   # the GPU's lit raster
    lines = render(pose, rotors, 96, 40)                        # the ornithopter's dots splatted here

`pose` is `machine.aircraft.ornithopter.Sky.state()`'s, its 'turn', 'at' and 'controls'; `rotors` the fore
and aft 63100 drives' (angle rad, speed rad/s, can C, board C[, sink C]), each can, board and
heatsink painted their heat (`ansi.thermal_rgb`). All four dragonfly wings articulate in diurnal
stroke, feathering pitch, and backward dive-fold sweep; above `BLADES_RAD_S`, their wingtip
stroke arcs shimmer in braille.
"""
import math

from coaxial.graphics import craft_view, shapes
from coaxial.graphics.callouts import lines
from coaxial.graphics.helicopter import force_arrows
from coaxial.graphics.lit import CORE, PLATE, paint, project
from coaxial.graphics.quadcopter import (BLADES_RAD_S, BOARD_H, BOARD_R, CARBON, CELLS,
                                         MASK, MOTOR_R, RIM_EVERY, RIM_INK, SHAFT_R, SINK_H,
                                         Mesh, mesh_at, heatsink_strip, pose_meshes, render_craft)
from machine.aircraft import ornithopter as orni_phys

#: The camera: the eye's distance in reaches framed, and the reach the ornithopter fills, m -
#: the 4 articulated wings spanning 0.56 m out, the split V-tail at -0.64 m.
SIGHT, REACH = craft_view.SIGHT, 0.68

#: The airframe's geometry, m: fore and aft wing shoulders on the dorsal carapace, wing span,
#: and landing skid height and span.
SHOULDER_X, SHOULDER_Y = orni_phys.SHOULDER_X, orni_phys.SHOULDER_Y
FORE_Z, AFT_Z = orni_phys.FORE_Z, orni_phys.AFT_Z
WING_SPAN, AFT_SPAN = orni_phys.WING_SPAN, 0.88 * orni_phys.WING_SPAN
SKID_M, FOOT_M, SKID_X, STRUT_Z = (
    orni_phys.SKID_M, orni_phys.FOOT_M, orni_phys.SKID_X, orni_phys.STRUT_Z)
#: A wing pair's motor, 42 x 40 mm (304 W at the governed top, aircraft.md), lying along z in
#: the thorax at MOTOR_Y, its 63100 board behind it, its crank up to the shoulders.
MOTOR_L, MOTOR_Y = 0.040, 0.020

_ORNI_MESH = {}

#: The pod's dust, its ribs' and veins' dusk, its wings' sand.
SHELL, DUSK, WING = (128, 120, 104), (58, 54, 48), (150, 142, 126)

#: The ornithopter's body, designed (no model), tail to nose: rings (z, half-width, half-height, middle's
#: height), m; glazed ahead of GLASS_Z, ribbed every RIB_M, the abdomen's segments SEGMENT_M
#: long behind WAIST_Z.
BODY = ((-0.66, 0.0, 0.0, 0.026), (-0.60, 0.014, 0.015, 0.026), (-0.50, 0.018, 0.020, 0.024),
        (-0.38, 0.024, 0.026, 0.022), (-0.26, 0.030, 0.033, 0.020), (-0.16, 0.036, 0.040, 0.016),
        (-0.11, 0.045, 0.048, 0.012), (-0.06, 0.055, 0.060, 0.006), (0.0, 0.058, 0.064, 0.004),
        (0.06, 0.055, 0.062, 0.006), (0.11, 0.050, 0.052, 0.012), (0.135, 0.058, 0.056, 0.020),
        (0.17, 0.068, 0.064, 0.020), (0.21, 0.070, 0.066, 0.020), (0.25, 0.064, 0.060, 0.020),
        (0.28, 0.050, 0.048, 0.020), (0.30, 0.030, 0.030, 0.020), (0.31, 0.0, 0.0, 0.020))
GLASS_Z, RIB_M, WAIST_Z, SEGMENT_M = 0.13, 0.045, -0.11, 0.06
#: A wing's chord along its span, both over WING_CHORD and the span; its leading edge
#: LEAD of the chord ahead of the shoulder.
PLAN, LEAD = ((0.0, 0.45), (0.08, 0.6), (0.3, 0.9), (0.5, 1.0), (0.7, 0.95), (0.85, 0.8),
              (0.95, 0.55), (1.0, 0.15)), 0.3
#: The V-tail's fins: span, root and tip chords, the tip's leading edge back, dihedral (deg),
#: their roots' (y, z), m.
TAIL, TAIL_AT = (0.10, 0.07, 0.035, 0.03, 40.0), (0.02, -0.575)

def _drive(k, z, frame):
    """The wing pair's drive at station `z`: its motor aft of it along z with the board and
    sink behind, or bare its shaft; the crank up to the shoulders' cross shaft."""
    out = [('crank%d' % k, mesh_at(shapes.drum(SHAFT_R, SHOULDER_Y - MOTOR_Y, 'y', PLATE), None,
                               (0.0, 0.5 * (SHOULDER_Y + MOTOR_Y), z))),
           ('cross%d' % k, mesh_at(shapes.drum(SHAFT_R, 2.0 * SHOULDER_X, 'x', PLATE), None,
                               (0.0, SHOULDER_Y, z)))]
    if not frame:
        return out
    stack = ((MOTOR_L, lambda: shapes.drum(MOTOR_R, MOTOR_L, 'z', PLATE), 'can'),
             (BOARD_H, lambda: shapes.drum(BOARD_R, BOARD_H, 'z', paint(MASK)), 'board'),
             (SINK_H, lambda: heatsink_strip(BOARD_R, SINK_H, 'z', paint(CARBON)), 'sink'))
    back = z
    for h, mesh, name in stack:
        out.append((name + str(k), mesh_at(mesh(), None, (0.0, MOTOR_Y, back - h / 2.0))))
        back -= h
    return out


def _body():
    """The pod lofted tail to nose: dust, its head glass between ribs, its abdomen segmented.

    known(form: its rings' pitch, its ribs' and joints' widths, m)."""
    from coaxial.model.blocks import numpy as np
    n = int(round((BODY[-1][0] - BODY[0][0]) / 0.012))
    zs = [BODY[0][0] + (BODY[-1][0] - BODY[0][0]) * j / n for j in range(1, n)]
    rings = [(z, shapes.over(BODY, z, 1), shapes.over(BODY, z, 2), -shapes.over(BODY, z, 3)) for z in zs]

    def coat(c):
        z, x = c[:, 2], c[:, 0]
        rib = ((z - GLASS_Z) % RIB_M < 0.009) | (np.abs(x) < 0.005)
        joint = (WAIST_Z - z) % SEGMENT_M < 0.009
        return np.where(z > GLASS_Z, np.where(rib, paint(DUSK), CORE),
                        np.where((z < WAIST_Z) & joint, paint(DUSK), paint(SHELL)))
    return shapes.loft(rings, coat, poles=(BODY[0][0], BODY[-1][0]), along='z')


def _fin(s):
    """A V-tail fin on side `s`, swept, tapered, its dihedral TAIL's.

    known(form: the rows it is cut in, and NACA 0006)."""
    span, root, tip, sweep, dihedral = TAIL
    y0, z0 = TAIL_AT
    d = math.radians(dihedral)
    out, up = (s * math.cos(d), math.sin(d), 0.0), (-s * math.sin(d), math.cos(d), 0.0)

    def edges(r):
        f = r / span
        return -sweep * f, -sweep * f - root - (tip - root) * f
    rows = [-k * (sweep + root) / 5.0 for k in range(6)]
    return shapes.surface([span * j / 4.0 for j in range(5)], rows, edges, shapes.foil(edges, 0.06),
                          lambda r, c, t: (r * out[0] + t * up[0], y0 + r * out[1] + t * up[1], z0 + c),
                          paint(WING))


def _orni_parts(see='shell'):
    """[(name, mesh)]: the ornithopter body in its own axes, x right, y up, z ahead; `see` a
    layer: the airframe a spine with its drives and legs, the pack in the thorax, bare the
    spine's line and the cranks. known(form: the spine's, pack's, shoulders' and legs' sizes and places, m)."""
    carbon, shell, frame = paint(CARBON), see == 'shell', see != 'bare'
    out = ([('body', _body()), ('fin0', _fin(-1.0)), ('fin1', _fin(1.0))] if shell else
           [('spine', mesh_at(shapes.drum(0.008 if frame else 0.003, 0.96, 'z', PLATE), None,
                          (0.0, 0.012, -0.18)))])
    if see == 'pack':
        out.append(('pack', shapes.box((0.0, MOTOR_Y, -0.005), (0.022, 0.018, 0.045), paint(CELLS))))
    out += _drive(0, FORE_Z, frame) + _drive(1, AFT_Z, frame)
    for s in (-1.0, 1.0):
        out.append(('sh_f%d' % (s > 0),
                    shapes.ellipsoid((s * SHOULDER_X, SHOULDER_Y, FORE_Z),
                                     (0.016, 0.012, 0.016), PLATE, rows=6)))
        out.append(('sh_a%d' % (s > 0),
                    shapes.ellipsoid((s * SHOULDER_X, SHOULDER_Y + 0.004, AFT_Z),
                                     (0.015, 0.011, 0.015), PLATE, rows=6)))
        for k, z in enumerate(STRUT_Z if frame else ()):
            out += [('leg%d_%d' % (s > 0, k), shapes.tube([(s * 0.035, -0.035, z), (s * 0.105, 0.0, z),
                                                         (s * SKID_X, -SKID_M, z)], 0.005, carbon)),
                    ('claw%d_%d' % (s > 0, k), shapes.ellipsoid((s * SKID_X, -SKID_M, z), (FOOT_M,) * 3,
                                                                PLATE, rows=6))]
    return out


def _wing_blade(span, side):
    """A dragonfly wing out along `side` x from its shoulder at the origin: its membrane on
    PLAN's planform with two veins along it and its pterostigma dusk, its spar carbon.
    known(form: its spar's radius, m, and shares of the span and the chord: spar, veins, pterostigma, stations)."""
    chord = orni_phys.WING_CHORD

    def edges(r):
        front = LEAD * chord * (1.0 - 0.5 * max(0.0, r / span - 0.9) / 0.1)
        return front, front - chord * shapes.over(PLAN, r / span, 1)

    def veined(r, c, _side):
        front, back = edges(r)
        u = (front - c) / max(front - back, 1e-6)
        return 0.2 < u < 0.28 or 0.55 < u < 0.63 or (0.8 < r / span < 0.88 and u < 0.3)
    rows = [LEAD * chord - chord * j / 8.0 for j in range(9)]
    return [('spar', mesh_at(shapes.drum(0.004, 0.95 * span, 'x', paint(CARBON)), None,
                         (side * 0.475 * span, 0.002, 0.9 * LEAD * chord))),
            ('blade', shapes.surface([span * j / 18.0 for j in range(19)], rows, edges, shapes.foil(edges, 0.03),
                                     lambda r, c, t: (side * r, t, c), paint(WING), (veined, paint(DUSK))))]


def orni_mesh(which, see='shell'):
    """The cached `Mesh` for `'frame'`, `'fore_l'`, `'fore_r'`, `'aft_l'`, or `'aft_r'`."""
    got = _ORNI_MESH.get((which, see))
    if got is None:
        builders = {
            'frame': lambda: _orni_parts(see),
            'fore_l': lambda: _wing_blade(WING_SPAN, -1.0),
            'fore_r': lambda: _wing_blade(WING_SPAN, 1.0),
            'aft_l': lambda: _wing_blade(AFT_SPAN, -1.0),
            'aft_r': lambda: _wing_blade(AFT_SPAN, 1.0),
        }
        got = _ORNI_MESH[(which, see)] = Mesh(builders[which]())
    return got


#: The controls where none are told, a hover's: the stroke, the pitch, the roll, the yaw.
HOVER = (0.45, 0.0, 0.0, 0.0)
#: A wing at rest, fore and aft: its dihedral, its pitch and its sweep, deg.
REST_FORE, REST_AFT = (20.0, 6.0, 14.0), (-8.0, 4.0, -20.0)
#: A wing's beat either side of its middle, deg: at no stroke, what a full one adds, and the share folding takes off it; the
#: aft pair's share of the fore's.
BEAT, BEAT_MORE, BEAT_FOLDED, AFT_OF = 22.0, 18.0, 0.65, 0.90
#: What yaw turns the aft pair's feathering by; what folding takes off a pair's sweep, the aft's own sweep, deg.
YAW_FEATHER, FORE_FOLD, AFT_SWEEP, AFT_FOLD = 14.0, 50.0, 20.0, 40.0
#: How far over the fore shoulders the aft ones stand, m.
AFT_UP_M = 0.004


def _wing_pose_angles(rotors, controls):
    """Compute `(dihedral_deg, pitch_deg, sweep_deg)` for each of the 4 wings (`fore_l`, `fore_r`,
    `aft_l`, `aft_r`) from the live drive azimuths `rotors` and normalized `controls`."""
    stroke, pitch_t, roll_d, yaw_t = controls if controls is not None else HOVER
    ang_f, w_f = float(rotors[0][0]), float(rotors[0][1])
    ang_a, w_a = float(rotors[1][0]), float(rotors[1][1])
    flapping = max(abs(w_f), abs(w_a)) >= BLADES_RAD_S
    fold = max(0.0, min(1.0, -stroke - 0.10)) if stroke < -0.10 else 0.0
    if not flapping:
        return (REST_FORE, REST_FORE,
                REST_AFT, REST_AFT)
    amp = (BEAT + BEAT_MORE * abs(stroke)) * (1.0 - BEAT_FOLDED * fold)
    phase_f = ang_f / orni_phys.GEAR_RATIO
    phase_a = ang_a / orni_phys.GEAR_RATIO + math.pi
    dih_fl = 12.0 + amp * (1.0 - 0.25 * roll_d) * math.sin(phase_f)
    dih_fr = 12.0 + amp * (1.0 + 0.25 * roll_d) * math.sin(phase_f)
    dih_al = -6.0 + AFT_OF * amp * (1.0 - 0.25 * roll_d) * math.sin(phase_a)
    dih_ar = -6.0 + AFT_OF * amp * (1.0 + 0.25 * roll_d) * math.sin(phase_a)
    feather_f = 10.0 * math.cos(phase_f) + 12.0 * pitch_t
    feather_a = 8.0 * math.cos(phase_a) + YAW_FEATHER * yaw_t
    sweep_f = 16.0 - FORE_FOLD * fold + 8.0 * pitch_t
    sweep_a = -AFT_SWEEP - AFT_FOLD * fold - 8.0 * pitch_t
    return ((dih_fl, feather_f, sweep_f), (dih_fr, feather_f, sweep_f),
            (dih_al, feather_a - 10.0 * yaw_t, sweep_a), (dih_ar, feather_a + 10.0 * yaw_t, sweep_a))


def posed(pose, rotors, dense, see='shell'):
    """(positions, normals, uv, materials, index) in the world: the ornithopter carapace at `pose`
    and all four dragonfly wings articulated at their shoulder joints; flapping (a drive past BLADES_RAD_S),
    the carapace's indices too, all the motion blur draws (`render_craft`): a wingbeat moves 28-80 degrees of
    its stroke between two frames, its wings smeared 9-17 px a frame where a rotor that fast is its ring."""
    wings = (('fore_l', -1.0, (-SHOULDER_X, SHOULDER_Y, FORE_Z)),
             ('fore_r', 1.0, (SHOULDER_X, SHOULDER_Y, FORE_Z)),
             ('aft_l', -1.0, (-SHOULDER_X, SHOULDER_Y + AFT_UP_M, AFT_Z)),
             ('aft_r', 1.0, (SHOULDER_X, SHOULDER_Y + AFT_UP_M, AFT_Z)))
    angles = _wing_pose_angles(rotors, pose.get('controls'))
    moving = [(orni_mesh(kind),
               shapes.turn_about('y', -side * sweep)
               @ shapes.turn_about('z', side * dih)
               @ shapes.turn_about('x', feather),
               spot)
              for (kind, side, spot), (dih, feather, sweep) in zip(wings, angles)]
    frame = orni_mesh('frame', see)
    posed = pose_meshes(pose, rotors, dense, frame, moving)
    flapping = max(abs(float(rotors[0][1])), abs(float(rotors[1][1]))) >= BLADES_RAD_S
    return posed + (frame.index.size,) if flapping else posed


_ARC_PHI: dict = {}
#: How far a tip's path bows fore and aft of its plane, a figure of eight, m.
ARC_BOW_M = 0.025


def _arc_phi(phi0: float, phi1: float):
    key = (phi0, phi1)
    got = _ARC_PHI.get(key)
    if got is None:
        from coaxial.model.blocks import numpy as np
        phi = np.linspace(phi0, phi1, 28)
        got = _ARC_PHI[key] = (np.cos(phi), np.sin(phi), ARC_BOW_M * np.sin(2.0 * phi))
    return got


def stroke_arcs(pose, rotors, m, cam, centre):
    """[(dots, ink)]: when flapping above `BLADES_RAD_S`, fore and aft wingtip stroke-envelope
    arcs sweeping through the diurnal dihedral arc on both sides of the carapace.
    known(form: where each pair's arc stands and what folding moves it by, m, and how far it goes, rad)."""
    from coaxial.model.blocks import numpy as np
    turn, at = np.asarray(pose['turn'], float), np.asarray(pose['at'], float)
    rim = np.zeros((cam['height'], cam['width']), bool)
    stroke = (pose.get('controls') or HOVER)[0]
    fold = max(0.0, min(1.0, -stroke - 0.10)) if stroke < -0.10 else 0.0
    pairs = ((WING_SPAN, FORE_Z + 0.05 - 0.18 * fold, (-0.28, 0.56), rotors[0][1]),
             (AFT_SPAN, AFT_Z - 0.07 - 0.14 * fold, (-0.42, 0.34), rotors[1][1]))
    arcs = []
    for span, z_tip, (phi0, phi1), w in pairs:
        if abs(float(w)) < BLADES_RAD_S:
            continue
        c_p, s_p, z_off = _arc_phi(phi0, phi1)
        y_col = SHOULDER_Y + span * s_p
        z_col = z_tip + z_off
        x_mag = SHOULDER_X + span * c_p
        arcs.append(np.stack([-x_mag, y_col, z_col], 1))
        arcs.append(np.stack([x_mag, y_col, z_col], 1))
    if not arcs:
        return []
    n_arc, n_pt = len(arcs), len(arcs[0])
    all_pts = np.concatenate(arcs, axis=0) @ turn.T + at
    sx, sy, _w = project(all_pts, m, cam, centre)
    sx2, sy2 = sx.reshape(n_arc, n_pt), sy.reshape(n_arc, n_pt)
    drawn = np.zeros_like(rim)
    lines(drawn, sx2[:, 1:].ravel(), sy2[:, 1:].ravel(), sx2[:, :-1].ravel(), sy2[:, :-1].ravel())
    ys, xs = np.nonzero(drawn)
    keep = ((xs + ys) % RIM_EVERY) == 0
    rim[ys[keep], xs[keep]] = True
    return [(rim, RIM_INK)] if rim.any() else []


#: Each wing pair's thrust from its shoulders, along the carapace's up.
ARROWS = (((0.0, SHOULDER_Y + 0.035, FORE_Z), 1, 0, 0.022),
          ((0.0, SHOULDER_Y + 0.035, AFT_Z), 1, 0, 0.022))


def render(pose, rotors, width, height, yaw=30.0, pitch=18.0, reach=REACH, *, centre=None,
           colour=True, lit=None, world=True, gate=None, thrusts=None, line_=False, inset=None,
           see='shell', lens=1.0, field=None, wind=None, clock=0.0):
    """The 4-wing Dune ornithopter at `pose` on its `rotors`, `width` x `height` cells, `reach` m
    framed about `centre` from SIGHT reaches off through a `lens` that much nearer: lines."""
    return render_craft(pose, rotors, width, height, yaw, pitch, reach, sight=SIGHT, base_reach=REACH, centre=centre,
                        colour=colour, lit=lit, world=world, gate=gate, thrusts=thrusts, line_=line_, inset=inset,
                        see=see, lens=lens, posed_fn=posed, discs_fn=stroke_arcs,
                        arrows_fn=lambda p, t, m, c, ctr: force_arrows(p, t, ARROWS, m, c, ctr),
                        course_mod=field, wind=wind, clock=clock)


def warm(lit=None):
    """Warm ornithopter mesh, course track/gates, and GPU/cffi pipelines inside `Ahead.serve`."""
    from coaxial.graphics.gpu_motion import warm_craft
    ways = next((getattr(r[1], 'ways', None) for r in orni_phys.COURSE_CARD if 'lapped' in str(r[4]).split()), True)
    warm_craft(render, 2, lit, ways=ways or True)

