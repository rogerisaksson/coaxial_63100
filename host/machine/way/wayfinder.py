"""The wayfinder's gauge (foliated_riemannian_nav.lisp): the gap the robot's way meets, trunk twisted.

    width = wayfinder.gap(centre, half, R, at, along, floor, most)  # the free width across the robot's way
    yaw = wayfinder.sliced(width, NOMINAL, DEPTH)  # its trunk's twist that fits it through it
    yaw = wayfinder.ahead(boxes, at, heading, speed, floor, margin)  # the twist for the robot's way AHEAD_S on
    yaw = wayfinder.gauged(g, s)               # a pass of its session: the room's boxes, its route's gauge

The text's forward gauge (`minkowski-gauge-projection`, `slice-narrow-aperture-axial`): the free width
across the robot's way the text's 0.6 s ahead among what its high band meets, the trunk's twist that
fits the robot's chest through it, the contorted-width impassability threshold (`CONTORTED`), and the
coupled backward pullback (`machine.way.pullback`) and crural foothold guard (`machine.way.foothold`).
"""
import functools
import math

from machine import blas, libm
from machine.texts import kernel
from machine.law import composer
from machine.body.figure import BODY, SEGMENTS

_ARM = next(seg for seg in SEGMENTS if seg[0] == 'left_upper_arm')
_TORSO = [c for c in BODY if c[0] == 'torso']
#: The robot's chest across its shoulders' skin and front to back, m: its upper arms' and its torso's
#: capsules.
NOMINAL = 2.0 * (abs(_ARM[3][0]) + next(c[1] for c in BODY if c[0] == 'upper_arm'))
DEPTH = (max(max(c[2][2], c[3][2]) + c[1] for c in _TORSO) - min(min(c[2][2], c[3][2]) - c[1] for c in _TORSO))
_GAUGE = kernel.node('synthesize-riemannian-metric', 'geodesic')['minkowski-gauge-projection']
_SLICER = kernel.node('slice-narrow-aperture-axial', 'aperture')['aperture-yaw-slicer']
#: How far ahead along the robot's flow a gap is gauged, s; its trunk's most twist, rad; contorted chest width, m.
AHEAD_S, TWIST = _GAUGE['lookahead-horizon-s'], _SLICER['max-axial-twist-rad']
TUCK_RAD = abs(float(_SLICER['arm-tuck-adduction-rad']))
CONTORTED = NOMINAL * libm.cos(TWIST) + DEPTH * libm.sin(TWIST)
#: Lateral hysteresis band suppressing trunk-slice sign chatter under bipedal doorway sway, m.
_SLICE_HYST_M = 0.064
_BAND = kernel.node('configure-foliated-sdf-bands', 'sdf-bands')['slabs'][2].args['z-window-mm']
#: The high band's heights over the robot's soles, m: what a gap across its chest is of.
BAND = (1e-3 * _BAND[0], 1e-3 * _BAND[1])
#: The skin a gap is read less, each side, m (`extrude-velocity-braking-cocoon`).
MARGIN = kernel.node('xform-universal-spatial-awareness', 'braking-cocoon')['base-margin-m']
#: Forward corridor gauge stations, lookahead reach cap (m), per-side limit (m), and channel span multiples of `NOMINAL`.
CORR_STATIONS, _GAUGE_REACH_CAP_M, _CORR_MOST = 25, 0.45, NOMINAL + 2.0 * MARGIN
_CORR_BACK_X, _CORR_SPAN_X = 2.0, 4.8
#: Shoulder-slicing time constant (s), top-down turn cascade, centripetal torso banking gain (rad), and door reach parameters.
_SLICE_TAU_S, _HEAD_LEAD_RAD, _TORSO_LEAD_RAD = 0.16, 0.26, 0.16
_HEAD_TAU_S, _TORSO_TAU_S = 0.08, 0.18
_BANK_GAIN = float(kernel.node('xform-smooth-interactive-stereo-navigator', 'clothoid')['bank-torso-into-curve-gain'])
_SLICE_ELBOW_RAD = float(kernel.node('xform-smooth-interactive-stereo-navigator', 'cubital')['flexion-bias-rad'])
_SLICE_REACH_RAD = 0.12
_DOOR_REACH_M, _DOOR_CLEAR_M, _DOOR_REACH_RAD, _DOOR_ELBOW_RAD, DOOR_TAU_S = 1.15, 0.25, 0.26, 0.34, 0.22
#: Overhead crouch-duck height window (m), duck flexion gains (rad), step-over window (m), and tactile crowding horizon.
DUCK_MIN_M, _DUCK_CLEAR_M, _DUCK_BEND_RAD, _DUCK_PITCH_RAD, _DUCK_TAU_S = 1.45, 1.82, 0.36, 0.20, 0.18
_STEP_MIN_M, _STEP_MAX_M, _STEP_CLEAR_M, _STEP_LOOK_M, _STEP_HALF_W_M = 0.03, 0.21, 0.04, 0.45, 0.22
_CROWD_KEEP_S, _CROWD_MERGE_M, _CROWD_OFFSET_M, _CROWD_FORCE_X, _CROWD_CAP = 12.0, 0.25, 0.30, 1.5, 8


def gap(centre, half, R, at, along, floor, most):
    """The free width across the robot's way at `at` (x, z) going `along` (x, z, a unit): the nearest box
    either side along the line across it, at a height of each box within the high band over `floor`,
    among the boxes (centre, half sizes, rotations) the band meets - the others masked, shapes fixed
    by the boxes' -; a side `most` m at the farthest, 0 where `at` is within a box (the slab method).
    Compiled on the robot's loop a room's size a part (`machine.law.motion.laid`)."""
    import numpy as np
    up = np.abs(R[:, 1, :])
    reach = (up * half).sum(1)
    meets = (centre[:, 1] - reach - floor <= BAND[1]) & (centre[:, 1] + reach - floor >= BAND[0])
    y = np.clip(centre[:, 1], floor + BAND[0], floor + BAND[1])
    o = np.stack([np.full(len(centre), at[0]), y, np.full(len(centre), at[1])], 1)
    lo_ = blas.einsum('kji,kj->ki', R, o - centre)
    d = blas.einsum('kji,j->ki', R, np.array([along[1], 0.0, -along[0]]))
    flat = np.abs(d) < 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - lo_) / d, (half - lo_) / d
    inside = np.abs(lo_) <= half
    enter = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2)).max(1)
    leave = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2)).min(1)
    hit = meets & (enter <= leave)
    ahead_ = np.where(hit & (enter >= 0.0), enter, most).min(initial=most)
    behind = np.where(hit & (leave <= 0.0), -leave, most).min(initial=most)
    within = (hit & (enter < 0.0) & (leave > 0.0)).any()
    return np.where(within, 0.0, np.minimum(ahead_, most) + np.minimum(behind, most))


def corridor_sides(centre, half, R, at, along, floor, reach):
    """[left, right] m to the nearest high-band box across `CORR_STATIONS` channel stations over
    `[-2 * NOMINAL .. reach + 2.8 * NOMINAL]`, capped at `_CORR_MOST`; compiled by `machine.law.compiled`."""
    import numpy as np
    tall = (np.abs(R[:, 1, :]) * half).sum(1)
    meets = (centre[:, 1] - tall - floor <= BAND[1]) & (centre[:, 1] + tall - floor >= BAND[0])
    y = np.clip(centre[:, 1], floor + BAND[0], floor + BAND[1])
    o = np.stack([np.full(len(centre), at[0]), y, np.full(len(centre), at[1])], 1)
    here = blas.einsum('kji,kj->ki', R, o - centre)
    fwd = blas.einsum('kji,j->ki', R, np.array([along[0], 0.0, along[1]]))
    d = blas.einsum('kji,j->ki', R, np.array([along[1], 0.0, -along[0]]))
    on = np.arange(CORR_STATIONS) * ((reach + _CORR_SPAN_X * NOMINAL) / (CORR_STATIONS - 1)) - _CORR_BACK_X * NOMINAL
    lo_ = here[None, :, :] + on[:, None, None] * fwd[None, :, :]
    flat = np.abs(d) < 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - lo_) / d, (half - lo_) / d
    inside = np.abs(lo_) <= half
    enter = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2)).max(2)
    leave = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2)).min(2)
    hit = meets & (enter <= leave)
    left = np.where(hit & (enter >= 0.0), enter, _CORR_MOST).min(initial=_CORR_MOST)
    right = np.where(hit & (leave <= 0.0), -leave, _CORR_MOST).min(initial=_CORR_MOST)
    return np.stack([left, right])


def laid(g):
    """Allocate scratch `(at, along)` 2-vectors on session `g` for compiled `corridor_sides`."""
    import numpy as np
    g['_gauge_at'] = (np.zeros(2), np.zeros(2))


def sliced(width, nominal, depth):
    """The robot's trunk's twist that fits its chest - `nominal` across, `depth` front to back, m -
    through a gap `width` m wide: 0 where it fits square on; else past the twist its depth
    first widens it to, nominal cos t + depth sin t = width; TWIST at most - past it the gap is under
    the robot's contorted width."""
    rho, phi = math.hypot(nominal, depth), libm.arctan2(depth, nominal)
    fit = phi + libm.arccos(max(-1.0, min(1.0, width / rho)))
    return min(TWIST, fit) * float(width < nominal)


def impassable(width: float, margin: float = 0.0, contorted: float = CONTORTED) -> bool:
    """Whether a gap of `width` m is narrower than the robot's contorted chest width (`CONTORTED`) plus `2 * margin`."""
    return float(width) < float(contorted) + 2.0 * float(margin)


def foothold(g, s, out, ask, dt: float):
    """Apply the crural foothold guard (`machine.way.foothold.step_foothold`) over swing phase 0.05-0.38."""
    from machine.way import foothold as fh
    fh.step_foothold(g, s, out, ask, dt)


_AHEAD_BUF: list = []


def ahead(boxes, at, heading, speed, floor, margin, gap=gap):
    """The robot's trunk's twist for the gap its way meets AHEAD_S on: `boxes` the room's
    (`schema.room`), `at` its pelvis (x, z) going `speed` m/s along `heading`, its lower sole
    at `floor`, each side's `margin` its skin's - by `gap`, this module's or its C (`gauged`). None where the robot's
    way runs into a thing: no gap is there to slip through, as in a shut door's leaf about to be pushed."""
    if not _AHEAD_BUF:
        import numpy as np
        _AHEAD_BUF.extend((np.empty(2), np.empty(2)))
    at_v, along_v = _AHEAD_BUF
    sh, ch = libm.sin(heading), libm.cos(heading)
    reach = max(0.0, speed) * AHEAD_S
    at_v[0], at_v[1] = at[0] + reach * sh, at[1] + reach * ch
    along_v[0], along_v[1] = sh, ch
    width = gap(boxes['centre'], boxes['half'], boxes['R'], at_v, along_v, floor, NOMINAL)
    return sliced(width - 2.0 * margin, NOMINAL, DEPTH) * float(width > 0.0)


@functools.cache
def _schema():
    """machine.law.schema and machine.eyes.vision, imported at a first gauge and not looked up again each pass."""
    from machine.eyes import vision
    from machine.law import schema
    return schema, vision


def side_sign(boxes, at, along, floor, prev: float = 0.0):
    """Sign (`+1` left obstacle closer, `-1` right obstacle closer) turning the nearer shoulder backward with hysteresis."""
    import numpy as np
    centre, half, R = boxes['centre'], boxes['half'], boxes['R']
    if not len(centre):
        return 1.0 if prev >= 0.0 else -1.0
    up = np.abs(R[:, 1, :])
    reach = (up * half).sum(1)
    meets = (centre[:, 1] - reach - floor <= BAND[1]) & (centre[:, 1] + reach - floor >= BAND[0])
    if not meets.any():
        return 1.0 if prev >= 0.0 else -1.0
    y = np.clip(centre[:, 1], floor + BAND[0], floor + BAND[1])
    o = np.stack([np.full(len(centre), at[0]), y, np.full(len(centre), at[1])], 1)
    lo_ = blas.einsum('kji,kj->ki', R, o - centre)
    d = blas.einsum('kji,j->ki', R, np.array([along[1], 0.0, -along[0]]))
    flat = np.abs(d) < 1e-12
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - lo_) / d, (half - lo_) / d
    inside = np.abs(lo_) <= half
    enter = np.where(flat, np.where(inside, -np.inf, np.inf), np.minimum(t1, t2)).max(1)
    leave = np.where(flat, np.where(inside, np.inf, -np.inf), np.maximum(t1, t2)).min(1)
    hit = meets & (enter <= leave)
    left_d = float(np.where(hit & (enter >= 0.0), enter, NOMINAL).min(initial=NOMINAL))
    right_d = float(np.where(hit & (leave <= 0.0), -leave, NOMINAL).min(initial=NOMINAL))
    if prev != 0.0 and abs(left_d - right_d) < _SLICE_HYST_M:
        return 1.0 if prev > 0.0 else -1.0
    return 1.0 if left_d <= right_d else -1.0


@functools.cache
def poise_mods():
    """Modules and upper-body skin indices read by `poised`, imported once on first errand pass."""
    from machine.law import latent, modal, se2
    from machine.senses import edge, touch
    upper = tuple(sorted(set(touch.ARMS[0] + touch.ARMS[1] + tuple(touch.CORE))))
    return edge, latent, modal, se2, upper


def crowded(g):
    """Active `[(x, z, weight)]` tactile crowding breadcrumbs felt along recent errand walks (`_CROWD_KEEP_S`)."""
    raw = g.get('_crowd')
    if not raw:
        return ()
    now = float(g.get('t', 0.0))
    kept = [row for row in raw if now - row[2] <= _CROWD_KEEP_S]
    g['_crowd'] = kept
    return tuple((row[0], row[1], libm.exp(-max(0.0, now - row[2]) / _CROWD_KEEP_S)) for row in kept)


def _lifted_over(g, at_x: float, at_z: float, floor: float, modal):
    """The robot's swing's clearance `a[modal.RAISE]` before each low thing over `floor` it is about to step over."""
    hd = float(g['heading'])
    sh, ch = libm.sin(hd), libm.cos(hd)
    spd = max(0.0, float(g.get('twist', (0.0,))[0]))
    reach_x = max(_STEP_LOOK_M, spd * AHEAD_S + _STEP_HALF_W_M)
    for t in g.get('things') or ():
        if len(t) < 4 or t[0] in ('rug', 'deck', 'floor', 'ground', 'slope', 'door'):
            continue
        bot, top = float(t[1][1]) - float(t[2][1]), float(t[1][1]) + float(t[2][1])
        if not (bot <= floor + _STEP_MIN_M and floor + _STEP_MIN_M < top <= floor + _STEP_MAX_M):
            continue
        dx, dz = float(t[1][0]) - at_x, float(t[1][2]) - at_z
        rad = math.hypot(float(t[2][0]), float(t[2][2]))
        along_d, aside_d = dx * sh + dz * ch, abs(dx * ch - dz * sh)
        if not (-rad <= along_d <= reach_x + rad and aside_d <= _STEP_HALF_W_M + rad):
            continue
        want = min(_STEP_MAX_M, (top - floor) + _STEP_CLEAR_M)
        if want > float(g['a'][modal.RAISE]):
            g['a'][modal.RAISE] = want


def _bumped(g, er, at_x: float, at_z: float, edge, upper):
    """A bump the robot's upper body feels as the robot walks, kept on the side it came from (`crowded`) and the errand's
    way told dirty."""
    import numpy as np
    schema, _vision = _schema()
    forces = g['sense'][edge.TOUCH].reshape(-1, 3)[list(upper)]
    mags = libm.hypot(forces[:, 0], forces[:, 2])
    k = int(np.argmax(mags))
    if float(mags[k]) > _CROWD_FORCE_X * edge.TOUCHED_N:
        fx, fz = float(forces[k, 0]), float(forces[k, 2])
        fn = max(float(mags[k]), 1e-6)
        # segment force pushes opposite the obstacle: step outward toward the obstacle side
        cx, cz = at_x - _CROWD_OFFSET_M * (fx / fn), at_z - _CROWD_OFFSET_M * (fz / fn)
        now = float(g.get('t', 0.0))
        buf = [row for row in (g.get('_crowd') or ())
               if now - row[2] <= _CROWD_KEEP_S and math.hypot(row[0] - cx, row[1] - cz) > _CROWD_MERGE_M]
        buf.append((cx, cz, now))
        g['_crowd'] = buf[-_CROWD_CAP:]
        er['crowd_dirty'] = True
        schema.room(g.get('things', ()))


def _step_and_crowd(g, s, er, edge, modal, se2, upper):
    """Pre-lift swing clearance `a[modal.RAISE]` before low step-over thresholds and log tactile crowding bumps."""
    p = g['inekf']['p'] if g.get('eyes') else g['est']['pos']
    at_x, at_z = float(p[0]), float(p[2])
    floor = min(float(f['sole'][1]) for f in s['feet']) - float(g['est']['pos'][1]) + float(p[1])
    _lifted_over(g, at_x, at_z, floor, modal)
    if (er.get('phase') == 'walk' and 'sense' in g and 'x_dock' in er
            and math.hypot(at_x - float(er['x_dock']), at_z - float(er['z_dock'])) > se2.STOP_M):
        _bumped(g, er, at_x, at_z, edge, upper)


def _ajar_gauged(g, er, boxes, at, spd: float, floor: float) -> float:
    """Signed trunk twist across `CORR_STATIONS` channel stations for a locked-ajar doorway `er`."""
    if not len(boxes['centre']):
        g.pop('_slice_sign', None)
        return 0.0
    reach = min(_GAUGE_REACH_CAP_M, spd * AHEAD_S)
    at_v, along_v = g['_gauge_at']
    at_v[0], at_v[1] = at[0], at[1]
    along_v[0], along_v[1] = -float(er['nx']), -float(er['nz'])
    left_d, right_d = g['corridor_sides'](boxes['centre'], boxes['half'], boxes['R'], at_v, along_v, floor, reach).tolist()
    width = left_d + right_d
    mag = (0.0 if (left_d >= _CORR_MOST or right_d >= _CORR_MOST)
           else float(sliced(width - 2.0 * MARGIN, NOMINAL, DEPTH)) * float(width > 0.0))
    if mag <= 0.0:
        g.pop('_slice_sign', None)
        return 0.0
    sgn = float(er.get('ajar_sgn', 1.0))
    g['_slice_sign'] = sgn
    return mag * sgn


# without an errand the robot's gauge is 0.0 times the gap's: at rest it is 0.0, the gap unread (`composer`)
@composer.capability(lambda g, _s: g.get('_errand') is not None, lambda _g, _s: 0.0)
def gauged(g, s):
    """The robot's trunk's twist this pass of its session `g`: the gauge's for the gap the robot's
    route meets among its things' boxes (`schema.room`) - none on a word's twist -, its gaze
    to be kept against it; the gap and corridor gauges in C (`g['gap']`, `g['corridor_sides']`)."""
    schema, vision = _schema()
    vision.joined(g)
    er = g.get('_errand')
    if er is None:
        g.pop('_slice_sign', None)
        return 0.0
    p = g['inekf']['p'] if g.get('eyes') else g['est']['pos']
    floor = min(float(f['sole'][1]) for f in s['feet']) - float(g['est']['pos'][1]) + float(p[1])
    at = (float(p[0]), float(p[2]))
    boxes = schema.room(g.get('things', ()))
    spd = max(0.0, float(g.get('twist', (0.0,))[0]))
    if er.get('ajar'):
        return _ajar_gauged(g, er, boxes, at, spd, floor)
    mag = float(ahead(boxes, at, g['heading'], spd, floor, MARGIN, g['gap']))
    if mag <= 0.0:
        g.pop('_slice_sign', None)
        return 0.0
    sh, ch = libm.sin(g['heading']), libm.cos(g['heading'])
    reach = spd * AHEAD_S
    sgn = side_sign(boxes, (at[0] + reach * sh, at[1] + reach * ch), (sh, ch), floor,
                    float(g.get('_slice_sign', 0.0)))
    g['_slice_sign'] = sgn
    return mag * sgn


def _in_doorway(g, er, unborne: float) -> float:
    """0 to 1 the robot's forearms readied for the doorway errand `er` goes in by: whole at its leaf, none a reach before it
    or clear of it (0 on a locked-ajar doorway so arms tuck rather than push forward)."""
    if er.get('ajar'):
        return 0.0
    p = g['inekf']['p'] if g.get('eyes') else g['est']['pos']
    s_par = (float(p[0]) - er['x_dock']) * er['nx'] + (float(p[2]) - er['z_dock']) * er['nz']
    if not -_DOOR_CLEAR_M <= s_par <= _DOOR_REACH_M:
        return 0.0
    u_in = min(1.0, max(0.0, (_DOOR_REACH_M - s_par) / (0.5 * _DOOR_REACH_M)))
    u_out = min(1.0, max(0.0, (s_par + _DOOR_CLEAR_M) / _DOOR_CLEAR_M))
    return u_in * u_out * unborne


def _curved(er, vx: float, wz: float, se2) -> float:
    """-1 to 1 the robot's way's curve's pull on it, of its most at a walk, till its curve's last stop."""
    cv = er.get('curve')
    if not (er.get('phase') == 'walk' and cv is not None and len(cv) > 0
            and float(cv[-1, 2] - cv[min(int(er.get('k', 0)), len(cv) - 1), 2]) > se2.STOP_M):
        return 0.0
    return max(-1.0, min(1.0, (vx * wz) / max(se2.WALK_SPEED * se2.YAW_RATE, 1e-6)))


@composer.capability(lambda g, _s, _dt: g.get('_errand') is not None, lambda _g, _s, _dt: (0.0, 0.0, 0.0, 0.0, 0.0))
def poised(g, s, dt):
    """`(torso_yaw, head_yaw, reach_rad, elbow_rad, bank_roll)` during an active errand: signed shoulder slicing,
    top-down head-then-torso turn cascade, doorway forearm readiness, and inward centripetal clothoid curve banking."""
    er = g.get('_errand')
    if er is None:
        g.pop('_way_poise', None)
        return 0.0, 0.0, 0.0, 0.0, 0.0
    edge, latent, modal, se2, upper = poise_mods()
    st_p = g.get('_way_poise')
    if st_p is None or len(st_p) < 6:
        st_p = g['_way_poise'] = (list(st_p) + [0.0] * 6)[:6] if st_p else [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    raw_slice = float(gauged(g, s))
    st_p[0] += min(1.0, dt / _SLICE_TAU_S) * (raw_slice - st_p[0])
    phase = er.get('phase')
    tw = g.get('twist', (0.0, 0.0, 0.0))
    vx, wz = max(0.0, float(tw[0])), float(tw[2])
    gain = min(1.0, max(0.0, float(g['st'][latent.NOW.start + latent.GAIN])))
    unborne = 1.0 - float(g['a'][modal.BORNE])
    if phase in ('walk', 'door') and unborne > 0.5:
        _step_and_crowd(g, s, er, edge, modal, se2, upper)
    wz_norm = max(-1.0, min(1.0, wz / se2.YAW_RATE)) if phase in ('look', 'walk', 'turn') else 0.0
    taper = 1.0
    if phase == 'turn':
        err_y = abs(se2.wrap_angle(float(er.get('hdd', 0.0)) - se2.wrap_angle(edge.yaw(g['sense']))))
        taper = min(1.0, err_y / (2.0 * modal.LIST_RAD))
    cascade = (1.0 - gain) * unborne * taper * wz_norm
    k_torso = min(1.0, dt / _TORSO_TAU_S)
    st_p[1] += min(1.0, dt / _HEAD_TAU_S) * (cascade * _HEAD_LEAD_RAD - st_p[1])
    st_p[2] += k_torso * (cascade * _TORSO_LEAD_RAD - st_p[2])
    u_door = _in_doorway(g, er, unborne) if phase == 'door' and len(er.get('way') or ()) <= 1 else 0.0
    k_door = min(1.0, dt / DOOR_TAU_S)
    u_slice = min(1.0, abs(st_p[0]) / max(TWIST, 1e-6)) * unborne
    st_p[3] += k_door * (max(u_door * _DOOR_REACH_RAD, u_slice * _SLICE_REACH_RAD * float(not er.get('ajar'))) - st_p[3])
    st_p[4] += k_door * (max(u_door * _DOOR_ELBOW_RAD, u_slice * _SLICE_ELBOW_RAD) - st_p[4])
    st_p[5] += k_torso * (-_BANK_GAIN * gain * unborne * _curved(er, vx, wz, se2) - st_p[5])
    return st_p[0] + st_p[2], st_p[1] - st_p[0], st_p[3], st_p[4], st_p[5]


def _low_ahead(g, s, u_duck, unborne):
    """How far down the robot is to bend for what hangs low on its way."""
    p = g['inekf']['p'] if g.get('eyes') else g['est']['pos']
    at_x, at_z = float(p[0]), float(p[2])
    floor = min(float(f['sole'][1]) for f in s['feet']) - float(g['est']['pos'][1]) + float(p[1])
    hd = float(g['heading'])
    sh, ch = libm.sin(hd), libm.cos(hd)
    spd = max(0.0, float(g.get('twist', (0.0,))[0]))
    reach_x = max(_STEP_LOOK_M, spd * AHEAD_S + _STEP_HALF_W_M)
    for t in g.get('things') or ():
        if len(t) < 4 or t[0] == 'door':
            continue
        bot = float(t[1][1]) - float(t[2][1]) - floor
        if not DUCK_MIN_M <= bot < _DUCK_CLEAR_M:
            continue
        dx, dz = float(t[1][0]) - at_x, float(t[1][2]) - at_z
        rad = math.hypot(float(t[2][0]), float(t[2][2]))
        if -rad <= dx * sh + dz * ch <= reach_x + rad and abs(dx * ch - dz * sh) <= _STEP_HALF_W_M + rad:
            u_duck = max(u_duck, min(1.0, (_DUCK_CLEAR_M - bot) / (_DUCK_CLEAR_M - DUCK_MIN_M)) * unborne)
    return u_duck


@composer.capability(lambda g, _s, _dt: g.get('_errand') is not None, lambda _g, _s, _dt: (0.0, 0.0))
def ducked(g, s, dt):
    """`(duck_bend, duck_pitch)` rad crouching smoothly under low overhead obstacles (`DUCK_MIN_M.._DUCK_CLEAR_M`)."""
    er = g.get('_errand')
    if er is None:
        g.pop('_way_duck', None)
        return 0.0, 0.0
    _edge, _latent, modal, _se2, _upper = poise_mods()
    st_d = g.get('_way_duck')
    if st_d is None:
        st_d = g['_way_duck'] = [0.0, 0.0]
    unborne = 1.0 - float(g['a'][modal.BORNE])
    u_duck = 0.0
    if er.get('phase') in ('walk', 'door') and unborne > 0.5:
        u_duck = _low_ahead(g, s, u_duck, unborne)
    k_d = min(1.0, dt / _DUCK_TAU_S)
    st_d[0] += k_d * (u_duck * _DUCK_BEND_RAD - st_d[0])
    st_d[1] += k_d * (u_duck * _DUCK_PITCH_RAD - st_d[1])
    return st_d[0], st_d[1]
