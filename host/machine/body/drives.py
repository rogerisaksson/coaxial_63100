"""The robot's drives: coaxial stacks of inverter disc, pancake outrunner and roller wave drive.

    size = drives.of('left_knee')      # (frame, Size)
    drives.kt('left_knee')             # N m/A q-axis joint torque
    drives.peak('left_knee')           # N m peak joint torque
    drives.armature('left_knee')       # kg m^2 reflected inertia
    drives.backdrive('left_knee')      # N m unpowered output drag
    drives.shock('left_knee')          # N m momentary gearbox limit

Each joint has a `Size` (`STACKS`, `JOINTS`), coaxial or rod-driven (`machine.body.linkage`).
"""
import math
from typing import Any

from machine.body import fits, linkage, mechatronics
from machine.body.figure import ANKLE_H, BALL, SCALE, SEGMENTS, SHANK, SOLE_HALF, THIGH, TOE_M
from machine.solver import drivetrain
from motor.pmsm import TORQUE_FACTOR

#: The parts library and the robot's build of it (machine/library, machine/humanoids): the tables below are
#: theirs, read once.
_LIB, _BUILD = mechatronics.library(), mechatronics.robot()
_MAT, _WORLD = mechatronics.materials(), mechatronics.environment()
_PACK = _BUILD['pack']
PACK_V = float(_BUILD.get('pack_v', _PACK['series'] * _PACK['cell_v_min']))


class Size:

    """One stack: its inverter, its outrunner, its gearbox, its envelope; `parts` along its axis
    from its input end, (part, radius m, length m) - of a unit bought with a nose, 'motor' its still
    body and 'gear' its joint's hub (`drivetrain.nosed`)."""

    __slots__ = ('amps', 'kt_motor', 'r', 'kv', 'rotor', 'winding', 'efficiency', 'housing_k_w',
                 'diameter', 'length', 'mass', 'drag', 'shock', 'board', 'parts', 'source',
                 'rated')

    def __init__(self, amps, kt_motor, r, kv, rotor, winding, efficiency, *, housing_k_w,
                 diameter, length, mass, drag, shock, board, parts, source, rated):
        self.amps, self.kt_motor, self.r, self.kv, self.rotor = amps, kt_motor, r, kv, rotor
        self.rated = rated
        self.winding, self.efficiency, self.housing_k_w = winding, efficiency, housing_k_w
        self.diameter, self.length, self.mass, self.source = diameter, length, mass, source
        self.drag, self.shock, self.board, self.parts = drag, shock, board, parts


#: Stacks' parts from `machine/library` and `machine/humanoids`: motor `(can_m, height_m, kg, ohm, peak_nm, rotor)`,
#: gearbox diameter/stiffness, inverter `(disc_m, amps, kg, laminate_k_w, height_m)`, and `[motor, gearbox, inverter]`.
_ROTOR_RING, _KV_REF = float(_MAT['rotor_ring_share']), float(_MAT['kv_ref'])
_RHO_STEEL, _MIN_WALL = float(_MAT['steel_kg_m3']), float(_MAT['min_wall_m'])
_G_STEEL, _ALLOW_STEEL = float(_MAT['solids']['steel'][1]), float(_MAT['solids']['steel'][2])
_CP_WIND = float(_MAT['copper_winding_j_k_kg'])
_H_SLOT, _H_DISC = float(_MAT['slot_w_m2_k']), float(_MAT['disc_w_m2_k'])
_SHELL = _BUILD['shell']
_LIP_M, _FASTENER_SHARE = float(_SHELL['lip_m']), float(_SHELL['fastener_share'])


def wave_box(b_spec):
    """Solved `drivetrain.WaveBox` mechanics for gearbox datasheet `b_spec`."""
    return drivetrain.stated(b_spec, _G_STEEL, _ALLOW_STEEL, _RHO_STEEL, _MIN_WALL)


FRAMES = {k: (m['can_m'], m['height_m'], m['kg'], m['ohm'], m['peak_nm'],
              float(m.get('rotor_kgm2', drivetrain.outrunner_inertia(
                  m['kg'], m['can_m'], m.get('ring_share', _ROTOR_RING), m['kv'], _KV_REF))))
          for k, m in _LIB['motors'].items()}
KV = {k: m['kv'] for k, m in _LIB['motors'].items()}
BOXES = {k: b['diameter_m'] for k, b in _LIB['gearboxes'].items()}
BOX_K = {k: float(b.get('stiffness_nm_rad', wave_box(b).stiffness_nm_rad))
         for k, b in _LIB['gearboxes'].items()}
INVERTERS = {k: (v['disc_m'], v['amps'], v['kg'],
                 float(v.get('laminate_k_w', round(1.0 / (_H_DISC * math.pi * (0.5 * v['disc_m']) ** 2), 1))),
                 v['height_m'])
             for k, v in _LIB['inverters'].items()}
LOOP_HZ = {k: float(v.get('loop_hz', drivetrain.control_rates(v['pwm_hz'])[0]))
           for k, v in _LIB['inverters'].items()}
STACKS = {kind: tuple(stack) for kind, stack in _BUILD['stacks'].items()}
_BOX = _LIB['gearboxes'][STACKS['knee'][1]]
RATIO, BOX_ZETA = _BOX['ratio'], float(_BOX.get('zeta', wave_box(_BOX).zeta))
BACKLASH_DEG = _BOX['backlash_deg']
#: What a build's file may state of its drives: the cooling's share, the play read as rigid, a fifth of the gear's where
#: unsaid, and the winding ahead.
COOLING = float(_BUILD.get('cooling', 1.0))
RIGID_PLAY_DEG = float(_BUILD.get('rigid_play_deg', 0.2 * BACKLASH_DEG))
AHEAD_WIND = float(_BUILD.get('ahead_wind', 0.0))
AHEAD_PLAY = float(_BUILD.get('ahead_play', 0.0))

def _boards():
    """Remote split inverter placements from `[boards]`, stacking twin discs by `height_m + gap_m`."""
    raw, out = _BUILD.get('boards', {}), {}

    def place(k, seen=()):
        if k in out:
            return out[k]
        b = raw[k]
        if 'stack_on' not in b:
            out[k] = (str(b['on']), tuple(float(v) for v in b['at']), str(b['face']))
            return out[k]
        on_k = str(b['stack_on'])
        if on_k not in raw or on_k in seen:
            from machine.errors import MachineError
            raise MachineError('%s: board %s stacks on %s, absent or cyclic' % (mechatronics.ROBOT, k, on_k))
        seg, base, face = place(on_k, seen + (k,))
        ax, sign = 'xyz'.index(face[-1]), (-1.0 if face.startswith('-') else 1.0)
        step = (0.5 * INVERTERS[STACKS[on_k][2]][4] + float(b['gap_m'])
                + 0.5 * INVERTERS[STACKS[k][2]][4])
        out[k] = (seg, tuple(round(v + sign * step, 6) if i == ax else v for i, v in enumerate(base)), face)
        return out[k]

    for k in raw:
        place(k)
    return out


#: Split inverter discs out of their stacks: (segment, offset m in its frame, normal axis).
BOARDS = _boards()
#: How far behind its left one a kind's right board stands along its face (`twin_m`), m: the two share a place on the
#: robot's middle, where a mirror would lay one in the other.
TWINS = {str(k): float(b['twin_m']) for k, b in _BUILD.get('boards', {}).items() if isinstance(b, dict) and 'twin_m' in b}

def flex(joint):
    """rad a N m its gearbox and the structure on to its limb wind up."""
    k = kind(joint)
    return 1.0 / BOX_K[STACKS[k][1]] + _structural()[0][k] * 1e-3


def box(joint):
    return _LIB['gearboxes'][STACKS[kind(joint)][1]]


def play(joint):
    """Half its gearbox's backlash at the joint, rad, through its transmission's lever; none
    undriven."""
    return 0.0 if passive(joint) else math.radians(float(box(joint)['backlash_deg'])) / 2.0 / linkage.lever(joint)


def wind(joint):
    """N m/rad the joint winds up by past its play: its gearbox's and its structure's (`flex`)
    through its lever squared; none undriven."""
    return 0.0 if passive(joint) else linkage.lever(joint) ** 2 / flex(joint)


def series(joint):
    """N m/rad of the spring in series between the joint's drive and the joint (SERIES), at the
    joint; 0 none, and none undriven."""
    return 0.0 if passive(joint) else float(_structural()[1].get(kind(joint), 0.0))


def track(joint):
    """SEA rotor torque-loop gain on `joint`'s series spring (`TRACKS`); 0 none, and none undriven."""
    return 0.0 if passive(joint) else float(_tracks()[1].get(kind(joint), 0.0))


def mesh(joint):
    """The friction in its gearbox's mesh at the joint, N m: the hysteresis loop's half width;
    none undriven."""
    if passive(joint):
        return 0.0
    b = box(joint)
    return float(b.get('friction_share', wave_box(b).friction_share)) * peak(joint)


def zeta(joint):
    """Structural damping ratio of `joint`'s gearbox lobed-ring mesh; none undriven."""
    if passive(joint):
        return 0.0
    b = box(joint)
    return float(b.get('zeta', wave_box(b).zeta))

#: Undriven joints (`passive`): way 1 sprung, way 2 held; `(stiffness, damping, rest)` and toe plate.
WAYS = {k: v['way'] for k, v in _BUILD['passive'].items()}
PASSIVE = {k: (v.get('stiffness'), float(v.get('damping', 0.0)), float(v.get('rest', 0.0)))
           for k, v in _BUILD['passive'].items()}
TOE_K = float(_BUILD['toes'].get(
    'stiffness', round(float(_MAT['solids']['carbon'][0]) * 1e9 * (2.0 * SOLE_HALF)
                       * (SCALE * float(_BUILD['toes']['thick_m'])) ** 3 / (12.0 * TOE_M), 1)))
TOE_LOSS, TOE_REST = float(_BUILD['toes']['loss']), float(_BUILD['toes'].get('rest', 0.0))
TOE_RAD_S = float(_BUILD['toes'].get(
    'rad_s', round(math.sqrt(float(_WORLD['g_m_s2']) * (THIGH + SHANK)) / math.hypot(BALL, ANKLE_H))))


def _stack(kind):
    """A kind's Size from its stack (`STACKS`): its frame's law, its winding (`KV`), its box,
    its inverter in it or apart (`BOARDS`)."""
    frame, box, inverter = STACKS[kind]
    kv = KV[frame]
    rotor, can, kg, ohm, top, inertia = FRAMES[frame]
    # N m an amp of q current, a sine's peak; a phase's ohm, half the pair's:
    # known(a wye's torque constant from its KV, 60 / (2 pi sqrt 3 KV))
    kt = round(TORQUE_FACTOR * 30.0 / (math.pi * math.sqrt(3.0)), 2) / kv
    disc, amps, b_kg, laminate, tall = INVERTERS[inverter]
    b_spec = _LIB['gearboxes'][box]
    wb = wave_box(b_spec)
    box_d = BOXES[box]
    # a wave box in its housing's lips; a unit with a nose as it is bought: its body, then its joint's hub, and
    # what that joint is fitted with (`fits`)
    nosed = 'nose_m' in b_spec
    drums = (fits.drums(b_spec, can + wb.length_share * box_d) if nosed
             else ((rotor / 2.0 + _LIP_M, can), (box_d / 2.0 + _LIP_M, wb.length_share * box_d + 2.0 * _LIP_M)))
    fit_kg = fits.mass(b_spec, drums[1]) if nosed else 0.0
    parts = ((() if kind in BOARDS else (('board', disc / 2.0, tall),))
             + tuple((part,) + drum for part, drum in zip(('motor', 'gear'), drums)))
    return Size(min(amps, top / kt), kt, 0.5 * ohm, kv, inertia,
                (_CP_WIND * kg, 1.0 / (_H_SLOT * math.pi * rotor * can)), float(b_spec['efficiency']),
                housing_k_w=laminate, diameter=2.0 * max(r for _p, r, _l in parts), length=sum(l for _p, _r, l in parts),
                mass=_FASTENER_SHARE * (kg + wb.mass_kg) + fit_kg, drag=wb.drag_nm, shock=wb.shock_nm, board=(b_kg, disc / 2.0),
                parts=parts, source='motor %s %.0f x %.0f mm KV %.0f, box %.0f mm, %.0f A' % (
                    frame, rotor * 1e3, can * 1e3, kv, box_d * 1e3, amps), rated=amps)


_SIZED = {}


def size(kind):
    """A kind's Size, laid once a stack and winding (`_stack`): STACKS and KV are knobs."""
    key = (kind,) + STACKS[kind] + (KV[STACKS[kind][0]],)
    if key not in _SIZED:
        _SIZED[key] = _stack(kind)
    return _SIZED[key]

def _left_joints():
    """{kind: (its segment, that one's parent, the segment's place, its axis, the joint before it there or None)}, the
    left side's and the trunk's."""
    out = {}
    for seg in SEGMENTS:
        if seg[0].startswith('right_'):
            continue
        for idx, (j, ax, _s) in enumerate(seg[2]):
            prev = seg[2][idx - 1][0].replace('left_', '') if idx > 0 else None
            out[j.replace('left_', '')] = (seg[0].replace('left_', ''),
                                           (seg[1] or '').replace('left_', ''), seg[3], ax, prev)
    return out


def _placed(k, m, on, rows):
    """Where the kind `k`'s assembly stands in the frame of `on` by its `[mounts]` entry `m`: as told, at a four-bar's
    crank, a rod's hub, or on its axis; `rows` `_left_joints`."""
    _seg, parent, offset, ax, _prev = rows[k]
    if 'at' in m:
        return tuple(float(v) for v in m['at'])
    if 'z_m' in m:
        cx, cy = linkage.PLANAR[k][0]
        return cx, cy, float(m['z_m'])
    if 'x_m' in m:
        up, ahead = linkage.RODS[k][0][:2]
        _r_seg, r_par, r_off, *_ = rows[linkage.ROD_AT[k][0]]
        piv = r_off if on == r_par else (0.0, 0.0, 0.0)
        return float(m['x_m']), round(up + piv[1] + float(m.get('dy_m', 0.0)), 6), round(piv[2] + ahead, 6)
    piv = offset if on == parent else (0.0, 0.0, 0.0)
    idx = 'xyz'.index(ax)
    return tuple(round(v + (float(m.get('along_m', 0.0)) if i == idx else 0.0), 6) for i, v in enumerate(piv))


def _mounts():
    """Drive assembly mounts derived from `figure.SEGMENTS`, `linkage` and `[mounts]`."""
    raw, out, rows = _BUILD.get('mounts', {}), {}, _left_joints()
    for k in STACKS:
        _seg, parent, _offset, _ax, prev = rows[k]
        if k not in raw:
            out[k] = (prev, (0.0, 0.0, 0.0)) if prev else None
            continue
        m = raw[k]
        on = str(m.get('on') or raw.get(linkage.ROD_AT.get(k, (k,))[0], {}).get('on', parent))
        out[k] = (on, _placed(k, m, on, rows)) + ((str(m['face']),) if 'face' in m else ())
    return out


#: Where each joint's stack sits: None on its own axis, else (segment, offset m[, face]).
JOINTS = _mounts()

#: Each stopped kind's travel, (low, high) deg: mechanical stops (`[stops]`) and linkage dead centres.
TRAVEL = {**{k: (float(s[0]), float(s[1])) for k, s in _BUILD.get('stops', {}).items()},
          **{k: p[7] for k, p in linkage.PLANAR.items()},
          **{k: r[1] for k, r in linkage.RODS.items() if k in linkage.PAIRS},
          **{v: (-linkage.ROLLED[k], linkage.ROLLED[k]) for k, v in linkage.PAIRS.items()}}


def kind(joint):
    """A joint's kind: its name after the side."""
    return joint.split('_', 1)[1] if joint.startswith(('left_', 'right_')) else joint


#: RS-485 8N1 bits/char, lockstep header and drive-slot bytes, wire share, and pendulum factor.
UART_8N1_BITS, LOCKSTEP_HEADER_BYTES, LOCKSTEP_SLOT_BYTES, WIRE_SHARE, LAW_PENDULUM_FACTOR = 10.0, 9, 27, 0.35, 100.0


def _bus_timing():
    bus = _BUILD['bus']
    baud, turn_s = float(bus['baud']), float(bus['turn_s'])
    n_drv = max(1, sum(1 for s in SEGMENTS if s[0] in ('left_thigh', 'left_shank', 'left_foot', 'left_toes')
                       for j, *_ in s[2] if kind(j) not in WAYS))
    wire_s = UART_8N1_BITS * (LOCKSTEP_HEADER_BYTES + LOCKSTEP_SLOT_BYTES * n_drv) / baud + n_drv * turn_s
    hz = float(bus.get('bus_hz', round(WIRE_SHARE / wire_s, -2)))
    w_p = LAW_PENDULUM_FACTOR * math.sqrt(float(_WORLD['g_m_s2']) * SCALE / (THIGH + SHANK + ANKLE_H))
    return hz, int(bus.get('law_div', max(1, round(hz / w_p))))


BUS_HZ, LAW_DIV = _bus_timing()


def travel(joint):
    """The joint's travel, (low, high) deg (`TRAVEL`); None where it turns on."""
    return TRAVEL.get(kind(joint))


def of(joint):
    """(frame, Size) of a joint's drive."""
    k = kind(joint)
    return STACKS[k][0], size(k)


def output(joint):
    """(axis letter, end) where `JOINTS` lays its drum - its gearbox's end +1 or -1 along it -,
    else None: on its joint's own axis, the end toward +."""
    where = JOINTS[kind(joint)]
    if where is None or len(where) < 3:
        return None
    return where[2][-1], -1.0 if where[2].startswith('-') else 1.0


def toward(joint, letter):
    """+1 or -1 along `letter`, its drum's axis, toward its gearbox's end: `output`'s, the right
    side's x mirrored."""
    end = (output(joint) or (letter, 1.0))[1]
    return -end if letter == 'x' and joint.startswith('right_') else end


def outlet(joint):
    """(segment, point) its output turns about, as `mount`: its drum's centre, or past its
    gearbox's end, a pitch radius over its bevel pair (`linkage.BEVELS`)."""
    where, laid = mount(joint), output(joint)
    if where is None or laid is None or kind(joint) not in linkage.BEVELS:
        return where
    (seg, at), (letter, end) = where, laid
    i = 'xyz'.index(letter)
    reach = length(joint) / 2.0 + linkage.BEVEL_T / 2.0 + linkage.BEVELS[kind(joint)]
    return seg, tuple(v + end * reach if k == i else v for k, v in enumerate(at))


def pivot(joint):
    """The joint's centre in the frame its drive rides (`mount`): its segment's place on its
    parent, or the frame's origin."""
    from machine.body.figure import SEGMENTS
    where = mount(joint)
    seg = next(s for s in SEGMENTS if joint in [j for j, *_ in s[2]])
    return seg[3] if where is None or where[0] == seg[1] else (0.0, 0.0, 0.0)


def mount(joint):
    """Where a joint's assembly sits: None on its axis, else (segment, offset) - its own side's,
    the right's x mirrored; the pelvis and the trunk have none."""
    where = JOINTS[kind(joint)]
    if where is None:
        return None
    side = joint[:-len(kind(joint))]
    segment, (x, y, z) = where[:2]
    unsided = segment in ('pelvis', 'torso', 'neck', 'head')
    return (segment if unsided else side + segment), (-x if side == 'right_' else x, y, z)


def ratio(joint, deg=None):
    """The joint's total ratio at rest - its gearbox's through its transmission's (`linkage`) -,
    or at `deg` along its rod's or four-bar's stroke."""
    k = kind(joint)
    total = float(_LIB['gearboxes'][STACKS[k][1]]['ratio']) * linkage.lever(joint)
    if deg is None or (k not in linkage.RODS and k not in linkage.PLANAR):
        return total
    return total * linkage.lever(joint, deg) / linkage.lever(joint)


def motors(joint):
    """The drives turning it: a parallel pair's joint 2 (`linkage.PAIRS`), each through its own
    rod - its torque, the inertia and the drag it carries theirs together -, else 1."""
    k = kind(joint)
    return 2 if k in linkage.PAIRS or k in linkage.PAIRS.values() else 1


def emf(joint):
    """The drive's motor's back-EMF through its size's ratio, V a rad/s of the joint: p lambda N."""
    s = of(joint)[1]
    return s.kt_motor / TORQUE_FACTOR * ratio(joint)


def kt(joint):
    """Joint torque an amp of q current in each of its drives, N m/A."""
    s = of(joint)[1]
    return (motors(joint) * s.kt_motor * ratio(joint) * s.efficiency
            * (linkage.BEVEL_EFF if kind(joint) in linkage.BEVELS else 1.0))


def length(joint):
    """The drive's stack's length, m."""
    return of(joint)[1].length


def mass(joint):
    """The drive's stack's mass, kg, its inverter apart (`board`)."""
    return of(joint)[1].mass


def along(joint):
    """[(part, radius m, centre m, length m)] of its stack, its centre along its axis from the
    stack's middle toward its gearbox's end."""
    s, at, out = of(joint)[1], -of(joint)[1].length / 2.0, []
    for part, radius, long in s.parts:
        out.append((part, radius, at + long / 2.0, long))
        at += long
    return out


def board(joint):
    """(segment, offset, kg, radius, axis) of its board: BOARDS', its side's, else None - with
    its drive."""
    where = BOARDS.get(kind(joint))
    if where is None:
        return None
    side = joint[:-len(kind(joint))]
    x, y, z = where[1]
    at = [-x if side == 'right_' else x, y, z]
    if side == 'right_' and kind(joint) in TWINS:
        at['xyz'.index(where[2][-1])] -= (-1.0 if where[2].startswith('-') else 1.0) * TWINS[kind(joint)]
    seg = where[0] if where[0] in ('pelvis', 'torso', 'neck', 'head') else side + where[0]
    return (seg, tuple(at)) + of(joint)[1].board + (where[2],)


def tall(joint):
    """The drive's board's height with its parts, m."""
    return INVERTERS[STACKS[kind(joint)][2]][4]


def boards():
    """{joint: its board apart (`board`)}, both sides'."""
    from machine.body.figure import JOINTS
    return {j: b for j in JOINTS if not passive(j) and (b := board(j)) is not None}


def r_ohm(joint):
    """The winding's copper watts an amp squared (1.5 r), ohm."""
    return TORQUE_FACTOR * of(joint)[1].r


def peak(joint):
    """The joint torque at the board's amps, N m, no more than its gearbox takes momentarily (`shock`): its
    stack's weakest part."""
    return min(kt(joint) * of(joint)[1].amps, shock(joint))


def wep_scale(joint):
    """Stator tooth-saturation torque gain sqrt(I_board / I_linear) from linear knee to board ceiling."""
    if passive(joint):
        return 1.0
    s = of(joint)[1]
    return min(math.sqrt(s.rated / s.amps), taken(joint) / peak(joint))


def slew(joint):
    """The drive's torque's fastest slew, N m/s: its peak through its board's current loop, first order at
    its bandwidth (`LOOP_HZ`)."""
    return peak(joint) * 2.0 * math.pi * LOOP_HZ[STACKS[kind(joint)][2]]


def jerk(joint):
    """The drive's joint's fastest angular jerk, rad/s^3: its torque's slew over its rotor's inertia
    through its box, unloaded (`armature`)."""
    return slew(joint) / armature(joint)


def passive(joint):
    """(stiffness N m/rad - None held -, damping N m s/rad, rest deg) of a joint with no drive
    (`WAYS`), else None."""
    way = WAYS.get(kind(joint), 0.0)
    if not way:
        return None
    stiffness, damping, rest = ((TOE_K, TOE_LOSS * TOE_K / TOE_RAD_S, TOE_REST) if kind(joint) == 'foot'
                                else PASSIVE.get(kind(joint), (None, 0.0, 0.0)))
    return (stiffness if way == 1.0 else None), damping, rest


def armature(joint):
    """The rotor's and the gearbox's inertia as the joint feels them, kg m^2; none undriven."""
    if passive(joint):
        return 0.0
    b = box(joint)
    j_share = float(b.get('input_j_share', wave_box(b).input_j_share))
    return motors(joint) * (1.0 + j_share) * of(joint)[1].rotor * ratio(joint) ** 2


def backdrive(joint):
    """The torque that turns the joint by its output, unpowered: its gearbox's drag through its
    ratio, N m; none undriven."""
    return 0.0 if passive(joint) else motors(joint) * of(joint)[1].drag * ratio(joint)


def shock(joint):
    """The torque its gearbox takes momentarily, at the joint through its transmission, N m."""
    return motors(joint) * of(joint)[1].shock * linkage.lever(joint)


def taken(joint):
    """The most its drive is asked, N m: its gearbox's momentary torque where its maker states it."""
    return shock(joint) if 'shock_nm' in box(joint) else math.inf


def speed(joint):
    """The joint's speed at PACK_V with no load, deg/s."""
    return of(joint)[1].kv * PACK_V * 6.0 / ratio(joint)


_structural_held = None
_tracks_held = None


def _structural():
    global _structural_held
    if _structural_held is None:
        from machine.body import structural
        wind_map = dict(_BUILD['wind']) if 'wind' in _BUILD else structural.wind_mrad()
        ser_map = ({k: v for k, v in _BUILD['series'].items() if k != 'track'}
                   if 'series' in _BUILD else structural.leaf_series(_BUILD.get('leaf')))
        _structural_held = (wind_map, ser_map)
    return _structural_held


def _tracks():
    global _tracks_held
    if _tracks_held is None:
        from machine.body import compile as _compile, structural
        wind_map, ser_map = _structural()
        if 'series' in _BUILD:
            trk = float(_BUILD['series'].get('track', 0.0))
            trk_map = {k: trk for k in ser_map}
        else:
            st = _compile.subtrees()
            def wind_fn(j):
                lev = linkage.lever(j)
                return (lev * lev) / (1.0 / BOX_K[STACKS[kind(j)][1]] + wind_map[kind(j)] * 1e-3)
            from machine.body import looped
            rows = looped.table(st)
            need = {k: rows[k][4]['stance'] for k in ser_map if k in rows and 'stance' in rows[k][4]}
            trk_map = structural.leaf_tracks(ser_map, armature, wind_fn=wind_fn, k_grav=st['weight'] * st['h0'],
                                             k_need=need)
            trk = float(trk_map.get('ankle', 0.0))
        _tracks_held = (trk, trk_map)
    return _tracks_held


def __getattr__(name: str) -> Any:
    if name in ('WIND', 'SERIES'):
        return _structural()[('WIND', 'SERIES').index(name)]
    if name in ('TRACK', 'TRACKS'):
        return _tracks()[('TRACK', 'TRACKS').index(name)]
    raise AttributeError(name)
