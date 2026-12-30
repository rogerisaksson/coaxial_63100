"""The robot's body's one edge: what a robot of its build reads of the world, what its drives are told.

    y = edge.laid(world)                 # (SENSED,), its layout once
    edge.felt(world, y)                  # the robot's pelvis's IMU and its joints' encoders, every pass
    edge.read(world, y)                  # and its soles' loads and its segments' contacts (`contacted`)
    edge.drive(world, joints, target=, feed=, kp=, limit=)    # its boards told, the next pass
    edge.noise(world, LINE_BER); edge.burst(world, 'left_leg', 8)   # its buses' line, a test's burst
    edge.held(world, passes)             # BusFault past `passes` setpoints refused in a row
    edge.off(world)                      # its drives off

The robot's law reads this array alone - an IMU on its pelvis (its turn as a rotation vector, its spin
and its specific force, its own frame), each joint's angle and rate and each motor's angle through its
gearbox, each drive's torque, each sole's load cell, each segment's skin: the force on it of whatever it
touches that is not the robot, in its own frame -, each insole's centre of pressure, never the world's state;
and writes the robot's drives' setpoints, feed, stiffness and clamps alone (test_structure).
"""
import ctypes
import functools
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import blas, libm
from machine.body import compile as _compile, peripherals
from machine.body.figure import BALL, HEEL, JOINTS, SEGMENTS
from machine.carried import carrying

_bus = peripherals.bus()
G = np.array([0.0, -_compile.G_M_S2, 0.0])
J = len(JOINTS)
#: The robot's segments with skin, `SEGMENTS`' order.
SKIN = tuple(seg[0] for seg in SEGMENTS)
#: The robot's soles' segments, each with an insole: (left foot, left toes, right foot, right toes).
INSOLES = ('left_foot', 'left_toes', 'right_foot', 'right_toes')
#: A foot's insole's cells: its heel's half and its ball's, split at the sole's middle.
FEET, MIDDLE_M = ('left_foot', 'right_foot'), 0.5 * (BALL - HEEL)
#: The array: the IMU's turn (w, x, y, z, world from pelvis), spin (rad/s) and specific force
#: (m/s^2), its frame; each joint's angle (rad) and rate (rad/s), each motor's angle seen through
#: its gearbox (rad); each sole's load (N); each segment's touch (N, its frame); each insole's
#: centre of pressure (m, its segment's frame) and its load (N); each foot's heel and ball cell's
#: load (N); where on each segment its touch is, its centre (m, its frame); each joint's drive's
#: torque as its current says it (N m, kt i through its box); the robot's boards' DC link (V); how much more
#: what bears each segment gives than its floor (s^2, its contacts' soft compliance by their force
#: past the floor's: a foam's 5.4e-3, a floor's and a chair's none).
QUAT, GYRO, ACCEL = slice(0, 4), slice(4, 7), slice(7, 10)
Q, QD, QM = (slice(10 + k * J, 10 + (k + 1) * J) for k in range(3))
LOAD = slice(10 + 3 * J, 12 + 3 * J)
TOUCH = slice(12 + 3 * J, 12 + 3 * J + 3 * len(SKIN))
COP = slice(TOUCH.stop, TOUCH.stop + 3 * len(INSOLES))
PRESS = slice(COP.stop, COP.stop + len(INSOLES))
CELLS = slice(PRESS.stop, PRESS.stop + 2 * len(FEET))
AT = slice(CELLS.stop, CELLS.stop + 3 * len(SKIN))
TAU = slice(AT.stop, AT.stop + J)
LINK = slice(TAU.stop, TAU.stop + 1)
#: Each segment's support's give: the solver's impedance R on its contacts' normal rows (a_n = a_ref - R f_n), force-
#: weighted, m/s^2 a N - one law on a chair and a bed (the foam's softness is in a_ref, its force building as the
#: robot sinks); a chair's is small, never none (machine.senses.borne.read, machine.stack.chain_qp.level1).
GIVE = slice(LINK.stop, LINK.stop + len(SKIN))
#: Each segment's touch's normal, its frame: the way its support pushes it, force-weighted over its contacts (unit
#: where one touches, 0 where none; the robot's skin's own estimate, the capsule's radial at the touch, stands in
#: where it has none - a fist's capsule normal on a seat read 49 of 50 N across, the robot's pelvis's on a bed 111
#: across on 84 up).
NORMAL = slice(GIVE.stop, GIVE.stop + 3 * len(SKIN))
SENSED = NORMAL.stop
TOUCHED_N = float(peripherals.world()['touched_n'])


def laid(world):
    """The robot's array for `world`, read: and the world's ids it reads by, kept on the world."""
    m = world.model
    robot_own = np.array([rooted(m, b, world.pelvis) for b in range(m.nbody)])
    world.skin = np.full(m.nbody, -1, int)
    for k, name in enumerate(SKIN):
        world.skin[m.body(name).id] = k
    world.skin_bodies = np.array([m.body(name).id for name in SKIN])
    world.robot_own = robot_own
    world.insole = np.full(m.nbody, -1, int)
    for k, name in enumerate(INSOLES):
        world.insole[m.body(name).id] = k
    world.foot = np.full(m.nbody, -1, int)
    for k, name in enumerate(FEET):
        world.foot[m.body(name).id] = k
    from tools.cores import wbc as cores
    kept = {'gb': np.ascontiguousarray(m.geom_bodyid, dtype=np.int32),
            'robot_own': np.ascontiguousarray(robot_own, dtype=np.bool_),
            'sole_side': np.array([int(s[1]) if s.any() else -1 for s in world.soles], dtype=np.int32),
            'insole': np.ascontiguousarray(world.insole, dtype=np.int32),
            'foot': np.ascontiguousarray(world.foot, dtype=np.int32),
            'skin': np.ascontiguousarray(world.skin, dtype=np.int32),
            'loads': np.zeros(2), 'touch': np.zeros((len(SKIN), 3)), 'pressed': np.zeros(len(INSOLES)),
            'at': np.zeros((len(INSOLES), 3)), 'cells': np.zeros(2 * len(FEET)), 'felt_n': np.zeros(len(SKIN)),
            'felt_at': np.zeros((len(SKIN), 3)), 'felt_give': np.zeros(len(SKIN)), 'felt_nrm': np.zeros((len(SKIN), 3))}
    c = cores.Contacts(nbody=m.nbody, nskin=len(SKIN), ninsoles=len(INSOLES), nfeet=len(FEET), middle_m=MIDDLE_M)
    for name in ('gb', 'sole_side', 'insole', 'foot', 'skin'):
        setattr(c, name, cores.pointer(kept[name], np.int32))
    c.robot_own = cores.pointer(kept['robot_own'], np.bool_)
    for name, a in (('xmat', world.data.xmat), ('xpos', world.data.xpos)):
        setattr(c, name, cores.pointer(a))
    for name in ('loads', 'touch', 'pressed', 'at', 'cells', 'felt_n', 'felt_at', 'felt_give', 'felt_nrm'):
        setattr(c, name, cores.pointer(kept[name]))
    #: The contacts' bins and the C that fills them off MuJoCo's data (wbc_world_contacted, wbc_pass.c), the
    #: contacts' layout laid at the first contact.
    lib = cores.library()
    cores.held('wbc_contacts_t', lib.wbh_pass_contacts_laid, cores.PASS_LAID['contacts'], ctypes.byref(c))
    world.contacts = (c, kept, lib.wbh_world_contacted, lib.wbh_pass_sensed)
    world._contacts_ref = (c, ctypes.byref(c), cores.address)
    return read(world, np.zeros(SENSED))


def rooted(m, body, pelvis):
    while body > 0:
        if body == pelvis:
            return True
        body = m.body_parentid[body]
    return False


def felt(world, y):
    """`y`'s IMU, encoders and drives' torques as the world stands now (wbc_pass.c, on the world's laid pass)."""
    _read()(ctypes.byref(world.passing), _cores().address(y), QUAT.start, GYRO.start, ACCEL.start, Q.start, QD.start,
            QM.start)
    np.divide(world.motor, world.trim, out=y[TAU])
    y[LINK] = world.link['v']
    # On native:// boards the attitude is the pelvis board's BNO085's, read over the axis bus (`NativeBody.felt`).
    return y if getattr(world, 'native_body', None) is None else world.native_body.felt(y)


@functools.cache
def _read():
    """The C read, bound once."""
    return _cores().library().wbh_pass_felt


def layout(c, con):
    """The contacts' layout on `c` (wbc_contacts_t), laid at their first: a contact's bytes, its
    fields' offsets from its place."""
    if not c.stride:
        base = con.pos.ctypes.data
        c.stride, c.off_geom, c.off_frame = con.pos.strides[0], con.geom.ctypes.data - base, con.frame.ctypes.data - base
        c.off_dim, c.off_efc = con.dim.ctypes.data - base, con.efc_address.ctypes.data - base
        c.off_friction = con.friction.ctypes.data - base


def read(world, y):
    """`y` whole: the IMU and encoders (`felt`), the robot's soles' loads, its segments' touch and
    where on each it is (`contacted`)."""
    felt(world, y)
    return contacted(world, y)


def _pushed(kept, world, d):
    """What pushes on the robot's skin outside its contacts, felt on each body as they are."""
    touch, felt_n, felt_at = kept['touch'], kept['felt_n'], kept['felt_at']
    sb = world.skin_bodies
    hands = d.xfrc_applied[sb, :3]
    for k, body in enumerate(sb):
        hand = hands[k]
        if hand[0] != 0.0 or hand[1] != 0.0 or hand[2] != 0.0:
            hn = float(blas.norm(hand))
            rm_t = d.xmat[body].reshape(3, 3).T
            touch[k] += blas.mm(rm_t, hand)
            felt_n[k] += hn
            felt_at[k] += blas.mm(hn * rm_t, d.xipos[body] - d.xpos[body])


def contacted(world, y):
    """`y`'s soles' loads, the robot's segments' touch and where on each it is, as the world stands now."""
    d = world.data
    c, kept, contacts, sensed = world.contacts
    ref = getattr(world, '_contacts_ref', None)
    if ref is None or ref[0] is not c:
        ref = world._contacts_ref = (c, ctypes.byref(c), _cores().address)
    _c0, c_ref, addr = ref
    # the contacts between a body of the robot's own and one not, in C off MuJoCo's data: each's force its rows of
    # the solver's (the cone elliptic, `mjcf.CONE`), a bin a segment in the contacts' order - its contacts', forces'
    # and impedances' views made here each law pass, and its shoves sought in numpy, were 30 of the robot's read's
    # 38 us. A shove is a hand on the robot: what the world applies to its bodies, its skin feels -
    # at their centres of mass, where the world applies it
    if contacts(d._address, c_ref) and d.xfrc_applied.any():
        _pushed(kept, world, d)
    sensed(c_ref, addr(y), LOAD.start, TOUCH.start, PRESS.start, COP.start, CELLS.start, AT.start,
           GIVE.start, NORMAL.start)
    return y


_contacted = contacted


def contacts_into(world, y):
    """`y`'s contact slices read without advancing the law's read stream (a wear ring's non-law pass)."""
    return _contacted(world, y)


def touched(y):
    """(SKIN,) each segment's touch, N."""
    return np.linalg.norm(y[TOUCH].reshape(-1, 3), axis=1)


def tilt(y, tip):
    """The robot's pelvis's lean off the way it stands, tipped `tip` rad ahead, as its IMU has it, deg."""
    q = y[QUAT]
    up = (libm.cos(tip) * (1.0 - 2.0 * float(q[1] * q[1] + q[3] * q[3]))
          - libm.sin(tip) * (2.0 * float(q[2] * q[3] - q[0] * q[1])))
    return math.degrees(libm.arccos(max(-1.0, min(1.0, up))))


def yaw(y):
    """The robot's pelvis's turn about up as its IMU has it, rad."""
    q = y[QUAT]
    return 2.0 * libm.arctan2(float(q[2]), float(q[0]))


BAUD = _bus['baud']
LINE_BER = _bus['line_ber']
LIMBS = (
    ('axis', ('spine', 'spine_roll', 'waist', 'neck', 'head')),
    ('left_arm', ('left_shoulder_roll', 'left_shoulder', 'left_elbow', 'left_wrist', 'left_gripper')),
    ('left_leg', ('left_hip_yaw', 'left_hip_roll', 'left_hip', 'left_knee', 'left_ankle', 'left_ankle_roll', 'left_foot')),
    ('right_arm', ('right_shoulder_roll', 'right_shoulder', 'right_elbow', 'right_wrist', 'right_gripper')),
    ('right_leg', ('right_hip_yaw', 'right_hip_roll', 'right_hip', 'right_knee', 'right_ankle', 'right_ankle_roll', 'right_foot')),
)


class LimbBus:

    """One extremity's 10 Mbit/s RS485 Modbus RTU SIL bus: commands cross as CRC-16/MODBUS frames
    into its SIL coaxial_63100 boards (`modbus_rtu.c`, `modbus_slave.c`) and can only address the
    boards wired to this extremity."""

    def __init__(self, link, name, joints, lib, baud=BAUD):
        self.link, self.name, self.joints, self.baud = int(link), name, tuple(joints), int(baud)
        self.indices = np.array([JOINTS.index(j) for j in self.joints], dtype=np.int32)
        self._lib = lib
        self._counts = np.zeros(5, dtype=np.uint64)
        self._health = np.zeros(7, dtype=np.float64)
        self._wire = ctypes.c_double(0.0)

    def _pull(self):
        self._lib.wbh_sil_stats(self.link, _cores().address(self._counts), ctypes.byref(self._wire))

    def _pull_health(self):
        self._lib.wbh_sil_health(self.link, _cores().address(self._health))
        return self._health

    def stats(self):
        """(frames, comm_errors, tx_bytes, stale) at once: one read of its counts (the robot's page's state,
        `page.state`)."""
        self._pull()
        c = self._counts
        return int(c[1]), int(c[2]), int(c[0]), int(c[4])

    @property
    def tx_bytes(self):
        self._pull()
        return int(self._counts[0])

    @property
    def frames(self):
        self._pull()
        return int(self._counts[1])

    @property
    def stale(self):
        """Setpoint frames refused in a row, now."""
        self._pull()
        return int(self._counts[4])

    @property
    def comm_errors(self):
        """Frames its boards refused, each once."""
        self._pull()
        return int(self._counts[2])

    @property
    def wire_s(self):
        self._pull()
        return float(self._wire.value)

    @property
    def length_m(self):
        return float(self._pull_health()[0])

    @property
    def z_eff_ohm(self):
        return float(self._pull_health()[1])

    @property
    def prop_s(self):
        return float(self._pull_health()[2])

    @property
    def gamma(self):
        return float(self._pull_health()[3])

    @property
    def v_eye_nom(self):
        return float(self._pull_health()[4])

    @property
    def v_eye(self):
        return float(self._pull_health()[5])

    @property
    def cm_v(self):
        return float(self._pull_health()[6])


@functools.cache
def _cores():
    """`tools.cores.wbc`, imported on first use."""
    from tools.cores import wbc
    return wbc


def buses(world):
    """The robot's world's extremity buses (`LIMBS`), their SIL boards laid at the first ask."""
    laid = getattr(world, 'limb_buses', None)
    if laid is None:
        from machine.body import cables
        lib = _cores().library()
        counts = np.array([len(jnts) for _, jnts in LIMBS], dtype=np.int32)
        flat = np.array([JOINTS.index(j) for _, jnts in LIMBS for j in jnts], dtype=np.int32)
        lib.wbh_sil_init(ctypes.byref(world.passing), len(LIMBS), counts.ctypes.data, flat.ctypes.data)
        for k, spec in enumerate(cables.rs485_buses()):
            lib.wbh_sil_line(k, spec['length_m'], spec['z0_ohm'], spec['z_eff_ohm'], spec['prop_s'],
                             spec['r_ac_ohm_m'], spec['l_h_m'], spec['c_f_m'], spec['node_c_f'],
                             spec['term_ohm'], spec['v_launch'], spec['cm_min_v'], spec['cm_max_v'],
                             spec['v_th'], spec['m_xtalk_h'], spec['gamma_stub'])
        laid = world.limb_buses = tuple(LimbBus(k, name, jnts, lib) for k, (name, jnts) in enumerate(LIMBS))
        world._sil_drive = lib.wbh_sil_drive
        world._idx_cache = {}
    return laid


def _c_arr(arr):
    """(`arr` laid contiguous in doubles, its address), (None, None) for none."""
    if arr is None:
        return None, None
    a = arr if (isinstance(arr, np.ndarray) and arr.dtype == np.float64 and arr.flags.c_contiguous) else np.ascontiguousarray(arr, dtype=np.float64)
    return a, _cores().address(a)


def _drives_kept(cache, joints, is_arr, key):
    """The drives `joints` names as C reads them, laid once and kept."""
    if len(cache) >= 64:
        cache.clear()
    idx = np.ascontiguousarray(joints, dtype=np.int32)
    hit = cache[key] = (joints if is_arr else None, idx, len(idx), _cores().address(idx))
    return hit


def drive(world, joints, target=None, feed=None, kp=None, limit=None):
    """The robot's SIL boards told for the next pass over each extremity's 10 Mbit/s RS485 Modbus RTU bus
    (`LIMBS`), each at `joints` (indices of JOINTS): their setpoints (rad), torques fed forward
    (N m), stiffness (N m/rad) and clamps (N m)."""
    buses(world)
    cache = world._idx_cache
    is_arr = isinstance(joints, np.ndarray)
    key = id(joints) if is_arr else tuple(joints)
    hit = cache.get(key)
    if hit is None or (is_arr and hit[0] is not joints):
        hit = _drives_kept(cache, joints, is_arr, key)
    _ref, _idx, n_idx, idx_addr = hit
    _t_a, t_p = _c_arr(target)
    _f_a, f_p = _c_arr(feed)
    _k_a, k_p = _c_arr(kp)
    _l_a, l_p = _c_arr(limit)
    p_ref = getattr(world, '_passing_ref', None)
    if p_ref is None:
        p_ref = world._passing_ref = ctypes.byref(world.passing)
    world._sil_drive(p_ref, n_idx, idx_addr, t_p, f_p, k_p, l_p)


def bound(world, joints, target=None, feed=None, kp=None, limit=None):
    """`drive` laid once on these arrays - each contiguous float64, written in place pass to pass -: a call of no
    arguments, the robot's buses' pointers and the joints' indices laid with it; None where one is not so laid (its
    pointer would be a copy's). Found and checked each pass by `drive`, the robot's boards' told setpoints took 14
    us of its 32."""
    buses(world)
    arrays = (target, feed, kp, limit)
    if any(a is not None and not (isinstance(a, np.ndarray) and a.dtype == np.float64 and a.flags.c_contiguous)
           for a in arrays):
        return None
    idx = np.ascontiguousarray(joints, dtype=np.int32)
    drive_ = functools.partial(world._sil_drive, ctypes.byref(world.passing), len(idx), _cores().address(idx),
                               *(None if a is None else _cores().address(a) for a in arrays))

    def told():
        drive_()
    return carrying(told, kept=(idx,) + arrays)     # what its pointers point at, alive while it is


def noise(world, ber, seed=1):
    """The robot's buses' line flipping a bit at `ber` (LINE_BER on a run), drawn from `seed`."""
    buses(world)
    _cores().library().wbh_sil_noise(float(ber), int(seed))


def burst(world, bus, frames):
    """The next `frames` frames on `bus` (a LIMBS name) corrupted: a test's fault."""
    buses(world)
    _cores().library().wbh_sil_burst([name for name, _j in LIMBS].index(bus), int(frames))


def terminate(world, bus, ohm):
    """Set RS-485 termination resistance (ohm) on `bus` (120 nominal, 1e9 open, 0 short)."""
    buses(world)
    _cores().library().wbh_sil_terminate([name for name, _j in LIMBS].index(bus), float(ohm))


def couple(world, cm_v, i_limb, dt):
    """Couple DC-bus return-path common-mode voltages and limb trunk currents onto SIL RS-485 buses."""
    if getattr(world, 'limb_buses', None) is None:
        return
    lib = _cores().library()
    p_ref = getattr(world, '_passing_ref', None)
    if p_ref is None:
        p_ref = world._passing_ref = ctypes.byref(world.passing)
    for k in range(len(LIMBS)):
        lib.wbh_sil_couple(p_ref, k, float(cm_v[k]), float(i_limb[k]), float(dt))


_stalest_held = None


def held(world, passes):
    """The robot's buses still steering it: BusFault where one's setpoints were refused more than
    `passes` in a row - a fault no longer sporadic."""
    global _stalest_held
    st = _stalest_held
    if st is None:
        st = _stalest_held = _stalest()
    hit = st[2](st[3], passes) if st[2] is not None else None
    if hit is not None:
        from machine.errors import BusFault
        raise BusFault('%s: %d setpoints refused in a row, past the robot\'s horizon: drives off' % (LIMBS[hit[1]][0], hit[0]))
    if st[2] is not None:
        return
    run = st[0]()
    if run > passes:
        from machine.errors import BusFault
        raise BusFault('%s: %d setpoints refused in a row, past the robot\'s horizon: drives off' % (LIMBS[st[1].value][0], run))


@functools.cache
def _stalest():
    """The robot's buses' longest run refused read (wbc_sil_stalest), bound once to the int its bus goes in:
    built and imported each pass, the robot's check was 3.9 us of it."""
    from tools.cores import quick
    at = ctypes.c_int(-1)
    fn = _cores().library().wbh_sil_stalest
    q = quick.module()
    fp = ctypes.cast(fn, ctypes.c_void_p).value if q is not None else 0
    return functools.partial(fn, ctypes.byref(at)), at, (None if q is None else q.stalest), fp


def off(world):
    """The robot's drives off: every board's clamp at zero."""
    buses(world)
    _cores().library().wbh_sil_off(ctypes.byref(world.passing))
