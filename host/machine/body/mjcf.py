"""The robot's figure as MuJoCo's XML: segments, a motor a joint, contacts, clothes, what hangs loose.

The world steps it (`machine.world.physics`). As built, each guard over the robot's tubes meets the floor and
the robot's own segments in flat boxes (`machine.body.guards`), its foam giving over its depth as a pad's gel
over its own.
"""
import math

from machine import libm_bound
from machine.body import build, drives, figure, guards, peripherals, peripherals_cfg as _c, skeleton, squatted
from machine.world import floor, hands, room
from machine.body.drives import kind
from machine.body.figure import HAIR_AT, HEM_AT, JOINTS, MASS_KG, SEGMENTS, contacts as undersides

_mj = peripherals.mujoco()
_J_IDX = {j: i for i, j in enumerate(JOINTS)}
HELD_DEG = float(_mj['held_deg_default'])

#: Pelvis weld stand height and stiffness time constant for system identification (`peripherals.mujoco`).
STAND, STAND_M = 0.0, float(_mj['stand_m'])
_STAND_SOLREF_S = float(_mj['stand_solref_s'])

#: Friction cone, tangential-to-normal impedance ratio, gravity and joint damping (`peripherals.mujoco`).
CONE, IMPRATIO = str(_mj['cone']), float(_mj['impratio'])
_GRAVITY, _JOINT_DAMP = float(_mj['gravity']), float(_mj['joint_damping'])

#: Garment sliding friction, padding compliance, loose hem/hair pendulums and lace tendon (`peripherals.mujoco`).
CLOTH = dict(_mj['cloth'])
CLOTH_GIVE_M = float(_mj['cloth_give_m'])
HEM_M, HEM_KG, HEM_K, HEM_D, HEM_FORE_DEG, HEM_BACK_DEG, HEM_SIDE_DEG = _mj['hem']
HEM_STOP_S = _STAND_SOLREF_S
HEMS = tuple('%s_hem_%s' % (side, axis) for side in ('left', 'right') for axis in 'xz')

HAIR_M, HAIR_KG, HAIR_K, HAIR_D, HAIR_DEG, HAIR_IN_DEG, HAIR_SIDE_DEG = _mj['hair']
HAIRS = ('hair_x', 'hair_z')

#: What hangs loose on the robot: the hinges `World.loose` reads.
LOOSE = HEMS + HAIRS

#: Contact bitmasks: 2 meets the floor's 1, 4 the robot's own segments and skeleton. A guard's (GUARDS) the
#: floor's and the room's alone: the robot's own body is its capsules, its law's (`capsules`, `momentum`) - its
#: guards meeting its own segments, walking, the observer read 331 N where its skin felt nothing.
ME, MEETS = 2 | 4, 1 | 4
GUARDS = 2, 1

#: Sole sliding/torsional friction and sneaker/gel-pad contact compliance (`peripherals.mujoco`).
FRICTION, TORSION_M, SOLE_ROLL_M = _mj['sole']
SOLE_S, SOLE_DAMP = float(_mj['sole_s']), float(_mj['sole_damp'])
SOLE_SOFT, SOLE_WIDTH_M = float(_mj['sole_soft']), float(_mj['sole_width_m'])
#: The sole's edge as it first touches: a strip its rubber's thickness wide where the flat sole bears its half-width -
#: that many times as yielding as borne whole (solimp's dmin against SOLIMP_FULL), the soles' own undersides'; the
#: garments' as sole_soft, and the floor's ice, slip and rug as the flat sole (a pair takes one solimp, its surface's
#: by priority: edged so, the robot ran on over ice, 7 of 13 wobbles met against 12). As hard as the flat sole, its
#: corners met the floor and let go each millisecond through a held jump's push (its soles' loads jumped 16-20 N a
#: millisecond) and it landed one sole first in 1 of 13 wobbles, each wobble its own.
SOLIMP_FULL = _c.SOLIMP_FULL
SOLE_EDGE = round(1.0 / (1.0 + figure.SOLE_HALF / SOLE_WIDTH_M * (1.0 - SOLIMP_FULL) / SOLIMP_FULL), 1)
PAD_SOFT, PAD_S, PAD_DAMP = float(_mj['pad_soft']), float(_mj['pad_s']), float(_mj['pad_damp'])
LACE_AT, LACE_M, LACE_S, LACE_HOLD_N = _mj['lace']

#: An inertia's principal frame: Jacobi's cyclic sweeps of its 3x3 (a 3x3's off-diagonal under a double's
#: last bit within five), its quaternion to 26 bits a component - their squares exact, MuJoCo's normalising
#: of it the same bits on every processor, fused or not: 1.5e-8 of a turn, inside the 1e-6 its moments
#: are written to (%g).
SWEEPS, QUAT_BITS = 8, 26


def principal(full):
    """(quat w x y z, diaginertia) of an inertia (xx, yy, zz, xy, xz, yz, as fullinertia orders it, at %g):
    its principal axes in plain IEEE arithmetic - every processor's the same bits, where MuJoCo's own
    eigendecomposition is its build's (an Arm's parted 9 of the robot's 50 bodies' in their last bits)."""
    xx, yy, zz, xy, xz, yz = (float('%g' % x) for x in full)
    a, v = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    for _sweep in range(SWEEPS):
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if a[p][q] == 0.0:
                continue
            theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
            t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1.0))
            c = 1.0 / math.sqrt(t * t + 1.0)
            s = t * c
            for m in (a, v):
                for k in range(3):
                    m[k][p], m[k][q] = c * m[k][p] - s * m[k][q], s * m[k][p] + c * m[k][q]
            for k in range(3):
                a[p][k], a[q][k] = c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]
    det = (v[0][0] * (v[1][1] * v[2][2] - v[1][2] * v[2][1]) - v[0][1] * (v[1][0] * v[2][2] - v[1][2] * v[2][0])
           + v[0][2] * (v[1][0] * v[2][1] - v[1][1] * v[2][0]))
    if det < 0.0:
        for k in range(3):
            v[k][2] = -v[k][2]
    return tuple(round(c * 2.0 ** QUAT_BITS) / 2.0 ** QUAT_BITS for c in _quat(v)), (a[0][0], a[1][1], a[2][2])


def _quat(r):
    """The unit quaternion (w, x, y, z) of a rotation matrix `r` (Shepperd's: from its largest pivot)."""
    tr = r[0][0] + r[1][1] + r[2][2]
    pivots = (tr, r[0][0], r[1][1], r[2][2])
    k = pivots.index(max(pivots))
    if k == 0:
        w = 0.5 * math.sqrt(1.0 + tr)
        return w, (r[2][1] - r[1][2]) / (4.0 * w), (r[0][2] - r[2][0]) / (4.0 * w), (r[1][0] - r[0][1]) / (4.0 * w)
    i, j, n = k - 1, k % 3, (k + 1) % 3
    s = 0.5 * math.sqrt(1.0 + r[i][i] - r[j][j] - r[n][n])
    q = [0.0, 0.0, 0.0]
    q[i], q[j], q[n] = s, (r[j][i] + r[i][j]) / (4.0 * s), (r[n][i] + r[i][n]) / (4.0 * s)
    return ((r[n][j] - r[j][n]) / (4.0 * s),) + tuple(q)


def _inertial(mass, pos, full):
    """An inertial of `mass` at `pos` and inertia `full` (fullinertia's order), on its principal frame (`principal`)."""
    quat, diag = principal(full)
    return '<inertial pos="%g %g %g" mass="%g" quat="%r %r %r %r" diaginertia="%r %r %r"/>' % (
        tuple(pos) + (mass,) + quat + diag)


#: The squat the robot lands a leap in: its shoulders, elbows, wrists and grippers, deg.
LANDING_ARM = (60.0, 30.0, 0.0, 80.0)


def mjcf(free=True):
    """The figure as MuJoCo's XML: y up, a drive's motor on every joint, the floor's contacts,
    the robot's skeleton colliding with itself, the floor and its skins but its segment's
    neighbours' - in the squat a hip's yaw stood 45 mm into the thigh's capsule, the boom 56
    (`machine.body.skeleton`) - MuJoCo's parent filter off, which takes a welded part for its segment, each
    segment kept from its parent by name, what touches standing or in the squat the robot lands in too - there
    the robot's arms stood 3-8 mm in its knees' drums and boards, the kick felling its walk.
    The robot's room's loose things `free` (its world's), else welded where they stand (its law's body: their
    freedom none of its own)."""
    from machine.world.physics import SKELETON
    held = hands.hung() if free else ([], [], [], [])
    xml = _mjcf(SKELETON, free, held)
    kin = [(s[0], s[1]) for s in SEGMENTS if s[1]] + held[2]
    if not SKELETON:
        return _apart(xml, kin)
    near = {s[0]: [s[1]] + [k[0] for k in SEGMENTS if k[1] == s[0]] for s in SEGMENTS}
    near.update({j: near[s[0]] + [s[0]] for s in SEGMENTS for j, _a, _s in s[2][:-1]})
    kin += [(part, other) for part, rides, _g in skeleton.bodies() for other in near[rides] if other]
    if xml not in _APART:
        model = libm_bound.mujoco().MjModel.from_xml_string(_apart(xml, kin))
        _APART[xml] = sorted(set(skeleton.overlapping(model, figure.stand()))
                             | set(skeleton.overlapping(model, squatted.SQUAT))
                             | set(skeleton.overlapping(model, squatted.squat(LANDING_ARM))))
    return _apart(xml, kin + _APART[xml])


_APART = {}


def stops(model):
    """(lo, hi) of the robot's joints' stops in `model`, rad, `JOINTS`' order: its ranges, unbounded where
    it has none - a pose laid within them (`physics.World.reset`): the robot's fingers, held a fist at 80
    deg, laid at the stand's 18 snapped in at 893.5 deg/s each lay, its wrists at 69.1."""
    import numpy as np
    ids = [model.joint(j).id for j in JOINTS]
    return tuple(np.where(model.jnt_limited[ids, None] > 0, model.jnt_range[ids], [-np.inf, np.inf]).T)


def _apart(xml, pairs):
    return xml.replace('<contact/>', '<contact>%s</contact>' % ''.join(
        '<exclude body1="%s" body2="%s"/>' % pair for pair in pairs))


def passive_j(joint):
    return float(_mj['passive_j'][_J_IDX[joint]])


def held_deg(joint):
    return float(_mj['held_deg'][_J_IDX[joint]])


def _stopped(joint, spring):
    """The joint's stops, deg, or None: its kind's travel, a rigid one's held width about its rest."""
    if spring and spring[0] is None:
        return spring[2] - held_deg(joint), spring[2] + held_deg(joint)
    return drives.TRAVEL.get(kind(joint))


def _joint(joint, axis, sign):
    """A joint's element: its axis through its anchor (`figure.ANCHORS`), its drive's armature, its stops, its
    spring or its gearbox's drag."""
    from machine.world.physics import BACKDRIVE, REFLECTED
    idx, spring = _J_IDX[joint], drives.passive(joint)
    stop = _stopped(joint, spring)
    axes = {'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}
    s0 = float(_mj['servo_armature'][idx])
    peers = (idx,) + tuple(b if a == idx else a for a, b in _mj['pairs'] if idx in (a, b))
    drag = 0.0 if all(float(_mj['series'][p]) > 0.0 for p in peers) else BACKDRIVE * float(_mj['backdrive_nm'][idx])
    anchor = ' pos="%g %g %g"' % figure.ANCHORS[joint] if joint in figure.ANCHORS else ''
    return '<joint name="%s"%s axis="%g %g %g" armature="%g"%s%s/>' % (
        (joint, anchor) + tuple(sign * v for v in axes[axis]) + (
            passive_j(joint) if spring else s0 + REFLECTED * (float(_mj['armature'][idx]) - s0),
            ' limited="true" range="%g %g"' % stop if stop else '',
            ' stiffness="%g" springref="%g" damping="%g"' % (spring[0], spring[2], spring[1])
            if spring and spring[0] else
            ' frictionloss="%g"' % drag if BACKDRIVE and not spring and drag > 0.0 else ''))


def _guarded(name):
    """The geoms of segment `name`'s guards (`machine.body.guards`): a flat box a piece, meeting the floor and
    the room's things (GUARDS) with the grip of the skin under it, its foam giving over its depth as a pad's gel."""
    worn = name.split('_', 1)[1] if name.startswith(('left_', 'right_')) else name
    return ['<geom name="%s_guard%d" type="box" size="%g %g %g" pos="%g %g %g" xyaxes="%g %g %g %g %g %g" contype="%d" '
            'conaffinity="%d" condim="4" friction="%g %g %g" priority="1" solref="%g %g" solimp="%g 0.95 %g"/>' % (
                (name, k) + tuple(half) + tuple(centre) + tuple(around) + tuple(along) + GUARDS
                + (CLOTH.get(worn, FRICTION), TORSION_M, SOLE_ROLL_M, PAD_S, PAD_DAMP, PAD_SOFT, guards.THICK_M))
            for k, (centre, around, along, half) in enumerate(guards.slabs(name))]


#: A fleshless body's inertial: of no weight, not none.
WEIGHTLESS = '<inertial pos="0 0 0" mass="1e-6" diaginertia="1e-10 1e-10 1e-10"/>'
#: A contact's give: its time and damping, its softness to all but its width.
GIVES = ' solref="%g %g" solimp="%g 0.95 %g"'
#: How a geom of the robot grips what it meets, its friction left open.
GRIP = ' contype="%d" conaffinity="%d" condim="4" friction="%%g %g %g"' % (ME, MEETS, TORSION_M, SOLE_ROLL_M)


def _soles(name):
    """The geoms under the segment `name` that touch the floor (`figure.contacts`), and a foot's lace's site."""
    edge = ' solref="%g %g" solimp="%g %g %g"' % (SOLE_S, SOLE_DAMP, SOLE_EDGE, SOLIMP_FULL, SOLE_WIDTH_M)
    out = ['<geom type="%s" size="%s" pos="%g %g %g"%s%s/>' % (
        (shape, ' '.join('%g' % v for v in size)) + tuple(at) + (GRIP % FRICTION, edge))
        for part, shape, size, at in undersides() if name.endswith(part)]
    return out + (['<site name="lace_%s" pos="%g %g %g" size="0.005"/>' % ((name.split('_')[0],) + LACE_AT)]
                  if name in ('left_foot', 'right_foot') else [])


def _skins(name):
    """The geoms of the segment `name`'s skin (`figure.skin_of`), clothed where CLOTH covers it."""
    part = name.split('_', 1)[1] if name.startswith(('left_', 'right_')) else name
    cloth = GIVES % (SOLE_S, SOLE_DAMP, SOLE_SOFT, CLOTH_GIVE_M)
    out = []
    for radius, top, end in figure.skin_of(name):
        shape = ('type="sphere" size="%g" pos="%g %g %g"' % ((radius,) + top) if top == end
                 else 'type="capsule" size="%g" fromto="%s"' % (
                     radius, ' '.join('%g' % v for v in top + end)))
        out.append('<geom %s%s%s/>' % (shape, GRIP % CLOTH.get(part, FRICTION),
                                        cloth if part in CLOTH else ''))
    return out


def _padded(name):
    """The geoms of the segment `name`'s pads (`figure.PADS`), the pelvis' either side."""
    out, give = [], GIVES % (PAD_S, PAD_DAMP, PAD_SOFT, figure.PAD_M)
    for k, (part, axis, radius, toward, size, wide) in enumerate(figure.PADS):
        for x in ((1.0, -1.0) if name == part == 'pelvis' else
                  ((1.0 if name.startswith('left') else -1.0),) if name.endswith('_' + part) else ()):
            at = figure.pad(axis, radius, toward, size, x)
            shape = ('type="capsule" size="%g" fromto="%g %g %g %g %g %g"' % (
                (size, at[0] - wide) + at[1:] + (at[0] + wide,) + at[1:]) if wide else
                     'type="sphere" size="%g" pos="%g %g %g"' % ((size,) + at))
            out.append('<geom name="%s_pad%d%s" %s%s priority="1"%s/>' % (
                name, k, '' if x > 0 else 'r', shape, GRIP % CLOTH.get(part, FRICTION), give))
    return out


def _hung(m, kg):
    """The inertial of a hem or the hair, `m` long and `kg`, at its end."""
    gyr2 = round(0.5 * m ** 2, 4)
    return '<inertial pos="0 %g 0" mass="%g" diaginertia="%g %g %g"/>' % (-m, kg, gyr2 * kg, gyr2 * kg, gyr2 * kg)


def _hem(name):
    """The trouser's hem on the shank `name`, a pendulum on two hinges; none on any other segment."""
    if not name.endswith('_shank'):
        return []
    side = name[:-len('_shank')]
    return ['<body name="%s_hem" pos="0 %g 0">' % (side, -HEM_AT)] + [
        '<joint name="%s_hem_%s" axis="%s" stiffness="%g" damping="%g" armature="0" limited="true" '
        'range="%g %g" solreflimit="%g 1"/>' % (side, ax, d, HEM_K, HEM_D, lo, hi, HEM_STOP_S)
        for ax, d, lo, hi in (('x', '1 0 0', -HEM_FORE_DEG, HEM_BACK_DEG),
                              ('z', '0 0 1', -HEM_SIDE_DEG, HEM_SIDE_DEG))] + [_hung(HEM_M, HEM_KG), '</body>']


def _hair(name):
    """The hair on the head, a pendulum on two hinges; none on any other segment."""
    if name != 'head':
        return []
    return ['<body name="hair" pos="%g %g %g">' % HAIR_AT] + [
        '<joint name="hair_%s" axis="%s" stiffness="%g" damping="%g" armature="0" limited="true" '
        'range="%g %g"/>' % (ax, d, HAIR_K, HAIR_D, lo, hi)
        for ax, d, lo, hi in (('x', '1 0 0', -HAIR_IN_DEG, HAIR_DEG),
                              ('z', '0 0 1', -HAIR_SIDE_DEG, HAIR_SIDE_DEG))] + [_hung(HAIR_M, HAIR_KG), '</body>']


class _Figure:
    """The figure's bodies as XML: its segments with the `bones` of its skeleton and its drives welded on, `eyed` where
    its eyes' cameras are asked for; its parts `empty` without what they hold (`build.segments`), which hangs on them itself."""

    def __init__(self, bones, eyed, placed, empty=()):
        self.shells = build.segments(empty) if build.SHELLS else {}
        self.riders = build.riders() if placed and not self.shells else {}
        self.parts, self.eyed = skeleton.bodies() if bones else [], eyed
        self.ridden = set(build.riders()) | {rides for _part, rides, _g in self.parts}
        self.kids = {}
        for seg in SEGMENTS:
            self.kids.setdefault(seg[1], []).append(seg)

    def _carried(self, at):
        """The drives' and the robot's skeleton's bodies riding `at`, welded."""
        out = ['<body name="%s_drive" pos="%g %g %g"><inertial pos="0 0 0" mass="%g" '
               'diaginertia="%g %g %g"/></body>' % ((joint,) + where + (kg,) + inertia)
               for joint, kg, where, inertia in self.riders.get(at, ())]
        return out + ['<body name="%s">%s%s</body>' % (part, WEIGHTLESS, ''.join(geoms))
                      for part, rides, geoms in self.parts if rides == at]

    def _weight(self, seg):
        """The segment's inertial: its shells' as built, else its share of the robot's weight less what rides it."""
        name, _parent, _joints, _offset, _rest, share, com, gyr = seg
        if self.shells:
            return _inertial(*self.shells[name][:3])
        # A kid's stages' drives come out of this segment's share: they rode it unstaged.
        staged = [j for kid in self.kids.get(name, []) for j, _a, _s in kid[2][:-1]]
        mass = share * MASS_KG - sum(kg for at in [name] + staged
                                     for _j, kg, _at, _i in self.riders.get(at, ()))
        return '<inertial pos="%g %g %g" mass="%g" diaginertia="%g %g %g"/>' % (
            tuple(com) + (mass,) + tuple(mass * g * g for g in gyr))

    def segment_xml(self, seg):
        """The XML's lines of the segment `seg` and all that hangs from it."""
        from machine.eyes import gimbal
        name, _parent, joints, offset, rest = seg[:5]
        h = math.radians(rest) / 2.0
        # A stage something rides, a body of its own: the joints before it on the one before.
        stages = [j for j, _a, _s in joints[:-1] if j in self.ridden]
        out = ['<body name="%s" pos="%g %g %g" quat="%g 0 0 %g">' % (
            ((stages or [name])[0],) + tuple(offset) + (math.cos(h), math.sin(h)))]
        if seg[1] is None:
            out.append('<freejoint name="root"/>')
        for joint, axis, sign in joints:
            out.append(_joint(joint, axis, sign))
            if joint in stages:
                k = stages.index(joint) + 1
                out += ([_inertial(*self.shells[joint][:3]) if joint in self.shells else WEIGHTLESS]
                        + self._carried(joint) + ['<body name="%s">' % (stages[k] if k < len(stages) else name)])
        out.append(self._weight(seg))
        out += gimbal.cameras() if name == 'head' and self.eyed else []
        out += self._carried(name) + _soles(name) + _skins(name) + _padded(name)
        out += (_guarded(name) if self.shells else []) + _hem(name) + _hair(name)
        for kid in self.kids.get(name, []):
            out += self.segment_xml(kid)
        return out + ['</body>'] * (1 + len(stages))


def _mjcf(bones, free=True, held=((), (), (), ())):
    from machine.eyes import sight
    from machine.world.physics import CAMERA, PLACED, ROOM, SIGHT, STEP_S
    eyed = bool(CAMERA or SIGHT)
    give = GIVES % (SOLE_S, SOLE_DAMP, SOLE_SOFT, SOLE_WIDTH_M)
    contacts = ' contype="1" conaffinity="2"'
    # the robot's constraints' Jacobian dense, as MuJoCo's auto laid it for the robot alone: its room's
    # loose things' 36 dofs took it past its 60 to sparse, the robot's step's constraint solve 34 us where
    # 28 - asleep, they take no row
    return '\n'.join(
        ['<mujoco model="gynoid">',
         '<option timestep="%g" gravity="0 %g 0" integrator="implicitfast" cone="%s" jacobian="dense" '
         'impratio="%g"%s' % (STEP_S, -_GRAVITY, CONE, IMPRATIO,
                              '><flag filterparent="disable"/></option>' if bones else '/>'),
         '<default><joint damping="%g"/><geom contype="0" conaffinity="0"/></default>' % _JOINT_DAMP,
         ] + (sight.assets() if eyed else []) + [
         '<worldbody>',
         ] + (sight.lights() if eyed else []) + floor.ground(contacts, give, TORSION_M)
        + _Figure(bones, eyed, PLACED, hands.LUMPED if held[0] else ()).segment_xml(SEGMENTS[0])
        + floor.rug(give, FRICTION, TORSION_M)
        + (room.furnish(contacts, textured=eyed, free=free) if ROOM else []) + list(held[0])
        + ['</worldbody>', '<contact/>', '<actuator>']
        + ['<motor joint="%s" ctrlrange="%g %g"/>' % (j, -pk, pk)
           for j, pk in zip(JOINTS, _mj['ctrl_peak'])]
        + ['</actuator>', '<tendon>',
           '<spatial name="lace" limited="true" range="0 10" solreflimit="%g 1" width="0.002">'
           '<site site="lace_left"/><site site="lace_right"/></spatial>' % LACE_S]
        + list(held[1]) + ['</tendon>'] + list(held[3]) + _stand(STAND, STAND_M) + ['</mujoco>'])


def _stand(stand, high):
    """The robot's pelvis welded to the world `high` m up, where it stands for identification."""
    return (['<equality><weld body1="pelvis" relpose="0 %g 0 1 0 0 0" solref="%g 1"/></equality>'
             % (-high, _STAND_SOLREF_S)] if stand else [])
