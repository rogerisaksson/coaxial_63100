"""Perturbations, drive faults, prop inspection, and body telemetry queries for `World`."""
import ctypes
import math

from machine import blas, libm
from machine.body import drives, heat
from machine.body.figure import JOINTS
from machine.body.mjcf import LACE_HOLD_N, LACE_M, LOOSE
from machine.errors import MachineError
from machine.rig.buses import QUIET
from machine.world import boxed, harness, shown


def stroked(self, reflected, rotor_ff, backdrive):
    """The joints a rod drives (`linkage.RODS`) as their angles have them: the ratio
    over their size's to their boards, the rotor seen to MuJoCo and their boards' feed, the
    drag and a short's damping to MuJoCo."""
    m, b = self.model, self.block
    for i, joint, base, free in self.strokes:
        s = drives.ratio(joint, math.degrees(self.data.qpos[self.qadr[i]])) / drives.ratio(joint)
        b.scale[i] = s
        seen = drives.armature(joint) * s * s
        m.dof_armature[self.vadr[i]] = base if self.boxes.sprung[i] else base + reflected * (seen - base)
        self.boxes.j[i] = seen
        b.rotor[i] = reflected * rotor_ff * seen
        m.dof_frictionloss[self.vadr[i]] = (0.0 if self.unhinged[i]
                                            else backdrive * drives.backdrive(joint) * s)
        m.dof_damping[self.vadr[i]] = free + (self.damping[i] * s * s if self.shorted[i]
                                              and not self.boxes.sprung[i] else 0.0)


def dents(self):
    """Where the robot's mattress gives under it (`shown.dents`)."""
    return shown.dents(self, self._np)


def props(self, has_room):
    """What lies on the floor (`shown.props`), and a lace snagged: ('lace', from, to), shoe
    to shoe."""
    m, d = self.model, self.data
    out = shown.props(self) + (boxed.props(self) if has_room else [])
    if self.laced:
        out.append(('lace', tuple(d.site_xpos[m.site('lace_left').id]),
                    tuple(d.site_xpos[m.site('lace_right').id])))
    return out


def rounds(self, prop_list, has_room):
    """Whether each of `prop_list` (`props()`') is round - the lodge's (`boxed.rounds`) -, the page drawing it so."""
    lodge, laced = (boxed.rounds(self) if has_room else []), int(bool(self.laced))
    return [False] * (len(prop_list) - len(lodge) - laced) + lodge + [False] * laced


def lace(self):
    """The robot's left shoe's lace snagged on its right shoe: LACE_M of it between them, or as
    far apart as they are now."""
    self.model.tendon_range[self.lace_at] = (
        0.0, max(LACE_M, float(self.data.ten_length[self.lace_at])))
    self.laced = True


def unlace(self):
    """The lace pulled off its snag: its tension LACE_HOLD_N."""
    d = self.data
    pull_n = sum(abs(d.efc_force[i]) for i in range(d.nefc)
                 if d.efc_type[i] == self._mj.mjtConstraint.mjCNSTR_LIMIT_TENDON
                 and d.efc_id[i] == self.lace_at)
    if pull_n >= LACE_HOLD_N:
        self.model.tendon_range[self.lace_at] = (0.0, 10.0)
        self.laced = False


def push(self, force, seconds):
    """A shove on the torso, world newtons, for `seconds`."""
    self.push_n = self._np.array(force, float)
    self.push_until = self.data.time + seconds


def hang(self):
    """The robot's pelvis hung where it is in a harness (`machine.world.harness`): springs to its place
    and its turn."""
    self.hung = (self.data.qpos[0:3].copy(), self.data.qpos[3:7].copy())


def pull(self):
    """What a load cell in the harness reads (`harness.pull`): its force on the robot's pelvis, world, N,
    and its moment about the robot's pelvis's origin, world, N m."""
    return harness.pull(self.data, self._np, self.hung, self.pelvis)


def _soa_glitched(self, soa_rds, i, seconds):
    """A drive's bridge told weaker for a while, the one before it well again."""
    if self.glitch_at is not None:
        self.block.rds[self.glitch_at] = 1.0
    self.block.rds[i], self.glitch_at = soa_rds, i
    self.glitch_until = self.data.time + seconds


def glitch(self, joint, kind, seconds, celsius, soa_rds):
    """Drive `joint`'s board glitched: 'soa' its switches SOA_RDS times their on-resistance
    for `seconds`, 'hot' its nodes at `celsius` at once. What it does of it, and says of it,
    is its own (`machine.body.heat`)."""
    if self.buses is None:
        raise MachineError('a glitch is a board\'s: this world has no buses')
    i = JOINTS.index(joint)
    if kind == 'soa':
        _soa_glitched(self, soa_rds, i, seconds)
    elif kind == 'hot':
        self.block.warm[i] = celsius
    else:
        raise MachineError('no glitch %r: soa or hot' % kind)


def arm(self, index):
    """A joint's board's gates on again: the host's gate write, with the next pass."""
    self.shorted[index], self.cut[index], self.testing[index] = False, False, 0.0
    self.model.dof_damping[self.vadr[index]] = self.free[index]
    if index in self.bus_of:
        self.bus_of[index].arm(index)


def short(self, index):
    """A joint's board's phases shorted through the low sides: the host's gate write, with
    the next pass."""
    self.shorted[index], self.cut[index], self.testing[index] = True, False, 0.0
    self.model.dof_damping[self.vadr[index]] = self.free[index] + (
        0.0 if self.boxes.sprung[index] else self.damping[index])
    if index in self.bus_of:
        self.bus_of[index].short(index)


def off(self, index):
    """A joint's board's gates off - no torque, nothing switched: the host's gate write, with
    the next pass."""
    self.shorted[index], self.cut[index], self.testing[index] = False, True, 0.0
    self.model.dof_damping[self.vadr[index]] = self.free[index]
    if index in self.bus_of:
        self.bus_of[index].off(index)


def test(self, index, amps):
    """A cut board checking itself on a d-axis current, `amps`: no torque, drawn."""
    self.testing[index] = amps


def drawn(self):
    """What the robot's drives draw now, W: the work they do - braking gives nothing back -, their
    copper's heat and their boards' own, housekeeping each, switching neither shorted nor
    cut but checking (`test`), and that check's copper."""
    cache = self.__dict__.get('_drawn_cache')
    sprung = self.sprung
    if cache is None or cache[0] != sprung:
        p = self.passing
        cache = self._drawn_cache = (
            sprung, (ctypes.byref(p), self._at(self.motor) if sprung else p.ctrl,
                     self._at(self.boxes.w) if sprung else None, *self._drawn_of,
                     heat.HOUSEKEEPING_W, heat.SWITCHING_W))
    return self._drawn(*cache[1])


def raw_reading(self, index):
    if index in self.bus_of:
        return self.bus_of[index].reading(index)
    d = self.data
    return ((math.degrees(d.qpos[self.qadr[index]]), math.degrees(d.qvel[self.vadr[index]]))
            + QUIET[2:])


def of_geoms(self, names):
    """The geoms of the segments whose names end in one of `names`."""
    m = self.model
    of = self._geoms = getattr(self, '_geoms', {})
    if names not in of:
        of[names] = [g for g in range(m.ngeom)
                     if m.body(m.geom_bodyid[g]).name.endswith(tuple(names))]
    return of[names]


def gap(self, one, other, reach=0.3):
    """The least distance, m, between the geoms of segments `one` and those of `other`
    (`_of`; negative: into each other), `reach` at most."""
    return min(self._mj.mj_geomDistance(self.model, self.data, a, b, reach, None)
               for a in of_geoms(self, one) for b in of_geoms(self, other))


def lifted(self, names):
    """The least distance, m, from segments `names`' geoms (`_of`) to the floor's slab."""
    slab = [self.model.geom(n).id for n in ('slab_a', 'slab_b')]
    return min(self._mj.mj_geomDistance(self.model, self.data, a, b, 0.5, None)
               for a in of_geoms(self, names) for b in slab)


def loose_hinges(self):
    """{hinge: degrees} of what hangs loose on the robot (`LOOSE`): the jeans' legs from its
    shins, its hair from its head."""
    return dict(zip(LOOSE, map(math.degrees, self.data.qpos[self.loose_at])))


def pose(self, load_s):
    """The pelvis and the body: place, turn (quaternion), speeds (world), the centre of mass,
    the head's turn (its IMU, head_q*), each sole's load (N), and since the reset the drives'
    work done and braked and their heat (J), and the torque they held (N m s)."""
    self.advance()
    d, m, np = self.data, self.model, self._np
    omega = blas.mm(d.xmat[self.pelvis].reshape(3, 3), d.qvel[3:6]).tolist()
    loads, force = [0.0, 0.0], np.zeros(6)
    if d.ncon:
        on = self.soles[m.geom_bodyid[d.contact.geom]].any(axis=1)
        for side in (0, 1):
            for i in np.flatnonzero(on[:, side]).tolist():
                self._mj.mj_contactForce(m, d, i, force)
                loads[side] += float(force[0])
    if load_s and self.borne_at is not None:
        k = 1.0 - libm.exp(-(d.time - self.borne_at) / load_s)
        loads = [w + k * (v - w) for w, v in zip(self.borne, loads)]
    self.borne, self.borne_at = loads, d.time
    com, v = d.subtree_com[self.pelvis].tolist(), d.qvel[0:3].tolist()
    return dict(zip(('x', 'y', 'z', 'qw', 'qx', 'qy', 'qz'), d.qpos[0:7].tolist()),
                **dict(zip(('head_qw', 'head_qx', 'head_qy', 'head_qz'),
                           d.xquat[self.head].tolist())),
                vx=v[0], vy=v[1], vz=v[2], wx=omega[0], wy=omega[1], wz=omega[2],
                com_x=com[0], com_y=com[1], com_z=com[2], left_load=loads[0],
                right_load=loads[1], t=d.time, work=self.work, brake=self.brake,
                heat=self.heat, effort=self.effort)
