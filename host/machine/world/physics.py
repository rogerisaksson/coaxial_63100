"""A body with mass under gravity: the figure in MuJoCo, each joint a drive with its own servo.

    machine = Machine.discover('gynoid', execution_mode=DYNAMIC)   # its nodes: `machine.rig.dynamic`
    machine.loop.write(left_knee=20.0); machine.loop.step(0.001)    # the world moves to the loop's time

A drive holds its setpoint by PD at the world's step, 1 ms, carrying it on at the rate it last
moved - on its board, on its limb's bus (`machine.rig.buses`), a process a limb in lockstep with the
world, the host's setpoints and its readings Modbus RTU frames on a socket a bus; a world with
no buses runs the drives itself. The world advances when the loop reads it, to the loop's time,
on the setpoints written the pass before. The floor is y 0, a slab over a plane a hole deep, its
events parked till placed (`World.terrain`); the robot's soles, toes, knees and knuckles alone touch it.
"""
import atexit
import ctypes
import importlib
import math
import os
from typing import Any

from machine import libm, libm_bound
from machine.body import dclink, drives, gearbox, heat, peripherals
from machine.world import boxed, floor, harness, loose, passing, room, shown, steps, stiction
from machine.rig.buses import QUIET, Block, Buses
from machine.rig.controller import Batch
from machine.errors import MachineError
from machine.body.mjcf import LACE_HOLD_N, LACE_M, LOOSE, mjcf, stops
from machine.body.figure import JOINTS

_mj = peripherals.mujoco()

#: The world's step, s (`peripherals.mujoco`).
STEP_S = float(_mj['step_s'])

#: Each sole's load as its sensor has it: the solver's through a first-order band of LOAD_S s (`peripherals.mujoco`).
LOAD_S = float(_mj['load_s'])

#: A drive's reading, `World.reading`'s.
READING = ('degrees', 'rate', 'celsius', 'spent', 'derate', 'status')

#: Plant switches and discrete rotor feedforward share (`peripherals.mujoco`).
REFLECTED = float(_mj['reflected'])
ROTOR_FF = float(_mj['rotor_ff'])
PLACED = float(_mj['placed'])
BACKDRIVE = float(_mj['backdrive'])
SKELETON = float(_mj['skeleton'])
WOUND = float(_mj['wound'])
BOXED = float(_mj['boxed'])
ROOM = float(_mj['room'])
CAMERA = float(_mj['camera'])
SIGHT = float(_mj['sight'])
ENVELOPE = float(_mj['envelope'])
SOA_RDS, WARM_C = float(_mj['soa_rds']), float(_mj['warm_c'])

class World:

    """The body in MuJoCo, advanced to `clock()` on the drives' setpoints (radians)."""

    #: The robot's pass's C calls and their fixed arguments, laid on it by `machine.world.passing`.
    _ctrl: Any
    _motor: Any
    _metered: Any
    _drawn: Any
    _drawn_of: Any
    _at: Any

    def __init__(self):
        os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
        mujoco = libm_bound.mujoco()
        np = importlib.import_module('numpy')
        self._mj, self._np = mujoco, np
        self.model = mujoco.MjModel.from_xml_string(mjcf())
        self.data = mujoco.MjData(self.model)
        m = self.model
        self.qadr = np.array([m.jnt_qposadr[m.joint(j).id] for j in JOINTS])
        self.loose_at = np.array([m.jnt_qposadr[m.joint(j).id] for j in LOOSE])
        self.vadr = np.array([m.jnt_dofadr[m.joint(j).id] for j in JOINTS])
        self.gains = np.array(_mj['gains'])
        self.peak = np.array(_mj['peak'])
        #: Each drive's copper loss a torque squared, W/(N m)^2: R/kt^2 of its motor through its
        #: cycloid (`peripherals.mujoco`), a pair's two. The work it does is metered only where
        #: positive - a drive does not charge its battery braking.
        self.loss = np.array(_mj['loss'])
        #: Each joint's N m an amp (`drives.kt`); each parallel pair, (joint, its roll): each's
        #: current the first's share plus or less the second's, within its own board's (wbc_pass.c).
        self.kt = np.array(_mj['kt'])
        self.pairs = np.array(_mj['pairs'], int).reshape(-1, 2)
        #: The drives whose phases are shorted (`short`), and kt^2/R each gives a rad/s of its
        #: joint's speed against it, N m s/rad: the joint's own damping while shorted, MuJoCo's,
        #: integrated implicitly - as a torque each step against the speed, 140 N m s/rad on an
        #: ankle's 0.05 kg m^2 flipped its speed each step, +-140 N m at 500 Hz, drawing 794 W
        #: as the robot lay still.
        self.shorted = np.zeros(len(JOINTS), bool)
        #: The drives cut (`off`): gates off, no torque, nothing switched; a cut board's check
        #: current (`test`), A, and its winding's copper an amp squared (1.5 r), ohm.
        self.cut, self.testing = np.zeros(len(JOINTS), bool), np.zeros(len(JOINTS))
        self.ohm = np.array(_mj['ohm'])
        #: The joints on a stroke's curve: (index, joint, SERVO's armature, its own damping).
        self.strokes = [(i, j, s0, float(m.dof_damping[self.vadr[i]])) for i, j, s0 in _mj['strokes']]
        #: The joints a drive turns, not held or sprung (`peripherals.mujoco`).
        self.driven = np.array(_mj['driven'], bool)
        self.damping = 1.0 / self.loss * self.driven
        self.free = m.dof_damping[self.vadr].copy()
        self.target = np.zeros(len(JOINTS))
        self.rate = np.zeros(len(JOINTS))
        #: A torque a joint fed forward onto its PD, N m - the whole-body law's (`machine.stack.wbc`):
        #: a world without buses alone.
        self.feed = np.zeros(len(JOINTS))
        self.was, self.stamp = self.target.copy(), 0.0
        #: The buses and their block (`machine.rig.buses`), the bus of each joint; the torque limit
        #: a step; the host's setpoints pending a broadcast and when they were written.
        self.buses: Any = None
        self.block: Any = None
        self.native_body: Any = None
        self.bus_of = {}
        self.limit = self.peak.copy()
        self.pending, self.pending_at = {}, 0.0
        self.pelvis = m.body('pelvis').id
        self.torso = m.body('torso').id
        self.head = m.body('head').id
        #: The robot's room's loose things, their joints and feet: their feet's grip switched each pass
        #: (`loose.stick`); posed where they stand before its first step (its room's props read a loose thing live:
        #: unposed, all at naught).
        self.furnished = loose.free(m)
        #: The world's contacts' slips since each stuck (`stiction`): what bears does not creep.
        self.stuck = stiction.laid(m, loose.shares(m, self.furnished, stiction.KINETIC))
        mujoco.mj_kinematics(m, self.data)
        #: Each body's sole, a column a side (left, right): its contacts bear on that side.
        self.soles = np.zeros((m.nbody, 2), bool)
        for k, side in enumerate(('left', 'right')):
            self.soles[[m.body(side + part).id for part in ('_foot', '_toes')], k] = True
        #: The named drives' channels, '<node>.angle.<key>' (READING), and their joints: one
        #: batch a pass (`drives`).
        self.keys, self.named = [], []
        self.batch = Batch(self.drives)
        self.push_n, self.push_until, self.pushed = np.zeros(3), -1.0, False
        #: The robot's pelvis's place and turn hung in a harness (`hang`), or None.
        self.hung: Any = None
        #: The lace (`lace`), and whether it is snagged.
        self.lace_at, self.laced = m.tendon('lace').id, False
        #: A board glitched in its SOA (`glitch`): its index and until when.
        self.glitch_at, self.glitch_until = None, -1.0
        #: The drives' energy since the reset: work done and braked (J), heat (J), and
        #: torque held (N m s) - what a muscle would pay for.
        self.work = self.brake = self.heat = self.effort = 0.0
        #: Each gearbox's peak torque since the reset, N m: its drive's less its rotor's
        #: (`drives.shock` what it takes).
        self.armature = m.dof_armature[self.vadr].copy()
        self.geared = np.zeros(len(JOINTS))
        #: The gearboxes (BOXED, `machine.body.gearbox`), their rotors' inertia off the joints'
        #: armature; the motors' torques this step.
        self.boxes = gearbox.Boxes(np, bool(BOXED))
        #: Whether any joint's box is stepped (`gearbox.Boxes.sprung`): every driven one BOXED, else the robot's
        #: ankle's leaf's; stepped, a joint's rotor is the box's, its armature the servo's.
        self.sprung = bool(self.boxes.sprung.any())
        self.unhinged = self.driven & (self.boxes.series > 0.0)
        for a, b in self.pairs:
            self.unhinged[a] = self.unhinged[b] = bool(self.unhinged[a] and self.unhinged[b])
        self.motor = np.zeros(len(JOINTS))
        self.link = dclink.laid(self.boxes.sprung if self.sprung else None, self.boxes.w if self.sprung else None)
        if self.sprung:
            m.dof_armature[self.vadr[self.boxes.sprung]] = np.array(_mj['servo_armature'])[self.boxes.sprung]
            link_m = m.dof_M0[self.vadr] - self.armature + m.dof_armature[self.vadr]
            self.boxes.v_mesh[:], self.boxes.inv_m[:] = self.boxes.rounding(np, link_m, STEP_S, self.unhinged)
            self.armature = m.dof_armature[self.vadr].copy()
        #: Each sole's load as last read (`pose`, LOAD_S), and when; None since the reset.
        self.borne, self.borne_at = [0.0, 0.0], None
        #: Where the world has stepped to, s: `advance` returns on it without touching MjData.
        self.at = 0.0
        self.clock = lambda: self.data.time
        #: The pass in C (wbc_pass.c, `tools.cores.wbc.World`): its struct pointing at the
        #: arrays above and MuJoCo's once, its calls bound.
        self.passing = passing.laid(self, WOUND)
        #: The robot's steps between MuJoCo's in C where nothing else is asked of them (`steps`), laid at the
        #: first; False in `in_c` keeps them here (test_tick's twin).
        self._steps, self._ahead, self.in_c = None, False, True
        self._park()


    def wire(self, limbs):
        """The boards on their buses: a bus a limb, `limbs` [[joint index, ..], ..], their
        processes in lockstep with the world over the block."""
        self.block = Block(len(JOINTS), len(limbs))
        self.block.gains[:] = self.gains.ravel()
        self.block.limit[:] = self.limit
        self.block.air[:] = self.block.rds[:] = self._np.ones(len(JOINTS))
        self.block.envelope[0] = ENVELOPE
        self.block.drive[:] = self._np.array(_mj['heat']).ravel()
        self.block.rotor[:] = REFLECTED * ROTOR_FF * self._np.array(_mj['armature'])
        self.block.scale[:] = self._np.ones(len(JOINTS))
        self.block.emf[:] = self._np.array(_mj['emf'])
        self.block.ohm[:] = self._np.array(_mj['phase_ohm'])
        self.block.volts[0] = float(_mj['pack_phase_v'])
        for i, r in self.pairs:
            self.block.pair[i], self.block.pair[r] = r + 1, -(i + 1)
        self.buses = Buses(self.block, limbs)
        self.bus_of = self.buses.of
        atexit.register(self.close)

    def wire_native(self):
        """Wire the robot's driven joints to 21 `native://` STM32H753 boards across five extremity buses."""
        from tools.cores.native_body import NativeBody
        self.native_body = NativeBody(self)
        atexit.register(self.close)

    def close(self):
        """The buses' processes and native boards over, the block released."""
        if self.native_body is not None:
            self.native_body.close()
            self.native_body = None
        if self.buses is not None:
            self.buses.close()
            self.block.close()
            self.buses, self.block, self.bus_of = None, None, {}

    def _park(self):
        floor.park(self)

    def terrain(self, kind, z, x=0.0, heading=0.0):
        floor.place(self, kind, z, x, heading)
        self._mj.mj_forward(self.model, self.data)

    def scenario(self, name):
        floor.scenario(self, name)
        self._mj.mj_forward(self.model, self.data)

    def reset(self, degrees, where=(0.0, 1.0, 0.0), turn=(1.0, 0.0, 0.0, 0.0), rates=None,
              speed=(0.0, 0.0, 0.0)):
        """Every joint at {joint: degrees}, moving at `rates` (deg/s), its drive holding it
        there; the pelvis at `where` turned by the quaternion `turn`, moving at `speed` (m/s)."""
        np, d = self._np, self.data
        steps.behind(self)
        d.qpos[:] = d.qvel[:] = 0.0
        d.qpos[self.qadr] = np.clip(np.radians([degrees.get(j, 0) for j in JOINTS]), *stops(self.model))
        d.qvel[self.vadr] = np.radians([(rates or {}).get(j, 0) for j in JOINTS])
        d.qpos[0:3], d.qpos[3:7], d.qvel[0:3] = where, turn, speed
        self._park()
        loose.home(self.model, d, self.furnished)
        stiction.home(self.stuck)
        self._mj.mj_forward(self.model, d)
        self.shorted[:] = self.cut[:] = False
        self.testing[:] = 0.0
        self.model.dof_damping[self.vadr] = self.free
        self.target[:] = d.qpos[self.qadr]
        self.was[:], self.rate[:] = self.target, d.qvel[self.vadr]
        self.work = self.brake = self.heat = self.effort = 0.0
        self.passing.effort = self.passing.work = self.passing.brake = self.passing.heat = 0.0
        self.geared[:] = 0.0
        self.boxes.reset(d.qpos[self.qadr])
        self.motor[:] = 0.0
        self.link, self._steps = dclink.laid(self.boxes.sprung if self.sprung else None, self.boxes.w if self.sprung else None), None
        self.borne_at = None
        self.stamp, self.at, self.glitch_at, self.pending = d.time, d.time, None, {}
        self.push_until, self.pushed, self.laced = -1.0, False, False
        self.hung, d.xfrc_applied[:] = None, 0.0
        self.model.tendon_range[self.lace_at] = (0.0, 10.0)
        if self.native_body is not None:
            self.native_body.reset(self)
        if self.buses is not None:
            self.buses.drain()
            self.block.hold[:] = self.target
            self.block.air[:] = self.block.rds[:] = self._np.ones(len(JOINTS))
            self.block.warm[:] = self._np.zeros(len(JOINTS))
            self.block.epoch[0] += 1
            for bus in self.buses.each:
                for i in bus.indices:
                    bus.hold(i, math.degrees(self.target[i]))

    def write(self, index, degrees):
        """A setpoint: to its board over the bus, with the pass's others (`advance`)."""
        self.target[index] = math.radians(degrees)
        self.pending[index], self.pending_at = degrees, self.clock()

    def advance(self):
        """On to the clock, a step at a time: the pass's setpoints broadcast on each bus and
        every board polled, the boards' loops a lockstep, the world stepped on their torques;
        where nothing else is asked of the steps, between MuJoCo's in C (`steps.advanced`), the robot's
        gearboxes with them."""
        now = self.clock()
        if now <= self.at + 1e-9:
            return
        d = self.data
        if steps.alone(self):
            steps.advanced(self, now, ROOM)
            loose.stick(self.model, d, self.furnished, self.in_c)
            return
        steps.behind(self)
        np = self._np
        if self.buses is not None:
            for bus in self.buses.each:
                mine = ({i: self.pending.get(i, math.degrees(self.target[i]))
                         for i in bus.indices}
                        if any(i in self.pending for i in bus.indices) else {})
                bus.send(self.pending_at, now, mine)
            self.pending = {}
        else:
            span = now - self.stamp
            if span > 1e-9:
                np.divide(self.target - self.was, span, out=self.rate)
            self.was[:], self.stamp = self.target, now
        start, p = d.time, self.passing
        while d.time < now - 1e-9:
            if self.buses is not None:
                b = self.block
                if self.glitch_at is not None and d.time >= self.glitch_until:
                    b.rds[self.glitch_at], self.glitch_at = 1.0, None
                b.time[0] = d.time
                b.q[:], b.qd[:] = d.qpos[self.qadr], d.qvel[self.vadr]
                b.delta[:] = (WOUND * self.boxes.delta if BOXED else self.boxes.rigid(np, b.q)) + self.boxes.zero
                b.delta_d[:] = WOUND * (self.boxes.w - b.qd) * self.boxes.sprung if self.sprung else np.zeros(len(JOINTS))
                b.ahead[:] = WOUND * self.boxes.ahead(np, self.motor) if self.sprung else np.zeros(len(JOINTS))
                self._stroked()
                self.buses.step()
                d.ctrl[:] = b.ctrl
            elif self.sprung:
                # a joint whose box is not stepped has its rotor's speed its own (`gearbox.Boxes.step` leaves it the
                # mid-step's qd): no rate of a wind-up on its board
                ahead = WOUND * self.boxes.ahead(np, self.motor)
                wrate = WOUND * (self.boxes.w - d.qvel[self.vadr]) * self.boxes.sprung
                p.delta = self.boxes.delta.ctypes.data
                self._ctrl(ctypes.byref(p), d.time - start, ahead.ctypes.data, wrate.ctypes.data)
            else:
                self._ctrl(ctypes.byref(p), d.time - start, None, None)
            if self.native_body is not None:
                d.ctrl[:] = self.native_body.step(self, d.ctrl, STEP_S)
            self._motor(ctypes.byref(p), STEP_S)
            if self.sprung:
                qvel, qacc = d.qvel[self.vadr], d.qacc[self.vadr]
                th0 = np.tanh((self.boxes.w - qvel) / self.boxes.v_mesh)
                b0 = self.boxes.c + (self.boxes.mesh / self.boxes.v_mesh) * (1.0 - th0 * th0)
                half, third = 0.5 * STEP_S, STEP_S / 3.0
                h_mid = np.where(self.boxes.inv_m > 0.0, half / (1.0 + (third * b0) * self.boxes.inv_m), half)
                lim_live = np.where(self.shorted | self.cut, 0.0, self.limit)
                d.ctrl[:] = self.boxes.step(np, d.ctrl, d.qpos[self.qadr], qvel + h_mid * qacc,
                                            np.where(self.shorted, self.damping, 0.0), STEP_S,
                                            d.ctrl if self.buses is not None else self.feed,
                                            lim_live, self.gains[:, 0])
                self.motor[:] = np.where(self.boxes.tracked, self.boxes.applied, self.motor)
                p.delta = self.boxes.delta.ctypes.data
            pushing = d.time < self.push_until
            if pushing or self.pushed:
                d.xfrc_applied[:, 0:3] = 0.0
                d.xfrc_applied[self.torso, 0:3] = self.push_n if pushing else 0.0
            self.pushed = pushing
            if self.hung is not None:
                d.xfrc_applied[self.pelvis] = harness.wrench(d, self._np, self.hung, self.pelvis)
            stiction.stepped(self._mj, self.model, d, self.stuck, self.in_c)
            if self.sprung:
                self.boxes.moved(d.qpos[self.qadr])
            self._metered(ctypes.byref(p), self.boxes.w.ctypes.data if self.sprung else None, STEP_S)
            dclink.stepped(self, STEP_S)
            if self.laced:
                self._unlace()
            if ROOM:
                room.touched(self, STEP_S)
        self.at = d.time
        self.effort, self.work, self.brake, self.heat = p.effort, p.work, p.brake, p.heat
        if self.buses is not None:
            self.buses.drain()
        loose.stick(self.model, d, self.furnished, self.in_c)

    def _stroked(self):
        """The joints a rod drives (`linkage.RODS`) as their angles have them: the ratio
        over their size's to their boards, the rotor seen to MuJoCo and their boards' feed, the
        drag and a short's damping to MuJoCo."""
        m, b = self.model, self.block
        for i, joint, base, free in self.strokes:
            s = drives.ratio(joint, math.degrees(self.data.qpos[self.qadr[i]])) / drives.ratio(joint)
            b.scale[i] = s
            seen = drives.armature(joint) * s * s
            m.dof_armature[self.vadr[i]] = base if self.boxes.sprung[i] else base + REFLECTED * (seen - base)
            self.boxes.j[i] = seen
            b.rotor[i] = REFLECTED * ROTOR_FF * seen
            m.dof_frictionloss[self.vadr[i]] = (0.0 if self.unhinged[i]
                                                else BACKDRIVE * drives.backdrive(joint) * s)
            m.dof_damping[self.vadr[i]] = free + (self.damping[i] * s * s if self.shorted[i]
                                                  and not self.boxes.sprung[i] else 0.0)

    def dents(self):
        """Where the robot's mattress gives under it (`shown.dents`)."""
        return shown.dents(self, self._np)

    def props(self):
        """What lies on the floor (`shown.props`), and a lace snagged: ('lace', from, to), shoe
        to shoe."""
        m, d = self.model, self.data
        out = shown.props(self) + (boxed.props(self) if ROOM else [])
        if self.laced:
            out.append(('lace', tuple(d.site_xpos[m.site('lace_left').id]),
                        tuple(d.site_xpos[m.site('lace_right').id])))
        return out

    def rounds(self, props):
        """Whether each of `props` (`props()`') is round - the lodge's (`boxed.rounds`) -, the page drawing it so."""
        lodge, laced = (boxed.rounds(self) if ROOM else []), int(bool(self.laced))
        return [False] * (len(props) - len(lodge) - laced) + lodge + [False] * laced

    def lace(self):
        """The robot's left shoe's lace snagged on its right shoe: LACE_M of it between them, or as
        far apart as they are now."""
        self.model.tendon_range[self.lace_at] = (
            0.0, max(LACE_M, float(self.data.ten_length[self.lace_at])))
        self.laced = True

    def _unlace(self):
        """The lace pulled off its snag: its tension LACE_HOLD_N."""
        d = self.data
        pull = sum(abs(d.efc_force[i]) for i in range(d.nefc)
                   if d.efc_type[i] == self._mj.mjtConstraint.mjCNSTR_LIMIT_TENDON
                   and d.efc_id[i] == self.lace_at)
        if pull >= LACE_HOLD_N:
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

    def glitch(self, joint, kind, seconds=0.0, celsius=WARM_C):
        """Drive `joint`'s board glitched: 'soa' its switches SOA_RDS times their on-resistance
        for `seconds`, 'hot' its nodes at `celsius` at once. What it does of it, and says of it,
        is its own (`machine.body.heat`)."""
        if self.buses is None:
            raise MachineError('a glitch is a board\'s: this world has no buses')
        i = JOINTS.index(joint)
        if kind == 'soa':
            if self.glitch_at is not None:
                self.block.rds[self.glitch_at] = 1.0
            self.block.rds[i], self.glitch_at = SOA_RDS, i
            self.glitch_until = self.data.time + seconds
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

    def reading(self, index):
        """(degrees, deg/s, C, spent, derate, status) of a joint's drive as its board last
        answered the host (`machine.rig.buses`) - with no bus the world's own angle, cool."""
        self.advance()
        return self._reading(index)

    def name(self, node, index):
        """Drive `index`'s channels in the batch as node `node`'s angle."""
        self.keys += ['%s.angle.%s' % (node, key) for key in READING]
        self.named.append(index)

    def drives(self):
        """{'<node>.angle.<key>': float} of every named drive (`reading`), advanced once."""
        self.advance()
        return dict(zip(self.keys, [float(v) for i in self.named for v in self._reading(i)]))

    def _reading(self, index):
        if index in self.bus_of:
            return self.bus_of[index].reading(index)
        d = self.data
        return ((math.degrees(d.qpos[self.qadr[index]]), math.degrees(d.qvel[self.vadr[index]]))
                + QUIET[2:])

    def angle(self, index):
        """(degrees, deg/s) of a joint as its board last answered the host."""
        return self.reading(index)[:2]

    def _of(self, names):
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
                   for a in self._of(one) for b in self._of(other))

    def lifted(self, names):
        """The least distance, m, from segments `names`' geoms (`_of`) to the floor's slab."""
        slab = [self.model.geom(n).id for n in ('slab_a', 'slab_b')]
        return min(self._mj.mj_geomDistance(self.model, self.data, a, b, 0.5, None)
                   for a in self._of(names) for b in slab)

    def loose(self):
        """{hinge: degrees} of what hangs loose on the robot (`LOOSE`): the jeans' legs from its
        shins, its hair from its head."""
        return dict(zip(LOOSE, map(math.degrees, self.data.qpos[self.loose_at])))

    def pose(self):
        """The pelvis and the body: place, turn (quaternion), speeds (world), the centre of mass,
        the head's turn (its IMU, head_q*), each sole's load (N), and since the reset the drives'
        work done and braked and their heat (J), and the torque they held (N m s)."""
        self.advance()
        d, m, np = self.data, self.model, self._np
        omega = (d.xmat[self.pelvis].reshape(3, 3) @ d.qvel[3:6]).tolist()
        loads, force = [0.0, 0.0], np.zeros(6)
        if d.ncon:
            on = self.soles[m.geom_bodyid[d.contact.geom]].any(axis=1)
            for side in (0, 1):
                for i in np.flatnonzero(on[:, side]).tolist():
                    self._mj.mj_contactForce(m, d, i, force)
                    loads[side] += float(force[0])
        if LOAD_S and self.borne_at is not None:
            k = 1.0 - libm.exp(-(d.time - self.borne_at) / LOAD_S)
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
