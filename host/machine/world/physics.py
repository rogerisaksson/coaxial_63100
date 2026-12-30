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
import ctypes
import math
import os
from typing import Any

from machine import libm, libm_bound
from machine.body import dclink, figure, gearbox, peripherals, tipped
from machine.world import floor, hands, harness, loose, passing, queries, room, steps, stiction, wiring
from machine.rig.controller import Batch
from machine.body.mjcf import LOOSE, mjcf, stops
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
        import numpy as np                          # after the cap above: OpenBLAS on one thread
        self.mj = self._mj = mujoco                 # public as `wbc.Body.mj`; the tracer sets both
        self._np = np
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
        self._unasked(m)
        self._contacting(m)
        #: The named drives' channels, '<node>.angle.<key>' (READING), and their joints: one
        #: batch a pass (`drives`).
        self.keys, self.named = [], []
        self.batch = Batch(self.drives)
        #: The drives' energy since the reset: work done and braked (J), heat (J), and
        #: torque held (N m s) - what a muscle would pay for.
        self.work = self.brake = self.heat = self.effort = 0.0
        self._geared(m)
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

    def _unasked(self, m):
        """What is asked of the drives, at rest: the setpoints, the torques fed forward, the buses that bring them; and
        what befalls the robot, nothing yet."""
        np = self._np
        self.push_n, self.push_until, self.pushed = np.zeros(3), -1.0, False
        #: The robot's pelvis's place and turn hung in a harness (`hang`), or None.
        self.hung: Any = None
        #: The lace (`lace`), and whether it is snagged.
        self.lace_at, self.laced = m.tendon('lace').id, False
        #: A board glitched in its SOA (`glitch`): its index and until when.
        self.glitch_at, self.glitch_until = None, -1.0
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

    def _contacting(self, m):
        """The bodies the world asks after and what touches: the room's loose things, the contacts' slips, the soles."""
        np, mujoco = self._np, self._mj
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
        #: The robot's hands that grip (`hands`), none on a build without.
        self.hands = hands.laid(self)

    def _geared(self, m):
        """The drives' gearboxes and the link that feeds them, the joints' armatures theirs where a box is stepped."""
        np = self._np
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
        #: What of each drive's torque asked its board is told: 1 less its torque's drift once named (`wear.trimmed`).
        self.trim = np.ones(len(JOINTS))
        self.link = dclink.laid(self.boxes.sprung if self.sprung else None, self.boxes.w if self.sprung else None)
        if self.sprung:
            m.dof_armature[self.vadr[self.boxes.sprung]] = np.array(_mj['servo_armature'])[self.boxes.sprung]
            link_m = m.dof_M0[self.vadr] - self.armature + m.dof_armature[self.vadr]
            self.boxes.v_mesh[:], self.boxes.inv_m[:] = self.boxes.rounding(np, link_m, STEP_S, self.unhinged)
            self.armature = m.dof_armature[self.vadr].copy()


    def wire(self, limbs):
        """The boards on their buses: a bus a limb, `limbs` [[joint index, ..], ..], their
        processes in lockstep with the world over the block."""
        wiring.wire_buses(self, limbs, _mj, ENVELOPE, REFLECTED, ROTOR_FF)

    def wire_native(self):
        """Wire the robot's driven joints, a `native://` STM32H753 board each, across five extremity buses."""
        wiring.wire_native(self)

    def close(self):
        """The buses' processes and native boards over, the block released."""
        wiring.close(self)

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
        self.hands.home()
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

    def stand_at(self, x=0.0, z=0.0, heading=0.0, height=None):
        """The robot set in its stance: its joints (`figure.stand`) and its pelvis's tip (`tipped.rested`) as one, its ankles at
        `x`, `z`, where its props are told from, facing `heading` (rad), its pelvis `figure.ahead` of them and `height` m up,
        unsaid `figure.standing`'s."""
        on = figure.ahead()
        self.reset(figure.stand(), where=(x + on * libm.sin(heading), figure.standing() if height is None else height,
                                          z + on * libm.cos(heading)),
                   turn=tipped.rested(libm.cos(0.5 * heading), libm.sin(0.5 * heading)))

    def write(self, index, degrees):
        """A setpoint: to its board over the bus, with the pass's others (`advance`)."""
        self.target[index] = math.radians(degrees)
        self.pending[index], self.pending_at = degrees, self.clock()

    def _heard(self, now):
        """The pass's setpoints taken at `now`: broadcast on each bus, or the rate they moved at since the last."""
        if self.buses is not None:
            for bus in self.buses.each:
                mine = ({i: self.pending.get(i, math.degrees(self.target[i]))
                         for i in bus.indices}
                        if any(i in self.pending for i in bus.indices) else {})
                bus.send(self.pending_at, now, mine)
            self.pending = {}
            return
        span = now - self.stamp
        if span > 1e-9:
            self._np.divide(self.target - self.was, span, out=self.rate)
        self.was[:], self.stamp = self.target, now

    def _polled(self, d):
        """Every board polled at the world's angles and speeds, its loops run a lockstep: their torques the world's."""
        np, b = self._np, self.block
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

    def _boxed(self, d):
        """The drives' torques `d.ctrl` through their gearboxes, their rotors stepped on."""
        np = self._np
        qvel, qacc = d.qvel[self.vadr], d.qacc[self.vadr]
        th0 = np.tanh((self.boxes.w - qvel) / self.boxes.v_mesh)
        b0 = self.boxes.c + (self.boxes.mesh / self.boxes.v_mesh) * (1.0 - th0 * th0)
        half, third = 0.5 * STEP_S, STEP_S / 3.0
        h_mid = np.where(self.boxes.inv_m > 0.0, half / (1.0 + (third * b0) * self.boxes.inv_m), half)
        lim_live = np.where(self.shorted | self.cut, 0.0, self.limit)
        d.ctrl[:] = self.boxes.step(np, d.ctrl, d.qpos[self.qadr], qvel + h_mid * qacc,
                                    np.where(self.shorted, self.damping, 0.0), STEP_S,
                                    d.ctrl if self.buses is not None else self.feed,
                                    limit=lim_live, kp=self.gains[:, 0])
        self.motor[:] = np.where(self.boxes.tracked, self.boxes.applied, self.motor)
        self.passing.delta = self.boxes.delta.ctypes.data

    def _leant(self, d):
        """What pushes and what holds the robot laid on its torso and its pelvis."""
        pushing = d.time < self.push_until
        if pushing or self.pushed:
            d.xfrc_applied[:, 0:3] = 0.0
            d.xfrc_applied[self.torso, 0:3] = self.push_n if pushing else 0.0
        self.pushed = pushing
        if self.hung is not None:
            d.xfrc_applied[self.pelvis] = harness.wrench(d, self._np, self.hung, self.pelvis)

    def advance(self):
        """On to the clock, a step at a time: the pass's setpoints broadcast on each bus and
        every board polled, the boards' loops a lockstep, the world stepped on their torques;
        where nothing else is asked of the steps, between MuJoCo's in C (`steps.advanced`), the robot's
        gearboxes with them."""
        now = self.clock()
        if now <= self.at + 1e-9:
            return
        d = self.data
        self.hands.borne()
        if steps.alone(self):
            steps.advanced(self, now, ROOM)
            loose.stick(self.model, d, self.furnished, self.in_c)
            return
        steps.behind(self)
        self._heard(now)
        start, p = d.time, self.passing
        while d.time < now - 1e-9:
            if self.buses is not None:
                self._polled(d)
            elif self.sprung:
                # a joint whose box is not stepped has its rotor's speed its own (`gearbox.Boxes.step` leaves it the
                # mid-step's qd): no rate of a wind-up on its board
                ahead = WOUND * self.boxes.ahead(self._np, self.motor)
                wrate = WOUND * (self.boxes.w - d.qvel[self.vadr]) * self.boxes.sprung
                p.delta = self.boxes.delta.ctypes.data
                self._ctrl(ctypes.byref(p), d.time - start, ahead.ctypes.data, wrate.ctypes.data)
            else:
                self._ctrl(ctypes.byref(p), d.time - start, None, None)
            if self.native_body is not None:
                d.ctrl[:] = self.native_body.step(self, d.ctrl, STEP_S)
            self._motor(ctypes.byref(p), STEP_S)
            if self.sprung:
                self._boxed(d)
            self._leant(d)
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
        queries.stroked(self, REFLECTED, ROTOR_FF, BACKDRIVE)

    def dents(self):
        """Where the robot's mattress gives under it (`shown.dents`)."""
        return queries.dents(self)

    def props(self):
        """What lies on the floor (`shown.props`), and a snagged lace."""
        return queries.props(self, ROOM)

    def rounds(self, props):
        """Whether each of `props` is round (`boxed.rounds`)."""
        return queries.rounds(self, props, ROOM)

    def lace(self):
        """Snag the robot's left shoe's lace on its right shoe."""
        queries.lace(self)

    def _unlace(self):
        queries.unlace(self)

    def push(self, force, seconds):
        """A shove on the torso, world newtons, for `seconds`."""
        queries.push(self, force, seconds)

    def hang(self):
        """Hang the robot's pelvis where it is in a harness."""
        queries.hang(self)

    def pull(self):
        """Force and moment read by a load cell in the harness."""
        return queries.pull(self)

    def glitch(self, joint, kind, seconds=0.0, celsius=WARM_C):
        """Glitch drive `joint`'s board ('soa' or 'hot')."""
        queries.glitch(self, joint, kind, seconds, celsius, SOA_RDS)

    def arm(self, index):
        """Re-arm joint `index`'s board gates on the next pass."""
        queries.arm(self, index)

    def short(self, index):
        """Short joint `index`'s board phases through the low sides."""
        queries.short(self, index)

    def off(self, index):
        """Turn joint `index`'s board gates off (zero torque)."""
        queries.off(self, index)

    def test(self, index, amps):
        """Run a cut board's d-axis check current `amps`."""
        queries.test(self, index, amps)

    def drawn(self):
        """Instantaneous electrical power drawn by the robot's drives, W."""
        return queries.drawn(self)

    def reading(self, index):
        """(degrees, deg/s, C, spent, derate, status) of a joint's drive."""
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
        return queries.raw_reading(self, index)

    def angle(self, index):
        """(degrees, deg/s) of a joint as its board last answered the host."""
        return self.reading(index)[:2]

    def _of(self, names):
        return queries.of_geoms(self, names)

    def gap(self, one, other, reach=0.3):
        """Least distance, m, between the geoms of segments `one` and `other`."""
        return queries.gap(self, one, other, reach=reach)

    def lifted(self, names):
        """Least distance, m, from segments `names`' geoms to the floor slab."""
        return queries.lifted(self, names)

    def loose(self):
        """{hinge: degrees} of what hangs loose on the robot (`LOOSE`)."""
        return queries.loose_hinges(self)

    def pose(self):
        """Pelvis pose, speeds, CoM, head quaternion, sole loads, and energy totals."""
        return queries.pose(self, LOAD_S)
