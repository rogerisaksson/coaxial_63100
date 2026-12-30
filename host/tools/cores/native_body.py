"""The robot's body on `native://` STM32H753 boards over its five extremity buses, this its computer.

Each board and each bus a process of its own (`sil_node`, `sil_bus`) on one shared block (`sil_plane`).

    world.wire_native()    # a board a drive on 5 buses, 50 kHz FOC and 10 Mbit/s Modbus RTU in lockstep

Each driven joint's board runs its firmware's own C - its 50 kHz FOC current regulator, TIM1 SVPWM, ADC1-3
front end, STO chain and thermal network, and its joint's servo (`board_joint.c`) - while MuJoCo owns the coupled
rigid-body dynamics. Brought up, each board is configured by the drive it is on and homed at the laid pose
(`sil_master`). Each 1 ms pass gives every board its turn round its limb, back to back at the bus's rate: one
FC23 transaction writes the law's setpoint, stiffness, feed and limit for it - a parallel pair's current - and
reads its status and readings back, the pelvis board's BNO085 among them; each bus carries its frames across its
line into every board's ears, each at its time on the wire; every board runs its joint's law and its FOC; the
boards' mean electromagnetic torques go back to MuJoCo. A lockstep: semaphores hand each round on, every board's
process in parallel.
"""
import math
import multiprocessing

import numpy as np

from machine import blas
from machine.body import cables, drives
from machine.body.figure import JOINTS
from machine.senses import edge
from tools.cores import native, native_library, sil_bus, sil_imu, sil_master, sil_node, sil_plane

_SIL = sil_node.SIL
#: The robot's attitude's report interval, s: the BNO085's rotation vector and gyroscope at their fastest, 400 Hz
#: (BNO08X datasheet Figure 6-16).
IMU_S = 1.0 / 400.0

#: A board's homing poll is asked this many rounds at the most, and each of its bring-up's writes. At the line's
#: bit error rate (`edge.LINE_BER`, 1e-7) a poll and its answer, 232 bits, break once in 43 000; three in a row
#: once in 8e13 bring-ups: a board silent through them all is no noise, and its bring-up is refused.
HOMING_POLLS = 3
#: How long a board's or a bus's process told to stop is waited for before it is ended, s.
STOP_WAIT_S = 5.0


def _rows_of(world):
    """([each bus's rows], [(its bus, its unit, its joint's index and name, whether it ends the bus)] a driven joint)."""
    rows: list = []
    limbs: list = []
    for b, (_name, joints) in enumerate(edge.LIMBS):
        driven = [j for j in joints if world.driven[JOINTS.index(j)]]
        limbs.append([len(rows) + u for u in range(len(driven))])
        rows += [(b, u, JOINTS.index(j), j, u == len(driven) - 1) for u, j in enumerate(driven, 1)]
    return limbs, rows


class NativeBody:

    """All driven joints of a `physics.World` backed by live `native://` boards on five buses, each a process."""

    def __init__(self, world):
        native_library.ensure()
        vdc = float(world.link['v'])
        self.pairs = [(int(p), int(r)) for p, r in world.pairs]
        self.pair_by = {p: (p, r, 0) for p, r in self.pairs}
        self.pair_by.update({r: (p, r, 1) for p, r in self.pairs})
        self.limbs, self.rows = _rows_of(world)
        self.kt_m = [float(drives.of(j)[1].kt_motor) for _b, _u, _i, j, _e in self.rows]
        self.ratio = [float(drives.ratio(j)) for _b, _u, _i, j, _e in self.rows]
        self.by_joint = {idx: k for k, (_b, _u, idx, _j, _e) in enumerate(self.rows)}
        self.kt_j = [float(world.kt[idx]) for _b, _u, idx, _j, _e in self.rows]
        n, nb = len(self.rows), len(self.limbs)
        self.procs, self.go, self.bus_go = [], [], []
        self.plane, self.closed = sil_plane.Plane(n, nb), False
        try:
            ctx = multiprocessing.get_context('spawn')
            self.go, self.done, self.bus_go, self.bus_done = (
                [ctx.Semaphore(0) for _ in range(count)] for count in (n, n, nb, nb))
            self.procs = self._processes(ctx, vdc)
            self.frames, self.errors = [0] * n, [0] * n
            self.seen: list = [None] * n
            self.imus = sil_imu.Imus(world, [idx for _b, _u, idx, _j, _e in self.rows],
                                     [j for _b, _u, _i, j, _e in self.rows])
            #: The robot's attitude's board: the axis bus's on the pelvis (`drives.mount`), its BNO085 read each pass.
            self.imu_k = self._pelvic()
            self.imu = None
            for proc in self.procs:
                proc.start()
            self._waited(self.done + self.bus_done)
            self._armed()
            self.us = int(round(max(float(c) for c in self.plane.clock) * 1e6))
            self.reset(world)
        except BaseException:
            self.close()
            raise

    def _processes(self, ctx, vdc):
        """Each board's process, then each bus's, none started: `ctx` starts them, the link at `vdc` V."""
        n, nb = len(self.rows), len(self.limbs)
        boards = [ctx.Process(target=sil_node.serve, daemon=True, args=(
            self.plane.name, n, nb, k, u, native.TERMINATE if end else 0, idx),
            kwargs={'joint': j, 'vdc': vdc, 'go': self.go[k], 'done': self.done[k]})
            for k, (_b, u, idx, j, end) in enumerate(self.rows)]
        lines = cables.rs485_buses()
        return boards + [ctx.Process(target=sil_bus.serve, daemon=True, args=(
            self.plane.name, n, nb, b, rows, lines[b], self.bus_go[b]),
            kwargs={'done': self.bus_done[b], 'goes': self.go, 'dones': self.done})
            for b, rows in enumerate(self.limbs)]

    def _pelvic(self):
        """The row of the axis bus's board on the pelvis (`drives.mount`), None where there is none."""
        for k in self.limbs[0]:
            at = drives.board(self.rows[k][3]) or drives.mount(self.rows[k][3]) or ('',)
            if at[0] == 'pelvis':
                return k
        return None

    def _armed(self):
        """Every board armed, else raised by its joint's name."""
        refused = [row[3] for k, row in enumerate(self.rows) if self.plane.armed[k] < 0]
        if refused:
            raise RuntimeError('native boards %s failed to arm' % ', '.join(refused))

    def _shaft(self, idx, q, qd):
        """Motor shaft mechanical angle (rad) and speed (rad/s) for joint `idx`."""
        if idx in self.pair_by:
            p, r, side = self.pair_by[idx]
            rp, rr = self.ratio[self.by_joint[p]], self.ratio[self.by_joint[r]]
            sign = 1.0 - 2.0 * side
            return rp * float(q[p]) + sign * rr * float(q[r]), rp * float(qd[p]) + sign * rr * float(qd[r])
        k = self.by_joint[idx]
        return self.ratio[k] * float(q[idx]), self.ratio[k] * float(qd[idx])

    def _posed(self, world):
        """Every board's shaft and link laid on the block from `world`: a round's first step, none on a body
        closed."""
        if self.closed:
            raise RuntimeError('the native body is closed: no round on it')
        q, qd, vdc = world.data.qpos[world.qadr], world.data.qvel[world.vadr], float(world.link['v'])
        for k, (_b, _u, idx, _j, _e) in enumerate(self.rows):
            self.plane.shaft[k] = (*self._shaft(idx, q, qd), vdc)

    def _gone(self):
        """The boards' joints and the buses whose processes have ended."""
        names = [row[3] for row in self.rows] + ['bus %d' % b for b in range(len(self.limbs))]
        return [name for name, proc in zip(names, self.procs) if not proc.is_alive()]

    def _waited(self, sems):
        """Every one of `sems` taken, a round's end. A process gone before it ends the body: closed, its name
        raised - no round is waited for past the processes that run it (`sil_plane.waited`)."""
        try:
            for sem in sems:
                if not sil_plane.waited(sem, self._gone):
                    raise RuntimeError('native %s ended in a round' % ', '.join(self._gone()))
        except BaseException:
            self.close()
            raise

    def _all(self, mode):
        """A round of `mode` on every board, waited for."""
        self.plane.ctl[sil_plane.MODE] = mode
        for sem in self.go:
            sem.release()
        self._waited(self.done)

    def reset(self, world):
        """Zero phase currents and align every board's shaft pose to `world` after `World.reset`: the shafts set
        anew, every board brought up and homed again on them."""
        self._posed(world)
        self._all(sil_plane.RESET)
        self._brought_up(world)

    def _iq_targets(self, world, ctrl):
        """Per-joint motor q-axis current command (A) from `ctrl` (N m), mixing parallel pairs."""
        iq = {}
        for p, r in self.pairs:
            a = 0.0 if (world.shorted[p] or world.cut[p]) else float(ctrl[p]) / float(world.kt[p])
            b = 0.0 if (world.shorted[r] or world.cut[r]) else float(ctrl[r]) / float(world.kt[r])
            iq[p], iq[r] = a + b, a - b
        for k, (_b, _u, idx, _j, _e) in enumerate(self.rows):
            if idx not in iq:
                iq[idx] = 0.0 if (world.shorted[idx] or world.cut[idx]) else float(ctrl[idx]) / self.kt_j[k]
        return iq

    def _rounds(self, frames, step_s=1e-3):
        """A tick with `frames` ({bus: [frame, ..]}) on the wire: each bus's carried, every board run; the
        answers each board gave ({row: bytes})."""
        plane = self.plane
        for b in range(len(self.limbs)):
            out = frames.get(b, ())
            plane.down_n[b] = len(out)
            for f, frame in enumerate(out):
                plane.down[b, f, :len(frame)] = np.frombuffer(frame, np.uint8)
                plane.down_len[b, f] = len(frame)
        plane.ctl[sil_plane.START] = self.us
        self.us += max(1, int(round(step_s * 1e6)))
        plane.ctl[sil_plane.TARGET], plane.ctl[sil_plane.MODE] = self.us, sil_plane.TICK
        for sem in self.bus_go:
            sem.release()
        self._waited(self.bus_done)
        return {k: bytes(plane.up[b, j, :int(plane.up_len[b, j])])
                for b, rows in enumerate(self.limbs) for j, k in enumerate(rows) if plane.up_len[b, j]}

    def _told(self, asked, what):
        """`asked` ({row: its writes}, a board a bus) a round, each board's answers read (`sil_master.written`): one
        missing or broken - its line's noise - asked again, HOMING_POLLS rounds at the most, as a homing poll is; a
        board that refused one, or left one unanswered through them all, refused by its joint's name - run on, it
        ran on what it never took."""
        for _ in range(HOMING_POLLS):
            said = self._rounds({self.rows[k][0]: frames for k, frames in asked.items()})
            got = {k: sil_master.written(frames, said.get(k, b'')) for k, frames in asked.items()}
            refused = ['%s (exception %d)' % (self.rows[k][3], code) for k, code in got.items() if code]
            if refused:
                raise RuntimeError('native boards %s refused %s' % (', '.join(refused), what))
            asked = {k: frames for k, frames in asked.items() if got[k] is None}
            if not asked:
                return
        raise RuntimeError('native boards %s left %s unanswered %d rounds'
                           % (', '.join(self.rows[k][3] for k in asked), what, HOMING_POLLS))

    def _told_ratios(self):
        """The gearbox's ratio each board is told: a pair's 0, its current told outright."""
        return [0.0 if idx in self.pair_by else self.ratio[k] for k, (_b, _u, idx, _j, _e) in enumerate(self.rows)]

    def _homed(self, ours, ratio):
        """{row: its state, None unanswered} of the boards `ours` {bus: row}, polled HOMING_POLLS rounds at the most: one
        with a `ratio` of its own silent through them refused by its joint's name."""
        homed: dict = dict.fromkeys(ours.values())
        again = ours
        for _ in range(HOMING_POLLS):
            said = self._rounds({b: [sil_master.poll(self.rows[k][1])] for b, k in again.items()})
            homed.update({k: sil_master.state(said.get(k, b'')) for k in again.values()})
            again = {b: k for b, k in ours.items() if homed[k] is None and ratio[k] > 0.0}
            if not again:
                return homed
        raise RuntimeError('native boards %s left their homing poll unanswered %d rounds'
                           % (', '.join(self.rows[k][3] for k in again.values()), HOMING_POLLS))

    def _brought_up(self, world):
        """Every board told what it drives - its damping, gearbox, torque a q amp; a pair's ratio 0 - and its gate
        on, then homed: its zero what puts its own reading on the laid joint's angle. A homing poll left
        unanswered - its line's noise - is asked again, HOMING_POLLS rounds at the most; a board silent through
        them is refused by its joint's name: left unhomed without a word, it served its joint off its zero. Each
        write's answer is read so too (`_told`): a board that refused one ran on what it never took."""
        q, kd = world.data.qpos[world.qadr], [float(world.gains.reshape(-1)[2 * idx + 1]) for _b, _u, idx, _j, _e in self.rows]
        ratio = self._told_ratios()
        for u in range(max(len(rows) for rows in self.limbs)):
            ours = {b: rows[u] for b, rows in enumerate(self.limbs) if u < len(rows)}
            imu = {k: IMU_S if k == self.imu_k else 0.0 for k in ours.values()}
            self._told({k: [sil_master.configured(self.rows[k][1], kd[k], ratio[k], self.kt_j[k], 0.0, imu[k]),
                            sil_master.gate(self.rows[k][1])] for k in ours.values()}, 'their configuration and gate')
            homed = self._homed(ours, ratio)
            zero = {k: float(q[self.rows[k][2]]) - st[0] for k, st in homed.items() if st is not None and ratio[k] > 0.0}
            self._told({k: [sil_master.configured(self.rows[k][1], kd[k], ratio[k], self.kt_j[k], zero[k], imu[k])]
                        for k in ours.values() if k in zero}, 'their zero')

    def step(self, world, ctrl, step_s):
        """Every board's turn round its limb (FC23): the law's words for it, a pair's current beside, written and
        its status and readings answered in the one transaction; the buses and boards a tick on; joint torques
        back."""
        iq = self._iq_targets(world, ctrl)
        self._posed(world)
        self._pipe_imu(world)
        frames = {b: [sil_master.turn(world, self.rows[k][1], self.rows[k][2],
                                      iq[self.rows[k][2]] if self.rows[k][2] in self.pair_by else None)
                      for k in rows] for b, rows in enumerate(self.limbs)}
        said = self._rounds(frames, step_s)
        for k in range(len(self.rows)):
            got = sil_master.state(said.get(k, b''))
            self.frames[k] += 1
            self.errors[k] += int(got is None)
            self.seen[k] = got if got is not None else self.seen[k]
            self.imu = got[6] if (got is not None and k == self.imu_k) else self.imu
        return self._torques(world, ctrl)

    def felt(self, y):
        """The law's attitude in `y` (`edge`'s QUAT) as the pelvis board's BNO085 last answered: its 9-axis rotation
        vector - its heading the magnetometer's - off the twin's world (z up) into the robot's (y up); MuJoCo's
        until it is had. The BNO085's rates and specific force (Q9, Q8 at 400-500 Hz, the law at 1 kHz) are answered
        too, but stay MuJoCo's: through them the stand's identification lost two in three of its trusted base
        parameters, so the law takes them only once its own estimate does (`self.imu`'s second and third)."""
        if self.imu is None or (self.imu[3] & 7) != 7:
            return y
        (i, j, k, r), _gyro, _accel, _had = self.imu
        # The twin's world is the robot's turned +90 deg about x (`sil_imu.TO_TWIN`): q = (cos 45, -sin 45, 0, 0) x
        # the twin's, in quaternions - no matrix's diagonal to lose a small tilt in.
        c = math.sqrt(0.5)
        q = np.array([c * (r + i), c * (i - r), c * (j + k), c * (k - j)])
        y[edge.QUAT] = q / blas.norm(q)
        return y

    def _torques(self, world, ctrl):
        """Joint torques from the boards' mean motor torques, parallel pairs unmixed."""
        tau = {idx: float(self.plane.torque[k]) for k, (_b, _u, idx, _j, _e) in enumerate(self.rows)}
        out = ctrl.copy()
        for p, r in self.pairs:
            km = self.kt_m[self.by_joint[p]]
            out[p] = float(world.kt[p]) * (tau[p] + tau[r]) / (2.0 * km)
            out[r] = float(world.kt[r]) * (tau[p] - tau[r]) / (2.0 * km)
        for k, (_b, _u, idx, _j, _e) in enumerate(self.rows):
            if idx not in self.pair_by:
                out[idx] = self.kt_j[k] * tau[idx] / self.kt_m[k]
        return out

    def _pipe_imu(self, world):
        """Every board's BNO085 fed what its place on the robot feels (`sil_imu`)."""
        self.imus.felt(world, self.plane.imu)
        self.plane.piped[:] = 1

    def pilot(self, volts, hz=_SIL['pilot_hz'], noise=0.0):
        """Set the master STO pilot amplitude (V) on every board across all five buses, from the next round."""
        self.plane.pilot[:] = (float(volts), float(hz), float(noise))
        self.plane.ctl[sil_plane.PILOTED] += 1

    def noise(self, ber, seed=1):
        """Every bus's line flipping a bit at `ber`, drawn from `seed`, from the next round."""
        self.plane.noise[:] = (float(ber), float(seed))
        self.plane.ctl[sil_plane.NOISED] += 1

    def stats(self):
        """Aggregate Modbus, FOC, thermal and STO telemetry across all boards."""
        st = self.plane.status
        return {'boards': len(self.rows), 'buses': len(self.limbs), 'frames': sum(self.frames),
                'comm_errors': sum(self.errors), 'armed': int((st[:, 2] != 0.0).sum()),
                'faults': int((st[:, 1] != 0.0).sum()), 'overruns': int(st[:, 3].sum()),
                'max_ntc_c': float(st[:, 4].max()), 'flips': int(self.plane.flips.sum())}

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        """Every board's and bus's process gone - those started, a set started in part too -, the block let go
        and unlinked whatever their ends raise."""
        if getattr(self, 'closed', True):
            return
        plane, self.closed = self.plane, True
        try:
            plane.ctl[sil_plane.MODE] = sil_plane.STOP
            for sem in self.go + self.bus_go:
                sem.release()
            for proc in (p for p in self.procs if p.pid is not None):
                proc.join(STOP_WAIT_S)
                if proc.is_alive():
                    proc.terminate()
                    proc.join(1.0)
        finally:
            plane.close()
            plane.unlink()
