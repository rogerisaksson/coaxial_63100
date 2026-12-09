"""The robot's body wired to `native://` STM32H753 boards across its five extremity buses.

    world.wire_native()    # 21 boards on 5 buses, 50 kHz FOC and 10 Mbit/s Modbus RTU in lockstep

Each driven joint owns an independent `native_board` shared library (board/src, comms/, drive/,
board/native) running its 50 kHz FOC current regulator, TIM1 SVPWM, ADC1-3 front end, STO chain
and 20-node thermal network while MuJoCo owns the coupled rigid-body dynamics. Each 1 ms pass
sends every board's q-axis current command in a CRC-16 Modbus RTU `0x6E` frame on its extremity
bus, aligns the shaft angle and speed from MuJoCo, runs all five limbs in parallel for 1000 us
in lockstep and applies the boards' mean electromagnetic torques back to MuJoCo.
"""
from concurrent.futures import ThreadPoolExecutor
import ctypes
import math

from machine.body import compile as body_compile, drives, peripherals
from machine.body.figure import JOINTS
from machine.senses import edge
from tools.cores import native
from tools.cores.native_board import SEED

_BUS = peripherals.bus()
_SIL = _BUS['native']
#: Motor electrical assumptions for coaxial outrunners on the robot's body (`peripherals.bus()['native']`).
POLE_PAIRS = float(_SIL['pole_pairs'])
INDUCTANCE_H = float(_SIL['inductance_h'])
FOC_BW_HZ = float(_SIL['foc_bw_hz'])
#: RS485 extremity bus character period derived from `bus['baud']` (10 bits/char).
BUS_CHAR_US = int(_BUS['char_us'])


def _bind(lib):
    """Bind ctypes signatures on a copied `native_board` library instance."""
    lib.fake_char_us.argtypes = [ctypes.c_uint32]
    lib.native_hand.argtypes = [ctypes.c_uint8] * 3
    lib.native_afe.argtypes = [ctypes.c_double] * 5 + [ctypes.c_uint32]
    lib.native_link.argtypes = [ctypes.c_double]
    lib.native_pilot.argtypes = [ctypes.c_double] * 3
    lib.native_imu.argtypes = [ctypes.POINTER(ctypes.c_double)]
    lib.native_seconds.restype = ctypes.c_double
    lib.native_body_attach.argtypes = [ctypes.c_double] * 10
    lib.native_body_attach.restype = ctypes.c_int
    lib.native_body_reset.argtypes = [ctypes.c_double] * 3
    lib.native_body_status.argtypes = [ctypes.POINTER(ctypes.c_double)]
    lib.native_body_limb_tick.argtypes = [
        ctypes.POINTER(ctypes.c_void_p), ctypes.c_int, ctypes.POINTER(ctypes.c_uint8),
        ctypes.POINTER(ctypes.c_int32), ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ctypes.c_double, ctypes.c_uint64, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int32)]
    lib.native_body_limb_tick.restype = None
    return lib


class _Slot:

    """One driven joint's `native://` STM32H753 board on its extremity bus."""

    def __init__(self, lib, unit, flags, joint_idx, joint_name, kt_j, vdc, afe):
        self.lib = _bind(lib)
        self.unit, self.joint_idx, self.joint = unit, joint_idx, joint_name
        _, sz = drives.of(joint_name)
        self.kt_m, self.kt_j = float(sz.kt_motor), float(kt_j)
        self.ratio = float(drives.ratio(joint_name))
        self.status_buf = (ctypes.c_double * 7)()
        lib.native_hand(unit, unit, flags)
        lib.native_open()
        lib.native_afe(*afe, SEED | (joint_idx + 1))
        lib.native_link(vdc)
        lib.fake_char_us(BUS_CHAR_US)
        lam = self.kt_m / (1.5 * POLE_PAIRS)
        bw = 2.0 * math.pi * FOC_BW_HZ
        kp, ki = bw * INDUCTANCE_H, bw * float(sz.r)
        i_max = max(_SIL['i_max_scale'] * float(sz.amps), _SIL['i_max_floor_a'])
        rc = lib.native_body_attach(float(sz.r), INDUCTANCE_H, INDUCTANCE_H, lam, POLE_PAIRS,
                                    vdc, kp, ki, i_max, float(_SIL['ntc_trip_c']))
        if rc != 0:
            raise RuntimeError('native board %s (unit %d) failed to arm (%d)' % (joint_name, unit, rc))
        self.tick_fn = ctypes.cast(lib.native_body_tick, ctypes.c_void_p).value
        self.frames = 0
        self.comm_errors = 0


class _Limb:

    """One extremity RS485 bus of `native://` boards stepped in a single C batch call."""

    def __init__(self, name, slots):
        self.name, self.slots = name, slots
        n = len(slots)
        self.n = n
        self.ticks = (ctypes.c_void_p * n)(*[s.tick_fn for s in slots])
        self.units = (ctypes.c_uint8 * n)(*[s.unit for s in slots])
        self.iq_ma = (ctypes.c_int32 * n)()
        self.theta = (ctypes.c_double * n)()
        self.omega = (ctypes.c_double * n)()
        self.torques = (ctypes.c_double * n)()
        self.errs = (ctypes.c_int32 * n)()
        self._run = slots[0].lib.native_body_limb_tick

    def step(self, iq_cmd, shaft_fn, q, qd, vdc, target_us):
        """Pack limb commands, run all boards in C (GIL released) and tally Modbus stats."""
        lim_ma = int(_SIL['iq_clamp_ma'])
        for k, s in enumerate(self.slots):
            iq = iq_cmd[s.joint_idx]
            self.iq_ma[k] = max(-lim_ma, min(lim_ma, int(round(iq * 1000.0))))
            self.theta[k], self.omega[k] = shaft_fn(s.joint_idx, q, qd)
        self._run(self.ticks, self.n, self.units, self.iq_ma, self.theta, self.omega,
                  vdc, target_us, self.torques, self.errs)
        for k, s in enumerate(self.slots):
            s.frames += 1
            s.comm_errors += int(self.errs[k] != 0)


class NativeBody:

    """All driven joints of a `physics.World` backed by live `native://` boards on five buses."""

    def __init__(self, world):
        board_path, _ = native._libraries()
        afe = native.afe_values()
        vdc = float(world.link['v'])
        self.pairs = [(int(p), int(r)) for p, r in world.pairs]
        self.pair_by = {p: (p, r, 0) for p, r in self.pairs}
        self.pair_by.update({r: (p, r, 1) for p, r in self.pairs})
        self.limbs, self.slots, self.by_joint = [], [], {}
        self.pool = ThreadPoolExecutor(max_workers=len(edge.LIMBS))

        def build_limb(spec):
            name, joints = spec
            driven = [(JOINTS.index(j), j) for j in joints if world.driven[JOINTS.index(j)]]
            slots = []
            try:
                for unit, (idx, j) in enumerate(driven, 1):
                    lib = native._copy(board_path)
                    try:
                        slot = _Slot(lib, unit, native.TERMINATE if unit == len(driven) else 0,
                                     idx, j, world.kt[idx], vdc, afe)
                    except BaseException:
                        native.unload(lib)
                        raise
                    slots.append(slot)
            except BaseException:
                for slot in slots:
                    native.unload(slot.lib)
                raise
            return _Limb(name, slots)

        try:
            self.limbs = list(self.pool.map(build_limb, edge.LIMBS))
            self.slots = [slot for limb in self.limbs for slot in limb.slots]
            self.by_joint = {slot.joint_idx: slot for slot in self.slots}
            self.us = int(round(max(s.lib.native_seconds() for s in self.slots) * 1e6))
            self._imu_buf = (ctypes.c_double * 13)()
            self.reset(world)
        except BaseException:
            self.close()
            raise

    def reset(self, world):
        """Zero phase currents and align every board's shaft pose to `world` after `World.reset`."""
        q, qd = world.data.qpos[world.qadr], world.data.qvel[world.vadr]
        vdc = float(world.link['v'])
        for slot in self.slots:
            q_m, qd_m = self._shaft(slot.joint_idx, q, qd)
            slot.lib.native_body_reset(q_m, qd_m, vdc)

    def _shaft(self, idx, q, qd):
        """Motor shaft mechanical angle (rad) and speed (rad/s) for joint `idx`."""
        if idx in self.pair_by:
            p, r, side = self.pair_by[idx]
            rp, rr = self.by_joint[p].ratio, self.by_joint[r].ratio
            sign = 1.0 if side == 0 else -1.0
            return rp * float(q[p]) + sign * rr * float(q[r]), rp * float(qd[p]) + sign * rr * float(qd[r])
        s = self.by_joint[idx]
        return s.ratio * float(q[idx]), s.ratio * float(qd[idx])

    def _iq_targets(self, world, ctrl):
        """Per-joint motor q-axis current command (A) from `ctrl` (N m), mixing parallel pairs."""
        iq = {}
        for p, r in self.pairs:
            a = 0.0 if (world.shorted[p] or world.cut[p]) else float(ctrl[p]) / float(world.kt[p])
            b = 0.0 if (world.shorted[r] or world.cut[r]) else float(ctrl[r]) / float(world.kt[r])
            iq[p], iq[r] = a + b, a - b
        for slot in self.slots:
            idx = slot.joint_idx
            if idx not in iq:
                iq[idx] = 0.0 if (world.shorted[idx] or world.cut[idx]) else float(ctrl[idx]) / slot.kt_j
        return iq

    def step(self, world, ctrl, step_s):
        """Command all 21 boards via Modbus RTU, step 5 limbs in parallel and return joint torques."""
        pool = self.pool
        if pool is None:
            raise RuntimeError('NativeBody is closed')
        q, qd = world.data.qpos[world.qadr], world.data.qvel[world.vadr]
        vdc = float(world.link['v'])
        iq_cmd = self._iq_targets(world, ctrl)
        target = self.us + max(1, int(round(step_s * 1e6)))
        self.us = target
        futs = [pool.submit(limb.step, iq_cmd, self._shaft, q, qd, vdc, target)
                for limb in self.limbs]
        for fut in futs:
            fut.result()
        motor_tau = {s.joint_idx: limb.torques[k] for limb in self.limbs
                     for k, s in enumerate(limb.slots)}
        out = ctrl.copy()
        for p, r in self.pairs:
            tm1, tm2 = motor_tau[p], motor_tau[r]
            km = self.by_joint[p].kt_m
            out[p] = float(world.kt[p]) * (tm1 + tm2) / (2.0 * km)
            out[r] = float(world.kt[r]) * (tm1 - tm2) / (2.0 * km)
        for slot in self.slots:
            idx = slot.joint_idx
            if idx not in self.pair_by:
                out[idx] = slot.kt_j * (motor_tau[idx] / slot.kt_m)
        self._pipe_imu(world)
        return out

    def _pipe_imu(self, world):
        """Pipe the pelvis IMU (accel, gyro, mag, quat i j k real) into the axis board's BNO085."""
        d = world.data
        qw, qx, qy, qz = (float(v) for v in d.qpos[3:7])
        wx, wy, wz = (float(v) for v in d.qvel[3:6])
        self._imu_buf[:] = (0.0, body_compile.G_M_S2, 0.0, wx, wy, wz, 0.0, 0.0, 0.0, qx, qy, qz, qw)
        self.slots[0].lib.native_imu(self._imu_buf)

    def pilot(self, volts, hz=_SIL['pilot_hz'], noise=0.0):
        """Set the master STO pilot amplitude (V) on every board across all five buses."""
        for slot in self.slots:
            slot.lib.native_pilot(float(volts), float(hz), float(noise))

    def stats(self):
        """Aggregate Modbus, FOC, thermal and STO telemetry across all 21 boards."""
        frames = sum(s.frames for s in self.slots)
        errors = sum(s.comm_errors for s in self.slots)
        armed = faults = overruns = 0
        max_ntc = 0.0
        for s in self.slots:
            s.lib.native_body_status(s.status_buf)
            faults += int(s.status_buf[1] != 0.0)
            armed += int(s.status_buf[2] != 0.0)
            overruns += int(s.status_buf[3])
            max_ntc = max(max_ntc, float(s.status_buf[4]))
        return {'boards': len(self.slots), 'buses': len(self.limbs), 'frames': frames,
                'comm_errors': errors, 'armed': armed, 'faults': faults,
                'overruns': overruns, 'max_ntc_c': max_ntc}

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        """Shut down the limb thread pool, unload all copied board libraries, and remove their files."""
        pool, self.pool = self.pool, None
        if pool is not None:
            pool.shutdown(wait=True)
        slots = list(self.slots) or [slot for limb in self.limbs for slot in limb.slots]
        self.limbs, self.slots, self.by_joint = [], [], {}
        for slot in slots:
            native.unload(slot.lib)
