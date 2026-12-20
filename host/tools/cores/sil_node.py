"""A board of the robot's process SIL, a process of its own: its firmware's C on its joint's shaft.

The board's firmware's own C (`native://`) hears its bus's frames each at its time on the wire (`sil_plane`,
`sil_bus`, `native_body`).

    sil_node.serve(name, nodes, buses, k, unit, flags, joint_idx, joint=j, vdc=v, go=go, done=done)   # a process's target

A round: its shaft and link posed, its IMU laid where piped, each frame its bus carried heard at its time on
the wire, run on to the tick's end; what it said and the torque it made laid on the block. One board a process:
its library loaded once here is its own, statics and all.
"""
import ctypes
import math

from machine.body import drives, peripherals
from tools.cores import native, sil_plane
from tools.cores.native_board import SEED

_BUS = peripherals.bus()
SIL = _BUS['native']
#: The coaxial outrunners' electrical assumptions on the robot's body (`peripherals.bus()['native']`).
POLE_PAIRS, INDUCTANCE_H, FOC_BW_HZ = float(SIL['pole_pairs']), float(SIL['inductance_h']), float(SIL['foc_bw_hz'])
#: A character's time on the extremity bus, us (10 bits a character, `bus['baud']`).
BUS_CHAR_US = int(_BUS['char_us'])
_D, _U8, _U16, _U32, _U64, _P = (ctypes.c_double, ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint32,
                                 ctypes.c_uint64, ctypes.c_void_p)


class JointRow(ctypes.Structure):

    """native_joint_t: a joint's motor, the link it runs from, its current loop's gains and its drive's bounds."""

    _fields_ = [(name, _D) for name in ('r', 'ld', 'lq', 'lambda', 'pole_pairs', 'vdc', 'kp', 'ki', 'i_max', 'i_trip')]


def bound(lib):
    """`lib` (a `native_board` library) with its calls typed, the joint's size held to the C's."""
    lib.native_joint_bytes.restype = _U32
    if ctypes.sizeof(JointRow) != lib.native_joint_bytes():
        raise RuntimeError('JointRow is %d bytes here and %d in native.h' % (ctypes.sizeof(JointRow), lib.native_joint_bytes()))
    lib.fake_char_us.argtypes = [_U32]
    lib.native_hand.argtypes = [_U8] * 3
    lib.native_afe.argtypes = [_D] * 5 + [_U32]
    lib.native_link.argtypes = [_D]
    lib.native_pilot.argtypes = [_D] * 3
    lib.native_imu.argtypes = [_P]
    lib.native_seconds.restype = _D
    lib.native_body_attach.argtypes, lib.native_body_attach.restype = [ctypes.POINTER(JointRow)], ctypes.c_int
    lib.native_body_reset.argtypes = [_D] * 3
    lib.native_body_pose.argtypes = [_D] * 3
    lib.native_body_status.argtypes = [_P]
    lib.native_body_torque.restype = _D
    lib.native_run_to.argtypes = [_U64]
    lib.fake_hear_frame.argtypes = [_U8, _P, _U16]
    lib.fake_said.argtypes, lib.fake_said.restype = [_U8, _P, _U16], _U16
    return lib


def arm(lib, unit, flags, joint_idx, joint, vdc, afe):
    """The board `unit` of its bus powered on `vdc` and its drive attached to `joint`'s motor, its FOC loop
    closed at FOC_BW_HZ: 0, or the drive's refusal."""
    _, sz = drives.of(joint)
    lib.native_hand(unit, unit, flags)
    lib.native_open()
    lib.native_afe(*afe, SEED | (joint_idx + 1))
    lib.native_link(vdc)
    lib.fake_char_us(BUS_CHAR_US)
    bw = 2.0 * math.pi * FOC_BW_HZ
    i_max = max(SIL['i_max_scale'] * float(sz.amps), SIL['i_max_floor_a'])
    return lib.native_body_attach(JointRow(
        float(sz.r), INDUCTANCE_H, INDUCTANCE_H, float(sz.kt_motor) / (1.5 * POLE_PAIRS), POLE_PAIRS, vdc,
        bw * INDUCTANCE_H, bw * float(sz.r), i_max, float(SIL['ntc_trip_c'])))


def _round(lib, plane, k, heard, said, imu, status):
    """One tick on board `k`: posed, its frames heard each at its time, run to the tick's end, laid."""
    shaft = plane.shaft[k]
    if plane.piped[k]:
        lib.native_imu(imu)
    lib.native_body_pose(float(shaft[0]), float(shaft[1]), float(shaft[2]))
    for f in range(int(plane.heard_n[k])):
        lib.native_run_to(int(plane.heard_at[k, f]))
        lib.fake_hear_frame(1, heard[f], int(plane.heard_len[k, f]))
    lib.native_run_to(int(plane.ctl[sil_plane.TARGET]))
    plane.said_len[k] = lib.fake_said(1, said, sil_plane.FRAME)
    plane.torque[k] = lib.native_body_torque()
    lib.native_body_status(status)


def serve(name, nodes, buses, k, unit, flags, joint_idx, *, joint, vdc, go, done):
    """Board `k`'s process: armed (`plane.armed`, -1 refused), its clock laid, then a round each `go` and a
    `done` each - a tick, or laid anew on its shaft (RESET) -, gone at STOP or once its world is
    (`sil_plane.orphaned`)."""
    plane = sil_plane.Plane(nodes, buses, name)
    board_path, _ = native.libraries()
    lib = bound(ctypes.CDLL(board_path))
    plane.armed[k] = 1 if arm(lib, unit, flags, joint_idx, joint, vdc, native.afe_values()) == 0 else -1
    plane.clock[k] = lib.native_seconds()
    done.release()
    heard = [plane.heard[k, f].ctypes.data for f in range(sil_plane.HEARD)]
    said, imu, status = plane.said[k].ctypes.data, plane.imu[k].ctypes.data, plane.status[k].ctypes.data
    piloted = 0
    try:
        while sil_plane.waited(go, sil_plane.orphaned):
            mode = int(plane.ctl[sil_plane.MODE])
            if mode == sil_plane.STOP:
                break
            if int(plane.ctl[sil_plane.PILOTED]) != piloted:
                piloted = int(plane.ctl[sil_plane.PILOTED])
                lib.native_pilot(*(float(v) for v in plane.pilot))
            if mode == sil_plane.RESET:
                lib.native_body_reset(*(float(v) for v in plane.shaft[k]))
            else:
                _round(lib, plane, k, heard, said, imu, status)
            done.release()
    finally:
        plane.close()
