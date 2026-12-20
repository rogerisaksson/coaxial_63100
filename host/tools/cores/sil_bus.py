"""An extremity bus of the robot's process SIL: its RS485 line, a process of its own.

The line between the onboard computer and its boards (`sil_plane`, `sil_node`, `native_body`).

    sil_bus.serve(name, nodes, buses, b, rows, line, go, done=done, goes=goes, dones=dones)   # a process's target

A round: the master's frames laid on the wire one after another, each its slot - the request, the answer
its shape asks, a turnaround each way -, carried across the line into each board's ears on a draw of its
own (`wbc_sil_wire`: a burst, the eye and common mode out of bounds, the line's noise), its common mode and
its limb's current coupled first (`wbc_sil_couple`); each board woken and waited for; each answer carried
back to the master. A board's answer is not carried into the others' ears: a standard answer's shape closes
it there unserved at once (`modbus_rtu.c` frame_proven), so it changes nothing but the time its slot holds.
"""
import numpy as np

from tools.cores import sil_master, sil_plane, sil_node
from machine.rig import rtu

#: The line turned round between a request and its answer, characters: the RTU's 3.5 of silence.
TURN_CHARS = 3.5


def answered(frame, n):
    """The bytes the answer to the `n` bytes of `frame` takes on the wire: none to a broadcast, a read's
    its registers, a write's its echo."""
    if frame[0] == rtu.BROADCAST:
        return 0
    if frame[1] in (rtu.READ, sil_master.READ_WRITE):
        return 5 + 2 * (int(frame[4]) << 8 | int(frame[5]))
    return rtu.GATE_B if frame[1] in (rtu.WRITE_ONE, rtu.WRITE) else n


def slots(plane, b, start):
    """Each of bus `b`'s frames' start on the wire, us: one after another from `start`."""
    char, turn = sil_node.BUS_CHAR_US, int(-(-TURN_CHARS * sil_node.BUS_CHAR_US // 1))
    out, at = [], int(start)
    for f in range(int(plane.down_n[b])):
        n = int(plane.down_len[b, f])
        out.append(at)
        at += (n + answered(plane.down[b, f], n)) * char + 2 * turn
    return out


def _round(lib, plane, b, rows, goes, dones, ptrs):
    """One tick on bus `b`: coupled, its frames into each board's ears, its boards run, their answers back;
    False where the round ended before a board answered (`sil_plane.ended`)."""
    start, target = int(plane.ctl[sil_plane.START]), int(plane.ctl[sil_plane.TARGET])
    lib.wbh_sil_couple(None, b, float(plane.couple[b, 0]), float(plane.couple[b, 1]), (target - start) * 1e-6)
    n, ats, flips = int(plane.down_n[b]), slots(plane, b, start), 0
    for k in rows:
        plane.heard_n[k] = n
        for f in range(n):
            size = int(plane.down_len[b, f])
            flips += max(0, lib.wbh_sil_wire(b, ptrs['down'][f], size, ptrs['heard'][k][f]))
            plane.heard_len[k, f], plane.heard_at[k, f] = size, ats[f]
        goes[k].release()
    for k in rows:
        if not sil_plane.waited(dones[k], lambda: sil_plane.ended(plane)):
            return False
    for j, k in enumerate(rows):
        size = int(plane.said_len[k])
        plane.up_len[b, j] = size
        if size:
            flips += max(0, lib.wbh_sil_wire(b, ptrs['said'][k], size, ptrs['up'][j]))
    plane.flips[b] += flips
    lib.wbh_sil_health(b, ptrs['health'])
    return True


def serve(name, nodes, buses, b, rows, line, go, *, done, goes, dones):
    """Bus `b`'s process: its line laid from `line` (`cables.rs485_buses()`), its boards the block's `rows`;
    a round each `go` and a `done` each, gone at STOP or with its master."""
    from tools.cores import wbc
    plane = sil_plane.Plane(nodes, buses, name)
    lib = wbc.library()
    counts = np.zeros(buses, np.int32)
    counts[b] = len(rows)
    joints = np.zeros(max(1, len(rows)), np.int32)
    lib.wbh_sil_init(None, buses, counts.ctypes.data, joints.ctypes.data)
    lib.wbh_sil_line(b, *(float(line[key]) for key in (
        'length_m', 'z0_ohm', 'z_eff_ohm', 'prop_s', 'r_ac_ohm_m', 'l_h_m', 'c_f_m', 'node_c_f', 'term_ohm',
        'v_launch', 'cm_min_v', 'cm_max_v', 'v_th', 'm_xtalk_h', 'gamma_stub')))
    ptrs = {'down': [plane.down[b, f].ctypes.data for f in range(sil_plane.HEARD)],
            'heard': {k: [plane.heard[k, f].ctypes.data for f in range(sil_plane.HEARD)] for k in rows},
            'said': {k: plane.said[k].ctypes.data for k in rows},
            'up': [plane.up[b, j].ctypes.data for j in range(sil_plane.HEARD)],
            'health': plane.health[b].ctypes.data}
    noised = 0
    done.release()
    try:
        while sil_plane.waited(go, sil_plane.orphaned):
            if int(plane.ctl[sil_plane.MODE]) == sil_plane.STOP:
                break
            if int(plane.ctl[sil_plane.NOISED]) != noised:
                noised = int(plane.ctl[sil_plane.NOISED])
                lib.wbh_sil_noise(float(plane.noise[0]), int(plane.noise[1]) + b)
            if not _round(lib, plane, b, rows, goes, dones, ptrs):
                break
            done.release()
    finally:
        plane.close()
