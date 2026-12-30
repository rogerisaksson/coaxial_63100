"""The robot set down elsewhere or in another pose: sensors, filter and drives told with it.

    set_down.place_robot(s, where=(0.4, 1.2), yaw_deg=90.0)      # its session `s`, its floor place and its heading
    set_down.place_robot(s, qpos={'left_knee': 40.0}, zero_vel=True)        # its joints, deg, and all it has at rest
"""
import math

from machine import blas, libm


def quat_mul(a, b):
    """Hamilton product of `(w, x, y, z)` unit quaternions."""
    import numpy as np
    aw, ax, ay, az = float(a[0]), float(a[1]), float(a[2]), float(a[3])
    bw, bx, by, bz = float(b[0]), float(b[1]), float(b[2]), float(b[3])
    return np.array([
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ], dtype=float)


def _yawed(q):
    """The heading, rad, of the unit quaternion `q` (w, x, y, z), y up."""
    qw, qx, qy, qz = q
    return libm.arctan2(2.0 * (qw * qy + qx * qz), 1.0 - 2.0 * (qx * qx + qy * qy))


def _moved(d, where):
    """The robot's root to floor place `where` (x, z), its height kept, or (x, y, z): how far that is, m."""
    import numpy as np
    if where is None:
        return np.zeros(3)
    p0 = d.qpos[0:3].copy()
    wv = [float(x) for x in where]
    new_p = np.array([wv[0], float(p0[1]), wv[1]], float) if len(wv) == 2 else np.array(wv[:3], float)
    d.qpos[0:3] = new_p
    return new_p - p0


def _turned(d, h0, yaw, quat):
    """The robot's root to attitude `quat`, or to heading `yaw` (rad) with its tilt kept and its velocity turned along: how
    far that is off the heading `h0`, rad."""
    import numpy as np
    if quat is not None:
        qv = np.asarray(quat, dtype=float)
        qv = qv / max(1e-12, float(blas.norm(qv)))
        d.qpos[3:7] = qv
        return _yawed(qv) - h0
    if yaw is None:
        return 0.0
    dyaw = float(yaw) - h0
    qy = np.array([libm.cos(0.5 * dyaw), 0.0, libm.sin(0.5 * dyaw), 0.0])
    q_new = quat_mul(qy, d.qpos[3:7])
    d.qpos[3:7] = q_new / max(1e-12, float(blas.norm(q_new)))
    if abs(dyaw) > 1e-12:
        cd, sd = libm.cos(dyaw), libm.sin(dyaw)
        vx, vy, vz = float(d.qvel[0]), float(d.qvel[1]), float(d.qvel[2])
        d.qvel[0], d.qvel[1], d.qvel[2] = vx * cd + vz * sd, vy, -vx * sd + vz * cd
    return dyaw


def _laid(values, at, rows, degrees):
    """`values` onto `rows` (MuJoCo's qpos or qvel): {a joint's name: its value, deg where `degrees`} at `at`, or the first
    rows as they are."""
    import numpy as np
    from machine.body.figure import JOINTS
    if isinstance(values, dict):
        for jname, val in values.items():
            j_idx = JOINTS.index(str(jname))
            rows[at[j_idx]] = math.radians(float(val)) if degrees else float(val)
        return
    arr = np.asarray(values, dtype=float)
    rows[:len(arr)] = arr


def _drives_told(g, world, zero_vel, posed):
    """The drives' targets, their observer and the move under way as the joints stand now; where `posed`, the move's own
    command too."""
    import numpy as np
    q_all = world.data.qpos[world.qadr]
    q_drv = q_all[g['joints']]
    world.was[:] = q_all
    world.target[g['joints']] = q_drv
    g['ref_q'][:] = q_drv
    g['eso'][0][:] = q_drv
    if zero_vel:
        g['ref_v'][:] = 0.0
        g['eso'][1:] = 0.0
    played = g.get('played')
    if not isinstance(played, dict) or 'pose' not in played:
        return
    played['pose'][:] = np.degrees(q_all)
    if posed:
        played['cmd'][:] = played['pose']
        played['target'][:] = np.radians(played['cmd'][played['joints']])


def _estimate_told(g, d, dyaw, zero_vel, qvel):
    """The robot's estimate of its place and speed as they are now: at rest, as given, or turned by `dyaw` (rad)."""
    g['est']['pos'][:] = d.qpos[0:3]
    if zero_vel:
        g['est']['vel'][:] = 0.0
    elif qvel is not None and not isinstance(qvel, dict) and len(qvel) >= 3:
        g['est']['vel'][:] = d.qvel[0:3]
    elif abs(dyaw) > 1e-12:
        cd, sd = libm.cos(dyaw), libm.sin(dyaw)
        ev = g['est']['vel']
        ev[0], ev[2] = float(ev[0]) * cd + float(ev[2]) * sd, -float(ev[0]) * sd + float(ev[2]) * cd


def _renormed(d, h0):
    """The robot's attitude as a pose of all its rows left it, at length 1: its heading off `h0`, rad."""
    qn = float(blas.norm(d.qpos[3:7]))
    if qn > 1e-12:
        d.qpos[3:7] /= qn
    return _yawed([float(x) for x in d.qpos[3:7]]) - h0


def _headed(g, hd, dyaw):
    """The robot's law's heading at `hd` (rad), `dyaw` off where it was, and its support's frame with it."""
    import numpy as np
    from machine.law import modal
    sh, ch = libm.sin(hd), libm.cos(hd)
    g['heading'] = hd
    if g.get('has_heading', 0.0):
        g['target_heading'] = float(g.get('target_heading', 0.0)) + dyaw
    g['fr'][modal.HEADING] = hd
    g['fr'][modal.ROT] = np.array([sh, 0.0, ch, ch, 0.0, -sh, 0.0, 1.0, 0.0])


def _whole(qpos, quat, yaw):
    """Whether `qpos` is the whole body's, its trunk's turn of it: a row of them, no turn told beside."""
    if qpos is None or isinstance(qpos, dict) or quat is not None or yaw is not None:
        return False
    return len(qpos) >= 7


def place_robot(s, *, where=None, yaw: float | None = None, yaw_deg: float | None = None,
                quat=None, qpos=None, qvel=None, degrees: bool = True, zero_vel: bool = False):
    """Reposition and/or re-pose the robot in MuJoCo while keeping sensors, EKF, and drives synced."""
    import numpy as np
    from machine.law import modal
    from machine.process.sensed import sensed as proc_sensed
    from machine.senses import edge, inekf
    from machine.world import steps
    g, world = s['g'], s['g']['world']
    mj, m, d, body = world._mj, world.model, world.data, g['body']
    steps.behind(world)
    h0 = float(g['heading'])
    if yaw is None and yaw_deg is not None:
        yaw = math.radians(float(yaw_deg))
    dp = _moved(d, where)
    dyaw = _turned(d, h0, yaw, quat)
    if zero_vel:
        d.qvel[:] = 0.0
        d.qacc_warmstart[:] = 0.0
    if qpos is not None:
        _laid(qpos, world.qadr, d.qpos, degrees)
    if _whole(qpos, quat, yaw):
        dyaw = _renormed(d, h0)
    if qvel is not None:
        _laid(qvel, world.vadr, d.qvel, degrees)
    mj.mj_forward(m, d)
    if qpos is not None or zero_vel:
        _drives_told(g, world, zero_vel, qpos is not None)
    edge.read(world, g['sense'])
    edge.contacted(world, g['sense'])
    _estimate_told(g, d, dyaw, zero_vel, qvel)
    from tools.cores import beat
    g['inekf'] = inekf.laid(d.qpos[0:3], d.qpos[3:7])
    g['beat'] = beat.laid(g)
    _headed(g, h0 + dyaw, dyaw)
    g['s'] = proc_sensed(body, g['est'], g['sense'], g['limbs'])
    modal.sensed(g['s'], g['loads'], g['y'])
    g['y'][modal.CELLS] = g['sense'][edge.CELLS]
    if np.any(dp != 0.0) or abs(dyaw) > 1e-12 or qpos is not None:
        g['fr'][modal.FLOOR_AT] = g['y'][modal.SOLE].reshape(2, 3)[:, [0, 2]].mean(axis=0)
    s['fallen_at'], s['shutdown'], s['refused'] = None, None, None
    s['worn'].emptied()
