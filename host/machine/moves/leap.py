"""The robot's leaps on the stack: which soles stand, told from this pass alone.

    ask = leap.step(ask, loads, s, hips)          # between a motion pass's ask and `wbc.step`

The stack lays a force on every sole it is asked to stand on; a floor that is not there gives
none. A sole the ask means to stand stands as it bears TOUCH_N; one that bears nothing stands
lying within TOUCH_M of the floor beside one that bears, or with the robot's centre of mass at rest. One
that does not stand is asked to its landing: under the robot's capture point as it comes down, as far
off it as it is off the others, drawn in to what its leg reaches (`reach.land`), its hip
LAND_DROP_M under the leg's length over it, coming down with the robot. With no sole standing no turn
is asked, the stack lays no force, and the robot's centre of mass comes down: `wbc.step` and the loop in C
need nothing more. A limb is an index, as `reach.LIMBS`; nothing is kept from one pass to the
next.
"""
import math

from machine import libm
from machine.body import gait, reach
from machine.body.compile import G_M_S2 as G
from machine.body.figure import ANKLE_H, BALL, HEEL
from machine.moves import leap_queue as _queue

jog_resume_entry = _queue.jog_resume_entry
update_leap_charge, stride_hop = _queue.update_leap_charge, _queue.stride_hop

#: The robot's touch's and its leaps' numbers, its build's (`[gait.leap]`, `machine.body.gait`).
LEAP_GAIT = gait.table('leap')

#: A sole bears at TOUCH_N, lies on the floor within TOUCH_M; the robot rests under REST_M_S.
TOUCH_N, TOUCH_M, REST_M_S = LEAP_GAIT['touch_n'], LEAP_GAIT['touch_m'], LEAP_GAIT['rest_m_s']

#: A sole in the air waits for the floor with its hip LAND_DROP_M under the leg's length over
#: it - the knee 25 deg -, no straighter than LAND_SHORT_M short of that length where drawn.
LAND_DROP_M, LAND_SHORT_M = LEAP_GAIT['land_drop_m'], LEAP_GAIT['land_short_m']

#: The sole's middle ahead of its ankle, m.
MIDDLE = (BALL - HEEL) / 2.0

#: The knee a sole in the air waits for the floor with, rad: its hip LAND_DROP_M under the leg's length over it.
LAND_KNEE = libm.arccos((libm.sq(reach.THIGH + reach.SHANK - LAND_DROP_M) - libm.sq(reach.THIGH) - libm.sq(reach.SHANK))
                        / (2.0 * reach.THIGH * reach.SHANK))


def standing(meant, loads, over, rising, borne=0.0):
    """Which soles stand, a bool a sole: `meant` the ask's stance, `loads` the soles' N, `over`
    each sole's height over the floor, `rising` the robot's centre of mass's speed up, `borne` what bears
    it off them, N."""
    rests = (max(loads) >= TOUCH_N) | (borne >= TOUCH_N) | (abs(rising) <= REST_M_S)
    return tuple(bool(m) & bool((n >= TOUCH_N) | ((h <= TOUCH_M) & rests))
                 for m, n, h in zip(meant, loads, over))


def landing(limb, hip, heading, yaw, com, vcom, off, *, target=(0.0, 0.0), pitch=0.0):
    """(sole's middle, speed, acceleration, quaternion), the stack's swing ask for a sole in the
    air: under the robot's capture point as it lands - from its hip the same whenever that is
    -, `off` it (x, z), drawn in to the leg's reach from `hip`, for `target` (height, distance) and
    `pitch`."""
    dh, dz = target
    drop = reach.THIGH + reach.SHANK - LAND_DROP_M - dh
    omega = math.sqrt(G / max(LEAP_GAIT['land_com_min_m'], com[1] - (hip[1] - drop - ANKLE_H)))
    c, s = libm.cos(yaw), libm.sin(yaw)
    want = ((com[0] + vcom[0] / omega + off[0] + (dz - MIDDLE) * s, hip[1] - drop,
             com[2] + vcom[2] / omega + off[1] + (dz - MIDDLE) * c), yaw)
    (ankle, yaw), _m = reach.land(limb, hip, heading, want, LAND_SHORT_M, pitch)
    c, s = libm.cos(yaw), libm.sin(yaw)
    cy, sy, cp, sp = libm.cos(0.5 * yaw), libm.sin(0.5 * yaw), libm.cos(0.5 * pitch), libm.sin(0.5 * pitch)
    return ((ankle[0] + MIDDLE * s, ankle[1] - ANKLE_H, ankle[2] + MIDDLE * c),
            (vcom[0], vcom[1], vcom[2]), (0.0, -G, 0.0),
            (cy * cp, cy * sp, sy * cp, -sy * sp))


def step(ask, loads, s, hips, floor=0.0):
    """`ask` as the stack is to be asked it: the soles it means to stand that do not touch asked
    to their landing, each knee to the bend it lands with; with none standing, no turn. `s` is `wbc.sense`'s,
    `hips` each limb's hip joint, world, `floor` the floor's height under the robot.

    Asked its sole alone, a knee thrown nearly straight ran on into its stop at 7 rad/s: the straighter a leg, the
    less of its knee's speed its sole tells. The other's, braked, took all the drives gave, and the robot landed 20
    deg over on one straight leg."""
    meant = ask['stance']
    feet = s['feet']
    over = [float(f['pts'][:, 1].min()) - floor for f in feet]
    stance = standing(meant, loads, over, float(s['vcom'][1]))
    count = sum(bool(m) for m in meant)
    mid = [sum(float(f['sole'][i]) * bool(m) for f, m in zip(feet, meant)) / max(1, count) for i in (0, 2)]
    w, x, y, z = (float(v) for v in s['turns'][0]['quat'])
    heading = libm.arctan2(2.0 * (x * z + w * y), 1.0 - 2.0 * (x * x + y * y))
    swing, fold = dict(ask.get('swing', {})), dict(ask.get('fold', {}))
    for k in filter(lambda k: meant[k] and not stance[k], (0, 1)):
        swing[k] = landing(k, hips[k], heading, libm.arctan2(feet[k]['R'][0][2], feet[k]['R'][2][2]), s['com'], s['vcom'],
                           (float(feet[k]['sole'][0]) - mid[0], float(feet[k]['sole'][2]) - mid[1]))
        fold[k] = (LAND_KNEE, 0.0, 0.0)
    # with no sole standing there is nothing to turn the robot against: asked, even as they were,
    # the stack spun its legs to hold its trunk still - the knees out at 3 rad/s with no
    # torque in them, on their stops as it landed
    return dict(ask, stance=stance, swing=swing, fold=fold, turns=ask['turns'][:2 * any(stance)])


#: Space hold window for progressive jump/leap charge (`[gait.leap]`).
HOP_MIN_S, HOP_MAX_S = LEAP_GAIT['hop_min_s'], LEAP_GAIT['hop_max_s']


def hop_charge(dt_s):
    """Map Space hold duration `dt_s` in [HOP_MIN_S, HOP_MAX_S] to [0.0, 1.0]."""
    return max(0.0, min(1.0, (float(dt_s) - HOP_MIN_S) / (HOP_MAX_S - HOP_MIN_S)))


#: The human's standing jump (`takes.jump(JUMP)`, test_leap holds them to it): the s his crouch
#: takes and his take-off comes at; the crouch he pushes from and his trunk's lean there, axial
#: and pitch; his stand at take-off, axial, and his legs' lengthening there, axial/s.
JUMP = 'standing_jump'
CROUCH_S, TAKEOFF_S = LEAP_GAIT['crouch_s'], LEAP_GAIT['takeoff_s']
CROUCH, LEAN, STRAIGHT, LEAVES = LEAP_GAIT['crouch'], LEAP_GAIT['lean'], LEAP_GAIT['straight'], LEAP_GAIT['leaves_1_s']
#: What a push asks of the knees' clamp, as `tools.sim.demand.PAST`: at the limit no margin.
PUSH = LEAP_GAIT['push_share']
#: A push's rows this far apart, ms, a sample of its curve each.
PUSH_MS = int(LEAP_GAIT['push_ms'])


def _a_z(fr, z):
    """The drives' acceleration of the robot's legs' shortening at `z` (axial/s^2): PUSH of the knees'
    clamp through the knee's lever to the leg's line there, against its weight."""
    from machine.body import drives, figure
    from machine.law import modal
    reach = max(fr[modal.REACH0] - modal.AXIAL_M * fr[modal.HIPS_BY] * z, 1e-6)
    cos_knee = (figure.THIGH * figure.THIGH + figure.SHANK * figure.SHANK - reach * reach) / (2.0 * figure.THIGH * figure.SHANK)
    lever = max(figure.THIGH * figure.SHANK * math.sqrt(1.0 - libm.sq(max(-1.0, min(1.0, cos_knee)))) / reach, 1e-6)
    force = 2.0 * PUSH * drives.peak('left_knee') / lever
    return (force / fr[modal.WEIGHT] * G - G) / modal.AXIAL_M


def pushed(fr, z0):
    """(the push's acceleration, axial a s^2, and its seconds) from the crouch `z0` to STRAIGHT
    at PUSH of the knees' clamp against the robot's weight, the knee's lever to the leg's line at the
    crouch - the longest of the push, where the clamp gives the least - so the drives carry every
    pass of it, the throw's share of it the crouch's share of his (a tap's shallow crouch at
    the whole clamp left at 10.5 axial/s of a hold's 12.3, a hop as high as the jump; the
    clamp's share so, a tap's push fell short of the robot's weight): asked as a spring (18 000) the
    step shrank the throw to a tenth and it rose 0.01 legs on either stack; his push 0.29 m
    in 0.3 s, its own 0.33 s at 472 N."""
    dz = max(float(z0 - STRAIGHT), 1e-6)
    a_z = max(_a_z(fr, z0) * dz / (CROUCH - STRAIGHT), 1e-6)
    return a_z, math.sqrt(2.0 * dz / a_z)


def bottom(fr, v_off):
    """The legs' shortening a landing at `v_off` axial/s brakes to from STRAIGHT at the drives'
    acceleration (`_a_z`), CROUCH at most: folded in flight as his, the robot had 0.07 m to brake 1.6
    m/s in and sank to the floor; from the crouch down, a tap's 0.7 m/s landed in a full squat."""
    import numpy as np
    zs = np.linspace(STRAIGHT, CROUCH, int(LEAP_GAIT['bottom_samples']))
    v2 = np.concatenate([[0.0], np.cumsum(2.0 * np.array([_a_z(fr, z) for z in zs[1:]]) * (zs[1] - zs[0]))])
    return float(np.interp(v_off * v_off, v2, zs))


def leap_specs():
    from machine.law import latent, modal
    z, k, d, zmp, gain = latent.Z.start, latent.K.start, latent.D.start, latent.ZMP, latent.GAIN
    return (
        (0, z + modal.AXIAL, LEAP_GAIT['spec_load_axial'], LEAP_GAIT['spec_load_axial_ch'], 0.0, 0.0),
        (0, z + modal.SAGITTAL, LEAP_GAIT['spec_load_sag'], 0.0, 0.0, 0.0),
        (0, z + modal.PITCH, 0.0, 0.0, 0.0, 0.0), (0, z + modal.ARMS, 0.0, LEAP_GAIT['spec_load_arms_ch'], 0.0, 0.0),
        (0, k + modal.AXIAL, LEAP_GAIT['spec_load_k_ax'], 0.0, 0.0, 0.0),
        (0, d + modal.AXIAL, LEAP_GAIT['spec_load_d_ax'], 0.0, 0.0, 0.0),
        (0, k + modal.SAGITTAL, LEAP_GAIT['spec_load_k_sag'], 0.0, 0.0, 0.0),
        (0, d + modal.SAGITTAL, LEAP_GAIT['spec_load_d_sag'], 0.0, 0.0, 0.0),
        (0, zmp, modal.SUPPORT, 0.0, 0.0, 0.0), (0, gain, 0.0, 0.0, 0.0, 0.0),
        (1, z + modal.AXIAL, LEAP_GAIT['spec_throw_axial'], LEAP_GAIT['spec_throw_axial_ch'], 0.0, 0.0),
        (1, k + modal.AXIAL, LEAP_GAIT['spec_throw_k_ax'], 0.0, 0.0, 0.0),
        (1, d + modal.AXIAL, LEAP_GAIT['spec_throw_d_ax'], 0.0, 0.0, 0.0),
        (1, z + modal.SAGITTAL, 0.0, 0.0, 0.0, 0.0),
        (1, k + modal.SAGITTAL, LEAP_GAIT['spec_throw_k_sag'], 0.0, 0.0, 0.0),
        (1, d + modal.SAGITTAL, LEAP_GAIT['spec_throw_d_sag'], 0.0, 0.0, 0.0),
        (1, z + modal.PITCH, 0.0, 0.0, 0.0, 0.0), (1, k + modal.PITCH, 0.0, 0.0, 0.0, 0.0),
        (1, d + modal.PITCH, LEAP_GAIT['spec_throw_d_pitch'], 0.0, 0.0, 0.0),
        (1, z + modal.ARMS, 0.0, LEAP_GAIT['spec_throw_arms_ch'], 0.0, 0.0),
        (1, zmp, modal.NONE, 0.0, 0.0, 0.0),
        (2, z + modal.AXIAL, LEAP_GAIT['spec_land_axial'], LEAP_GAIT['spec_land_axial_ch'], 0.0, 0.0),
        (2, z + modal.SAGITTAL, 0.0, 0.0, 0.0, 0.0), (2, z + modal.PITCH, 0.0, 0.0, 0.0, 0.0),
        (2, z + modal.ARMS, 0.0, 0.0, 0.0, 0.0),
        (2, k + modal.AXIAL, LEAP_GAIT['spec_land_k_ax'], 0.0, 0.0, 0.0),
        (2, d + modal.AXIAL, LEAP_GAIT['spec_land_d_ax'], 0.0, 0.0, 0.0),
        (2, k + modal.SAGITTAL, LEAP_GAIT['spec_land_k_sag'], 0.0, 0.0, 0.0),
        (2, d + modal.SAGITTAL, LEAP_GAIT['spec_land_d_sag'], 0.0, 0.0, 0.0),
        (2, k + modal.PITCH, LEAP_GAIT['spec_land_k_pitch'], 0.0, 0.0, 0.0),
        (2, d + modal.PITCH, LEAP_GAIT['spec_land_d_pitch'], 0.0, 0.0, 0.0),
        (2, k + modal.LIFT, LEAP_GAIT['spec_land_k_lift'], LEAP_GAIT['spec_land_k_lift_ch'], 0.0, 0.0),
        (2, d + modal.LIFT, LEAP_GAIT['spec_land_d_lift'], 0.0, 0.0, 0.0),
        (2, zmp, modal.SUPPORT, 0.0, 0.0, 0.0),
    )


def _build_leap(base_wire, times_ms, blends_ms, spec, weights):
    import numpy as np
    from machine.law import latent
    from machine.texts import ortho
    rb = np.frombuffer(base_wire, latent.WIRE).copy()
    t0, t1, t2 = times_ms
    rb['at'][:3], rb['blend'][:3] = (0, t0, t0 + t1), blends_ms
    rb['at'][3:4], rb['blend'][3:4] = t0 + t1 + t2, ortho.REST_MS
    w0, w1, w2, w3 = weights
    for r, col, a0, a1, a2, a3 in spec:
        rb['p'][r, col] = a0 * w0 + a1 * w1 + a2 * w2 + a3 * w3
    return rb.tobytes(), ('load', 'throw', 'land', 'rest'), (t0 + t1 + t2) * 0.001, t0


def standing_leap(base_wire, fr, ch=0.0):
    """The robot's standing jump's rows (`latent.WIRE`, the lisp's `hop` their base) by the hold's charge
    `ch` in [0, 1]: the human's own descent (`takes.frames` to CROUCH_S) to his crouch at full
    charge (CROUCH, leant LEAN), shallower by the charge at his pace - told a line to it the robot fell
    70 ms free, a sole 8 mm up, its parry stepped it and the robot crouched and pushed on one leg;
    quickened by its depth, a tap's dip of 0.08 m in 0.12 s dropped the robot's 0.2 m off its soles -,
    held a period of the row's spring so the push begins from rest - begun as it still sank,
    the step caught it up at 14 m/s^2 and it led the curve by 0.1 -; the push a curve of rows
    PUSH_MS apart (`pushed`, its frame `fr`) to STRAIGHT; then his frames from his take-off on
    (`takes.wire`), his fold in flight and his squat landing by how fast it leaves against him
    (LEAVES) - told upright in flight, its legs swung 0.35 m ahead with its trunk's spin and
    the robot fell back -, the landing row's springs on the first; its rest. And their names, the
    seconds to the robot's rest, the ms the push begins at."""
    import numpy as np
    from machine.moves import ballistic
    from machine.law import latent, modal
    from machine.texts import takes
    ch = max(0.0, min(1.0, float(ch)))
    z0 = LEAP_GAIT['crouch_min'] + ch * (ballistic.crouch(fr) - LEAP_GAIT['crouch_min'])
    a_z, seconds = pushed(fr, z0)
    n = max(2, int(math.ceil(1e3 * seconds / PUSH_MS)))
    push_ms = int(round(1e3 * seconds / n))
    wire, _names, _dur, _t0 = _build_leap(base_wire, (0, (n + 1) * push_ms, 0), (0, push_ms, 0),
                                          leap_specs(), (1.0, ch, 0.0, 0.0))
    rows = np.frombuffer(wire, latent.WIRE).copy()
    depth = z0 / CROUCH
    load, sag0 = _sunk(rows, z0, depth)
    period_ms = int(round(1e3 * math.tau * math.sqrt(fr[modal.WEIGHT] / G / rows['p'][0, latent.K.start + modal.AXIAL])))
    t0 = int(load['at'][-1]) + period_ms
    throw = _thrown(rows, z0, depth, sag0, a_z=a_z, seconds=seconds, n=n, push_ms=push_ms)
    throw['at'] += t0
    v_off = a_z * seconds
    t_h, z_h = takes.frames(JUMP, TAKEOFF_S)
    deepest = int(np.argmax(z_h[:, modal.AXIAL]))
    flight, brake = _flown(rows, fr, t0 + (n + 1) * push_ms, sag0, (t_h, z_h, z_h[deepest, modal.PITCH]),
                           v_off=v_off, a_z=a_z, push_ms=push_ms)
    n_f, n_b = len(flight), len(brake)
    rows['at'][3] = t0 + (n + 1) * push_ms + n_f * push_ms + n_b * push_ms
    rows['blend'][3] = int(round(1e3 * (t_h[-1] - t_h[deepest])))
    end_ms = int(rows['at'][3] + rows['blend'][3])
    names = ('load',) * len(load) + ('throw',) * (n + 1) + ('flight',) * n_f + ('land',) * n_b + ('rest',)
    return np.concatenate([load, throw, flight, brake, rows[3:]]).tobytes(), names, end_ms * 1e-3, t0


def _columns():
    """The columns of a row's `p` its leap's curves tell: (axial, pitch, sagittal)."""
    from machine.law import latent, modal
    z = latent.Z.start
    return z + modal.AXIAL, z + modal.PITCH, z + modal.SAGITTAL


def _sunk(rows, z0, depth):
    """(the rows the robot sinks by into its crouch `z0`, `depth` of the human's, its sagittal shift at their end)."""
    import numpy as np
    from machine.law import modal
    from machine.texts import ortho, takes
    axial, pitch, sagittal = _columns()
    t_d, z_d = takes.frames(JUMP, 0.0, CROUCH_S)
    step = t_d[1] - t_d[0]
    load = np.repeat(rows[0:1], len(t_d) + 1)
    for k in range(len(t_d)):
        load['at'][k], load['blend'][k] = int(round(1e3 * t_d[k])), int(round(1e3 * step))
        load['flags'][k] = ortho.CURVE
        load['p'][k, axial], load['p'][k, sagittal] = z_d[k, modal.AXIAL] * depth, z_d[k, modal.SAGITTAL] * depth
        load['p'][k, pitch] = z_d[k, modal.PITCH] * depth
    load['at'][-1], load['blend'][-1], load['flags'][-1] = load['at'][-2] + load['blend'][-2], 0, 0
    load['p'][-1, axial], load['p'][-1, sagittal], load['p'][-1, pitch] = z0, z_d[-1, modal.SAGITTAL] * depth, LEAN * depth
    return load, float(z_d[-1, modal.SAGITTAL] * depth)


def _thrown(rows, z0, depth, sag0, *, a_z, seconds, n, push_ms):
    """The push's `n` + 1 rows `push_ms` apart, from the crouch `z0` up at `a_z` over `seconds`, its first at 0 ms."""
    import numpy as np
    from machine.texts import ortho
    axial, pitch, sagittal = _columns()
    throw = np.repeat(rows[1:2], n + 1)
    for k in range(n + 1):
        t = k * push_ms * 1e-3
        throw['at'][k], throw['blend'][k], throw['flags'][k] = k * push_ms, push_ms, ortho.CURVE
        throw['p'][k, axial] = max(STRAIGHT, z0 - 0.5 * a_z * t * t)
        # its lean let go over the push, leaving the held crouch over the throw's first row: straight on from the held
        # crouch its curve's first row asked the trunk 149 rad/s^2, its soles 175 N m of pitch, and a 5 ms hop stayed
        tb = push_ms * 1e-3
        u = min(t, tb)
        went = (0.5 * u * u / tb + max(0.0, t - tb)) / (seconds - 0.5 * tb)
        throw['p'][k, pitch] = LEAN * depth * (1.0 - min(went, 1.0))
        throw['p'][k, sagittal] = sag0
    return throw


def _flown(rows, fr, t_off, sag0, his, *, v_off, a_z, push_ms):
    """(the flight's rows, the landing's) of a leap that leaves the floor at `t_off`, ms, at `v_off`, m/s: `his` the
    human's frames from his take-off on (seconds, modes) and his pitch at his deepest."""
    import numpy as np
    from machine.law import latent, modal
    from machine.texts import ortho
    (t_h, z_h, pitched), (axial, pitch, sagittal) = his, _columns()
    # the robot's flight at the push's end speed, its legs long and soft (no height spring) and its
    # centre of mass where the crouch had it over the robot's soles, 0.21 m forward over the jump
    # (his 0.45 to 0.04 in his last 30 ms is his heels' rise: told there in a line it left
    # 0.17 m back, told there with its rate dying 0.28 m back; folded in flight as his the robot
    # landed on its heels 0.17 m behind them), his trunk's fold over it; the absorption a damper told the
    # bottom the drives brake the robot to (`bottom`): it asks them what the robot's speed is worth and the clamp
    # gives what it can (a parabola from the push's end speed yanked the robot down at 23 m/s^2 where it met
    # the floor slower), the polygon held again from the floor (let go through the absorption, no parry stepped the
    # robot off a landing's tip and it fell); then its rest over his rise's seconds (his own rise,
    # told as rows, carries his rebound - a second squat at 1.3-1.5 s - and it jumped again off the landing)
    flight_s = 2.0 * v_off * modal.AXIAL_M / G
    fold = min(1.0, v_off / LEAVES)
    deep = bottom(fr, v_off)
    n_f, n_b = max(1, int(round(1e3 * flight_s / push_ms))), max(2, int(round(1e3 * v_off / a_z / push_ms)))
    flight = np.repeat(rows[2:3], n_f)
    for k in range(n_f):
        flight['at'][k], flight['blend'][k], flight['flags'][k] = t_off + k * push_ms, push_ms, ortho.CURVE
        flight['p'][k, axial], flight['p'][k, sagittal] = STRAIGHT, sag0
        flight['p'][k, pitch] = fold * np.interp(k * push_ms * 1e-3 * LEAVES / v_off, t_h - TAKEOFF_S, z_h[:, modal.PITCH])
        flight['p'][k, latent.ZMP], flight['p'][k, latent.K.start + modal.AXIAL] = modal.NONE, 0.0
    t_land = t_off + n_f * push_ms
    brake = np.repeat(rows[2:3], n_b)
    for k in range(n_b):
        brake['at'][k], brake['blend'][k], brake['flags'][k] = t_land + k * push_ms, push_ms, ortho.CURVE
        brake['p'][k, axial], brake['p'][k, latent.K.start + modal.AXIAL] = deep, 0.0
        # its centre of mass brought over its soles' middle: to his deepest's (behind them, the way to its heels'
        # edge by the fold) it landed on its heels' edge, its trunk's unfold rocked it back and it stepped on back
        brake['p'][k, sagittal] = sag0 * (1.0 - k / max(1, n_b - 1))
        brake['p'][k, pitch], brake['p'][k, latent.ZMP] = fold * pitched, modal.SUPPORT
    return flight, brake


def stride_leap(fr, turns, now, label):
    """The robot's leap in stride from the sole landing now (`ballistic.bound`); the hold's charge is the standing
    jump's."""
    from machine.moves import ballistic
    return ballistic.bound(fr, turns, now, label)



