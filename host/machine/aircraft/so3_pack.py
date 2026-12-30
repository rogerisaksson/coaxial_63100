"""Flat array layouts and fast memoryview packers for compiled craft laws (`tools.cores.bodied`)."""
import os

from machine.aircraft import aerokin

_DOING_MAP = {None: 0.0, aerokin.BURN: 1.0, aerokin.FALL: 2.0}
_DOING_REV = (None, aerokin.BURN, aerokin.FALL)
#: A craft's up before its law has asked one of it, and once it stands.
UPRIGHT = (0.0, 1.0, 0.0)

#: Persistent state vector `mem` offsets: common core + law state (`MEM_BASE`), the rotary laws' fed-forward
#: acceleration (`MEM_ROTOR`), aerobat tail (`MEM_AERO`).
M_VEL, M_PUSH, M_WIND, M_SPIN, M_TURN = 0, 3, 6, 9, 12
M_RPREV, M_HAS_R, M_UP, M_WFF = 15, 24, 25, 28
M_BEGUN, M_FLIP, M_ROLL, M_PIRO, M_TIC, M_UP_PULL = 31, 32, 33, 34, 35, 36
M_CTRL = 37
M_AL_CUR, M_AL_TO, M_UP_CUR, M_UP_TO, M_WG_CUR, M_WG_TO, M_PLAN_DT, M_HAS_AL = 43, 45, 47, 48, 49, 50, 51, 52
M_SPOT, M_SPEED, M_HEAD, M_DOING, M_HELD, M_SEQ, M_SENSE = 53, 55, 57, 59, 60, 61, 62
MEM_BASE = 63
M_AFF, M_HAS_AFF = 63, 66
#: ... and each axis's share of its torque past 1, then its fed-forward turn through the observer's two lags and at rest,
#: and the observer's turn at rest (`learnt_step.learnt_np`).
M_GIVE, M_LAG = 67, 70
#: ... and the axis, rad in the wing-nose plane, a turn to or from inverted turns about (`rotor_step.hinge_np`).
M_HINGE, M_GRATE, M_RWAS_STUNT = 82, 83, 84
M_ROFF, M_RST_U, M_RHRATE, M_RFDES, M_RHAS_F = 85, 92, 93, 94, 95
MEM_ROTOR = 96
#: ... and the helicopter's own past those: the moment its head has on the mast as reckoned, its motor's speed a pass ago.
M_MAST, M_W_WAS = 96, 98
MEM_HEAD = 99
M_WSLOW, M_GUST2, M_PSLOW = 63, 66, 67
M_LANDED, M_LAST_ROLL, M_AIRBORNE, M_ROTATED = 70, 71, 72, 73
M_WINGBORNE, M_WING_AIR, M_FLOOR = 74, 75, 76
M_PREV_W, M_HAS_PW, M_W_GATE, M_HAS_WG, M_GUST = 77, 79, 80, 81, 82
M_TR_MARG, M_HAS_TRM = 83, 84
#: ... and the aerobat's own share, lags, and fed-forward acceleration past its tail.
M_AGIVE, M_ALAG = 85, 88
M_AAFF, M_AHAS_AFF, M_AWAS_STUNT = 100, 103, 104
M_ASM_AFF, M_ASM_HAS, M_AWB_AFF, M_AWB_HAS = 105, 108, 109, 112
M_AOFF, M_AST_U, M_ARL_U, M_AST_ROLL, M_AHRATE = 113, 120, 121, 122, 123
MEM_AERO = 124

#: Per-pass input vector `inp` offsets: row fields, state fields, step arguments.
(I_HEIGHT, I_PACE, I_CLIMB, I_PUSH, I_SPEED, I_SLIDE, I_X, I_Z, I_HOME, I_SURGE,
 I_SWAY, I_LEAN, I_TURN, I_RAIL, I_FLIP, I_ROLL, I_NOSE, I_LIGHT, I_KNIFE, I_WING, I_LINED) = range(21)
I_RMAT, I_SPIN, I_VEL, I_AT = 21, 30, 33, 36
I_H, I_V, I_LIFT, I_TAIL, I_PHASE = 39, 40, 41, 42, 43
I_SP, I_PCTRL = 44, 46
I_DT, I_PULL, I_HAS_LIM, I_LIM, I_HAS_AL, I_ALONG, I_OUT_SP0 = 50, 51, 52, 53, 55, 56, 58
I_THROUGH, I_KAPPA, I_FACE, I_FACING, I_SPAN, I_SKIM = 59, 60, 61, 62, 63, 64
IN_SIZE = 65

#: Per-pass output vector `out` offsets: answer fields (`OUT_BASE`) and aerobat MPPI handoff (`OUT_AERO`).
O_SPEEDS, O_CTRL, O_FORCES, O_HEAD, O_WIND, O_BOUND = 0, 2, 6, 8, 10, 13
OUT_BASE = 14
O_RDES, O_HAS_RDES, O_WCUR, O_QS, O_RAW_CTRL, O_THRUST, O_WTOP, O_FDES = 14, 23, 24, 25, 26, 30, 31, 32
OUT_AERO = 33


def tag_of(lisp_path):
    """Sanitized C identifier stem for a craft manifest path so variants keep separate caches."""
    stem = os.path.splitext(os.path.basename(lisp_path))[0]
    return ''.join(ch if ch.isalnum() or ch == '_' else '_' for ch in stem)


def buffers(mem_n, out_n, in_n=IN_SIZE):
    """Allocate `(mem, inp, out, mem_v, inp_v, out_v)` contiguous float64 buffers and memoryviews."""
    os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
    import numpy as np
    mem, inp, out = np.zeros(mem_n), np.zeros(in_n), np.zeros(out_n)
    return mem, inp, out, memoryview(mem), memoryview(inp), memoryview(out)


def write_common(mem, out, vel_hat, push_hat, wind, spin_hat, turn_hat, *, r_prev, has_r, up_filt, w_ff,
                 flip, roll, piro, tic, up_pull, sp_out, ctrl_out, frc_out, use_plan, keep_prev, al_p,
                 al_cur_h, up_p, up_cur_h, wg_p, wg_cur_h, dt, pdt_h, spot, l_speed, c, s, doing, held,
                 seq, bound):
    """Write common craft `mem` and `out` slots in place."""
    import numpy as np
    mem[M_VEL:M_VEL + 3], mem[M_PUSH:M_PUSH + 3], mem[M_WIND:M_WIND + 3] = vel_hat, push_hat, wind
    mem[M_SPIN:M_SPIN + 3], mem[M_TURN:M_TURN + 3] = spin_hat, turn_hat
    mem[M_RPREV:M_RPREV + 9], mem[M_HAS_R] = r_prev.ravel(), has_r
    mem[M_UP:M_UP + 3], mem[M_WFF:M_WFF + 3], mem[M_BEGUN] = up_filt, w_ff, 1.0
    mem[M_FLIP], mem[M_ROLL], mem[M_PIRO], mem[M_TIC], mem[M_UP_PULL] = flip, roll, piro, tic, up_pull
    mem[M_CTRL:M_CTRL + 2], mem[M_CTRL + 2:M_CTRL + 6] = sp_out, ctrl_out
    mem[M_AL_CUR:M_AL_CUR + 2] = np.where(use_plan, np.where(keep_prev, mem[M_AL_TO:M_AL_TO + 2], al_p), al_cur_h)
    mem[M_AL_TO:M_AL_TO + 2] = np.where(use_plan, al_p, mem[M_AL_TO:M_AL_TO + 2])
    mem[M_UP_CUR] = np.where(use_plan, np.where(keep_prev, mem[M_UP_TO], up_p), up_cur_h)
    mem[M_UP_TO] = np.where(use_plan, up_p, mem[M_UP_TO])
    mem[M_WG_CUR] = np.where(use_plan, np.where(keep_prev, mem[M_WG_TO], wg_p), wg_cur_h)
    mem[M_WG_TO] = np.where(use_plan, wg_p, mem[M_WG_TO])
    mem[M_PLAN_DT], mem[M_HAS_AL] = np.where(use_plan, dt, pdt_h), np.where(use_plan, 1.0, mem[M_HAS_AL])
    mem[M_SPOT:M_SPOT + 2], mem[M_SPEED:M_SPEED + 2] = spot, l_speed
    mem[M_HEAD], mem[M_HEAD + 1], mem[M_DOING], mem[M_HELD], mem[M_SEQ] = c, s, doing, held, seq
    out[O_SPEEDS:O_SPEEDS + 2], out[O_CTRL:O_CTRL + 4], out[O_FORCES:O_FORCES + 2] = sp_out, ctrl_out, frc_out
    out[O_HEAD], out[O_HEAD + 1], out[O_WIND:O_WIND + 3], out[O_BOUND] = c, s, wind, bound


def _pack_core(core, law, mv):
    """The estimates, targets and holds of `core` and the spot, speed and heading of `law` into `mv`."""
    mv[M_VEL], mv[M_VEL + 1], mv[M_VEL + 2] = core.vel_hat[0], core.vel_hat[1], core.vel_hat[2]
    mv[M_PUSH], mv[M_PUSH + 1], mv[M_PUSH + 2] = core.push_hat[0], core.push_hat[1], core.push_hat[2]
    mv[M_WIND], mv[M_WIND + 1], mv[M_WIND + 2] = core.wind[0], core.wind[1], core.wind[2]
    mv[M_SPIN], mv[M_SPIN + 1], mv[M_SPIN + 2] = core.spin_hat[0], core.spin_hat[1], core.spin_hat[2]
    mv[M_TURN], mv[M_TURN + 1], mv[M_TURN + 2] = core.turn_hat[0], core.turn_hat[1], core.turn_hat[2]
    rp = core.r_prev
    if rp is not None:
        r0, r1, r2 = rp
        mv[M_RPREV], mv[M_RPREV + 1], mv[M_RPREV + 2] = r0[0], r0[1], r0[2]
        mv[M_RPREV + 3], mv[M_RPREV + 4], mv[M_RPREV + 5] = r1[0], r1[1], r1[2]
        mv[M_RPREV + 6], mv[M_RPREV + 7], mv[M_RPREV + 8] = r2[0], r2[1], r2[2]
        mv[M_HAS_R] = 1.0
    else:
        mv[M_HAS_R] = 0.0
    uf = core.up_filt
    mv[M_UP], mv[M_UP + 1], mv[M_UP + 2] = uf[0], uf[1], uf[2]
    wf = core.w_ff
    mv[M_WFF], mv[M_WFF + 1], mv[M_WFF + 2] = wf[0], wf[1], wf[2]
    mv[M_BEGUN] = 1.0 if core.begun else 0.0
    mv[M_FLIP], mv[M_ROLL], mv[M_PIRO], mv[M_TIC] = core.flip_ang, core.roll_ang, core.piro_ang, core.tic_phase
    mv[M_UP_PULL], mv[M_SENSE] = getattr(core, 'up_pull', 0.0), core.flip_sense
    cc = core.Controls
    (mv[M_CTRL], mv[M_CTRL + 1], mv[M_CTRL + 2],
     mv[M_CTRL + 3], mv[M_CTRL + 4], mv[M_CTRL + 5]) = cc[0], cc[1], cc[2], cc[3], cc[4], cc[5]
    if hasattr(core, '_al_cur'):
        mv[M_AL_CUR], mv[M_AL_CUR + 1] = core._al_cur[0], core._al_cur[1]
        mv[M_AL_TO], mv[M_AL_TO + 1] = core._al_to[0], core._al_to[1]
        mv[M_UP_CUR], mv[M_UP_TO] = core._up_cur, core._up_to
        mv[M_WG_CUR], mv[M_WG_TO] = core._wg_cur, core._wg_to
        mv[M_PLAN_DT], mv[M_HAS_AL] = core._plan_dt, 1.0
    else:
        mv[M_HAS_AL] = 0.0
    sp_l, v_l, h_l = law['spot'], law['speed'], law['heading']
    mv[M_SPOT], mv[M_SPOT + 1], mv[M_SPEED], mv[M_SPEED + 1] = sp_l[0], sp_l[1], v_l[0], v_l[1]
    mv[M_HEAD], mv[M_HEAD + 1] = h_l[0], h_l[1]
    mv[M_DOING] = _DOING_MAP.get(law.get('doing'), 0.0)
    mv[M_HELD] = 1.0 if law['held'] else 0.0
    mv[M_SEQ] = float(law['sequence'])


def _pack_row(row, iv):
    """The card's `row` into `iv`, what it does not say as its core takes it."""
    iv[I_HEIGHT], iv[I_PACE] = float(row['height']), float(row['pace'])
    iv[I_CLIMB], iv[I_PUSH] = float(row['climb']), float(row['push'])
    iv[I_SPEED], iv[I_SLIDE] = float(row['speed']), float(row['slide'])
    iv[I_X], iv[I_Z], iv[I_HOME] = float(row['x']), float(row['z']), float(row['home'])
    iv[I_SURGE], iv[I_SWAY], iv[I_LEAN] = float(row['surge']), float(row['sway']), float(row['lean'])
    iv[I_TURN], iv[I_RAIL] = float(row.get('turn', 0.0)), float(row.get('rail', 0.0))
    iv[I_FLIP], iv[I_ROLL] = float(row.get('flip', 0.0)), float(row.get('roll', 0.0))
    iv[I_THROUGH], iv[I_KAPPA], iv[I_SPAN] = float(row.get('through', -1.0)), float(row.get('kappa', 1.0)), float(row.get('span', 1.0))
    iv[I_FACE], iv[I_FACING], iv[I_SKIM] = float(row.get('face', 0.0)), float(row.get('facing', 0.0)), float(row.get('skim', 0.0))
    iv[I_NOSE], iv[I_LIGHT] = float(row.get('nose', 1.0)), float(row.get('light', 0.5))
    iv[I_KNIFE], iv[I_WING], iv[I_LINED] = (
        float(row.get('knife', 0.0)), float(row.get('wing', 1.0)), float(row.get('lined', 1.0)))


def _pack_frame(state, iv):
    """The frame's attitude, spin, velocity and place in `state` into `iv`, read in MuJoCo's own arrays where they are it."""
    t_in = state['turn']
    if state.get('_turn_ref') is t_in:
        xm, qv, qp = state['_xm'], state['_qv'], state['_qp']
        iv[I_RMAT], iv[I_RMAT + 1], iv[I_RMAT + 2] = xm[0], xm[1], xm[2]
        iv[I_RMAT + 3], iv[I_RMAT + 4], iv[I_RMAT + 5] = xm[3], xm[4], xm[5]
        iv[I_RMAT + 6], iv[I_RMAT + 7], iv[I_RMAT + 8] = xm[6], xm[7], xm[8]
        iv[I_SPIN], iv[I_SPIN + 1], iv[I_SPIN + 2] = qv[3], qv[4], qv[5]
        iv[I_VEL], iv[I_VEL + 1], iv[I_VEL + 2] = qv[0], qv[1], qv[2]
        iv[I_AT], iv[I_AT + 1], iv[I_AT + 2] = qp[0], qp[1], qp[2]
    else:
        t0, t1, t2 = t_in[0], t_in[1], t_in[2]
        iv[I_RMAT], iv[I_RMAT + 1], iv[I_RMAT + 2] = float(t0[0]), float(t0[1]), float(t0[2])
        iv[I_RMAT + 3], iv[I_RMAT + 4], iv[I_RMAT + 5] = float(t1[0]), float(t1[1]), float(t1[2])
        iv[I_RMAT + 6], iv[I_RMAT + 7], iv[I_RMAT + 8] = float(t2[0]), float(t2[1]), float(t2[2])
        s_in, v_in, a_in = state['spin'], state['vel'], state['at']
        iv[I_SPIN], iv[I_SPIN + 1], iv[I_SPIN + 2] = float(s_in[0]), float(s_in[1]), float(s_in[2])
        iv[I_VEL], iv[I_VEL + 1], iv[I_VEL + 2] = float(v_in[0]), float(v_in[1]), float(v_in[2])
        iv[I_AT], iv[I_AT + 1], iv[I_AT + 2] = float(a_in[0]), float(a_in[1]), float(a_in[2])
    iv[I_H], iv[I_V] = float(state['h']), float(state['v'])


def pack_common(core, law, row, state, dt, pull_max, limits, *, along, mv, iv):
    """Pack common craft `core`, `law`, `row` and `state` into pre-allocated memoryviews `mv`, `iv`."""
    _pack_core(core, law, mv)
    _pack_row(row, iv)
    _pack_frame(state, iv)
    iv[I_LIFT], iv[I_TAIL], iv[I_PHASE] = (
        float(state.get('lift', 0.0)), float(state.get('tail', 0.0)), float(state.get('phase', 0.0)))
    sp = state.get('speeds', (0.0, 0.0))
    iv[I_SP], iv[I_SP + 1] = float(sp[0]), float(sp[1])
    pc = state.get('controls', core.Controls[2:])
    iv[I_PCTRL], iv[I_PCTRL + 1] = float(pc[0]), float(pc[1])
    iv[I_PCTRL + 2], iv[I_PCTRL + 3] = float(pc[2]), float(pc[3])
    iv[I_DT], iv[I_PULL] = float(dt), float(pull_max)
    if limits:
        iv[I_HAS_LIM], iv[I_LIM], iv[I_LIM + 1] = 1.0, float(limits[0]), float(limits[1])
    else:
        iv[I_HAS_LIM], iv[I_LIM], iv[I_LIM + 1] = 0.0, 0.0, 0.0
    if along is not None:
        iv[I_HAS_AL], iv[I_ALONG], iv[I_ALONG + 1] = 1.0, float(along[0]), float(along[1])
    else:
        iv[I_HAS_AL], iv[I_ALONG], iv[I_ALONG + 1] = 0.0, 0.0, 0.0
    iv[I_OUT_SP0] = float(core.out.speeds[0])


def unpack_common(core, law, mv, ov, answer_cls):
    """Unpack common craft `core`, `law` and `Answer` from updated memoryviews `mv`, `ov`."""
    core.vel_hat[:] = (mv[M_VEL], mv[M_VEL + 1], mv[M_VEL + 2])
    core.push_hat[:] = (mv[M_PUSH], mv[M_PUSH + 1], mv[M_PUSH + 2])
    core.wind[:] = (mv[M_WIND], mv[M_WIND + 1], mv[M_WIND + 2])
    core.spin_hat[:] = (mv[M_SPIN], mv[M_SPIN + 1], mv[M_SPIN + 2])
    core.turn_hat[:] = (mv[M_TURN], mv[M_TURN + 1], mv[M_TURN + 2])
    if mv[M_HAS_R] > 0.5:
        core.r_prev = ((mv[M_RPREV], mv[M_RPREV + 1], mv[M_RPREV + 2]),
                       (mv[M_RPREV + 3], mv[M_RPREV + 4], mv[M_RPREV + 5]),
                       (mv[M_RPREV + 6], mv[M_RPREV + 7], mv[M_RPREV + 8]))
        core.up_filt = (mv[M_UP], mv[M_UP + 1], mv[M_UP + 2])
    else:
        core.r_prev, core.up_filt = None, UPRIGHT
    core.w_ff = (mv[M_WFF], mv[M_WFF + 1], mv[M_WFF + 2])
    core.begun = mv[M_BEGUN] > 0.5
    core.flip_ang, core.roll_ang, core.piro_ang, core.tic_phase = mv[M_FLIP], mv[M_ROLL], mv[M_PIRO], mv[M_TIC]
    core.up_pull, core.flip_sense = mv[M_UP_PULL], mv[M_SENSE]
    core.Controls = (mv[M_CTRL], mv[M_CTRL + 1], mv[M_CTRL + 2],
                     mv[M_CTRL + 3], mv[M_CTRL + 4], mv[M_CTRL + 5])
    if mv[M_HAS_AL] > 0.5:
        core._al_cur, core._al_to = (mv[M_AL_CUR], mv[M_AL_CUR + 1]), (mv[M_AL_TO], mv[M_AL_TO + 1])
        core._up_cur, core._up_to = mv[M_UP_CUR], mv[M_UP_TO]
        core._wg_cur, core._wg_to = mv[M_WG_CUR], mv[M_WG_TO]
        core._plan_dt = mv[M_PLAN_DT]
    law['spot'] = [mv[M_SPOT], mv[M_SPOT + 1]]
    law['speed'] = (mv[M_SPEED], mv[M_SPEED + 1])
    law['heading'] = (mv[M_HEAD], mv[M_HEAD + 1])
    law['doing'] = _DOING_REV[int(round(mv[M_DOING]))]
    law['held'] = mv[M_HELD] > 0.5
    law['sequence'] = int(round(mv[M_SEQ]))
    core.out = answer_cls((ov[O_SPEEDS], ov[O_SPEEDS + 1]),
                          (ov[O_CTRL], ov[O_CTRL + 1], ov[O_CTRL + 2], ov[O_CTRL + 3]),
                          (ov[O_FORCES], ov[O_FORCES + 1]), (ov[O_HEAD], ov[O_HEAD + 1]),
                          (ov[O_WIND], ov[O_WIND + 1], ov[O_WIND + 2]), int(round(ov[O_BOUND])))
    return core.out


def pack_rotor(core, mv):
    """Pack a rotary law's fed-forward acceleration held from its last pass into `mv`, none after a
    stunt, a stop or a reset."""
    a = core.a_fed
    if a is not None:
        mv[M_AFF], mv[M_AFF + 1], mv[M_AFF + 2], mv[M_HAS_AFF] = a[0], a[1], a[2], 1.0
    else:
        mv[M_HAS_AFF] = 0.0
    for k, value in enumerate(core.learnt):
        mv[M_GIVE + k] = value
    mv[M_HINGE], mv[M_GRATE] = core.hinge, core.gate_rate
    mv[M_RWAS_STUNT] = 1.0 if core.was_stunt else 0.0
    off = core.osc_off
    mv[M_ROFF], mv[M_ROFF + 1], mv[M_ROFF + 2], mv[M_ROFF + 3] = off[0], off[1], off[2], off[3]
    mv[M_ROFF + 4], mv[M_ROFF + 5], mv[M_ROFF + 6] = off[4], off[5], off[6]
    mv[M_RST_U], mv[M_RHRATE] = core.stunt_u, core.head_rate
    ff = core.f_fed
    if ff is not None:
        mv[M_RFDES], mv[M_RHAS_F] = ff, 1.0
    else:
        mv[M_RHAS_F] = 0.0


def unpack_rotor(core, mv):
    """Unpack a rotary law's fed-forward acceleration from `mv`."""
    core.a_fed = (mv[M_AFF], mv[M_AFF + 1], mv[M_AFF + 2]) if mv[M_HAS_AFF] > 0.5 else None
    core.learnt[:] = mv[M_GIVE:M_HINGE].tolist()
    core.hinge, core.gate_rate = mv[M_HINGE], mv[M_GRATE]
    core.was_stunt = mv[M_RWAS_STUNT] > 0.5
    core.osc_off = (mv[M_ROFF], mv[M_ROFF + 1], mv[M_ROFF + 2], mv[M_ROFF + 3],
                    mv[M_ROFF + 4], mv[M_ROFF + 5], mv[M_ROFF + 6])
    core.stunt_u, core.head_rate = mv[M_RST_U], mv[M_RHRATE]
    core.f_fed = mv[M_RFDES] if mv[M_RHAS_F] > 0.5 else None


def pack_head(core, mv):
    """Pack what the helicopter's law reckons its head by into `mv`: the moment on its mast, its motor's speed a pass ago."""
    mv[M_MAST], mv[M_MAST + 1], mv[M_W_WAS] = core.mast[0], core.mast[1], core.w_was


def unpack_head(core, mv):
    """Unpack them from `mv`."""
    core.mast, core.w_was = (mv[M_MAST], mv[M_MAST + 1]), mv[M_W_WAS]


def pack_aero(core, law, row, state, dt, pull_max, limits, *, along, mv, iv):
    """Pack aerobat `core`, `law`, `row`, `state` into memoryviews `mv`, `iv`."""
    pack_common(core, law, row, state, dt, pull_max, limits, along=along, mv=mv, iv=iv)
    ws, ps = core.wind_slow, core.push_slow
    mv[M_WSLOW], mv[M_WSLOW + 1], mv[M_WSLOW + 2] = ws[0], ws[1], ws[2]
    mv[M_GUST2] = core.gust2
    for k, value in enumerate(core.learnt):
        mv[M_AGIVE + k] = value
    mv[M_PSLOW], mv[M_PSLOW + 1], mv[M_PSLOW + 2] = ps[0], ps[1], ps[2]
    mv[M_LANDED], mv[M_LAST_ROLL] = (1.0 if core.landed else 0.0), core._last_roll
    mv[M_AIRBORNE], mv[M_ROTATED] = (1.0 if core.airborne else 0.0), core.rotated
    mv[M_WINGBORNE], mv[M_WING_AIR], mv[M_FLOOR] = core.wingborne, core.wing_air, core.floor
    pw = getattr(core, '_prev_w', None)
    if pw is not None:
        mv[M_PREV_W], mv[M_PREV_W + 1], mv[M_HAS_PW] = pw[0], pw[1], 1.0
    else:
        mv[M_HAS_PW] = 0.0
    wg = getattr(core, '_w_gate', None)
    if wg is not None:
        mv[M_W_GATE], mv[M_HAS_WG] = wg, 1.0
    else:
        mv[M_HAS_WG] = 0.0
    mv[M_GUST] = float(law.get('gust', 0.0))
    trm = getattr(core, '_tr_marg', None)
    if trm is not None:
        mv[M_TR_MARG], mv[M_HAS_TRM] = trm, 1.0
    else:
        mv[M_HAS_TRM] = 0.0
    af = core.a_fed
    if af is not None:
        mv[M_AAFF], mv[M_AAFF + 1], mv[M_AAFF + 2], mv[M_AHAS_AFF] = af[0], af[1], af[2], 1.0
    else:
        mv[M_AHAS_AFF] = 0.0
    mv[M_AWAS_STUNT] = 1.0 if core.was_stunt else 0.0
    a_sm = core.a_sm_fed
    if a_sm is not None:
        mv[M_ASM_AFF], mv[M_ASM_AFF + 1], mv[M_ASM_AFF + 2], mv[M_ASM_HAS] = a_sm[0], a_sm[1], a_sm[2], 1.0
    else:
        mv[M_ASM_HAS] = 0.0
    a_wb = core.a_wb_fed
    if a_wb is not None:
        mv[M_AWB_AFF], mv[M_AWB_AFF + 1], mv[M_AWB_AFF + 2], mv[M_AWB_HAS] = a_wb[0], a_wb[1], a_wb[2], 1.0
    else:
        mv[M_AWB_HAS] = 0.0
    off = core.osc_off
    mv[M_AOFF], mv[M_AOFF + 1], mv[M_AOFF + 2], mv[M_AOFF + 3] = off[0], off[1], off[2], off[3]
    mv[M_AOFF + 4], mv[M_AOFF + 5], mv[M_AOFF + 6] = off[4], off[5], off[6]
    mv[M_AST_U], mv[M_ARL_U], mv[M_AST_ROLL], mv[M_AHRATE] = (
        core.stunt_u, core.roll_u, core.stunt_roll, core.head_rate)


def unpack_aero(core, law, mv, ov, answer_cls):
    """Unpack aerobat `core`, `law` and `Answer` from updated memoryviews `mv`, `ov`."""
    ans = unpack_common(core, law, mv, ov, answer_cls)
    core.wind_slow = [mv[M_WSLOW], mv[M_WSLOW + 1], mv[M_WSLOW + 2]]
    core.gust2 = mv[M_GUST2]
    core.learnt[:] = mv[M_AGIVE:M_AAFF].tolist()
    core.a_fed = (mv[M_AAFF], mv[M_AAFF + 1], mv[M_AAFF + 2]) if mv[M_AHAS_AFF] > 0.5 else None
    core.was_stunt = mv[M_AWAS_STUNT] > 0.5
    core.a_sm_fed = (mv[M_ASM_AFF], mv[M_ASM_AFF + 1], mv[M_ASM_AFF + 2]) if mv[M_ASM_HAS] > 0.5 else None
    core.a_wb_fed = (mv[M_AWB_AFF], mv[M_AWB_AFF + 1], mv[M_AWB_AFF + 2]) if mv[M_AWB_HAS] > 0.5 else None
    core.osc_off = (mv[M_AOFF], mv[M_AOFF + 1], mv[M_AOFF + 2], mv[M_AOFF + 3],
                    mv[M_AOFF + 4], mv[M_AOFF + 5], mv[M_AOFF + 6])
    core.stunt_u, core.roll_u, core.stunt_roll, core.head_rate = (
        mv[M_AST_U], mv[M_ARL_U], mv[M_AST_ROLL], mv[M_AHRATE])
    core.push_slow = [mv[M_PSLOW], mv[M_PSLOW + 1], mv[M_PSLOW + 2]]
    core.landed, core._last_roll = mv[M_LANDED] > 0.5, mv[M_LAST_ROLL]
    core.airborne, core.rotated = mv[M_AIRBORNE] > 0.5, mv[M_ROTATED]
    core.wingborne, core.wing_air, core.floor = mv[M_WINGBORNE], mv[M_WING_AIR], mv[M_FLOOR]
    if mv[M_HAS_PW] > 0.5:
        core._prev_w = (mv[M_PREV_W], mv[M_PREV_W + 1])
    core._w_gate = mv[M_W_GATE] if mv[M_HAS_WG] > 0.5 else None
    core._tr_marg = mv[M_TR_MARG] if mv[M_HAS_TRM] > 0.5 else None
    law['gust'] = mv[M_GUST]
    return ans
