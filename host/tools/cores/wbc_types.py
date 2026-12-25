"""ctypes struct mirrors for wbc/ C interfaces (`wbc.h`, `wbc_ortho.h`, `wbc_pass.h`).

Split from `tools.cores.wbc` so the struct layouts stay cohesive and under token budget while `wbc.py`
re-exports every class by its original name.
"""
import ctypes
import re

from machine.texts import ortho
from tools.cores.model import HEADER


def define(name):
    with open(HEADER, encoding='utf-8') as f:
        found = re.search(r'#define %s (\d+)' % name, f.read())
    if not found:
        raise RuntimeError('%s is not defined in %s' % (name, HEADER))
    return int(found.group(1))


#: The model's sizes, as wbc_model.h defines them.
N, DRIVEN = define('WBC_N'), define('WBC_DRIVEN')
_d, _i, _vp = ctypes.c_double, ctypes.c_int, ctypes.c_void_p


class Ask(ctypes.Structure):

    """wbc_ask_t: what the loop is asked, R^k."""

    _fields_ = [('stance', _i * 2), ('com_acc', _d * 3), ('turn', (_d * 4) * 2),
                ('swing', _i * 2), ('swing_at', (_d * 3) * 2), ('swing_speed', (_d * 3) * 2),
                ('swing_acc', (_d * 3) * 2), ('swing_quat', (_d * 4) * 2), ('fold', _i * 2),
                ('fold_knee', _d * 2), ('fold_rate', _d * 2), ('fold_acc', _d * 2), ('knee_rate', _d * 2),
                ('posture', _d * DRIVEN), ('derate', _d * DRIVEN), ('wep', _i),
                ('kdot_given', _i), ('kdot', _d * 3), ('settle', (_d * 6) * 2), ('edge', _d * 2),
                ('strides', _d), ('mu', _d * 2), ('lo', _d * DRIVEN), ('hi', _d * DRIVEN), ('hold', _d)]


class Out(ctypes.Structure):

    """wbc_out_t: what the loop answers."""

    _fields_ = [('tau', _d * DRIVEN), ('udot', _d * N), ('wrench', (_d * 6) * 2),
                ('bears', _d * 2), ('held', _i), ('passes', _i), ('guarded', _i * 5),
                ('ids', _i * 32), ('spare_ids', _i), ('alpha', _d * 3), ('residual', _d),
                ('over', _i * DRIVEN), ('spare_over', _i), ('load', _d * DRIVEN), ('jeff', _d * DRIVEN),
                ('force', (_d * 12) * 2), ('stuck', _i), ('spare_stuck', _i), ('clipped', _d * 2)]


class OrthoRow(ctypes.Structure):

    """ortho_row_t: a row on the wire (machine.texts.ortho.ROW)."""

    _fields_ = [('id', ctypes.c_uint32), ('at', ctypes.c_uint32), ('blend', ctypes.c_uint32),
                ('flags', ctypes.c_uint32), ('p', ctypes.c_float * ortho.P)]


class Drives(ctypes.Structure):

    """wbc_drives_t: the robot's law's drive-side step, pointing at its law's arrays (`machine.law.laid`)."""

    _fields_ = [('n', _i), ('q_at', _i), ('qd_at', _i), ('qm_at', _i), ('knee', _i * 2), ('cervical', _i * 2),
                ('knee_nm', _d), ('knee_soft', _d), ('leak_s', _d), ('wep_hold_s', _d),
                ('joints', _vp), ('act', _vp), ('y', _vp), ('qacc', _vp), ('tau', _vp), ('over', _vp), ('sea', _vp),
                ('jeff', _vp), ('clamp', _vp), ('wep', _vp), ('wep_lim', _vp), ('clamp_j', _vp), ('q_lo', _vp),
                ('q_hi', _vp), ('eso', _vp), ('ref_q', _vp), ('ref_v', _vp), ('hold', _vp), ('sb', _vp),
                ('feed', _vp), ('limit', _vp), ('release', _vp), ('bus_k', _vp), ('bus', _vp),
                ('posture_kd', _d), ('stop_width', _d), ('stop_reach', _d),
                ('knee_under', _d), ('knee_pull', _d), ('knee_ramp', _d), ('knee_ramp_span', _d),
                ('knee_stop_k', _d), ('knee_soft_max', _d), ('knee_ramp_max', _d), ('passive_damp', _d),
                ('passive_j_cap', _d), ('qacc_max', _d), ('eso_z_share', _d), ('eso_j_floor', _d),
                ('eso_q_band', _d), ('ref_v_max', _d), ('hop_neck_lo', _d), ('hop_neck_hi', _d),
                ('hop_head_lim', _d), ('dry_slip', _d), ('dry', _vp)]


class World(ctypes.Structure):

    """wbc_world_t: the robot's world's pass, pointing at the world's arrays and MuJoCo's
    (`physics.World`)."""

    _fields_ = [('n', _i), ('npairs', _i), ('pelvis', _i), ('pelvis_saved', _i), ('wound', _d),
                ('qadr', _vp), ('vadr', _vp), ('pairs', _vp), ('qpos', _vp), ('qvel', _vp), ('qacc', _vp),
                ('xmat', _vp), ('ctrl', _vp), ('target', _vp), ('rate', _vp), ('feed', _vp), ('gains', _vp),
                ('limit', _vp), ('kt', _vp), ('trim', _vp), ('shorted', _vp), ('cut', _vp), ('delta', _vp), ('zero', _vp),
                ('armature', _vp), ('motor', _vp), ('geared', _vp),
                ('effort', _d), ('work', _d), ('brake', _d), ('loss', _vp), ('blas', _vp), ('heat', _d),
                ('pelvis_xmat', _d * 9)]


class Contacts(ctypes.Structure):

    """wbc_contacts_t: the robot's soles' and skin's contacts read, pointing at the edge's bins
    (`machine.senses.edge.laid`)."""

    _fields_ = [('nbody', _i), ('nskin', _i), ('ninsoles', _i), ('nfeet', _i), ('stride', _i), ('off_geom', _i),
                ('off_frame', _i), ('off_dim', _i), ('off_efc', _i), ('off_friction', _i),
                ('middle_m', _d),
                ('gb', _vp), ('robot_own', _vp), ('sole_side', _vp), ('insole', _vp), ('foot', _vp), ('skin', _vp),
                ('xmat', _vp), ('xpos', _vp), ('loads', _vp), ('touch', _vp), ('pressed', _vp), ('at', _vp),
                ('cells', _vp), ('felt_n', _vp), ('felt_at', _vp), ('felt_give', _vp), ('felt_nrm', _vp)]


class Heat(ctypes.Structure):

    """wbc_heat_t: the robot's drives' heat, pointing at `machine.body.heat.Heat`'s arrays."""

    _fields_ = [('n', _i), ('spare', _i), ('at', _d), ('haste', _d), ('ambient_c', _d), ('rds_ohm', _d),
                ('rds_alpha', _d), ('rds_beta', _d), ('shunt_ohm', _d), ('switching_w', _d), ('into_k_w', _d),
                ('rth_jc', _d), ('lookahead_s', _d), ('throttle_at', _d), ('recover_per_s', _d),
                ('trip_margin', _d), ('trip_recover_per_s', _d), ('tj_max_c', _d),
                ('substep_s', _d), ('limb_air_k', _d), ('limb_air_max', _d), ('rotor_air_k', _d),
                ('lam_air_share', _d), ('stator_air_share', _d), ('stator_rotor_share', _d),
                ('kt', _vp), ('scale', _vp), ('ratio_k', _vp), ('cloth_air', _vp), ('r', _vp), ('g_ls', _vp),
                ('g_ws', _vp), ('lam_k_w', _vp), ('win_k_w', _vp), ('capacity', _vp), ('ceiling', _vp),
                ('house_w', _vp), ('active', _vp), ('t', _vp), ('sq', _vp), ('krpm', _vp), ('limb_rad_s', _vp),
                ('derate', _vp), ('spent', _vp), ('die', _vp), ('cap', _vp), ('cap_at', _vp), ('ticks', _vp),
                ('worst', _vp), ('trips', _vp), ('gates', _vp), ('shorted', _vp)]
