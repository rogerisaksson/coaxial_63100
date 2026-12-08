"""Declarative DC-bus and RS-485 cable impedance models derived from the robot's harness and geometry.

    dc = cables.dc_bus()        # per-limb daisy-chain DC power segments (R, L, C) and remote phase leads
    rs = cables.rs485_buses()   # per-limb 120-ohm STP RS-485 transmission-line specs (Z_eff, prop_s, V_eye)

Every conductor area and insulation diameter comes from `materials.toml` (`[leads]`), every routed segment
length from the standing pose's 3D board and pack positions (`figure`, `drives`), and every limb ordering
from `routines.TYPES['gynoid'].body`.
"""
import functools
import math

from machine import libm
from machine.body import drives, figure, mechatronics, peripherals
from machine.rig.routines import TYPES

#: Copper resistivity at 20 C (ohm mm^2 / m, matching `materials.toml`), vacuum constants, and speed of light.
RHO_CU = 0.0172
MU0 = 4.0e-7 * math.pi
EPS0 = 8.8541878128e-12
C_LIGHT = 299792458.0

#: Harness routing slack factor across joint loops, minimum board-to-board hop (m), and go+return contact ohm.
SLACK = 1.15
MIN_SEG_M = 0.025
CONN_R_OHM = 0.004

#: Relative permittivity of thin-wall power-pair insulation and twisted-pair shielded crosstalk mutual inductance.
BUS_EPS_R = 2.3
M_XTALK_H_M = 0.5e-9
#: Pack terminal lead loop inductance per pack (`hot_swap.asc` L3+L4 = 1.5 uH + 1.5 uH) and LM5069 references.
PACK_LEAD_L_H = 3.0e-6
LM5069_VREF_V = 2.5
LM5069_SENSE_V = 0.055

#: RS-485 STP nominal impedance, velocity factor, termination ohm, and THVD1450 transceiver bus parameters.
RS485_Z0_OHM = 120.0
RS485_VF = 0.66
RS485_TERM_OHM = 120.0
THVD1450_NODE_C_F = 24.0e-12
THVD1450_R_IN_OHM = 96000.0
THVD1450_CM_MIN_V = -7.0
THVD1450_CM_MAX_V = 12.0
THVD1450_RX_TH_V = 0.20
THVD1450_TX_LAUNCH_V = 2.1

_LEADS = mechatronics.materials()['leads']

#: Conductor cross-sections (mm^2) and outer diameters (m) from `materials.toml` `[leads]`.
PHASE_MM2, PHASE_OD_M = float(_LEADS['phase'][0]), float(_LEADS['phase'][1])
BUS_MM2, BUS_OD_M = float(_LEADS['bus'][0]), float(_LEADS['bus'][1])
SIG_MM2, SIG_OD_M = float(_LEADS['signal'][0]), float(_LEADS['signal'][1])

#: Distributed DC-bus power-pair parameters (go + return): resistance (ohm/m), loop inductance (H/m), cap (F/m).
_BUS_RAD_M = math.sqrt(BUS_MM2 * 1.0e-6 / math.pi)
BUS_R_OHM_M = 2.0 * RHO_CU / BUS_MM2
BUS_L_H_M = (MU0 / math.pi) * (libm.log(max(BUS_OD_M / _BUS_RAD_M, 1.05)) + 0.25)
_BUS_RATIO = max(BUS_OD_M / (2.0 * _BUS_RAD_M), 1.05)
BUS_C_F_M = math.pi * EPS0 * BUS_EPS_R / libm.log(_BUS_RATIO + math.sqrt(_BUS_RATIO * _BUS_RATIO - 1.0))

#: Distributed RS-485 STP parameters at Nyquist frequency `baud / 2`: velocity, L', C', DC and skin-effect AC R'.
RS485_BAUD = float(peripherals.bus()['baud'])
RS485_VP_M_S = RS485_VF * C_LIGHT
RS485_L_H_M = RS485_Z0_OHM / RS485_VP_M_S
RS485_C_F_M = 1.0 / (RS485_Z0_OHM * RS485_VP_M_S)
RS485_R_DC_OHM_M = 2.0 * RHO_CU / SIG_MM2
_SIG_RAD_M = math.sqrt(SIG_MM2 * 1.0e-6 / math.pi)
_SKIN_M = math.sqrt((RHO_CU * 1.0e-6) / (math.pi * (0.5 * RS485_BAUD) * MU0))
_SKIN_RATIO = _SIG_RAD_M / (2.0 * _SKIN_M)
RS485_R_AC_OHM_M = RS485_R_DC_OHM_M * math.sqrt(1.0 + _SKIN_RATIO * _SKIN_RATIO)


def _world_point(frames, segment, offset):
    """Transform `offset` (m) in `segment`'s frame to world coordinates at standing pose `frames`."""
    place, turn = frames[segment]
    return figure.add(place, figure.apply(turn, offset))


def _dist(a, b):
    """Euclidean distance (m) between two 3D points."""
    dx, dy, dz = a[0] - b[0], a[1] - b[1], a[2] - b[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _pack_hub(frames):
    """DC-bus and RS-485 central hub position in standing pose: midpoint of torso pack mounts."""
    pack = mechatronics.robot().get('pack', {})
    mounts = pack.get('mounts', ())
    if not mounts:
        return frames['torso'][0]
    pts = [_world_point(frames, 'torso', tuple(figure.SCALE * float(v) for v in at)) for at in mounts]
    inv = 1.0 / len(pts)
    return (sum(p[0] for p in pts) * inv, sum(p[1] for p in pts) * inv, sum(p[2] for p in pts) * inv)


def _motor_place(frames, joint):
    """Standing-pose 3D position (m) of `joint`'s motor assembly."""
    where = drives.mount(joint)
    if where is not None:
        return _world_point(frames, where[0], where[1])
    for name, parent, joints, offset, *_ in figure.SEGMENTS:
        for k, (j, _ax, _s) in enumerate(joints):
            if j == joint:
                if k == 0 and parent is not None:
                    return _world_point(frames, parent, offset)
                return frames[name][0]
    return frames['torso'][0]


def _board_place(frames, joint):
    """Standing-pose 3D position (m) of `joint`'s inverter board (remote if in `drives.BOARDS`, else on motor)."""
    rem = drives.board(joint)
    if rem is not None:
        return _world_point(frames, rem[0], rem[1])
    return _motor_place(frames, joint)


def rs485_metrics(length_m, node_count, term_ohm=RS485_TERM_OHM):
    """Loaded RS-485 STP transmission-line impedance, delay, reflection, attenuation, and nominal eye height."""
    length = max(float(length_m), MIN_SEG_M)
    c_load = (float(node_count) * THVD1450_NODE_C_F) / length
    c_eff = RS485_C_F_M + c_load
    z_eff = math.sqrt(RS485_L_H_M / c_eff)
    prop_s = length * math.sqrt(RS485_L_H_M * c_eff)
    term = max(float(term_ohm), 0.0)
    gamma = (term - z_eff) / (term + z_eff) if (term + z_eff) > 0.0 else -1.0
    alpha = RS485_R_AC_OHM_M / (2.0 * z_eff)
    atten = libm.exp(-alpha * length)
    ag = abs(gamma)
    div = (2.0 * term) / (term + z_eff) if (term + z_eff) > 0.0 else 0.0
    v_eye_nom = THVD1450_TX_LAUNCH_V * atten * div * ((1.0 - ag) / (1.0 + ag))
    return {'length_m': length, 'nodes': int(node_count), 'z0_ohm': RS485_Z0_OHM, 'z_eff_ohm': z_eff,
            'prop_s': prop_s, 'r_ac_ohm_m': RS485_R_AC_OHM_M, 'l_h_m': RS485_L_H_M, 'c_f_m': RS485_C_F_M,
            'node_c_f': THVD1450_NODE_C_F, 'term_ohm': term, 'gamma': gamma, 'atten': atten,
            'v_launch': THVD1450_TX_LAUNCH_V, 'v_eye_nom': v_eye_nom, 'cm_min_v': THVD1450_CM_MIN_V,
            'cm_max_v': THVD1450_CM_MAX_V, 'v_th': THVD1450_RX_TH_V, 'm_xtalk_h': M_XTALK_H_M * length}


def pack_lead_l_h():
    """Effective pack lead loop inductance (H) across parallel packs in `[pack].mounts`."""
    mounts = mechatronics.robot().get('pack', {}).get('mounts', ())
    return PACK_LEAD_L_H / max(len(mounts), 1)


@functools.lru_cache(maxsize=8)
def board_input(name='coaxial_63100'):
    """Resolved power-input impedance stage of inverter board `name` from `inverters.toml` (`hot_swap.asc`)."""
    inv = mechatronics.library()['inverters'][name]
    inp = inv['input']
    c_bulk, r_bulk = float(inp['c_bulk_f']), float(inp['r_bulk_ohm'])
    c_damp, r_damp = float(inp['c_damp_f']), float(inp['r_damp_ohm'])
    r_sense, r_fet = float(inp['r_sense_ohm']), float(inv['rds_ohm'])
    l_cmc, k_cmc, r_cmc = float(inp['l_cmc_h']), float(inp['k_cmc']), float(inp['r_cmc_ohm'])
    l_pcb, c_emi = float(inp['l_pcb_h']), float(inp['c_emi_f'])
    r20, r19, r21 = (float(x) for x in inp['divider_ohm'])
    r_div = r20 + r19 + r21
    r_cmc_tot = 2.0 * r_cmc
    l_dm_cmc = 2.0 * l_cmc * (1.0 - k_cmc)
    r_hs = r_sense + 2.0 * r_fet
    return {'name': name, 'c_bulk_f': c_bulk, 'r_bulk_ohm': r_bulk, 'c_damp_f': c_damp, 'r_damp_ohm': r_damp,
            'c_total_f': c_bulk + c_damp, 'r_sense_ohm': r_sense, 'r_fet_ohm': r_fet, 'r_hs_ohm': r_hs,
            'l_cmc_h': l_cmc, 'k_cmc': k_cmc, 'l_dm_cmc_h': l_dm_cmc, 'r_cmc_ohm': r_cmc_tot,
            'l_pcb_h': l_pcb, 'c_emi_f': c_emi, 'r_in_ohm': r_cmc_tot + r_hs, 'l_in_h': l_dm_cmc + l_pcb,
            'r_div_ohm': r_div, 'g_div_s': 1.0 / r_div, 'uvlo_v': LM5069_VREF_V * r_div / (r19 + r21),
            'ovlo_v': LM5069_VREF_V * r_div / r21, 'i_lim_a': LM5069_SENSE_V / r_sense,
            'tvs_v': float(inp['tvs_v'])}


def board_impedance(f_hz, name='coaxial_63100'):
    """Complex differential input impedance Z_in(j*2*pi*f) (ohm) at board `name`'s bus connector."""
    st = board_input(name)
    w = math.tau * float(f_hz)
    if w <= 0.0:
        return complex(st['r_div_ohm'], 0.0)
    s = complex(0.0, w)
    z_bulk = st['r_bulk_ohm'] + 1.0 / (s * st['c_bulk_f'])
    z_damp = st['r_damp_ohm'] + 1.0 / (s * st['c_damp_f'])
    z_cap = 1.0 / (1.0 / z_bulk + 1.0 / z_damp)
    z_hs = complex(st['r_hs_ohm'], w * st['l_pcb_h'])
    y_post = st['g_div_s'] + s * st['c_emi_f'] + 1.0 / (z_hs + z_cap)
    z_cmc = complex(st['r_cmc_ohm'], w * st['l_dm_cmc_h'])
    return 1.0 / (s * st['c_emi_f'] + 1.0 / (z_cmc + 1.0 / y_post))


@functools.lru_cache(maxsize=1)
def dc_bus():
    """Per-limb DC-bus daisy-chain harness, remote phase-lead resistance, and per-board input impedance."""
    frames = figure.frames(figure.stand(), (0.0, 0.0, 0.0), figure.IDENT)
    hub = _pack_hub(frames)
    joint_idx = {j: i for i, j in enumerate(figure.JOINTS)}
    n = len(figure.JOINTS)
    seg_len, seg_r, seg_l, seg_c, phase_r = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    r_in, l_in, c_bulk, r_bulk = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    c_damp, r_damp, c_emi, g_div = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    chains, limb_names, limb_lengths = [], [], {}
    for limb in TYPES['gynoid'].body:
        limb_names.append(limb.name)
        driven = [j for j in limb.actuators if j in joint_idx and not drives.passive(j)]
        idxs = tuple(joint_idx[j] for j in driven)
        chains.append(idxs)
        prev, total_m = hub, 0.0
        for j, i in zip(driven, idxs):
            pos = _board_place(frames, j)
            ell = max(MIN_SEG_M, SLACK * _dist(prev, pos))
            seg_len[i] = ell
            seg_r[i] = ell * BUS_R_OHM_M + CONN_R_OHM
            seg_l[i] = ell * BUS_L_H_M
            seg_c[i] = ell * BUS_C_F_M
            total_m += ell
            prev = pos
            st = board_input(drives.STACKS[drives.kind(j)][2])
            r_in[i], l_in[i] = st['r_in_ohm'], st['l_in_h']
            c_bulk[i], r_bulk[i] = st['c_bulk_f'], st['r_bulk_ohm']
            c_damp[i], r_damp[i] = st['c_damp_f'], st['r_damp_ohm']
            c_emi[i], g_div[i] = 2.0 * st['c_emi_f'], st['g_div_s']
            if drives.board(j) is not None:
                m_pos = _motor_place(frames, j)
                ph_m = max(MIN_SEG_M, SLACK * _dist(pos, m_pos))
                phase_r[i] = 1.5 * (RHO_CU / PHASE_MM2) * ph_m
        limb_lengths[limb.name] = total_m
    return {'limbs': tuple(limb_names), 'chains': tuple(chains), 'limb_m': limb_lengths,
            'total_m': sum(limb_lengths.values()), 'pack_l_h': pack_lead_l_h(),
            'seg_m': tuple(seg_len), 'seg_r': tuple(seg_r), 'seg_l': tuple(seg_l), 'seg_c': tuple(seg_c),
            'phase_r': tuple(phase_r), 'r_in': tuple(r_in), 'l_in': tuple(l_in),
            'c_bulk': tuple(c_bulk), 'r_bulk': tuple(r_bulk), 'c_damp': tuple(c_damp), 'r_damp': tuple(r_damp),
            'c_emi': tuple(c_emi), 'g_div': tuple(g_div),
            'link_f': sum(c_bulk) + sum(c_damp)}


@functools.lru_cache(maxsize=1)
def rs485_buses():
    """Tuple of per-limb RS-485 transmission-line specs in `routines.TYPES['gynoid'].body` order."""
    dc = dc_bus()
    out = []
    for name, limb in zip(dc['limbs'], TYPES['gynoid'].body):
        nodes = len([j for j in limb.actuators if j in figure.JOINTS])
        spec = rs485_metrics(dc['limb_m'][name], nodes)
        spec['name'] = name
        out.append(spec)
    return tuple(out)
