"""Declarative 5-bus DC power and RS-485 harness impedance models derived from the robot's geometry.

    dc = cables.dc_bus()        # 5 routed daisy-chain DC trunks, per-board tap stubs, and phase leads
    rs = cables.rs485_buses()   # 5 routed 120-ohm STP RS-485 links with millimeter PCB stubs and eye

Conductor areas and hose minimum bend radii come from `materials.toml`, routed runs follow the
standing kinematic skeleton (`figure`, `drives`, `hose_table`, `[releases]`, `[holds]`), and the
five buses match `routines.TYPES['gynoid'].body`.
"""
import functools
import math
from typing import Any

from machine import libm
from machine.body import drives, figure, mechatronics, peripherals
from machine.rig.routines import TYPES

#: Copper resistivity at 20 C (ohm mm^2 / m, matching `materials.toml`), vacuum constants, and speed of light.
RHO_CU = 0.0172
MU0 = 4.0e-7 * math.pi
EPS0 = 8.8541878128e-12
C_LIGHT = 299792458.0

#: Harness bend clearance along tubes, minimum board hop (m), and trunk splice / quick-release / lug ohms.
ROUTE_SLACK = 1.08
MIN_SEG_M = 0.025
SPLICE_R_OHM = 0.002
QR_CONN_R_OHM = 0.002
LUG_R_OHM = 0.002
COAX_PHASE_M = 0.035
#: A joint's pivot nearer either end of a run than this, m, is that end: no joint crossed.
END_M = 5.0e-3
#: What the raw run counts already of a knee's and an elbow's hose, m: the rest of the hose is flex.
KNEE_RUN_M, ELBOW_RUN_M = 0.065, 0.045
#: A lead's way over a board's disc to its DC and its bus terminals, a share of the disc's diameter: on a remote board,
#: on the ankle's, on any other.
DC_REMOTE, DC_ANKLE, DC_COAXIAL = 0.35, 0.60, 0.50
BUS_REMOTE, BUS_COAXIAL = 0.20, 0.35

#: Relative permittivity of thin-wall power-pair insulation and twisted-pair shielded crosstalk mutual inductance.
BUS_EPS_R = 2.3
M_XTALK_H_M = 0.5e-9
#: Pack terminal lead loop inductance per pack (`hot_swap.asc` L3+L4 = 1.5 uH + 1.5 uH) and LM5069 references.
PACK_LEAD_L_H = 3.0e-6
LM5069_VREF_V = 2.5
LM5069_SENSE_V = 0.055

#: RS-485 STP nominal impedance, velocity factor, termination ohm, 6 mm PCB stub, and THVD1450 specs (3 ns t_r).
RS485_Z0_OHM = 120.0
RS485_VF = 0.66
RS485_TERM_OHM = 120.0
RS485_STUB_M = 0.006
THVD1450_TR_S = 3.0e-9
THVD1450_NODE_C_F = 24.0e-12
THVD1450_R_IN_OHM = 96000.0
THVD1450_CM_MIN_V = -7.0
THVD1450_CM_MAX_V = 12.0
THVD1450_RX_TH_V = 0.20
THVD1450_TX_LAUNCH_V = 2.1

_LEADS = mechatronics.materials()['leads']
#: Quarter-circle joint flex allowance from the PA12 corrugated hose minimum flex radius (`materials.toml [hoses]`).
HOSE_MIN_R_M = float(mechatronics.materials()['hoses']['bus'][4])
JOINT_FLEX_M = 0.5 * math.pi * HOSE_MIN_R_M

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
    """Battery pack midpoint in standing pose from torso `[pack].mounts`."""
    pack = mechatronics.robot().get('pack', {})
    mounts = pack.get('mounts', ())
    if not mounts:
        return frames['torso'][0]
    pts = [_world_point(frames, 'torso', tuple(figure.SCALE * float(v) for v in at)) for at in mounts]
    inv = 1.0 / len(pts)
    return (sum(p[0] for p in pts) * inv, sum(p[1] for p in pts) * inv, sum(p[2] for p in pts) * inv)


def _hold_hub(frames, segment):
    """Standing-pose `(segment, world_xyz)` of the first internal payload in `[holds][segment]`, else origin."""
    rows = mechatronics.robot().get('holds', {}).get(segment, ())
    if rows:
        return segment, _world_point(frames, segment, tuple(figure.SCALE * float(v) for v in rows[0][1:4]))
    return segment, frames[segment][0]


def _frame_parents():
    """Parent map across `figure.SEGMENTS` and intermediate multi-DOF stage frames."""
    parents = {}
    for name, parent, joints, *_ in figure.SEGMENTS:
        prev = parent
        for k, (j, _ax, _sg) in enumerate(joints):
            if k < len(joints) - 1:
                parents[j] = prev
                prev = j
        parents[name] = prev
    return parents


def _ancestors(frame, parents):
    """Ancestor chain from `frame` up to root."""
    out, cur = [], frame
    while cur is not None:
        out.append(cur)
        cur = parents.get(cur)
    return out


def _seg_base(frame):
    """Unsided segment basename (`left_thigh` -> `thigh`)."""
    if frame.startswith('left_'):
        return frame[5:]
    if frame.startswith('right_'):
        return frame[6:]
    return frame


def _motor_loc(frames, joint):
    """Standing-pose `(frame, world_xyz)` of `joint`'s motor assembly."""
    where = drives.mount(joint)
    if where is not None:
        return where[0], _world_point(frames, where[0], where[1])
    for name, parent, joints, offset, *_ in figure.SEGMENTS:
        for k, (j, _ax, _s) in enumerate(joints):
            if j != joint:
                continue
            if k == 0 and parent is not None:
                return parent, _world_point(frames, parent, offset)
            return name, frames[name][0]
    return 'torso', frames['torso'][0]


def _board_loc(frames, joint):
    """Standing-pose `(frame, world_xyz)` of `joint`'s inverter board (remote if in `drives.BOARDS`, else coaxial)."""
    rem = drives.board(joint)
    if rem is not None:
        return rem[0], _world_point(frames, rem[0], rem[1])
    return _motor_loc(frames, joint)


def _crossed(seg_a, seg_b, parents):
    """The segments a run from `seg_a` to `seg_b` crosses the joints of: up to what both hang from, then down."""
    above = set(_ancestors(seg_a, parents))
    lca = next(x for x in _ancestors(seg_b, parents) if x in above)
    ways = []
    for cur in (seg_a, seg_b):
        way = []
        while cur != lca:
            way.append(cur)
            cur = parents.get(cur)
        ways.append(way)
    return ways[0] + ways[1][::-1]


def _apart(points, least):
    """`points` in order without those within `least` m of the one kept before."""
    out = []
    for p in points:
        if not out or _dist(out[-1], p) > least:
            out.append(p)
    return out


def _routed_path(frames, parents, hoses, releases, seg_a, pt_a, seg_b, *, pt_b):
    """Kinematic skeleton-following cable run `(routed_m, raw_m, joints_crossed, has_qr)` between two points."""
    crossed = _crossed(seg_a, seg_b, parents)
    pivots = _apart([frames[f][0] for f in crossed], 1.0e-3)
    pts = _apart([pt_a] + pivots + [pt_b], 1.0e-4)
    raw_m = sum(_dist(a, b) for a, b in zip(pts[:-1], pts[1:]))
    jx = sum(1 for p in pivots if _dist(p, pt_a) > END_M and _dist(p, pt_b) > END_M)
    if jx == 0 and pivots:
        jx = 1
    routed = ROUTE_SLACK * raw_m + JOINT_FLEX_M * jx
    for hose, seg, run_m in (('knee', 'shank', KNEE_RUN_M), ('elbow', 'forearm', ELBOW_RUN_M)):
        if hose in hoses and any(_seg_base(f) == seg for f in crossed):
            routed = max(routed, ROUTE_SLACK * raw_m + max(JOINT_FLEX_M, float(hoses[hose]['length']) - run_m))
    has_qr = any(_seg_base(f) in releases for f in crossed)
    return max(MIN_SEG_M, routed), raw_m, jx, has_qr


def _dc_stub_m(joint):
    """Per-board DC-bus tap stub length (m) from T-cross trunk splice to M4 screw terminals (`boards.py`/`tees.py`)."""
    disc_m = drives.INVERTERS[drives.STACKS[drives.kind(joint)][2]][0]
    if drives.board(joint) is not None:
        return DC_REMOTE * disc_m
    if drives.kind(joint) in ('ankle', 'ankle_roll'):
        return DC_ANKLE * disc_m
    return DC_COAXIAL * disc_m


def _rs485_loop_m(joint, is_last):
    """RS-485 in-and-out daisy-chain loop length (m) at dual JST-SH connectors (`RS485IN`/`RS485OUT`, no external stub)."""
    if drives.passive(joint):
        return 0.0
    disc_m = drives.INVERTERS[drives.STACKS[drives.kind(joint)][2]][0]
    drop = BUS_REMOTE * disc_m if drives.board(joint) is not None else BUS_COAXIAL * disc_m
    return drop if is_last else 2.0 * drop


def _order_chain(frames, parents, hoses, releases, raw_boards, hub_seg, hub_pt, *, joints, rs_axis=False):
    """Order `joints` monotonically outward from `hub_seg`, keeping `stack_on` twin discs adjacent."""
    def key(j):
        k = drives.kind(j)
        spec = raw_boards.get(k)
        base_k = spec.get('stack_on') if isinstance(spec, dict) else None
        if base_k:
            pref = j[:-len(k)] + base_k
            ref_j = pref if pref in joints else (base_k if base_k in joints else j)
        else:
            ref_j = j
        b_seg, b_pt = _board_loc(frames, ref_j)
        r_m = _routed_path(frames, parents, hoses, releases, hub_seg, hub_pt, b_seg, pt_b=b_pt)[0]
        if rs_axis:
            return (0 if b_seg == hub_seg else 1, round(r_m, 4), 1 if base_k else 0, joints.index(j))
        depth = len(_ancestors(b_seg, parents)) - 1
        return (1 if drives.passive(j) else 0, depth, round(r_m, 4), 1 if base_k else 0, joints.index(j))
    return tuple(sorted(joints, key=key))


def rs485_metrics(length_m, node_count, term_ohm=RS485_TERM_OHM, stub_m=RS485_STUB_M):
    """Loaded RS-485 STP transmission-line impedance, delay, stub reflection, attenuation, and nominal eye height."""
    length = max(float(length_m), MIN_SEG_M)
    stub = max(float(stub_m), 0.0)
    stub_c = stub * RS485_C_F_M
    stub_l = stub * RS485_L_H_M
    node_c = THVD1450_NODE_C_F + stub_c
    c_load = (float(node_count) * node_c) / length
    c_eff = RS485_C_F_M + c_load
    z_eff = math.sqrt(RS485_L_H_M / c_eff)
    prop_s = length * math.sqrt(RS485_L_H_M * c_eff)
    term = max(float(term_ohm), 0.0)
    gamma = (term - z_eff) / (term + z_eff) if (term + z_eff) > 0.0 else -1.0
    alpha = RS485_R_AC_OHM_M / (2.0 * z_eff)
    atten = libm.exp(-alpha * length)
    ag = abs(gamma)
    div = (2.0 * term) / (term + z_eff) if (term + z_eff) > 0.0 else 0.0
    rt_ratio = min(1.0, (2.0 * stub) / (RS485_VP_M_S * THVD1450_TR_S))
    gamma_stub = (z_eff / (z_eff + 2.0 * RS485_Z0_OHM)) * rt_ratio
    v_eye_nom = THVD1450_TX_LAUNCH_V * atten * div * ((1.0 - ag) / (1.0 + ag)) * (1.0 - gamma_stub)
    return {'length_m': length, 'nodes': int(node_count), 'z0_ohm': RS485_Z0_OHM, 'z_eff_ohm': z_eff,
            'prop_s': prop_s, 'r_ac_ohm_m': RS485_R_AC_OHM_M, 'l_h_m': RS485_L_H_M, 'c_f_m': RS485_C_F_M,
            'node_c_f': node_c, 'stub_m': stub, 'stub_c_f': stub_c, 'stub_l_h': stub_l, 'gamma_stub': gamma_stub,
            'term_ohm': term, 'gamma': gamma, 'atten': atten, 'v_launch': THVD1450_TX_LAUNCH_V,
            'v_eye_nom': v_eye_nom, 'cm_min_v': THVD1450_CM_MIN_V, 'cm_max_v': THVD1450_CM_MAX_V,
            'v_th': THVD1450_RX_TH_V, 'm_xtalk_h': M_XTALK_H_M * length}


def pack_lead_l_h():
    """Effective pack lead loop inductance (H) across parallel packs in `[pack].mounts`."""
    mounts = mechatronics.robot().get('pack', {}).get('mounts', ())
    return PACK_LEAD_L_H / max(len(mounts), 1)


@functools.lru_cache(maxsize=8)
def board_input(name='coaxial_63100') -> dict[str, Any]:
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
def dc_bus() -> dict[str, Any]:
    """Five routed daisy-chain DC-bus trunks from the pelvis PDB, per-board tap stubs, phase leads, and board inputs."""
    frames = figure.frames(figure.stand(), (0.0, 0.0, 0.0), figure.rest()[1])
    robot = mechatronics.robot()
    parents, hoses, releases = _frame_parents(), mechatronics.hose_table(), robot.get('releases', {})
    raw_boards = robot.get('boards', {})
    hub_seg, hub_pt = _hold_hub(frames, 'pelvis')
    pack_feed_m = _routed_path(frames, parents, hoses, releases, 'torso', _pack_hub(frames), hub_seg, pt_b=hub_pt)[0]
    joint_idx = {j: i for i, j in enumerate(figure.JOINTS)}
    n = len(figure.JOINTS)
    seg_len, seg_r, seg_l, seg_c = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    stub_len, stub_r, stub_l, stub_c = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    phase_len, phase_r = [0.0] * n, [0.0] * n
    r_in, l_in, c_bulk, r_bulk = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    c_damp, r_damp, c_emi, g_div = [0.0] * n, [0.0] * n, [0.0] * n, [0.0] * n
    chains, limb_names, limb_lengths, limb_stubs = [], [], {}, {}
    for limb in TYPES['gynoid'].body:
        limb_names.append(limb.name)
        driven = [j for j in limb.actuators if j in joint_idx and not drives.passive(j)]
        ordered = _order_chain(frames, parents, hoses, releases, raw_boards, hub_seg, hub_pt, joints=driven)
        idxs = tuple(joint_idx[j] for j in ordered)
        chains.append(idxs)
        prev_seg, prev_pt, total_m, total_stub = hub_seg, hub_pt, 0.0, 0.0
        for j, i in zip(ordered, idxs):
            b_seg, b_pt = _board_loc(frames, j)
            ell, _raw, _jx, has_qr = _routed_path(frames, parents, hoses, releases, prev_seg, prev_pt, b_seg, pt_b=b_pt)
            seg_len[i] = ell
            seg_r[i] = ell * BUS_R_OHM_M + SPLICE_R_OHM + (QR_CONN_R_OHM if has_qr else 0.0)
            seg_l[i] = ell * BUS_L_H_M
            seg_c[i] = ell * BUS_C_F_M
            total_m += ell
            prev_seg, prev_pt = b_seg, b_pt
            st_m = _dc_stub_m(j)
            stub_len[i] = st_m
            stub_r[i] = st_m * BUS_R_OHM_M + LUG_R_OHM
            stub_l[i] = st_m * BUS_L_H_M
            stub_c[i] = st_m * BUS_C_F_M
            total_stub += st_m
            st = board_input(drives.STACKS[drives.kind(j)][2])
            r_in[i], l_in[i] = st['r_in_ohm'], st['l_in_h']
            c_bulk[i], r_bulk[i] = st['c_bulk_f'], st['r_bulk_ohm']
            c_damp[i], r_damp[i] = st['c_damp_f'], st['r_damp_ohm']
            c_emi[i], g_div[i] = 2.0 * st['c_emi_f'], st['g_div_s']
            if drives.board(j) is not None:
                m_seg, m_pt = _motor_loc(frames, j)
                ph_m = _routed_path(frames, parents, hoses, releases, b_seg, b_pt, m_seg, pt_b=m_pt)[0]
            else:
                ph_m = COAX_PHASE_M
            phase_len[i] = ph_m
            phase_r[i] = 1.5 * (RHO_CU / PHASE_MM2) * ph_m
        limb_lengths[limb.name] = total_m
        limb_stubs[limb.name] = total_stub
    return {'limbs': tuple(limb_names), 'chains': tuple(chains), 'limb_m': limb_lengths,
            'limb_stub_m': limb_stubs, 'pack_feed_m': pack_feed_m, 'total_m': sum(limb_lengths.values()),
            'total_stub_m': sum(limb_stubs.values()), 'pack_l_h': pack_lead_l_h(),
            'seg_m': tuple(seg_len), 'seg_r': tuple(seg_r), 'seg_l': tuple(seg_l), 'seg_c': tuple(seg_c),
            'stub_m': tuple(stub_len), 'stub_r': tuple(stub_r), 'stub_l': tuple(stub_l), 'stub_c': tuple(stub_c),
            'phase_m': tuple(phase_len), 'phase_r': tuple(phase_r), 'r_in': tuple(r_in), 'l_in': tuple(l_in),
            'c_bulk': tuple(c_bulk), 'r_bulk': tuple(r_bulk), 'c_damp': tuple(c_damp), 'r_damp': tuple(r_damp),
            'c_emi': tuple(c_emi), 'g_div': tuple(g_div), 'link_f': sum(c_bulk) + sum(c_damp)}


@functools.lru_cache(maxsize=1)
def rs485_buses():
    """Five routed RS-485 transmission-line specs from the torso compute hub in `TYPES['gynoid'].body` order."""
    frames = figure.frames(figure.stand(), (0.0, 0.0, 0.0), figure.rest()[1])
    robot = mechatronics.robot()
    parents, hoses, releases = _frame_parents(), mechatronics.hose_table(), robot.get('releases', {})
    raw_boards = robot.get('boards', {})
    hub_seg, hub_pt = _hold_hub(frames, 'torso')
    dc = dc_bus()
    out = []
    for name, limb in zip(dc['limbs'], TYPES['gynoid'].body):
        nodes = [j for j in limb.actuators if j in figure.JOINTS]
        ordered = _order_chain(frames, parents, hoses, releases, raw_boards, hub_seg, hub_pt, joints=nodes,
                               rs_axis=(name == 'axis'))
        prev_seg, prev_pt, trunk_m, loop_m = hub_seg, hub_pt, 0.0, 0.0
        for idx, j in enumerate(ordered):
            b_seg, b_pt = _board_loc(frames, j)
            trunk_m += _routed_path(frames, parents, hoses, releases, prev_seg, prev_pt, b_seg, pt_b=b_pt)[0]
            loop_m += _rs485_loop_m(j, idx == len(ordered) - 1)
            prev_seg, prev_pt = b_seg, b_pt
        spec = rs485_metrics(trunk_m + loop_m, len(nodes), stub_m=RS485_STUB_M)
        spec['name'] = name
        spec['trunk_m'] = trunk_m
        spec['loop_m'] = loop_m
        spec['m_xtalk_h'] = M_XTALK_H_M * min(dc['limb_m'][name], trunk_m)
        out.append(spec)
    return tuple(out)
