"""The robot's DC link: its packs and boards' capacitance under its drives' power, bled by its boards.

    link = dclink.laid()                       # at the robot's packs' rest volts as charged (REST_V)
    dclink.step(link, tau, qvel, vadr, dt)     # its drives' torques at their speeds a step on: link['v']
    dclink.stepped(world, dt)                  # the world's, its step `compiled`; the robot's boards' buses driven

Each step the robot's drives' electrical power - the work they do, braking negative, their copper, each
board's housekeeping and switching - is drawn from its packs through their impedance (`R_eff + L_pack / dt`),
their rest volts their cells' curve at the charge left in them (`battery`), which goes with their amps;
momentary braking spikes flow directly into the packs through that impedance without an artificial continuous-
charge clamp. No drive draws or gives more than its bridge passes at all its modulation (MODULATED) of its phase
current, nor draws more than of what its board's volts hold against its back-EMF: by its power over its volts alone, the
drives of a robot falling at a stop asked 6.8 kW of the packs, whose volts went 19, -367, then none a number, and
the robot's loop ended there. Solved implicit in the link's volts (its RC, 0.52 ms, is under a step). Past the text's bleed
onset (`shunt-regenerative-bus-overvoltage`) each board drives its d axis in proportion to its clamp, at
the current its drive's peak leaves its torque's - copper heat, no torque: the text's sinks,
unloaded, have the most. The bleed's share is solved with the link's volts at the step's end, its boards'
current loops far under a step: read at the step's start, feedback of 22 A/V on the link's 6.9 a step rang
60.0 -> 51.5 -> 57.8 V.
"""
import math
from typing import Any

from machine import blas
from machine.body import battery, cables, drives, linkage, mechatronics
from machine.texts import kernel
from machine.body.figure import JOINTS
from motor.constants import KELVIN_AT_ZERO_C

_PACK, _INVS = mechatronics.robot()['pack'], mechatronics.library()['inverters']
_SHUNT = kernel.node('shunt-regenerative-bus-overvoltage', 'dc-bus')
#: The robot's packs: their resistance, ohm, and BMS's most charge, A (`battery`).
PACK_OHM, CHARGE_A = battery.OHM, battery.CHARGE_A
DRIVEN = [j for j in JOINTS if not drives.passive(j)]
#: Per-limb DC-bus daisy-chain harness, board input impedance stages (`hot_swap.asc`), and pack lead inductance.
_DC = cables.dc_bus()
CHAINS: Any = _DC['chains']
LINK_F = _DC['link_f']
PACK_L_H = _DC['pack_l_h']
#: The packs' rest volts by the charge left, as the step sums them: the curve's foot, V, each of its pieces' start,
#: span and slope, V a share (`battery.pieces`), and the share of their charge an amp takes a second - a pack that
#: names no cell one flat piece at its least volts, no charge taken. REST_V their rest volts as charged.
FOOT_V, KNOT, SPAN, SLOPE = battery.pieces() if battery.CURVE else (drives.PACK_V, (0.0,), (1.0,), (0.0,))
PER_AS = 1.0 / (3600.0 * battery.AH) if battery.CURVE else 0.0
REST_V = battery.rest_volts(battery.CHARGED) if battery.CURVE else drives.PACK_V
#: The bleed's clamp, V, the kernel's over its packs' rest volts and no higher than its boards' ceilings; its onset
#: as far from their rest volts to the clamp as the kernel's is from its nominal to its most.
_V_CEIL = min(float(_INVS[drives.STACKS[drives.kind(j)][2]]['volts']) for j in DRIVEN)
_NOMINAL_V, _MOST_V, _BLEED_V = (float(_SHUNT[k]) for k in ('nominal-voltage-v', 'max-voltage-v', 'bleed-threshold-v'))
CLAMP_V = min(_V_CEIL, round(_MOST_V * REST_V / _NOMINAL_V, 4))
ONSET_V = round(REST_V + (_BLEED_V - _NOMINAL_V) / (_MOST_V - _NOMINAL_V) * (CLAMP_V - REST_V), 4)


#: An inverter's DC current at all its modulation, of its phase current's peak: its phase volts link / sqrt(3), its power
#: 3/2 of their product.
MODULATED = 0.5 * math.sqrt(3.0)
#: The least ohms a joint's drive is divided by: one with no drive has none.
OHM_LEAST = 1e-6
#: What an inverter's entry states that the link's tables read.
BRIDGE = ('rds_ohm', 'shunt_ohm', 'housekeeping_w', 'switch_q_c', 'pwm_hz', 'deadtime_s')


def _tables():
    """The link's tables a joint, a passive one's neutral: each drive's torque an amp, its ohms with its bridge's and its
    lead's, its efficiency, what its board keeps house with, its switching's charge and its dead time's share, its amps."""
    import numpy as np
    driven = np.array([not drives.passive(j) for j in JOINTS])
    inv = {j: {k: float(v) for k, v in _INVS[drives.STACKS[drives.kind(j)][2]].items() if k in BRIDGE}
           for j, d in zip(JOINTS, driven) if d}

    def each(of, rest=0.0):
        return np.array([of(j) if d else rest for j, d in zip(JOINTS, driven)], float)
    phase_r = _DC['phase_r']
    kt = each(drives.kt, 1.0)
    bridge = dict(zip(JOINTS, each(lambda j: drives.motors(j) * 1.5 * (inv[j]['rds_ohm'] + inv[j]['shunt_ohm']))))
    ohm = each(lambda j: drives.motors(j) * drives.r_ohm(j) + phase_r[JOINTS.index(j)] + bridge[j])
    eta = each(lambda j: drives.of(j)[1].efficiency * (linkage.BEVEL_EFF if drives.kind(j) in linkage.BEVELS else 1.0), 1.0)
    house_j = each(lambda j: inv[j]['housekeeping_w'])
    sw_a = each(lambda j: inv[j]['switch_q_c'] * inv[j]['pwm_hz'])
    return {'kt': kt, 'ohm': ohm, 'eta': eta, 'inv_eta': 1.0 / eta,
            'amps': each(lambda j: drives.peak(j) / drives.kt(j)), 'loss': ohm / (kt * kt),
            'house_w': math.fsum(float(house_j[i]) + float(sw_a[i]) * REST_V for i, d in enumerate(driven) if d),
            'house_j': house_j, 'sw_a': sw_a,
            'sw_i': each(lambda j: drives.motors(j) * (6.0 / math.pi) * inv[j]['deadtime_s'] * inv[j]['pwm_hz'])}


def laid(sprung=None, w_rot=None):
    """The link at rest at the robot's packs' volts as charged: battery 2-RC/thermal state, daisy-chain bus,
    per-board `hot_swap.asc` input impedance states, drive efficiency/bridge loss tables, and aux loads."""
    import numpy as np
    n, table = len(JOINTS), _tables()
    sprung_a = np.zeros(n, float) if sprung is None else np.asarray(sprung, float).copy()
    w_rot_a = np.zeros(n, float) if w_rot is None else w_rot
    r_init = battery.resistance(battery.CHARGED, battery.AMBIENT_C)
    return {'v': np.array(REST_V, float), 'peak': np.array(REST_V, float), 'bled': np.zeros(()),
            'left': np.array(battery.CHARGED, float), 'v_rc1': np.zeros(()), 'v_rc2': np.zeros(()),
            'v_hyst': np.zeros(()), 'temp_c': np.array(battery.AMBIENT_C, float), 'r_eff': np.array(r_init, float),
            'i_pack': np.zeros(()),
            'knot': np.array(KNOT), 'span': np.array(SPAN), 'slope': np.array(SLOPE),
            'id': np.zeros(n), **{k: table[k] for k in ('kt', 'ohm', 'eta', 'inv_eta', 'amps', 'loss', 'house_w',
                                                        'house_j', 'sw_a', 'sw_i')},
            'aux_w': np.zeros(n), 'w_rot': w_rot_a, 'sprung': sprung_a,
            **{k: np.array(_DC[k], float) for k in ('seg_r', 'seg_l', 'stub_r', 'stub_l', 'r_in', 'l_in', 'c_bulk',
                                                    'r_bulk', 'c_damp', 'r_damp', 'c_emi', 'g_div')},
            'i_seg': np.zeros(n), 'i_in': np.zeros(n), 'v_tap': np.full(n, REST_V, float),
            'v_board': np.full(n, REST_V, float), 'v_bulk': np.full(n, REST_V, float),
            'v_damp': np.full(n, REST_V, float), 'v_min': np.array(REST_V, float), 'v_max': np.array(REST_V, float),
            'cable_w': np.zeros(()), 'cable_j': np.zeros(()), 'board_w': np.zeros(()), 'board_j': np.zeros(()),
            'cm_v': np.zeros(len(CHAINS)), 'i_limb': np.zeros(len(CHAINS))}


def compiled():
    """`step` compiled on the robot's arrays (`tools.cores.bodied`), its `vadr` and `dt` constants: a world's
    own."""
    from tools.cores import bodied
    return bodied.on_args(step, 'dclink', (0, 1, 2))


def _tree_backward(link, i_mot, i_sink, zero, dt, inv_dt):
    """Exact implicit Norton reduction from distal boards to central hub across all daisy-chain limbs,
    carrying the exact linear hub sensitivity `dj_bus` to per-board d-axis overvoltage bleed."""
    n = len(JOINTS)
    seg_r, seg_l, i_seg_prev = link['seg_r'], link['seg_l'], link['i_seg']
    stub_r, stub_l = link['stub_r'], link['stub_l']
    r_in, l_in, i_in_prev = link['r_in'], link['l_in'], link['i_in']
    c_bulk, r_bulk, c_damp, r_damp = link['c_bulk'], link['r_bulk'], link['c_damp'], link['r_damp']
    c_emi, g_div = link['c_emi'], link['g_div']
    v_tap_prev, v_bulk_prev, v_damp_prev = link['v_tap'], link['v_bulk'], link['v_damp']
    gb_a, gd_a, gi_a, ji_a, al_a = [zero] * n, [zero] * n, [zero] * n, [zero] * n, [zero] * n
    gu_a, ju_a, dju_a = [zero] * n, [zero] * n, [zero] * n
    g_bus, j_bus, dj_bus = zero, zero, zero
    for chain in CHAINS:
        if chain:
            g_down, j_down, dj_down = zero, zero, zero
            for j in reversed(chain):
                gb = c_bulk[j] / (dt + r_bulk[j] * c_bulk[j])
                gd = c_damp[j] / (dt + r_damp[j] * c_damp[j])
                g_int = gb + gd
                j_int = (i_mot[j] - gb * v_bulk_prev[j]) - gd * v_damp_prev[j]
                r_br = r_in[j] + stub_r[j]
                l_br = l_in[j] + stub_l[j]
                li_dt = l_br * inv_dt
                alpha = 1.0 / (1.0 + (r_br + li_dt) * g_int)
                ce_dt = c_emi[j] * inv_dt
                g_port = (g_div[j] + ce_dt) + alpha * g_int
                j_port = alpha * (j_int + (g_int * li_dt) * i_in_prev[j]) - ce_dt * v_tap_prev[j]
                dj_port = alpha * i_sink[j]
                gb_a[j], gd_a[j], gi_a[j], ji_a[j], al_a[j] = gb, gd, g_int, j_int, alpha
                g_sub, j_sub, dj_sub = g_port + g_down, j_port + j_down, dj_port + dj_down
                ls_dt = seg_l[j] * inv_dt
                beta = 1.0 / (1.0 + (seg_r[j] + ls_dt) * g_sub)
                g_up = beta * g_sub
                j_up = beta * (j_sub + (g_sub * ls_dt) * i_seg_prev[j])
                dj_up = beta * dj_sub
                gu_a[j], ju_a[j], dju_a[j] = g_up, j_up, dj_up
                g_down, j_down, dj_down = g_up, j_up, dj_up
            g_bus = g_bus + g_down
            j_bus = j_bus + j_down
            dj_bus = dj_bus + dj_down
    return g_bus, j_bus, dj_bus, (gb_a, gd_a, gi_a, ji_a, al_a, gu_a, ju_a, dju_a)


def _tree_forward(link, v_new, coeffs, i_sink, s2, zero, dt, *, inv_dt):
    """Forward voltage/current back-substitution from central hub to every board's internal RC bank,
    distributing active d-axis bleed (`s2 * i_sink`) locally onto each board."""
    import numpy as np
    n = len(JOINTS)
    gb_a, gd_a, gi_a, ji_a, al_a, gu_a, ju_a, dju_a = coeffs
    seg_r, seg_l, i_seg_prev = link['seg_r'], link['seg_l'], link['i_seg']
    stub_r, stub_l = link['stub_r'], link['stub_l']
    r_in, l_in, i_in_prev = link['r_in'], link['l_in'], link['i_in']
    c_bulk, r_bulk, c_damp, r_damp, g_div = link['c_bulk'], link['r_bulk'], link['c_damp'], link['r_damp'], link['g_div']
    v_bulk_prev, v_damp_prev = link['v_bulk'], link['v_damp']
    i_seg_vals, i_in_vals = [zero] * n, [zero] * n
    v_tap_vals, v_board_vals = [v_new] * n, [v_new] * n
    v_bulk_vals, v_damp_vals = [v_new] * n, [v_new] * n
    board_w = zero
    for b, chain in enumerate(CHAINS):
        if chain:
            v_prev = v_new
            for j in chain:
                i_s = gu_a[j] * v_prev + (ju_a[j] + s2 * dju_a[j])
                ls_dt = seg_l[j] * inv_dt
                vt = v_prev - ((seg_r[j] + ls_dt) * i_s - ls_dt * i_seg_prev[j])
                r_br = r_in[j] + stub_r[j]
                l_br = l_in[j] + stub_l[j]
                li_dt = l_br * inv_dt
                i_b = al_a[j] * ((gi_a[j] * vt + (ji_a[j] + s2 * i_sink[j])) + (gi_a[j] * li_dt) * i_in_prev[j])
                vb = vt - ((r_br + li_dt) * i_b - li_dt * i_in_prev[j])
                i_bulk = gb_a[j] * (vb - v_bulk_prev[j])
                i_damp = gd_a[j] * (vb - v_damp_prev[j])
                v_bk = v_bulk_prev[j] + (dt / c_bulk[j]) * i_bulk
                v_dp = v_damp_prev[j] + (dt / c_damp[j]) * i_damp
                p_bd = (((r_in[j] * (i_b * i_b) + r_bulk[j] * (i_bulk * i_bulk))
                         + r_damp[j] * (i_damp * i_damp)) + g_div[j] * (vt * vt))
                board_w = board_w + p_bd
                i_seg_vals[j], i_in_vals[j] = i_s, i_b
                v_tap_vals[j], v_board_vals[j], v_bulk_vals[j], v_damp_vals[j] = vt, vb, v_bk, v_dp
                v_prev = vt
            link['i_limb'][b] = i_seg_vals[chain[0]]
            link['cm_v'][b] = 0.5 * (v_new - v_tap_vals[chain[-1]])
        else:
            link['i_limb'][b] = 0.0
            link['cm_v'][b] = 0.0
    i_seg = np.stack(i_seg_vals)
    i_in = np.stack(i_in_vals)
    v_board = np.stack(v_board_vals)
    cable_w = blas.mm(seg_r, i_seg * i_seg) + blas.mm(stub_r, i_in * i_in)
    link['i_seg'][:] = i_seg
    link['i_in'][:] = i_in
    link['v_tap'][:] = np.stack(v_tap_vals)
    link['v_board'][:] = v_board
    link['v_bulk'][:] = np.stack(v_bulk_vals)
    link['v_damp'][:] = np.stack(v_damp_vals)
    link['v_min'][()] = np.min(v_board)
    link['v_max'][()] = np.max(v_board)
    link['cable_w'][()] = cable_w
    link['cable_j'][()] = link['cable_j'][()] + cable_w * dt
    link['board_w'][()] = board_w
    link['board_j'][()] = link['board_j'][()] + board_w * dt


def step(link, tau, qvel, vadr, dt):
    """`link` `dt` s on under drives' torques `tau` and speeds `qvel[vadr]`: exact implicit Norton tree sweep
    over 5 daisy-chain DC limbs and every board's `hot_swap.asc` input impedance, coupled to the 2-RC
    electro-thermal battery with pack lead inductance."""
    import numpy as np
    from machine import libm
    speed = np.where(link['sprung'] > 0.0, link['w_rot'], qvel[vadr])
    v, left = link['v'][()], link['left'][()]
    v_rc1, v_rc2, v_hyst, temp_c = link['v_rc1'][()], link['v_rc2'][()], link['v_hyst'][()], link['temp_c'][()]
    i_pack_prev = link['i_pack'][()]
    v_board_prev = link['v_board']
    p_mech = tau * speed
    q_base = tau / link['kt']
    q_cur = np.where(p_mech >= 0.0, q_base, q_base * (link['eta'] * link['eta']))
    p_air = np.where(p_mech >= 0.0, p_mech * link['inv_eta'], p_mech * link['eta'])
    p_cond = link['ohm'] * (q_cur * q_cur)
    p_sw = (link['sw_a'] + link['sw_i'] * np.abs(q_cur)) * v_board_prev
    p_node = ((p_air + p_cond) + (link['house_j'] + p_sw)) + link['aux_w']
    q_held = np.maximum((MODULATED * v_board_prev - link['kt'] * np.abs(speed)) / np.maximum(link['ohm'], OHM_LEAST), 0.0)
    drawn_most = MODULATED * np.minimum(np.abs(q_cur), q_held)
    rest_i = ((link['house_j'] + p_sw) + link['aux_w']) / v_board_prev
    i_mot = np.maximum(np.minimum(p_node / v_board_prev, drawn_most + rest_i), -(MODULATED * np.abs(q_cur)))
    spare = np.sqrt(np.maximum(link['amps'] * link['amps'] - q_cur * q_cur, 0.0))
    i_sink = (link['ohm'] * (spare * spare)) / v_board_prev
    zero, inv_dt = np.abs(v) * 0.0, 1.0 / dt
    g_bus, j_bus, dj_bus, coeffs = _tree_backward(link, i_mot, i_sink, zero, dt, inv_dt)
    t_k = np.maximum(temp_c + KELVIN_AT_ZERO_C, battery.TEMP_MIN_K)
    ft = libm.exp(battery.R_TEMP_K * (1.0 / t_k - 1.0 / battery.TEMP_REF_K))
    u_low = np.maximum(0.0, (battery.SOC_LOW_KNEE - left) / battery.SOC_LOW_KNEE)
    r_eff = (PACK_OHM * ft) * (1.0 + battery.R_SOC_LOW * (u_low * u_low))
    r1_eff, r2_eff = battery.R1_OHM * ft, battery.R2_OHM * ft
    rest = FOOT_V + blas.mm(link['slope'], np.minimum(np.maximum(left - link['knot'], 0.0), link['span']))
    emf = ((rest - v_rc1) - v_rc2) - v_hyst
    lp_dt = PACK_L_H * inv_dt
    inv_z = 1.0 / (r_eff + lp_dt)
    emf_eff = emf + lp_dt * i_pack_prev
    v_new = _settled(g_bus + inv_z, emf_eff * inv_z - j_bus, dj_bus)
    drawn = (emf_eff - v_new) * inv_z
    eff_i = np.where(drawn < 0.0, battery.COULOMB_EFF * drawn, drawn)
    left_new = np.maximum(np.minimum(left - eff_i * (PER_AS * dt), 1.0), 0.0)
    a1, a2 = libm.exp(-dt / battery.TAU1_S), libm.exp(-dt / battery.TAU2_S)
    v_rc1_new = a1 * v_rc1 + (r1_eff * (1.0 - a1)) * drawn
    v_rc2_new = a2 * v_rc2 + (r2_eff * (1.0 - a2)) * drawn
    ah_f = libm.exp(-(np.abs(drawn) * dt) * battery.HYST_INV_AS)
    v_hyst_new = ah_f * v_hyst + (1.0 - ah_f) * (np.sign(drawn) * battery.HYST_V)
    p_heat = (((drawn * drawn) * r_eff + (v_rc1 * v_rc1) / r1_eff) + (v_rc2 * v_rc2) / r2_eff) + np.abs(drawn * v_hyst)
    a_th = libm.exp(-dt / (battery.R_TH_K_W * battery.C_TH_J_K))
    t_eq = battery.AMBIENT_C + p_heat * battery.R_TH_K_W
    temp_new = t_eq + a_th * (temp_c - t_eq)
    t_k_next = np.maximum(temp_new + KELVIN_AT_ZERO_C, battery.TEMP_MIN_K)
    ft_next = libm.exp(battery.R_TEMP_K * (1.0 / t_k_next - 1.0 / battery.TEMP_REF_K))
    u_low_next = np.maximum(0.0, (battery.SOC_LOW_KNEE - left_new) / battery.SOC_LOW_KNEE)
    r_next = (PACK_OHM * ft_next) * (1.0 + battery.R_SOC_LOW * (u_low_next * u_low_next))
    link['v'][()], link['left'][()], link['i_pack'][()] = v_new, left_new, drawn
    link['v_rc1'][()], link['v_rc2'][()], link['v_hyst'][()] = v_rc1_new, v_rc2_new, v_hyst_new
    link['temp_c'][()], link['r_eff'][()] = temp_new, r_next
    share = np.clip((v_new - ONSET_V) / (CLAMP_V - ONSET_V), 0.0, 1.0)
    _tree_forward(link, v_new, coeffs, i_sink, share * share, zero, dt, inv_dt=inv_dt)
    np.multiply(spare, share, out=link['id'])
    bleed = blas.mm(link['ohm'], link['id'] * link['id'])
    np.maximum(link['peak'], v_new, out=link['peak'])
    link['bled'][()] = link['bled'][()] + bleed * dt


def _settled(a, r, sink):
    """The link's volts a step on along one of its packs' branches: `a v + sink c(v)^2 = r`, `a` its A/V a step,
    `r` its A held with no bleed, `sink` the bleed's A at its clamp, c its share of the clamp past its onset."""
    import numpy as np
    band = a * (CLAMP_V - ONSET_V)
    past = np.maximum(r - a * ONSET_V, 0.0)
    share = np.minimum(2.0 * past / (band + np.sqrt(band * band + 4.0 * sink * past)), 1.0)
    return (r - sink * share * share) / a


def stepped(world, dt):
    """`world`'s link `dt` s on under the robot's drives' torques and speeds (`world.linked`, `compiled`); the
    robot's boards' current loops on their buses driven from it (their back-EMF's headroom, `buses`)."""
    world.linked(world.link, world.motor, world.data.qvel, world.vadr, dt)
    if getattr(world, 'limb_buses', None) is not None:
        from machine.senses import edge
        edge.couple(world, world.link['cm_v'], world.link['i_limb'], dt)
    if world.buses is not None:
        world.block.volts[0] = world.link['v'] / math.sqrt(3.0)
