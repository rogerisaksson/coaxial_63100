"""The robot's DC link: its packs and boards' capacitance under its drives' power, bled by its boards.

    link = dclink.laid()                       # at the robot's packs' rest volts as charged (REST_V)
    dclink.step(link, tau, qvel, vadr, dt)     # its drives' torques at their speeds a step on: link['v']
    dclink.stepped(world, dt)                  # the world's, its step `compiled`; the robot's boards' buses driven

Each step the robot's drives' electrical power - the work they do, braking negative, their copper, each
board's housekeeping and switching - is drawn from its packs through their resistance, their rest volts their
cells' curve at the charge left in them (`battery`), which goes with their amps; what comes
back they take no faster than their BMS's charge, the rest charges its boards' DC link. Solved
implicit in the link's volts (its RC, 0.52 ms, is under a step): the packs' linear share or their
charge's limit, whichever leaves the link higher. Past the text's bleed onset
(`shunt-regenerative-bus-overvoltage`) each board drives its d axis in proportion to its clamp, at
the current its drive's peak leaves its torque's - copper heat, no torque: the text's sinks,
unloaded, have the most. The sinks alone (880 W) let a hop down's landing to 60.78 V. The bleed's
share is solved with the link's volts at the step's end, its boards' current loops far under a step:
read at the step's start it fed back 22 A/V on the link's 6.9 a step and rang 60.0 -> 51.5 -> 57.8 V.
"""
import math

from machine.body import battery, cables, drives, mechatronics
from machine.texts import kernel
from machine.body.figure import JOINTS
from motor.constants import KELVIN_AT_ZERO_C

_PACK, _INVS = mechatronics.robot()['pack'], mechatronics.library()['inverters']
_SHUNT = kernel.node('shunt-regenerative-bus-overvoltage', 'dc-bus')
#: The robot's packs: their resistance, ohm, their BMS's most charge, A (`battery`); its boards' DC link, F.
PACK_OHM, CHARGE_A = battery.OHM, battery.CHARGE_A
DRIVEN = [j for j in JOINTS if not drives.passive(j)]
LINK_F = _PACK['board_link_f'] * len(DRIVEN)
#: Per-limb DC-bus daisy-chain harness topology and remote phase leads (`machine.body.cables`).
_DC = cables.dc_bus()
CHAINS = _DC['chains']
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


def laid():
    """The link at rest at the robot's packs' volts as charged: {v, peak, bled (J), id (A, JOINTS order), left,
    v_rc1, v_rc2, v_hyst, temp_c, r_eff, v_board, v_min, cable_w, cable_j, cm_v, i_limb, i_seg}, written in place."""
    import numpy as np
    n = len(JOINTS)
    driven = np.array([not drives.passive(j) for j in JOINTS])
    kt = np.array([drives.kt(j) if d else 1.0 for j, d in zip(JOINTS, driven)])
    phase_r = _DC['phase_r']
    ohm = np.array([drives.motors(j) * drives.r_ohm(j) + phase_r[i] if d else 0.0
                    for i, (j, d) in enumerate(zip(JOINTS, driven))])
    house_j = np.array([float(_INVS[drives.STACKS[drives.kind(j)][2]]['housekeeping_w'])
                        + mechatronics.dry_loss(_INVS[drives.STACKS[drives.kind(j)][2]], REST_V) if d else 0.0
                        for j, d in zip(JOINTS, driven)])
    house_w = math.fsum(float(house_j[i]) for i, d in enumerate(driven) if d)
    r_init = battery.resistance(battery.CHARGED, battery.AMBIENT_C)
    return {'v': np.array(REST_V, float), 'peak': np.array(REST_V, float), 'bled': np.zeros(()),
            'left': np.array(battery.CHARGED, float), 'v_rc1': np.zeros(()), 'v_rc2': np.zeros(()),
            'v_hyst': np.zeros(()), 'temp_c': np.array(battery.AMBIENT_C, float), 'r_eff': np.array(r_init, float),
            'knot': np.array(KNOT), 'span': np.array(SPAN), 'slope': np.array(SLOPE),
            'id': np.zeros(n), 'kt': kt, 'ohm': ohm,
            'amps': np.array([drives.peak(j) / drives.kt(j) if d else 0.0 for j, d in zip(JOINTS, driven)]),
            'loss': ohm / (kt * kt), 'house_w': house_w, 'house_j': house_j,
            'seg_r': np.array(_DC['seg_r'], float), 'seg_l': np.array(_DC['seg_l'], float),
            'i_seg': np.zeros(n), 'v_board': np.full(n, REST_V, float), 'v_min': np.array(REST_V, float),
            'cable_w': np.zeros(()), 'cable_j': np.zeros(()), 'cm_v': np.zeros(len(CHAINS)),
            'i_limb': np.zeros(len(CHAINS))}


def compiled():
    """`step` compiled on the robot's arrays (`tools.cores.bodied`), its `vadr` and `dt` constants: a world's
    own."""
    from tools.cores import bodied
    return bodied.on_args(step, 'dclink', (0, 1, 2))


def step(link, tau, qvel, vadr, dt):
    """`link` `dt` s on under the robot's drives' torques `tau` at their speeds `qvel[vadr]`: 2-RC polarization,
    OCV hysteresis, thermal self-heating, Arrhenius/low-SoC resistance, and DC-bus daisy-chain cable impedance."""
    import numpy as np
    from machine import libm
    speed, v, left = qvel[vadr], link['v'][()], link['left'][()]
    v_rc1, v_rc2, v_hyst, temp_c = link['v_rc1'][()], link['v_rc2'][()], link['v_hyst'][()], link['temp_c'][()]
    tau_sq = tau * tau
    p_node = (tau * speed + link['loss'] * tau_sq) + link['house_j']
    i_node = p_node / v
    zero = np.abs(v) * 0.0
    i_seg_vals = [zero] * len(JOINTS)
    v_drop_vals = [zero] * len(JOINTS)
    inv_dt = 1.0 / dt
    seg_r, seg_l, i_prev = link['seg_r'], link['seg_l'], link['i_seg']
    for b, chain in enumerate(CHAINS):
        if chain:
            last = chain[-1]
            acc = i_node[last]
            i_seg_vals[last] = acc
            for j in reversed(chain[:-1]):
                acc = acc + i_node[j]
                i_seg_vals[j] = acc
            link['i_limb'][b] = acc
            j0 = chain[0]
            drop = seg_r[j0] * i_seg_vals[j0] + seg_l[j0] * ((i_seg_vals[j0] - i_prev[j0]) * inv_dt)
            v_drop_vals[j0] = drop
            for j in chain[1:]:
                dv = seg_r[j] * i_seg_vals[j] + seg_l[j] * ((i_seg_vals[j] - i_prev[j]) * inv_dt)
                drop = drop + dv
                v_drop_vals[j] = drop
            link['cm_v'][b] = 0.5 * drop
        else:
            link['i_limb'][b] = 0.0
            link['cm_v'][b] = 0.0
    i_seg = np.stack(i_seg_vals)
    v_drop = np.stack(v_drop_vals)
    cable_w = seg_r @ (i_seg * i_seg)
    t_k = np.maximum(temp_c + KELVIN_AT_ZERO_C, battery.TEMP_MIN_K)
    ft = libm.exp(battery.R_TEMP_K * (1.0 / t_k - 1.0 / battery.TEMP_REF_K))
    u_low = np.maximum(0.0, (0.20 - left) / 0.20)
    f_soc = 1.0 + battery.R_SOC_LOW * (u_low * u_low)
    r_eff = (PACK_OHM * ft) * f_soc
    r1_eff = battery.R1_OHM * ft
    r2_eff = battery.R2_OHM * ft
    rest = FOOT_V + link['slope'] @ np.minimum(np.maximum(left - link['knot'], 0.0), link['span'])
    emf = ((rest - v_rc1) - v_rc2) - v_hyst
    q_cur = tau / link['kt']
    spare = np.sqrt(np.maximum(link['amps'] * link['amps'] - q_cur * q_cur, 0.0))
    sink = (link['ohm'] @ (spare * spare)) / v
    load = ((tau @ speed + link['loss'] @ tau_sq + link['house_w']) + cable_w) / v
    held = LINK_F / dt
    inv_r = 1.0 / r_eff
    linear = _settled(held + inv_r, (held * v + emf * inv_r) - load, sink)
    limited = _settled(held, (held * v - CHARGE_A) - load, sink)
    v_new = np.maximum(linear, limited)
    drawn = np.maximum((emf - v_new) * inv_r, -CHARGE_A)
    eff_i = np.where(drawn < 0.0, battery.COULOMB_EFF * drawn, drawn)
    left_new = np.maximum(np.minimum(left - eff_i * (PER_AS * dt), 1.0), 0.0)
    a1 = libm.exp(-dt / battery.TAU1_S)
    a2 = libm.exp(-dt / battery.TAU2_S)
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
    u_low_next = np.maximum(0.0, (0.20 - left_new) / 0.20)
    r_next = (PACK_OHM * ft_next) * (1.0 + battery.R_SOC_LOW * (u_low_next * u_low_next))
    link['v'][()] = v_new
    link['left'][()] = left_new
    link['v_rc1'][()] = v_rc1_new
    link['v_rc2'][()] = v_rc2_new
    link['v_hyst'][()] = v_hyst_new
    link['temp_c'][()] = temp_new
    link['r_eff'][()] = r_next
    link['i_seg'][:] = i_seg
    np.subtract(v_new, v_drop, out=link['v_board'])
    link['v_min'][()] = np.min(link['v_board'])
    link['cable_w'][()] = cable_w
    link['cable_j'][()] = link['cable_j'][()] + cable_w * dt
    np.multiply(spare, np.clip((v_new - ONSET_V) / (CLAMP_V - ONSET_V), 0.0, 1.0), out=link['id'])
    bleed = link['ohm'] @ (link['id'] * link['id'])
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
