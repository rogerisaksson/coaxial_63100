"""The robot's pack as its cells are: its rest volts by its charge, its bus under its drives' draw.

    cells = battery.pack()                      # a pack as charged (`CHARGED` of its charge), at rest
    volts = battery.drawn(cells, watts, dt)     # its bus `dt` s on with `watts` taken at it, braked into negative
    battery.OHM, battery.CHARGE_A, battery.WH   # its cells' resistance, the most it is charged with, what it holds

A cell's rest volts follow the charge left in it along its maker's curve (`library/cells.toml`, the `[pack]`'s
`cell`), and what goes through its resistance drops the bus or lifts it: taken, the bus sags; braked into, it
rises over its rest by the amps' ohms alone - a pack this size takes what the robot's drives give back as a large
capacitor would, and the robot stops and goes, no mass kept in motion. The robot's packs side by side are one of
their strings together. Full is where the pack's BMS stops its charge (`[pack] charge_v`), a setting, not the top of
the cells' curve: CHARGED is the share of their charge the cells hold there. A build whose pack names no cell has
no curve: `rest_volts` refuses it by name.
"""
import math

from machine.body import mechatronics
from machine.errors import MachineError
from motor.constants import KELVIN_AT_ZERO_C

_PACK = mechatronics.robot()['pack']
#: The robot's packs: SERIES cells a string, STRINGS strings side by side; their resistance, ohm, and their BMS's
#: most charge, A (`dclink`); their charge, A h; a cell's rest volts by the share of its charge left, empty first.
SERIES, STRINGS = int(_PACK['series']), int(_PACK['parallel']) * len(_PACK['mounts'])
CELLS = SERIES * STRINGS
OHM = _PACK['series'] * _PACK['cell_ohm'] / _PACK['parallel'] / len(_PACK['mounts'])
CHARGE_A = _PACK['cell_charge_a'] * _PACK['parallel'] * len(_PACK['mounts'])
DISCHARGE_A = float(_PACK.get('cell_discharge_a', 45.0)) * STRINGS
AH = float(_PACK.get('cell_ah', 0.0)) * STRINGS
CURVE = tuple((float(left), float(volts)) for left, volts in _PACK.get('cell_v', ()))
#: What the packs hold to their curve's top, W h: their charge under their cells' rest curve.
WH = SERIES * AH * sum(0.5 * (low + high) * (b - a) for (a, low), (b, high) in zip(CURVE, CURVE[1:]))
#: Pack-scaled 2-RC Thevenin polarization, OCV hysteresis, lumped thermal model, Arrhenius/low-SoC impedance,
#: and charging coulombic efficiency (defaults scaled from OHM when a build names no cell).
AMBIENT_C = 25.0
TEMP_REF_K = AMBIENT_C + KELVIN_AT_ZERO_C
TEMP_MIN_K = -50.0 + KELVIN_AT_ZERO_C
R1_OHM = float(_PACK.get('cell_r1_ohm', 0.20 * _PACK['cell_ohm'])) * SERIES / STRINGS
TAU1_S = float(_PACK.get('cell_tau1_s', 12.0))
R2_OHM = float(_PACK.get('cell_r2_ohm', 0.43 * _PACK['cell_ohm'])) * SERIES / STRINGS
TAU2_S = float(_PACK.get('cell_tau2_s', 120.0))
HYST_V = float(_PACK.get('cell_hyst_v', 0.015)) * SERIES
HYST_AS = float(_PACK.get('cell_hyst_ah', 0.35)) * 3600.0 * STRINGS
HYST_INV_AS = 1.0 / HYST_AS if HYST_AS > 0.0 else 0.0
C_TH_J_K = float(_PACK.get('cell_c_th_j_k', 68.0)) * CELLS
R_TH_K_W = float(_PACK.get('cell_r_th_k_w', 15.0)) / CELLS
R_TEMP_K = float(_PACK.get('cell_r_temp_k', 2400.0))
R_SOC_LOW = float(_PACK.get('cell_r_soc_low', 0.85))
SOC_LOW_KNEE = float(_PACK.get('cell_soc_low_knee', 0.20))
COULOMB_EFF = float(_PACK.get('cell_coulomb_eff', 0.995))


def rest_volts(left):
    """The packs' volts at rest with `left` of their charge in them: their cells' curve, held at its ends."""
    if not CURVE:
        raise MachineError('%s: its pack names no cell, so no rest curve (library/cells.toml)' % mechatronics.ROBOT)
    left = max(CURVE[0][0], min(CURVE[-1][0], left))
    for (a, low), (b, high) in zip(CURVE, CURVE[1:]):
        if left <= b:
            return SERIES * (low + (high - low) * (left - a) / (b - a))
    return SERIES * CURVE[-1][1]


def share_at(volts):
    """The share of their charge the packs hold resting at `volts`: their cells' curve read the other way, held at
    its ends."""
    cell = volts / SERIES
    for (a, low), (b, high) in zip(CURVE, CURVE[1:]):
        if cell <= high:
            return a + (b - a) * max(0.0, cell - low) / (high - low)
    return CURVE[-1][0]


#: The share of their charge the packs hold as charged: where they rest at their BMS's `charge_v`, what it calls
#: full - the whole of the curve where the pack states none.
CHARGED = share_at(float(_PACK['charge_v'])) if CURVE and 'charge_v' in _PACK else 1.0


def pieces():
    """(the curve's foot V, each piece's start, its span, its slope V a share): the packs' rest volts as the DC
    link's step sums them - the foot and each piece's slope times how far the charge left is into it."""
    rows = list(zip(CURVE, CURVE[1:]))
    return (SERIES * CURVE[0][1], tuple(a for (a, _l), _n in rows), tuple(b - a for (a, _l), (b, _h) in rows),
            tuple(SERIES * (high - low) / (b - a) for (a, low), (b, high) in rows))


def energy(low, high):
    """What the packs give from `high` of their charge down to `low`, W h, at rest: the charge between under
    their curve."""
    marks = sorted({low, high} | {a for a, _v in CURVE if low < a < high})
    return AH * sum(0.5 * (rest_volts(a) + rest_volts(b)) * (b - a) for a, b in zip(marks, marks[1:]))


def temp_factor(temp_c):
    """Arrhenius internal-resistance multiplier at pack temperature `temp_c` C (unity at 25 C)."""
    from machine import libm
    t_k = max(float(temp_c) + KELVIN_AT_ZERO_C, TEMP_MIN_K)
    return float(libm.exp(R_TEMP_K * (1.0 / t_k - 1.0 / TEMP_REF_K)))


def soc_factor(left):
    """Low-SoC ohmic resistance multiplier below `SOC_LOW_KNEE` charge (unity at and above the knee)."""
    u = max(0.0, (SOC_LOW_KNEE - float(left)) / SOC_LOW_KNEE)
    return 1.0 + R_SOC_LOW * u * u


def resistance(left, temp_c=AMBIENT_C):
    """Effective pack ohmic internal resistance (ohm) at charge share `left` and temperature `temp_c` C."""
    return OHM * temp_factor(temp_c) * soc_factor(left)


def pack(left=None, temp_c=AMBIENT_C):
    """Packs with `left` of their charge in them - as charged where none is told -, at rest: {left, volts, amps
    given - taken back negative -, watts, v_rc1, v_rc2, v_hyst, temp_c, r_eff}."""
    left = CHARGED if left is None else left
    temp = float(temp_c)
    return {'left': left, 'volts': rest_volts(left), 'amps': 0.0, 'watts': 0.0,
            'v_rc1': 0.0, 'v_rc2': 0.0, 'v_hyst': 0.0, 'temp_c': temp, 'r_eff': resistance(left, temp)}


def loaded(volts, watts, ohm=None):
    """The bus with `watts` taken at it, V - braked into where negative -: `volts` less the amps' `ohm`."""
    r = OHM if ohm is None else float(ohm)
    return 0.5 * (volts + math.sqrt(max(0.0, volts * volts - 4.0 * r * watts)))


def drawn(cells, watts, dt):
    """The packs `cells` `dt` s on with `watts` taken at their bus: 2-RC polarization, OCV hysteresis,
    Arrhenius and low-SoC resistance, self-heating/dissipation, and charging coulombic efficiency."""
    from machine import libm
    left = float(cells['left'])
    v_rc1 = float(cells.get('v_rc1', 0.0))
    v_rc2 = float(cells.get('v_rc2', 0.0))
    v_hyst = float(cells.get('v_hyst', 0.0))
    temp_c = float(cells.get('temp_c', AMBIENT_C))
    ft = temp_factor(temp_c)
    r_eff = OHM * ft * soc_factor(left)
    r1_eff, r2_eff = R1_OHM * ft, R2_OHM * ft
    emf = ((rest_volts(left) - v_rc1) - v_rc2) - v_hyst
    bus = loaded(emf, watts, r_eff)
    amps = (emf - bus) / r_eff
    eff_i = COULOMB_EFF * amps if amps < 0.0 else amps
    left_new = max(0.0, min(1.0, left - eff_i * dt / (3600.0 * AH)))
    a1, a2 = float(libm.exp(-dt / TAU1_S)), float(libm.exp(-dt / TAU2_S))
    v_rc1_new = a1 * v_rc1 + (r1_eff * (1.0 - a1)) * amps
    v_rc2_new = a2 * v_rc2 + (r2_eff * (1.0 - a2)) * amps
    ah_f = float(libm.exp(-(abs(amps) * dt) * HYST_INV_AS))
    h_tgt = (1.0 if amps > 0.0 else (-1.0 if amps < 0.0 else 0.0)) * HYST_V
    v_hyst_new = ah_f * v_hyst + (1.0 - ah_f) * h_tgt
    p_heat = (((amps * amps) * r_eff + (v_rc1 * v_rc1) / r1_eff) + (v_rc2 * v_rc2) / r2_eff) + abs(amps * v_hyst)
    a_th = float(libm.exp(-dt / (R_TH_K_W * C_TH_J_K)))
    t_eq = AMBIENT_C + p_heat * R_TH_K_W
    temp_new = t_eq + a_th * (temp_c - t_eq)
    r_next = resistance(left_new, temp_new)
    cells.update(left=left_new, volts=bus, amps=amps, watts=watts, v_rc1=v_rc1_new, v_rc2=v_rc2_new,
                 v_hyst=v_hyst_new, temp_c=temp_new, r_eff=r_next)
    return bus
