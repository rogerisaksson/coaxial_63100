"""A drive's thermal figures: its stator's mass, its board's mount, its clothing, its heat's row.

    thermals.heat('left_knee')     # (kt, winding ohm, amps' scale, winding J/K and K/W, laminate K/W)
    thermals.stator('left_knee')   # (stator J/K, mount K/W, clothing's insulation)

What `machine.body.heat` keeps a joint's drive by, read once off the parts library and the robot's build
(`machine.body.drives`): clothing's insulation over bare air by kind (ISO 9920), each motor's housing's thermal
mass, J/K, and a board's K/W to its stator on its axis and off it.
"""
import math

from machine.body import drives, mechatronics

_LIB, _BUILD = mechatronics.library(), mechatronics.robot()
_CP_HOUS = float(mechatronics.materials()['aluminium_housing_j_k_kg'])
#: The shell's thermal interface under a board: its thickness, its and the laminate's conductivity, the wall's.
_TIM_M, _K_TIM, _K_CF_THRU, _WALL_M = (float(_BUILD['shell'][k]) for k in ('tim_m', 'tim_w_m_k', 'cf_thru_w_m_k', 'wall_m'))


def _mount_k_w(disc_m):
    area = math.pi * (0.5 * disc_m) ** 2 / 3.0
    on = float(_BUILD['mount_k_w']) if 'mount_k_w' in _BUILD else round(_TIM_M / (_K_TIM * area), 2)
    off = (float(_BUILD['off_mount_k_w']) if 'off_mount_k_w' in _BUILD
           else round(on + _WALL_M / (_K_CF_THRU * area), 2))
    return on, off


CLOTH_AIR = dict(_BUILD['cloth'])
STATOR_J_K = {k: float(m.get('stator_j_k', round(_CP_HOUS * m['kg']))) for k, m in _LIB['motors'].items()}
_PRIMARY_INV = mechatronics.primary_inverter(_BUILD, _LIB)
_REF_AMPS = drives.INVERTERS[_PRIMARY_INV][1]
MOUNT_BY_INV = {k: _mount_k_w(v[0]) for k, v in drives.INVERTERS.items()}


def cloth_air(joint=None):
    """Clothing thermal insulation multiplier (`>= 1.0`) for `joint` (or mean dressed factor)."""
    return sum(CLOTH_AIR.values()) / len(CLOTH_AIR) if joint is None else CLOTH_AIR[drives.kind(joint)]


def stator(joint):
    """(stator_j_k J/K, mount_k_w K/W, cloth_air) of `joint`'s coaxial stator-housing assembly."""
    k = drives.kind(joint)
    on_k_w, off_k_w = MOUNT_BY_INV[drives.STACKS[k][2]]
    return STATOR_J_K[drives.STACKS[k][0]], (off_k_w if k in drives.BOARDS else on_k_w), cloth_air(joint)


def heat(joint):
    """(kt N m/A, winding ohm, the board's amps against the 100 A board's, the winding's J/K and
    K/W, the laminate's K/W to the air): what `machine.body.heat` keeps a joint's drive by."""
    s = drives.of(joint)[1]
    return (drives.kt(joint), drives.r_ohm(joint), _REF_AMPS / s.rated, s.winding[0], s.winding[1] * drives.COOLING,
            s.housing_k_w * drives.COOLING)
