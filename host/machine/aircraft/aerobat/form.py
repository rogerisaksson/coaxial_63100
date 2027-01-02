"""The aerobat's Extra 300 geometry, re-exported from `machine.aircraft.aerobat_form`."""
from machine.aircraft import aerobat_form as _f

HALF, THRUST_Y = _f.HALF, _f.THRUST_Y
SECTIONS, COWL_X, COWL_AFT, CANOPY, HULL = _f.SECTIONS, _f.COWL_X, _f.COWL_AFT, _f.CANOPY, _f.HULL
WING_LE, WING_TE, WING_MID, WING_T = _f.WING_LE, _f.WING_TE, _f.WING_MID, _f.WING_T
TIP_Z, TIP_TE, AILERON, AIL_Z = _f.TIP_Z, _f.TIP_TE, _f.AILERON, _f.AIL_Z
STAB_LE, STAB_TE, STAB_Y, STAB_Z, STAB_T, ELEV_X, ELEV_Z = (
    _f.STAB_LE, _f.STAB_TE, _f.STAB_Y, _f.STAB_Z, _f.STAB_T, _f.ELEV_X, _f.ELEV_Z)
FIN_LE, FIN_Y, TOP_Y, RUDDER_X, RUDDER_Y, FOOT, RAKE, FIN_T = (
    _f.FIN_LE, _f.FIN_Y, _f.TOP_Y, _f.RUDDER_X, _f.RUDDER_Y, _f.FOOT, _f.RAKE, _f.FIN_T)
WHEEL_R, TAIL_WHEEL_R, SPAT, SPAT_AT, LEG = _f.WHEEL_R, _f.TAIL_WHEEL_R, _f.SPAT, _f.SPAT_AT, _f.LEG
body, wing_edges, stab_edges, fin_edges = _f.body, _f.wing_edges, _f.stab_edges, _f.fin_edges
side, wing_area, half_middles, tail_arm, extents = _f.side, _f.wing_area, _f.half_middles, _f.tail_arm, _f.extents
