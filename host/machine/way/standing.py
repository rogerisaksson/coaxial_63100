"""Where the robot's soles stand about its errand's dock, as the errand's rows test turning and docked.

    standing.about(g, e, ctx, phase, mid)       # a pass's words of errand `e`, told into its context (`errand.on_rows`)

`mid` is the middle of the robot's soles, (x, z) (`errand.soles_mid`); split from `errand.step_errand`.
"""
import math

from machine import libm
from machine.law import poise, se2
from machine.way import dock


def about(g, e, ctx, phase, mid):
    """The robot's soles' middle about the dock of `e`, told a turn, a settling and a dock done (`phase`): aside of its
    line, beside its thing, off it, even, and settling whether it may turn and which way it faces."""
    mid_dx, mid_dz = mid[0] - e['x_dock'], mid[1] - e['z_dock']
    mid_par, mid_perp = mid_dx * e['nx'] + mid_dz * e['nz'], mid_dx * e['tx'] + mid_dz * e['tz']
    off, lat_tol, standoff = abs(mid_perp), e['lat_tol'], e['standoff']
    # the robot's soles further aside of the dock's line than its tolerance and the way left onto its standoff:
    # placed onto the line where the robot stands before backing on (`words._placing`). Told the standoff 0.35 m
    # aside of the lodge chair's line, 0.22 m off it, the robot's steps went back before aside (`stride.meets`), a
    # sole swept the chair's front and the stop's step 11 cm past the rest struck a leg of it in 4 starts of 9;
    # sidestepped 0.52 m at the bed's end, 0.61 m off it, the robot fell in 2 of 3
    ctx['aside'] = off > max(lat_tol, mid_par - poise.HALF_M - standoff)
    # its placing's rest along the face (`errand._rest`): its soles', a sole's half in the band at most
    band = max(0.0, max(0.5 * lat_tol, lat_tol - poise.MARGIN_M) - poise.SOLE_HALF)
    e['within'] = max(-band, min(band, mid_perp))
    # beside its thing: its soles' middle behind the edge it docks at and aside of the dock's line - stood there
    # facing away with no turn clear, the stunt was taken where the robot stood, 0.35-0.45 m aside of the lodge
    # chair's seat (5 of 112 starts sat down past its edge); from there its way to the stage is walked anew
    ctx['beside'] = mid_par < poise.HALF_M and off > lat_tol
    ctx['off_dock'] = off > lat_tol or not e.get('through', True) and mid_par > poise.HALF_M + standoff + poise.MARGIN_M
    if phase != 'turn':
        ctx['even'] = dock.even(g, e)
    if phase == 'settle':
        _facing(g, e, ctx)


def _facing(g, e, ctx):
    """Settling, whether the robot may turn onto its dock yet, and whether it faces its thing or away from it."""
    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    # a turn onto a dock waits for its rhythm's end, not for even soles: its first swing starts on its
    # orbit whatever they bear (`poise.ignited`: within 0.14 m of its spot through the stop's rocking);
    # said on a rhythm a quarter alive it carried the robot 0.43 m and its hand met the loft
    ctx['turn_ready'] = ctx['still'] and (ctx['even'] if e['through'] else spd < se2.HALT_M_S)
    dot_n = e['nx'] * libm.sin(ctx['pyaw']) + e['nz'] * libm.cos(ctx['pyaw'])
    lim_n = libm.cos(dock.ARRIVALS[1])
    ctx['facing'], ctx['away'] = dot_n < -lim_n, dot_n > lim_n
