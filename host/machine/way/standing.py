"""Where the robot stands about its dock, and its treads there: out to where it turns, then on.

    standing.about(g, e, ctx, phase, mid)              # a pass's words of errand `e`, told into its context (`errand.on_rows`)
    standing.room(g, gym, er, c, heard, heard_say)     # no turn clears where it stands: along to where one does
    standing.placing(g, gym, er, c, heard, heard_say)  # its back to its thing: the dock's point told it to tread onto
    standing.onto(g, gym, er, c, heard, heard_say)     # a pass of that tread: aside of the dock's line, onto it before back

`mid` is the middle of the robot's soles, (x, z) (`errand.soles_mid`). The robot turns on the spot where a turn as measured
clears its things (`dock.turns`) and nowhere else: turned 0.05-0.25 m from the bed's edge, where its walk's stop had ended,
the robot trod on the bed's frame and fell, 13 times of 14. Turned as it treads out, in one movement, it fell 11 times of 36
from still beside the bed and 9 with the bed gone, its body carried sideways past a sole still in the air; out first, then
round, none of 36 (findings/spots.md).
"""
import math

from machine.law import poise, se2, stride
from machine.way import corridor, dock

#: How near the point to turn at the robot's soles come before it stands there, m: half its stops' spread. Held to the point
#: itself (`dock.placed`) it trod 2.3 s at the median and 13 at the most.
NEAR_M = 0.5 * se2.STOP_SPREAD_M


def about(g, e, ctx, phase, mid):
    """The robot's soles' middle about the dock of `e`, told a settling, a turn, a tread and a dock done (`phase`): beside its
    thing, off it, even, and settling whether it may begin a step and which way a turn clears."""
    mid_dx, mid_dz = mid[0] - e['x_dock'], mid[1] - e['z_dock']
    mid_par, mid_perp = mid_dx * e['nx'] + mid_dz * e['nz'], mid_dx * e['tx'] + mid_dz * e['tz']
    off, lat_tol, on = abs(mid_perp), e['lat_tol'], poise.HALF_M + e['standoff']
    ctx['mid_par'], ctx['aside'] = mid_par, max(0.0, off - lat_tol)
    if phase == 'room':
        left = (e['rest'][0] - mid[0]) * e['nx'] + (e['rest'][1] - mid[1]) * e['nz']
        ctx['there'] = math.copysign(1.0, e['far']) * left <= NEAR_M
        return
    if phase == 'place':
        ctx['placed'] = dock.placed(g, e, _point(e, e['along'] if e['through'] else on), mid)
        return
    # its rest along the face: its soles', a sole's half in the band at most
    band = max(0.0, max(0.5 * lat_tol, lat_tol - poise.MARGIN_M) - poise.SOLE_HALF)
    e['within'] = max(-band, min(band, mid_perp))
    # beside its thing: its soles' middle aside of the dock's line and behind the edge it docks at, or two strides aside
    # - stood behind it facing away with no turn clear, the stunt was taken where the robot stood, 0.35-0.45 m aside of
    # the lodge chair's seat (5 of 112 starts sat down past its edge); thrown 1.1 m aside by a half turn to the left it
    # trod back sideways and fell, 2 of 3. From there its way to the stage is walked anew
    ctx['beside'] = off > lat_tol and (mid_par < poise.HALF_M or off > 2.0 * stride.STRIDE_M)
    ctx['off_dock'] = off > lat_tol or not e['through'] and mid_par > on + poise.MARGIN_M
    if phase == 'turn':
        return
    ctx['even'] = dock.even(g, e)
    if phase == 'settle':
        _begins(g, e, ctx)


def _begins(g, e, ctx):
    """Settling: whether the robot may begin a step from its stop, the way its turn onto the dock clears its things (0 none),
    and whether it faces away from its thing but for what a tread turns it."""
    # a step waits for its rhythm's end, not for even soles: its first swing starts on its orbit whatever they
    # bear (`poise.ignited`: within 0.14 m of its spot through the stop's rocking); said on a rhythm a quarter
    # alive a turn carried the robot 0.43 m and its hand met the loft
    slow = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2])) < se2.HALT_M_S
    near = abs(ctx['s_perp']) <= e['lat_tol'] + poise.HALF_M
    ctx['ready'] = ctx['still'] and (ctx['even'] or ctx['off'] and near and slow and not e['through'])
    ctx['away'], ctx['turns'], ctx['far'] = abs(ctx['err_yaw']) < dock.ARRIVALS[1], 0.0, None
    ctx['astray'] = not corridor.staged(e, ctx['s_par'], ctx['s_perp'])
    if ctx['ready'] and ctx['off'] and ctx['idle']:         # asked in the pass it is taken in alone
        at = ctx['gx'], ctx['gz']
        ctx['turns'] = dock.turns(g, at, ctx['pyaw'], e['hdd'], math.copysign(1.0, ctx['err_yaw']))
        if not ctx['turns'] and not ctx['away']:
            # along the dock's normal, from its stage in to a stride past it out, and past where it stands either way
            lo = min(-3, math.floor((e['d_stage'] - ctx['s_par']) / NEAR_M) - 1)
            hi = max(3, math.ceil((e['d_stage'] + stride.STRIDE_M - ctx['s_par']) / NEAR_M))
            clear = dock.turned_from(g, at, ctx['pyaw'], e['hdd'], (e['nx'], e['nz']), [k * NEAR_M for k in range(lo, hi + 1)])
            ctx['far'] = clearing(clear, lo, (e['d_stage'] - ctx['s_par']) / NEAR_M)


def clearing(clear, lo, stage):
    """How far along its dock's normal the robot treads to turn, m, out +, None where a turn clears nowhere: the nearest of
    `clear` - whether one clears k NEAR_M on from where it stands, from k = `lo` - with one clear either side of it, in no
    further than its `stage` (in NEAR_M). Two on at the least, so a tread goes somewhere: told only that a turn cleared 6 cm
    nearer, the robot stood where another thing hemmed it further out, and came to its tread and its settling 1000 times
    a second."""
    fits = [k for k in range(lo + 1, lo + len(clear) - 1) if abs(k) >= 2 and k >= stage - 1.0 and all(clear[k - lo - 1:k - lo + 2])]
    return min(fits, key=abs) * NEAR_M if fits else None


def _point(e, out):
    """The point `out` m off the edge along the normal of `e`'s dock, (x, z), `within` m along the face where the robot's soles
    stood in the dock's band. Told the line, the bed's end's placing was held done 0.29 m short, treading, and its stop
    threw the robot's pelvis 0.13 m past its soles."""
    by = e.get('within', 0.0)
    return e['x_dock'] + out * e['nx'] + by * e['tx'], e['z_dock'] + out * e['nz'] + by * e['tz']


def room(g, _gym, er, c, _heard_fn, _say_fn):
    """No turn onto the dock clears where the robot stands: the point along the dock's normal where one does told it
    (`clearing`; its stage's distance, none known), its heading kept."""
    from machine.way import errand
    mid, far = errand.soles_mid(g, c['gx'], c['gz']), c.get('far') or er['d_stage'] - c['s_par']
    er.update(far=far, rest=(mid[0] + far * er['nx'], mid[1] + far * er['nz']))
    g['has_heading'], g['target_heading'] = 1.0, c['raw_yaw']


def placing(g, gym, er, c, heard_fn, say_fn):
    """The robot, its back to its thing and still off its dock, told to tread onto the dock's point, its heading the dock's -
    where it stands along the dock's line going through a door, else its heels the stunt's standoff off the edge."""
    er['along'] = c['s_par']
    g['has_heading'], g['target_heading'] = 1.0, er['hdd']
    onto(g, gym, er, c, heard_fn, say_fn)


def onto(_g, _gym, er, c, _heard_fn, _say_fn):
    """A pass of the robot's tread onto its dock: the point told it to rest over (`errand.resting`), no further in than it
    stands aside of the dock's band. Told the standoff at once 0.35 m aside of the lodge chair's line, 0.22 m off it, the
    robot's steps went back before aside (`landings.meets`), a sole swept the chair's front and the stop's step 11 cm past
    the rest struck a leg of it in 4 starts of 9."""
    on = er['along'] if er['through'] else poise.HALF_M + er['standoff']
    er['rest'] = _point(er, on if er['through'] else min(max(on, c['mid_par']), on + c['aside']))
