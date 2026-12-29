"""The robot's leave of a thing risen from: a tread out of its halo, a turn to where its walk fits.

    er = leave.laid(g)                  # the errand a rise said off a seat or a bed begins: its rise awaited
    leave.up(c, er)                     # whether that rise has ended and the robot stands still
    leave.further(c, er)                # m on along its heading to where it stands clear of the thing
    leave.away(g, gym, er, c, heard, heard_say)     # the point out of the halo told, the robot treading onto it
    leave.landed(c, er)                 # whether its soles bear about that point (`dock.placed`)
    leave.aimed(g, gym, er, c, heard, heard_say)    # still: the nearest heading its walk's stop fits, turned onto
    leave.barred(c, er)                 # whether that turn would carry the robot into a thing: `halted` then
    leave.faced(g, gym, er, c, heard, heard_say)    # facing it: the errand over, its keys' again

Risen, the robot stands 4-5 cm inside the box its chair is to its cocoon, 3 cm off its bed's: the thing its own
to leave (`cocoon.leaving`) and every way but the one out refused. The robot treads on its heading (`place`, as
onto a dock) to where it stands a stop's spread clear of the thing (`cocoon.out`), no further than the room that
way allows; there, its walk's stop not fitting the room ahead (`cocoon.fits`: off its chair a table 0.46 m on, its
W refused), the robot turns in place the nearest way that clears its things (`dock.turns`) onto a heading it
fits. A key told meanwhile that asks a way (`holds`) is kept through the errand and the robot's again at its end
(`over`: the cocoon's cut key, told anew once it fits); a turn or a stop told ends the errand and is heard as any.
"""
import math

from machine import libm


#: How much more bent than it stands a knee may be as the robot has risen, rad.
BENT_RAD = 0.35


def rows(nothing, to_face):
    """The errand's phases (`errand.on_rows`): risen, away onto the point out where it does not stand clear already, still
    there, round onto its heading."""
    from machine.law import modal, poise
    from machine.way.phases import RESTED_S, STOOD_S, TROD_S, Body, Phase
    return {
        'risen': Phase(((lambda c, er: up(c, er) and further(c, er) > poise.MARGIN_M, 'away', away), (up, 'still', nothing)),
                       nothing, Body.KEEPS, RESTED_S, ('risen', halted)),
        'away': Phase(((landed, 'still', nothing),), nothing, Body.TREADS, TROD_S, ('still', nothing)),
        'still': Phase(((lambda c, er: c['idle'] and c['still'], 'round', aimed),),
                       nothing, Body.STANDS, STOOD_S, ('round', halted)),
        'round': Phase(((lambda c, er: abs(c['err_yaw']) <= modal.LIST_RAD, 'round', faced), (barred, 'round', halted)),
                       to_face, Body.GOES, STOOD_S, ('round', halted))}


def laid(g):
    """The errand of a rise said: nothing told till the rise has ended (`up`)."""
    from machine.way import words
    return dict(words.looking(g, 'leave', None), phase='risen', through=True)


def ahead(g):
    """The way the robot faces (x, z), a unit."""
    from machine.senses import edge
    yaw = edge.yaw(g['sense'])
    return libm.sin(yaw), libm.cos(yaw)


def holds(g, twist):
    """Whether the robot's leave keeps the key `twist` told through it: an errand of this kind, a way asked."""
    er = g.get('_errand')
    return bool(er and er['kind'] in ('leave', 'caught') and twist is not None and math.hypot(twist[0], twist[1]) > 0.0)


def over(g, gym, er, heard_fn, facing=None):
    """The errand over, the robot on the heading it chose or `facing` another way: the key kept through it the robot's cut
    one, told anew as its cocoon lets (`worker`); what was said meanwhile said (`kept.told`)."""
    from machine.way import kept
    key = er.get('key')
    g['_errand'] = None
    if key:
        g['_key_twist'], g['_cocoon_cut'], g['target_heading'], g['has_heading'] = key, True, 0.0, 0.0
    kept.told(g, gym, er, heard_fn, facing)


def up(c, er):
    """Whether the robot's rise has ended (`risen.in_stunt_transient`) and it stands still on its soles, its knees as they stand but for
    BENT_RAD: its rows done, it was up 0.73 m of 0.89, and a tread begun there had a foot in the bed's side (test_floor)."""
    from machine.law import modal
    from machine.process import risen, sprung
    knees = modal.CHAIN[:, 1]
    return (not risen.in_stunt_transient(c.g) and sprung.doing(c.g) in ('stand', 'rest') and c['idle']
            and all(float(c.g['s']['q'][k]) - float(c.g['posture'][k]) < BENT_RAD for k in knees))


def landed(c, er):
    """Whether both of the robot's soles bear about the point told it, its capture point with them (`dock.placed`)."""
    from machine.way import dock, errand
    return dock.placed(c.g, er, er['rest'], errand.soles_mid(c.g, c['gx'], c['gz']))


#: The headings the robot turns onto off the one it stands on, rad, nearest first: by an eighth of a turn.
ROUND = tuple(k * 0.25 * math.pi for k in (0, 1, -1, 2, -2, 3, -3, 4))


def aimed(g, gym, er, c, heard_fn, heard_say_fn):
    """Stood out of the halo and still: the nearest heading (`ROUND`) the robot's walk's stop fits the room along, or what it
    was told meanwhile (`kept.fits`), the errand's, the robot turning onto it (`words.to_face`) the way that clears its things
    (`dock.turns`), else the way its keys' spin is let (`cocoon.spun`, watched each pass: `barred`); the heading it
    stands on, or none, its errand over."""
    from machine.law import se2
    from machine.way import cocoon, dock, kept
    at, yaw = (c['gx'], c['gz']), c['raw_yaw']
    fit = [off for off in ROUND if kept.fits(g, er, (libm.sin(yaw + off), libm.cos(yaw + off)))]
    ways = [(off, dock.turns(g, at, yaw, yaw + off, math.copysign(1.0, off)) if off else 1.0) for off in fit]
    let = [(off, math.copysign(1.0, off)) for off in fit if not cocoon.spun(g, off)]
    off, way = next((ow for ow in ways if ow[1]), next(iter(let), (0.0, 0.0)))
    er['hdd'], er['turn_dir'] = se2.wrap_angle(yaw + off), way * float(off != 0.0)
    if not off:
        g['has_heading'] = 0.0
        over(g, gym, er, heard_fn, ahead(g))


def barred(c, er):
    """Whether the robot's turn onto its leave's heading carries it into a thing (`cocoon.spun`), as a key's would."""
    from machine.way import cocoon
    return cocoon.spun(c.g, er['turn_dir'])


def halted(g, gym, er, c, heard_fn, heard_say_fn):
    """The robot's turn barred: stopped where it faces, its errand over."""
    from machine.way import steer, tour
    steer.tell(g, gym, heard_fn, {'twist': tour.STOP})
    g['has_heading'] = 0.0
    over(g, gym, er, heard_fn, ahead(g))


def faced(g, gym, er, c, heard_fn, heard_say_fn):
    """Facing the heading its walk fits: the robot stopped on it, its errand over."""
    from machine.way import steer, tour
    steer.tell(g, gym, heard_fn, {'heading': er['hdd'], 'twist': tour.STOP})
    over(g, gym, er, heard_fn)


def further(c, er):
    """m on along the robot's heading to where it stands a stop's spread clear of the thing (`cocoon.out`), or on to where it
    can begin what it was told meanwhile (`kept.beyond`)."""
    from machine.law import se2
    from machine.way import cocoon, kept
    way = (libm.sin(c['raw_yaw']), libm.cos(c['raw_yaw']))
    return kept.beyond(c.g, er, cocoon.out(c.g, way), cocoon.along(c.g, way) - se2.STOP_SPREAD_M)


def away(g, _gym, er, c, _heard_fn, _say_fn):
    """Risen and still: the point clear of the thing (`further`) told the robot, its heading kept."""
    trodden(g, er, c, further(c, er))


def trodden(g, er, c, far):
    """The point `far` m on along its heading told the robot to tread onto, its heading kept."""
    from machine.law import se2
    from machine.way import errand
    yaw, mid = c['raw_yaw'], errand.soles_mid(g, c['gx'], c['gz'])
    nx, nz = libm.sin(yaw), libm.cos(yaw)
    er.update(x_dock=c['gx'], z_dock=c['gz'], nx=nx, nz=nz, tx=nz, tz=-nx, hdd=yaw, lat_tol=se2.STOP_SPREAD_M,
              rest=(mid[0] + far * nx, mid[1] + far * nz))
    g['has_heading'], g['target_heading'] = 1.0, yaw
