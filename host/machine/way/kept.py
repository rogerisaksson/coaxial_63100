"""What is told the robot midway onto a thing, off one or at rest on one, kept till it can begin it.

    kept.keeps(g, gym, command)                        # whether the robot keeps the say `command`, its errand begun (`rows`)
    kept.rows(nothing)                                 # that errand's phases (`errand.on_rows`): the robot at rest, or up
    kept.fits(g, er, way)                              # whether facing `way` it can begin what it kept (`leave.aimed`)
    kept.beyond(g, er, far, room)                      # how far ahead it goes to where it can (`leave.away`)
    kept.told(g, gym, er, heard)                       # its leave over (`leave.over`): what it kept said

Told to walk as they sit down, a person sits, gets up and goes; told to sit as they get up off the floor, gets up first.
Told it where it was, the robot stood from its knees, from the bed's edge, lying: of 66 things said midway onto the floor,
a chair or a bed or off one 13 felled it and 22 left it in the phase it was in for good; at rest, told to stand it
stood lying in its bed and fell, and told the floor from its seat it knelt on the chair (findings/kept.md).
Heard at once stay what the robot goes on from its rest with: a gait and a hop (`gaits._rise_first`), the rest's own
rise, from a seat another thing to go to; and, as it sits down on a chair, its rise and a gait.
"""

from machine import errors, libm

#: Said at once wherever the robot is: a shove's parry, a fall let go.
REFLEXES = frozenset(('parry_shove', 'controlled_fall'))
#: How far one sole may stand ahead of the other as the robot lies down on the floor, how near abreast it treads them, m,
#: and how often at most.
STAGGER_M, ABREAST_M, TREADS = 0.03, 0.015, 2
#: How closely the floor ahead of the robot is asked for room to lie down on, and how far it goes to it, m.
AHEAD_M, GOES_M = 0.3, 1.2
#: What rests the robot where it is: said there, or on its way there, nothing more is asked.
RESTS = {'sit_chair': 'seated', 'lie_bed': 'bed_rest', 'lie_floor': 'floor_rest'}


def _placed(g):
    """(the rest the robot is at or on its way onto, '' with none; whether it is still there; whether it gets up off one)."""
    from machine.law import se2
    from machine.process import joints, risen, sprung
    doing, played = sprung.doing(g), (g.get('played') or {}).get('name')
    rest = se2.rest_of(doing) or ''
    return rest, doing in se2.RISE_OF and played in (None, 'scoot', *joints.LEADS), not rest and risen.rise_until(g) > g['t']


def _at_once(verb, rest, still):
    """Whether the robot goes on from `rest`, `still` there or on its way onto it, as it is told `verb`."""
    from machine.law import se2
    from machine.way import dock
    goes, rises = verb in se2.FWD_GAITS + se2.BACK_GAITS or verb == se2.RISE_OF[rest], tuple(se2.RISE_OF.values())
    if not still:
        return rest == 'seated' and goes
    return goes or (rest == 'seated' and verb in dock.docks()) or verb not in ('stand', 'lie_floor', *dock.docks(), *rises)


def _while_rising(g, gym, verb, command):
    """Told as it gets up, the robot comes up first: `command` after its leave, the gait it was told before let go; told its
    chair again off it, it sits back at once."""
    from machine.law import se2
    from machine.process import gaits
    from machine.way import words
    er = g.get('_errand')
    if verb == 'sit_chair' and g.get('active_entry') == 'rise_chair':
        return False
    if verb == 'hop':
        return True
    gaits.queue_post_rise(g, gym, (0.0, 0.0, 0.0))
    after = None if verb == 'stand' or verb in se2.RISE_OF.values() else command
    if er is not None and er['kind'] == 'leave':
        er['said'] = after
    else:
        g['_errand'] = after and dict(words.looking(g, verb, command.get('at')), phase='down', said=after)
    return True


def keeps(g, gym, command):
    """Whether the robot keeps what `command` says till it can begin it, its errand begun (`rows`) or its leave told to say it
    after; what it is at already is kept for nothing, and a stand is its rest's own rise."""
    from machine.law import se2
    from machine.process import worker_heard
    from machine.way import words
    verb = worker_heard.verb(gym, command['say']) if 'say' in command and 'scenario' not in command else ''
    rest, still, rising = _placed(g) if verb and verb not in REFLEXES else ('', False, False)
    if rising:
        return _while_rising(g, gym, verb, command)
    if not rest:
        return _to_the_floor(g, gym, command) if verb == 'lie_floor' else _steps_clear(g, verb, command)
    stands = verb == 'stand'
    if stands:
        verb = se2.RISE_OF[rest]
        command = {'say': verb}
    if stands and _at_once(verb, rest, still):
        worker_heard.heard(g, gym, command)
        return True
    if _at_once(verb, rest, still):
        return False
    there = verb == 'hop' or RESTS.get(verb) == rest
    g['_errand'] = None if there else dict(words.looking(g, verb, command.get('at')), phase='down', said=command)
    return True


def _steps_clear(g, verb, command):
    """Told to go to a thing as it stands close by another, the robot steps clear of that first, as off a thing risen from
    (`leave`), and is told again there (`_cleared`): turned where it stood, its heels at the bed's side, its foot struck the
    bed and it fell in 3 of 24. A thing at hand (`words.within`) it is on already."""
    from machine.law import poise
    from machine.process import sprung
    from machine.way import cocoon, dock, leave, words
    if g.pop('_cleared', None) is command or verb not in dock.docks() or sprung.doing(g) not in ('stand', 'rest'):
        return False
    hit = words.seen_for(g, verb, command.get('at'))
    if (hit is not None and not words.within(verb, hit, g, command.get('at'))) or cocoon.out(g, leave.ahead(g)) <= poise.MARGIN_M:
        return False
    g['_cleared'], g['_errand'] = command, dict(leave.laid(g), said=command, phase='risen')
    return True


def _still(g):
    """Whether the robot stands still, its soles abreast: its rhythm none, its capture point inside them, both bearing alike."""
    from machine.law import latent
    from machine.way import dock, errand
    return (float(g['st'][latent.NOW][latent.GAIN]) < 1e-6 and errand.settled_on(g) > 0.0 and dock.even(g)
            and _staggered(g) < STAGGER_M)


def _staggered(g):
    """m one of the robot's soles stands ahead of the other along its way."""
    from machine.way import leave
    (lx, _ly, lz), (rx, _ry, rz) = (foot['sole'] for foot in g['s']['feet'])
    wx, wz = leave.ahead(g)
    return abs(float((lx - rx) * wx + (lz - rz) * wz))


def _to_the_floor(g, gym, command):
    """Told to lie down on the floor, the robot stands still first, its soles abreast (`rows`), and with a thing in its way
    steps clear and turns its back to free floor before (`leave`). From a walk's stop, one sole 7 cm ahead of the other, it
    leant 25 deg aside in its squat."""
    from machine.process import worker_heard
    from machine.way import leave
    room = fits(g, {'said': command}, leave.ahead(g))
    if room and _still(g):
        return False
    worker_heard.heard(g, gym, {'say': 'stand'})
    g['_errand'] = dict(leave.laid(g), said=command, phase='poised' if room else 'risen')
    return True


def _eased(c, er):
    """Whether the robot rests on a thing, nothing played there but its scoot, or stands."""
    from machine.way import leave
    return _placed(c.g)[1] or leave.up(c, er)


def _begun(g, gym, er, c, heard_fn, _say_fn):
    """At rest or stood: what was kept said, or, not begun from this rest, the rise off it, what was kept after its leave."""
    from machine.law import se2
    rest, still, _rising = _placed(g)
    g['_errand'] = None
    if still and not _at_once(er['kind'], rest, still):
        heard_fn(g, gym, {'say': se2.RISE_OF[rest]})
        g['_errand']['said'] = er['said']
    else:
        heard_fn(g, gym, er['said'])


def _poised(c, er):
    """Whether the robot has stood still a while, its soles bearing alike (`dock.even`)."""
    from machine.way import dock
    return c['idle'] and c['still'] and dock.even(c.g, er)


def _down(g, gym, er, c, heard_fn, _say_fn):
    """Stood still, floor free about it: the robot lies down on it, held to no heading - to the one it had turned onto, 6 deg
    off its soles', it was turned on them as it stooped and fell."""
    g['_errand'], g['target_heading'], g['has_heading'] = None, 0.0, 0.0
    heard_fn(g, gym, dict(er['said'], _errand_cmd=True))


def _tread(g, _gym, er, c, _heard_fn, _say_fn):
    """The robot told the spot it stands on to tread on, its soles coming abreast."""
    from machine.way import leave
    er['trod'] = er.get('trod', 0) + 1
    leave.trodden(g, er, c, 0.0)


def _abreast(c, er):
    """Whether the robot's tread has brought its soles abreast, both on the floor."""
    from machine.moves import leap
    return _staggered(c.g) < ABREAST_M and float(min(c.g['loads'])) > leap.TOUCH_N


def rows(nothing):
    """The errand's phases (`errand.on_rows`): let come to rest, or up; stood still, its soles abreast, before it lies down on
    the floor."""
    from machine.way import words
    from machine.way.phases import RESTED_S, STOOD_S, TROD_S, Body, Phase
    apart = lambda c, er: _staggered(c.g) >= STAGGER_M and er.get('trod', 0) < TREADS
    return {'down': Phase(((_eased, 'down', _begun),), nothing, Body.KEEPS, RESTED_S, ('down', words.given_up)),
            'poised': Phase(((lambda c, er: _poised(c, er) and apart(c, er), 'abreast', _tread), (_poised, 'poised', _down)),
                            nothing, Body.STANDS, STOOD_S, ('poised', words.given_up)),
            'abreast': Phase(((_abreast, 'poised', nothing),), nothing, Body.TREADS, TROD_S, ('poised', nothing))}


def fits(g, er, way, on=(0.0, 0.0), things=None):
    """Whether facing `way` (x, z, a unit), `on` (x, z, m) off where it stands, the robot can begin what it was told
    meanwhile: to lie down on the floor, with room for it among `things` (`cocoon.lies`; `cocoon.standing`'s unless told);
    nothing, its walk's stop ahead (`cocoon.fits`); any other thing from where it stands."""
    from machine.way import cocoon
    if not er.get('said'):
        return cocoon.fits(g, way)
    return er['said'].get('say') != 'lie_floor' or cocoon.lies(g, way, cocoon.standing(g) if things is None else things, on)


def beyond(g, er, far, room):
    """m, `far` or more and within `room`, the robot goes on ahead to where it can begin what it was told meanwhile facing one
    of its leave's headings (`leave.ROUND`); `far` with none."""
    from machine.way import cocoon, leave
    if (er.get('said') or {}).get('say') != 'lie_floor':
        return far
    (wx, wz), near, things = leave.ahead(g), max(far, 0.0), cocoon.standing(g)
    turned = [(libm.cos(off) * wx + libm.sin(off) * wz, libm.cos(off) * wz - libm.sin(off) * wx) for off in leave.ROUND]
    ways = [near + k * AHEAD_M for k in range(1 + max(0, int((min(room, GOES_M) - near) / AHEAD_M)))]
    return next((m for m in ways if any(fits(g, er, way, (m * wx, m * wz), things) for way in turned)), far)


def told(g, gym, er, heard_fn, way=None):
    """The robot's leave of the thing risen from over: what it kept meanwhile (`keeps`) said from where it stands, to lie
    down on the floor once it stands still; facing `way` instead of the heading it chose for that and no floor free there,
    refused."""
    if not er.get('said'):
        return
    errors.require(way is None or fits(g, er, way), 'no floor free about the robot to lie down on')
    if er['said'].get('say') == 'lie_floor':
        g['_errand'] = dict(er, phase='poised')
    else:
        heard_fn(g, gym, er['said'])
