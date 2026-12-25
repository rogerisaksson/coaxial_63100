"""What is told the robot midway onto a thing, off one or at rest on one, kept till it can begin it.

    kept.keeps(g, gym, command)                        # whether the robot keeps the say `command`, its errand begun (`rows`)
    kept.rows(nothing)                                 # that errand's phases (`errand.on_rows`): the robot at rest, or up
    kept.fits(g, er, way)                              # whether facing `way` it can begin what it kept (`leave.aimed`)
    kept.told(g, gym, er, heard, way)                  # its leave over (`leave.over`), facing `way`: what it kept said

Told to walk as they sit down, a person sits, gets up and goes; told to sit as they get up off the floor, gets up first.
Told it where it was, the robot stood from its knees, from the bed's edge, lying: of 66 things said midway onto the floor,
a chair or a bed or off one 13 felled it and 22 left it in the phase it was in for good; at rest, told to stand it
stood lying in its bed and fell, and told the floor from its seat it knelt on the chair (findings/kept.md).
Heard at once stay what the robot goes on from its rest with: a gait and a hop (`gaits._rise_first`), the rest's own
rise, from a seat another thing to go to; and, as it sits down on a chair, its rise and a gait.
"""

from machine import errors

#: Said at once wherever the robot is: a shove's parry, a fall let go.
REFLEXES = frozenset(('parry_shove', 'controlled_fall'))
#: What rests the robot where it is: said there, or on its way there, nothing more is asked.
RESTS = {'sit_chair': 'seated', 'lie_bed': 'bed_rest', 'lie_floor': 'floor_rest'}


def _placed(g):
    """(the rest the robot is at or on its way onto, '' with none; whether it is still there; whether it gets up off one)."""
    from machine.law import se2
    from machine.process import risen, sprung
    doing, played = sprung.doing(g), (g.get('played') or {}).get('name')
    rest = se2.rest_of(doing) or ''
    return rest, doing in se2.RISE_OF and played in (None, 'scoot'), not rest and risen.rise_until(g) > g['t']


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
    if verb != 'hop':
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
        return verb == 'lie_floor' and _to_the_floor(g, gym, command)
    if verb == 'stand':
        verb = se2.RISE_OF[rest]
        command = {'say': verb}
        if _at_once(verb, rest, still):
            worker_heard.heard(g, gym, command)
            return True
    if _at_once(verb, rest, still):
        return False
    there = verb == 'hop' or RESTS.get(verb) == rest
    g['_errand'] = None if there else dict(words.looking(g, verb, command.get('at')), phase='down', said=command)
    return True


def _still(g):
    """Whether the robot stands still: its rhythm none, its capture point inside its soles, both bearing alike."""
    from machine.law import latent
    from machine.way import dock, errand
    return float(g['st'][latent.NOW][latent.GAIN]) < 1e-6 and errand.settled_on(g) > 0.0 and dock.even(g)


def _to_the_floor(g, gym, command):
    """Told to lie down on the floor, the robot stands still first (`_poised`), and with a thing in its way steps clear and
    turns its back to free floor before (`leave`). Knelt as it came round from a turn, 244 N on one sole and 85 on the
    other, it fell from 4 of 23 starts."""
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
    """Stood still, floor free about it: the robot lies down on it."""
    g['_errand'] = None
    heard_fn(g, gym, dict(er['said'], _errand_cmd=True))


def rows(nothing):
    """The errand's phases (`errand.on_rows`): let come to rest, or up; stood still before it lies down on the floor."""
    return {'down': (((_eased, 'down', _begun),), nothing), 'poised': (((_poised, 'poised', _down),), nothing)}


def fits(g, er, way):
    """Whether facing `way` (x, z, a unit) the robot can begin what it was told meanwhile: to lie down on the floor, with room
    for it (`cocoon.lies`); nothing, its walk's stop ahead (`cocoon.fits`); any other thing from where it stands."""
    from machine.way import cocoon
    if not er.get('said'):
        return cocoon.fits(g, way)
    return er['said'].get('say') != 'lie_floor' or cocoon.lies(g, way)


def told(g, gym, er, heard_fn, way):
    """The robot's leave of the thing risen from over, facing `way`: what it kept meanwhile (`keeps`) said from where it
    stands, to lie down on the floor once it stands still; no floor free there, refused."""
    if er.get('said'):
        errors.require(fits(g, er, way), 'no floor free about the robot to lie down on')
        if er['said'].get('say') == 'lie_floor':
            g['_errand'] = dict(er, phase='poised')
        else:
            heard_fn(g, gym, er['said'])
