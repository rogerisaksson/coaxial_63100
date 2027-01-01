"""The heliquad's flights on four stand-in boards: its drives hold their speed, a side's rotors step."""
import contextlib
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: The airs its card is flown in, once each: a kind of `weather` and a seed, none the still one; how long it may take at the most, s; a pass, s.
AIRS, LONGEST_S, PASS_S = ((None, 0), ('turbulent', 1), ('gusty', 1)), 110.0, 0.02
#: How far a side's rotors may part, deg: their blades meet from eighty; the slowest a motor may sink to, a share of its speed.
PARTED_DEG, SINKS = 60.0, 0.85
#: When a rotor is broken by its key, s into the page's card: over its pad, at the top of the show's first climb; how long it is watched after that, s, and one whose sensor
#: sticks.
BREAKS_S, WATCHED_S, STUCK_S = 6.0, 60.0, 15.0


@contextlib.contextmanager
def _boarded(air, seed):
    """(rotors, sky, route, law, flight) of the page's card on four stand-in boards in an `air` from a `seed`, each board off and closed after."""
    from coaxial import Coaxial63100
    from machine.aircraft import aerobatics, aerokin, grounds, heliquad, senses, weather
    from machine.rig.modes import SIMULATED
    from terminal.views.heliquad import flight
    rotors = [flight.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in flight.ROTORS]
    try:
        sky = heliquad.Sky(grounds.world())
        route, law, flown = aerobatics.routine(flight.CARD), aerokin.stood(sky, flight.CARD[0][1]), flight.fresh()
        flown['air'], flown['eyes'] = (weather.air(seed, air), senses.eyes(seed)) if air else (None, None)
        yield rotors, sky, route, law, flown
    finally:
        for rotor in rotors:
            rotor['rig'].board.drive.off()
            rotor['rig'].gates.off()
            rotor['rig'].close()


def _flown(air, seed, figures):
    """(how far a side's rotors part at the most, deg, and in which of the `figures`; the slowest motor's speed in them, a share; crashes; the stages flown) of the page's card on four
    boards: its show, and two laps of the course on motors warm from that."""
    from machine.aircraft.heliquad.airframe import GOV_RAD_S
    from terminal.views.heliquad import flight
    clock, worst, slowest, names = 0.0, (0.0, ''), math.inf, []
    with _boarded(air, seed) as (rotors, sky, route, law, flown):
        while clock < LONGEST_S and names.count('land') < 2 and not flown['crashes']:
            for clock, _frame in flight.passed(rotors, sky, route, law, flown, clock, PASS_S):
                names += [flown['stage']] if flown['stage'] not in names[-1:] else []
                if flown['stage'] not in figures:                       # before them the motors come to their speed, after them they land
                    continue
                worst = max(worst, (math.degrees(flown['shaft'].parted(rotors)), flown['stage']))
                slowest = min(slowest, min(rotor['w'] for rotor in rotors))
        return worst, slowest / GOV_RAD_S, flown['crashes'], names


def _broken(what, seconds=WATCHED_S):
    """{what came of the page's flight with `what` of a rotor broken by its key over its pad, or its rotors let out of step ('step'), till it is off again, struck, or so many `seconds` on: 'broke' what
    and of which rotor, 'knew' what its law made of that, 'names' the stages after it, 'hit' what struck, 'apart' how far a side's two were out of step at the most while it flew, deg}."""
    from terminal.views.heliquad import flight
    from terminal.views.quad import flight as qflight
    clock, asked, out = 0.0, False, {'broke': None, 'knew': None, 'names': [], 'hit': None, 'apart': 0.0}
    with _boarded(None, 0) as (rotors, sky, route, law, flown):
        while clock < BREAKS_S + seconds and out['names'][-2:] != ['idle', 'spool'] and not out['hit']:
            if clock >= BREAKS_S and not asked:
                asked = True
                flown.update(synced=False) if what == 'step' else flown.update(breaks=what)
            for clock, _frame in flight.passed(rotors, sky, route, law, flown, clock, qflight.STEP_S):
                lame, gone = flown['core'].lame, [(rotor['gone'], k) for k, rotor in enumerate(rotors) if rotor.get('gone')]
                out.update(broke=out['broke'] or (gone[0] if gone else None), knew=out['knew'] or (lame and (lame.what, lame.k)), hit=out['hit'] or sky.hit)
                out['names'] += [flown['stage']] if clock > BREAKS_S and flown['stage'] not in out['names'][-1:] else []
                out['apart'] = max(out['apart'], math.degrees(flown['shaft'].parted(rotors))) if clock > BREAKS_S else 0.0
    return out


def test_four_boards_fly_the_show_and_the_course(report):
    """In still air, turbulent and gusty: no crash, every figure of the show and the laps flown and the craft down after each, no motor bogged, a side's rotors far from where their blades would meet."""
    from machine.aircraft.heliquad import line_rows
    figures = {*(row[0] for row in line_rows.LINES['show']), 'lap'}
    for air, seed in AIRS:
        (parted, name), slowest, crashes, names = _flown(air, seed, figures)
        left = sorted(figures - set(names))
        report.check('%s air: the show and the course flown on four boards, nothing struck' % (air or 'still'), not crashes and not left and names.count('land') == 2, '%d crashes; not flown: %s' % (crashes, left))
        report.check('... no motor sinks far under its one speed', slowest > SINKS, '%.0f %% of it' % (100.0 * slowest))
        report.check("... and a side's two rotors keep step", parted < PARTED_DEG, '%.0f deg in %s' % (parted, name))


def test_a_rotor_broken_by_its_key_is_flown_home_on_three(report):
    """A drive, blades and a rod broken over the show's pad: the flight's law knows by its boards and its instruments which part of which rotor, the craft comes home, stands, is mended and goes off
    anew."""
    from terminal.views.heliquad import flight
    for what in ('drive', 'blades', 'rod'):
        got = _broken(what)
        report.check('its %s broken: it knows which, and of which rotor' % what, got['broke'] is not None and got['broke'][0] == what and got['knew'] == got['broke'], str(got))
        report.check('... and comes home on three, is mended and spools up anew', not got['hit'] and got['names'][-4:] == [flight.LIMPS, flight.DOWN, 'idle', 'spool'], str(got))


def test_nothing_but_their_step_keeps_a_sides_blades_apart(report):
    """Led by their motors' position sensors a side's two keep step; a sensor stuck, the drive's observer has the count, and they keep it still. Let out of step, or one's belt gone, blade meets blade."""
    from machine.aircraft import heliquad_form
    report.check("one place of a motor is one place of its rotor's blades", heliquad_form.solved() == 1, '%d' % heliquad_form.solved())
    stuck = _broken('sensor', STUCK_S)
    report.check('a position sensor stuck: the count leads on, in step', stuck['broke'] is not None and not stuck['hit'] and stuck['apart'] < PARTED_DEG, str(stuck))
    for what in ('belt', 'step'):
        got = _broken(what)
        report.check('%s: blade meets blade, and the craft falls' % {'belt': 'a belt gone', 'step': 'let out of step'}[what], got['hit'] == 'blades', str(got))


ROSTER = (test_four_boards_fly_the_show_and_the_course, test_a_rotor_broken_by_its_key_is_flown_home_on_three, test_nothing_but_their_step_keeps_a_sides_blades_apart)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
