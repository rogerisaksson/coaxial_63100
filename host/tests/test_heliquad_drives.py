"""The heliquad's flights on four stand-in boards: its drives hold their speed, a side's rotors step."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: The airs its card is flown in, once each: a kind of `weather` and a seed, none the still one; how long it may take at the most, s; a pass, s.
AIRS, LONGEST_S, PASS_S = ((None, 0), ('turbulent', 1), ('gusty', 1)), 110.0, 0.02
#: How far a side's rotors may part, deg: their blades meet from eighty; the slowest a motor may sink to, a share of its speed.
PARTED_DEG, SINKS = 60.0, 0.85


def _flown(air, seed, figures):
    """(how far a side's rotors part at the most, deg, and in which of the `figures`; the slowest motor's speed in them, a share; crashes; the stages flown) of the page's card on four
    boards: its show, and two laps of the course on motors warm from that."""
    from coaxial import Coaxial63100
    from machine.aircraft import aerobatics, aerokin, grounds, heliquad, senses, weather
    from machine.rig.modes import SIMULATED
    from terminal.views.heliquad import flight
    rotors = [flight.arm(Coaxial63100(execution_mode=SIMULATED).open()) for _ in flight.ROTORS]
    sky = heliquad.Sky(grounds.world())
    route, law, flown = aerobatics.routine(flight.CARD), aerokin.stood(sky, flight.CARD[0][1]), flight.fresh()
    flown['air'], flown['eyes'] = (weather.air(seed, air), senses.eyes(seed)) if air else (None, None)
    clock, worst, slowest, names = 0.0, (0.0, ''), math.inf, []
    try:
        while clock < LONGEST_S and names.count('land') < 2 and not flown['crashes']:
            for clock, _frame in flight.passed(rotors, sky, route, law, flown, clock, PASS_S):
                names += [flown['stage']] if flown['stage'] not in names[-1:] else []
                if flown['stage'] not in figures:                       # before them the motors come to their speed, after them they land
                    continue
                worst = max(worst, (math.degrees(flown['shaft'].parted(rotors)), flown['stage']))
                slowest = min(slowest, min(rotor['w'] for rotor in rotors))
    finally:
        for rotor in rotors:
            rotor['rig'].board.drive.off()
            rotor['rig'].gates.off()
            rotor['rig'].close()
    return worst, slowest / heliquad.airframe.GOV_RAD_S, flown['crashes'], names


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


ROSTER = (test_four_boards_fly_the_show_and_the_course,)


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
