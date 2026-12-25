#!/usr/bin/env python3
"""The robot down onto the floor, sat up on it to scoot, and up off it however it lies."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from floor_entry_kit import test_the_robot_lets_itself_down_onto_the_floor
from floor_exit_kit import (test_a_phase_ends_by_how_the_robot_lies,
                            test_fallen_the_robot_gets_up_where_it_lies,
                            test_how_the_robot_lies_and_leans_is_its_pelvis_own,
                            test_sat_on_the_floor_it_lets_itself_down_and_rises,
                            test_the_robot_knows_its_side_with_more_room,
                            test_the_robot_rises_off_the_floor_however_it_lies)
from floor_sit_kit import test_the_robot_sits_up_on_the_floor_to_scoot

ROSTER = (test_the_robot_rises_off_the_floor_however_it_lies, test_the_robot_knows_its_side_with_more_room,
          test_sat_on_the_floor_it_lets_itself_down_and_rises,
          test_fallen_the_robot_gets_up_where_it_lies, test_the_robot_lets_itself_down_onto_the_floor,
          test_the_robot_sits_up_on_the_floor_to_scoot,
          test_a_phase_ends_by_how_the_robot_lies,
          test_how_the_robot_lies_and_leans_is_its_pelvis_own)


def main(argv=None):
    """Run every test, or those named on the command line."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
