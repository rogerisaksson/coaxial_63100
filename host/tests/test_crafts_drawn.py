"""The crafts drawn of primitives, held still: nothing goes through the frame, the feet are lowest."""
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: How far a quad's propellers are let down through its arms, m, to see that told.
SUNK_M = 0.03


def test_each_craft_moves_clear_of_itself_and_stands_on_its_feet(report):
    """Blades, wings and surfaces through their whole ways, the frame's lowest its feet, a quad's arms under its rotors at their most (`tools.render.crafts_drawn`)."""
    from tools.render import crafts_drawn
    for name in crafts_drawn.CRAFTS:
        wrong = crafts_drawn.faults(name)
        report.check('the %s: nothing found wrong as it is drawn' % name, wrong == [], '; '.join(wrong))


def test_a_propeller_through_an_arm_is_told(report):
    """The quad's propellers let down into its arms: told, by what they go through."""
    from coaxial.graphics import quadcopter
    from tools.render import crafts_drawn
    was = quadcopter.BLADES_UP_M
    quadcopter.BLADES_UP_M = was - SUNK_M
    try:
        wrong = crafts_drawn.faults('quad')
    finally:
        quadcopter.BLADES_UP_M = was
    report.check('a propeller that goes through an arm is told', any(line.startswith('prop goes through') for line in wrong), '; '.join(wrong))


ROSTER = (test_each_craft_moves_clear_of_itself_and_stands_on_its_feet, test_a_propeller_through_an_arm_is_told)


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
