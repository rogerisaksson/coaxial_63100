"""SHAFT ANGLE: the magnet and the air gap, on a protractor."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'SHAFT ANGLE', 'A', 'motor axle rotation position'
#: The page's place in the menu, and its name.
ORDER, NAME = 30, 'angle'


def run(args, name):
    from terminal.views import show_angle
    return call(show_angle.main, common(args))
