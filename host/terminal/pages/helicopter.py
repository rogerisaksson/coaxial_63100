"""HELICOPTER: one coaxial board flying our own 700 class 3D machine, tail on a belt, stunts and gates."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'HELICOPTER 3D FLYING', 'E', '3D helicopter, collective stunts and gates'
#: The page's place in the menu, and its name.
ORDER, NAME = 67, 'helicopter'
#: The helicopter's flight - its craft and how it is flown, by module - as the front page's hover keeps it ready.
FLIGHT = ('machine.aircraft.heli700', 'terminal.views.heli700.flight')
#: The control system its page lays, that craft's, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = FLIGHT[0].rpartition('.')[2]


def run(args, name):
    from terminal.views import show_heli700
    return call(show_heli700.main, common(args, fusta=True))
