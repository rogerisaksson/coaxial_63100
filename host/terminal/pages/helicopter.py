"""HELICOPTER: one coaxial board flying a 3D helicopter, the tail on a belt, through stunts and gates."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'HELICOPTER 3D FLYING', 'E', '3D helicopter, collective stunts and gates'
#: The page's place in the menu, and its name.
ORDER, NAME = 67, 'helicopter'
#: The control system its page lays, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = 'helicopter'
#: The helicopter's flight - its craft and how it is flown, by module - as the front page's hover keeps it ready.
FLIGHT = ('machine.aircraft.helicopter', 'terminal.views.helicopter.flight')


def run(args, name):
    from terminal.views import show_helicopter
    extra = ['--fusta', args.fusta] if getattr(args, 'fusta', None) else []
    return call(show_helicopter.main, common(args) + extra)
