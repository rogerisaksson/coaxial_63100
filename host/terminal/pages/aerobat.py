"""AIRCRAFT XE AEROBATICS: one coaxial board flying a 3D monoplane through stunts and gates."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'AIRCRAFT XE AEROBATICS', 'P', '3D aerobatic monoplane, prop-hang stunts and gates'
#: The page's place in the menu, and its name.
ORDER, NAME = 69, 'aerobat'
#: The control system its page lays, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = 'aerobat'
#: The aerobat's flight - its craft and how it is flown, by module - as the front page's hover keeps it ready.
FLIGHT = ('machine.aircraft.aerobat', 'terminal.views.aerobat.flight')


def run(args, name):
    from terminal.views import show_aerobat
    extra = ['--fusta', args.fusta] if getattr(args, 'fusta', None) else []
    return call(show_aerobat.main, common(args) + extra)
