"""ORNITHOPTER: two coaxial boards flying a 4-wing Dune ornithopter through stunts and gates."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'ORNITHOPTER DUNE FLYING', 'O', '4-wing Dune ornithopter, wing-fold dives and gates'
#: The page's place in the menu, and its name.
ORDER, NAME = 68, 'ornithopter'
#: The control system its page lays, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = 'ornithopter'
#: The ornithopter's flight - its craft and how it is flown, by module - as the front page's hover keeps it ready.
FLIGHT = ('machine.aircraft.ornithopter', 'terminal.views.ornithopter.flight')


def run(args, name):
    from terminal.views import show_ornithopter
    extra = ['--fusta', args.fusta] if getattr(args, 'fusta', None) else []
    return call(show_ornithopter.main, common(args) + extra)
