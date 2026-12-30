"""HELIQUAD: four coaxial boards in one hull, four rotors of variable pitch, flown either way up.

The quad of fixed propellers flies from its own view beside it: `terminal/views/show_quad.py`.
"""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'QUAD 3D FLYING', 'D', 'four rotors of variable pitch, either way up'
#: The page's place in the menu, and its name.
ORDER, NAME = 66, 'heliquad'
#: The control system its page lays, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = 'heliquad'
#: The heliquad's flight - its craft and how it is flown, by module - as the front page's hover keeps it ready.
FLIGHT = ('machine.aircraft.heliquad', 'terminal.views.heliquad.flight')


def run(args, name):
    from terminal.views import show_heliquad
    return call(show_heliquad.main, common(args, fusta=True))
