"""QUAD: four coaxial boards lifting a frame, full tilt into the sky and a stop over the pad."""
from terminal.loader import call, common

HEADLINE, KEY, WHAT = 'QUAD ACRO FLYING', 'D', 'four rotors, full tilt and back'
#: The page's place in the menu, and its name.
ORDER, NAME = 66, 'quad'
#: The control system its page lays, compiled behind the front page while it is behind (`terminal.compiling`).
COMPILED = 'quad'
#: The quad's flight - its craft and how it is flown, by module - as the front page's hover keeps it ready.
FLIGHT = ('machine.aircraft.quad', 'terminal.views.quad.flight')


def run(args, name):
    from terminal.views import show_quad
    return call(show_quad.main, common(args, fusta=True))
