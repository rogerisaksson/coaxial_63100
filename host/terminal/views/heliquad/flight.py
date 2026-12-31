"""The HELIQUAD page's flight: its four boards armed, each on its own motor and belt.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # one of the four boards
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies (`machine.aircraft.heliquad`), its rotors' names the drives' (`ROTORS`). The motors turn twice
a rotor's turn: a drive's speed is told by its motor, the picture's rotor by the belt. Each side's two are held in step (`shaft.Shaft`).
"""
from machine.aircraft import compile as aircraft_compile, heliquad
from terminal.views.helicopter import flight as hflight
from terminal.views.heliquad import shaft, wreck
from terminal.views.quad import flight as qflight
from terminal.views.quad.flight import KIND, reset

#: The heliquad's drives by name, as its airframe states them (`heliquad.DRIVES`).
ROTORS = tuple(name for name, _model in heliquad.DRIVES)
#: The page's flights, its show and then two laps of the course, and what of its pack each takes (`quad.flight.NEEDS`).
CARD = heliquad.CARD + heliquad.COURSE_CARD
NEEDS = (0.18, 0.08)


def arm(rig, **kw):
    """A stand-in board armed (`quad.flight.arm`) under its rotor's load by the belt, on the heliquad's own motor."""
    rotor_m = kw.pop('rotor_m', heliquad.ROTOR)
    kw.setdefault('speed_hz', shaft.LOOP_HZ)
    kw.setdefault('slews', shaft.SLEWS)
    return hflight.geared(qflight.arm(rig, rotor_m=rotor_m, profile=aircraft_compile.motor_of('heliquad'), **kw))


def fresh():
    """The heliquad flights' own before the first: its rotors on two shafts, a side's two on each, and each breaking by itself where it strikes."""
    flight = hflight.fresh(heliquad, NEEDS)
    flight.update(shaft=shaft.Shaft(), whipped=wreck.whipped)
    return flight


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the heliquad's flight by `dt` s from `clock` in steps of `STEP_S`."""
    return hflight.passed(rotors, sky, route, law, flight, clock, dt, craft=heliquad)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the heliquad's flight."""
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=heliquad)


def begun(law, flight):
    """Reset `law` and the heliquad's 3D `Core` back to the spot."""
    hflight.begun(law, flight, heliquad)


def flown(rotors, sky, core, law, row, flight, dt):
    """Step the four drives, `heliquad.Core` and `heliquad.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=heliquad)


EXPORTED = (KIND, reset)
