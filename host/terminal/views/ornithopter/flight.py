"""The ORNITHOPTER page's flight: FORE and AFT 63100 boards armed, Dune stunts and the course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # FORE and AFT wing boards
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies: the Dune 4-wing ornithopter routine (`machine.aircraft.ornithopter`), the
ornithopter's two 63100 drives (`FORE` and `AFT` flapping the fore and aft wing pairs) and their thermal
observers warmed on it, then the 16-gate course (`machine.aircraft.course`).
"""
from machine.aircraft import ornithopter, sweep
from terminal.views.helicopter import flight as hflight
from terminal.views.quad import flight as qflight
from terminal.views.quad.flight import observers, reset, struck

#: The ornithopter's 63100 wing drives by name, as its airframe states them (`ornithopter.DRIVES`).
ROTORS = tuple(name for name, _model in ornithopter.DRIVES)
#: What each is, as the page's LINKING counts them.
KIND = 'wing drive'

#: The page's flights: the Dune ornithopter routine first, then the 16-gate race course.
CARD = sweep.opened(ornithopter.CARD, *ornithopter.SWEEP) + ornithopter.COURSE_CARD
#: What of its pack each takes (`quad.flight.NEEDS`): by flight 0.53 and 0.43, and a tenth over.
NEEDS = (0.58, 0.47)


def arm(rig, **kw):
    """A stand-in board armed (`quad.flight.arm`) under one flapping wing pair's reflected inertia
    and drag on the drive's model and speed loop."""
    rotor_m = kw.pop('rotor_m', ornithopter.ROTOR)
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    return qflight.arm(rig, rotor_m=rotor_m, **kw)


def fresh():
    """The ornithopter flights' own before the first."""
    return hflight.fresh(ornithopter, NEEDS)


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the ornithopter flight by `dt` s from `clock` in steps of `STEP_S`."""
    return hflight.passed(rotors, sky, route, law, flight, clock, dt, craft=ornithopter)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the ornithopter flight."""
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=ornithopter)


def begun(law, flight):
    """Reset `law` and the ornithopter's 3D `Core` back to the desert floor."""
    hflight.begun(law, flight, ornithopter)


def flown(rotors, sky, core, law, row, flight, dt):
    """Step the `FORE` and `AFT` 63100 drives, `ornithopter.Core`, and `ornithopter.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=ornithopter)


ORNI_REEXPORTS = (observers, reset, struck)
