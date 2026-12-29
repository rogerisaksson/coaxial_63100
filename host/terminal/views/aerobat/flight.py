"""The AEROBAT page's flight: its PROP 63100 board armed, 3D monoplane stunts and course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # the PROP board
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies: the unlimited 3D aerobatic monoplane routine (`machine.aircraft.aerobat`),
the aerobat's one 63100 drive (`PROP`, driving the single tractor propeller) and its thermal observer
warmed on it, then its airfield's gate course (`machine.aircraft.airfield`).
"""
from machine.aircraft import aerobat, airfield, compile as aircraft_compile
from terminal.views.helicopter import flight as hflight
from terminal.views.quad import flight as qflight
from terminal.views.quad.flight import observers, reset, struck

#: The aerobat's 63100 drives by name, as its airframe states them (`aerobat.DRIVES`).
ROTORS = tuple(name for name, _model in aerobat.DRIVES)
#: What each is, as the page's LINKING counts them.
KIND = 'drive'

#: The page's flights: the 3D aerobat routine, then two laps of the aerobat's airfield's course.
CARD, FIELD = aerobat.CARD + airfield.CARD, airfield
#: What of its pack each takes (`quad.flight.NEEDS`): by flight 0.33 and 0.25, and a tenth over.
NEEDS = (0.37, 0.28)


def arm(rig, **kw):
    """A stand-in board armed (`quad.flight.arm`) under the tractor propeller's load: its inertia
    and its drag on the drive's model and its speed's loop."""
    rotor_m = kw.pop('rotor_m', aerobat.ROTOR)
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    return qflight.arm(rig, rotor_m=rotor_m, profile=aircraft_compile.motor_of('aerobat'), **kw)


def fresh():
    """The aerobat flights' own before the first."""
    return hflight.fresh(aerobat, NEEDS)


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the aerobat flight by `dt` s from `clock` in steps of `STEP_S`."""
    return hflight.passed(rotors, sky, route, law, flight, clock, dt, craft=aerobat)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the aerobat flight."""
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=aerobat)


def begun(law, flight):
    """Reset `law` and the aerobat's 3D `Core` back to the runway."""
    hflight.begun(law, flight, aerobat)


def flown(rotors, sky, core, law, row, flight, dt):
    """Step the `PROP` 63100 drive, `aerobat.Core`, and `aerobat.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=aerobat)


AERO_REEXPORTS = (observers, reset, struck)
