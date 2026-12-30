"""The HELICOPTER page's flight: the 700 class one's board armed, its 3D figures and the course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # its one board, MAIN
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies: the 3D routine (`machine.aircraft.heli700`), its sweep and its runs down the runway, its 63100 drive and that one's thermal observer
warmed on it, then the 16-gate course (`machine.aircraft.course`). The loop is the helicopters' (`terminal.views.helicopter.flight`).
"""
from typing import Any

from machine.aircraft import compile as aircraft_compile, flightpack, heli700, pull, sweep
from machine.aircraft.heli700 import scraped, wide
from terminal.views.helicopter import flight as hflight
from terminal.views.quad import flight as qflight
from terminal.views.quad.flight import observers, reset, struck

#: The 63100 drive by name, as the airframe states it (`heli700.DRIVES`): the head's on the mast and, on its belt, the tail's.
ROTORS = tuple(name for name, _model in heli700.DRIVES)
#: What each turns, as the page's LINKING counts them: a rotor.
KIND = hflight.KIND
#: The page's flights: the 3D routine first, its blades down the runway after its sweep, wide and fast past the spectator, and round its pad before its
#: last climb, then the course.
CARD = scraped.on_pad(wide.opened(sweep.opened(heli700.CARD, heli700.SWEEP))) + heli700.COURSE_CARD
#: What of its own pack each is begun on, over its reserve: a fresh one (`helicopter.flight.FRESH`); the show takes 0.202 of it, the laps 0.066.
NEEDS = hflight.NEEDS


def _none():
    """No speed of a propeller's on its own motor."""
    return 0.0


def arm(rig, slot=0, **kw):
    """A stand-in board armed (`quad.flight.arm`) on its own motor under its drive's (`slot`) inertia and drag."""
    rotor_m = kw.pop('rotor_m', heli700.DRIVE_ROTORS[slot])
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    rotor = qflight.arm(rig, rotor_m=rotor_m, profile=aircraft_compile.motor_of('heli700'), **kw)
    # Geared, its motor's speed tells no wash: 22 500 rpm read as 97 m/s over its board. The disc's is told with its airspeed (`Sky.wash`).
    rotor['washes'] = 0.0
    own: Any = rotor['rig']
    own.board.thermal.speed_of = _none
    return rotor


def fresh():
    """What its flights have of their own before the first."""
    return hflight.fresh(heli700, NEEDS, heli700.lifted(pull.ceiling(flightpack.open_volts(1.0, heli700.PACK), heli700.CLAMP_A, heli700.ROTOR)))


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the flight by `dt` s from `clock` in steps of `STEP_S`."""
    return hflight.passed(rotors, sky, route, law, flight, clock, dt, craft=heli700)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the flight."""
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=heli700)


def begun(law, flight):
    """Reset `law` and its `Core` back to the pad."""
    hflight.begun(law, flight, heli700)


def flown(rotors, sky, core, law, row, flight, dt):
    """Step its drive, `heli700.Core`, and `heli700.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=heli700)


HELI_REEXPORTS = (observers, reset, struck)
