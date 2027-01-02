"""The HELICOPTER page's flight: the 700 class one's board armed, its 3D figures and the course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # its one board, MAIN
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...
    sky.lose(TAIL)                                                 # its tail rotor gone as it flies
"""
from machine.aircraft import compile as aircraft_compile, flightpack, heli700, pull, sweep
from machine.aircraft.heli700 import scraped, wide
from machine.aircraft.heli700.sky import TAIL
from terminal.views.helicopter import flight as hflight
from terminal.views.quad import drives, flight as qflight, lamed
from terminal.views.quad.flight import reset

#: The 63100 drive by name, as the airframe states it (`heli700.DRIVES`): the head's on the mast and, on its belt, the tail's.
ROTORS = tuple(name for name, _model in heli700.DRIVES)
#: What each turns, as the page's LINKING counts them: a rotor.
KIND = hflight.KIND
#: The page's flights: the 3D routine first, its blades down the runway after its sweep, wide and fast past the spectator, and round its pad before its last climb, then the course.
CARD = scraped.on_pad(wide.opened(sweep.opened(heli700.CARD, heli700.SWEEP))) + heli700.COURSE_CARD
#: What of its own pack each is begun on, over its reserve: a fresh one (`helicopter.flight.FRESH`); the show takes 0.202 of it, the laps 0.066.
NEEDS = hflight.NEEDS
#: What a key may break (`flying.Flight.apply`), from how high, m, and how far upright, a share.
BREAKS, OFF_M, STANDS = (TAIL,), 2.0, 0.5


def arm(rig, slot=0, **kw):
    """A stand-in board armed (`quad.flight.arm`) on its own motor under its drive's inertia and drag."""
    rotor_m = kw.pop('rotor_m', heli700.DRIVE_ROTORS[slot])
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    return hflight.geared(qflight.arm(rig, rotor_m=rotor_m, profile=aircraft_compile.motor_of('heli700'), **kw))


def fresh():
    """What its flights have of their own before the first."""
    flight = hflight.fresh(heli700, NEEDS, heli700.lifted(pull.ceiling(flightpack.open_volts(1.0, heli700.PACK), heli700.CLAMP_A, heli700.ROTOR)))
    flight.update(lamed.fresh())
    return flight


def _led(rotors, lame):
    """A motor led by the torque that is its helicopter's rudder now."""
    drives.pulled(rotors[0], lame.torque)


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the flight by `dt` s from `clock` in steps of `STEP_S`."""
    return qflight.passed(rotors, sky, route, law, flight, clock, dt, step_fn=step)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the flight."""
    lamed.broken(sky, flight, sky.lose, lost=sky.lost, off_m=OFF_M, stands=STANDS)
    rotors[0].update(own=(rotors[0]['w'], rotors[0]['angle']), gone=sky.lost)
    if lamed.limps(sky, flight):
        return WAY.on(rotors, sky, route, law, flight, clock, dt)
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=heli700)


def begun(law, flight):
    """Reset `law` and its `Core` back to the pad."""
    hflight.begun(law, flight, heli700)
    flight['down'] = 0.0


def flown(rotors, sky, core, law, row, flight, dt):
    """Step its drive, `heli700.Core`, and `heli700.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=heli700)


#: What the page calls its way down with no tail rotor, and it down after that.
WAY = lamed.Way('no tail rotor', 'brought down', flown=flown, begun=begun, leads=_led)
HELI_REEXPORTS = (reset,)
