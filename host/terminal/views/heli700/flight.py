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
from terminal.views.quad import drives, flight as qflight, flying
from terminal.views.quad.flight import reset

#: The 63100 drive by name, as the airframe states it (`heli700.DRIVES`): the head's on the mast and, on its belt, the tail's.
ROTORS = tuple(name for name, _model in heli700.DRIVES)
#: What each turns, as the page's LINKING counts them: a rotor.
KIND = hflight.KIND
#: The page's flights: the 3D routine first, its blades down the runway after its sweep, wide and fast past the spectator, and round its pad before its last climb, then the course.
CARD = scraped.on_pad(wide.opened(sweep.opened(heli700.CARD, heli700.SWEEP))) + heli700.COURSE_CARD
#: What of its own pack each is begun on, over its reserve: a fresh one (`helicopter.flight.FRESH`); the show takes 0.202 of it, the laps 0.066.
NEEDS = hflight.NEEDS
#: What the page calls its way down with no tail rotor, and it down after that; mended so much later, s.
LIMPS, DOWN, MENDED_S = 'no tail rotor', 'brought down', 6.0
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
    flight.update(breaks=None, down=0.0)
    return flight


def _broken(sky, flight):
    """What was asked to break, broken now that it flies."""
    whole = flight['wreck'] is None and sky.lost is None
    now = sky.state(False)
    if flight['breaks'] and whole and now['h'] > OFF_M and float(now['turn'][1][1]) > STANDS:
        sky.lose(flight['breaks'])
        flight['breaks'] = None
    flight['breaks'] = flight['breaks'] if whole else None


def _limped(rotors, sky, route, law, flight, clock, dt):
    """A craft with no tail its `dt` s: down on its head alone, and its motor let go there."""
    lame = flight['core'].tail.down
    if not lame.done:
        drives.pulled(rotors[0], lame.torque)
        flown(rotors, sky, flight['core'], law, flight['row'], flight, dt)
        return LIMPS
    flight['down'] += dt
    if flight['down'] < MENDED_S:
        qflight.fallen(rotors, sky, flight, dt)
    else:
        flying.mended(rotors, sky, route, law, flight, clock, begun=begun)
    return DOWN


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the flight by `dt` s from `clock` in steps of `STEP_S`."""
    return qflight.passed(rotors, sky, route, law, flight, clock, dt, step_fn=step)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the flight."""
    _broken(sky, flight)
    rotors[0].update(own=(rotors[0]['w'], rotors[0]['angle']), gone=sky.lost)
    whole = flight['core'].tail.down is None or flight['wreck'] is not None or sky.state(False)['hit']
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=heli700) if whole else _limped(rotors, sky, route, law, flight, clock, dt)


def begun(law, flight):
    """Reset `law` and its `Core` back to the pad."""
    hflight.begun(law, flight, heli700)
    flight['down'] = 0.0


def flown(rotors, sky, core, law, row, flight, dt):
    """Step its drive, `heli700.Core`, and `heli700.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=heli700)


HELI_REEXPORTS = (reset,)
