"""The HELIQUAD page's flight: its four boards armed, each on its own motor and belt.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # one of the four boards
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...
    lose(rotors, sky, 'belt', 2)                                   # a part of a rotor gone as it flies (`heliquad.heads.LOST`), or a motor's position 'sensor' stuck

`CARD` is what the page flies (`machine.aircraft.heliquad`), its rotors' names the drives' (`ROTORS`). The motors turn twice
a rotor's turn: a drive's speed is told by its motor, the picture's rotor by the belt. Each side's two are held in step (`shaft.Shaft`).
Nothing else does: switched off ('synced'), or one's belt gone, their blades meet (`heliquad.Sky.rounds`), break, and the craft falls.
A rotor's rod, blades or drive lost, nobody tells the craft: once its law knows (`heliquad.watched`) the card waits while it goes home on three (`heliquad.limp`), stands there and is mended.
"""
from machine.aircraft import compile as aircraft_compile, heliquad
from machine.aircraft.heliquad import heads
from terminal.views.helicopter import flight as hflight
from terminal.views.heliquad import shaft, wreck
from terminal.views.quad import drives, flight as qflight, flying
from terminal.views.quad.flight import KIND, reset
from tools.cores.stand import ANGLE_WRAP

#: The heliquad's drives by name, as its airframe states them (`heliquad.DRIVES`).
ROTORS = tuple(name for name, _model in heliquad.DRIVES)
#: The page's flights, its show and then two laps of the course, and what of its pack each takes (`quad.flight.NEEDS`).
CARD = heliquad.CARD + heliquad.COURSE_CARD
NEEDS = (0.18, 0.08)
#: What the page calls a flight home on three rotors, and the craft down after it, its rotors let go; it is mended so much later, s.
LIMPS, DOWN, MENDED_S = 'limping home', 'down on three', 6.0
#: What a key may break (`flying.Flight.apply`), and how high the craft has to be for that, m: asked on its pad, it breaks as it is off.
SENSOR, OFF_M = 'sensor', 1.5
BREAKS = ('drive', 'blades', 'rod', 'belt', SENSOR)
#: What leaves a motor with nothing to turn; a drive is lost as its board drops it: tripped by the first amps past so few, A.
BARE, TRIPS_A = ('belt', 'blades'), 0.005


def arm(rig, **kw):
    """A stand-in board armed (`quad.flight.arm`) under its rotor's load by the belt, on the heliquad's own motor."""
    rotor_m = kw.pop('rotor_m', heliquad.ROTOR)
    kw.setdefault('speed_hz', shaft.LOOP_HZ)
    kw.setdefault('slews', shaft.SLEWS)
    return hflight.geared(qflight.arm(rig, rotor_m=rotor_m, profile=aircraft_compile.motor_of('heliquad'), **kw))


def fresh():
    """The heliquad flights' own before the first: its rotors on two shafts, a side's two on each, and each breaking by itself where it strikes."""
    flight = hflight.fresh(heliquad, NEEDS)
    flight.update(shaft=shaft.Shaft(), whipped=wreck.whipped, lost=[None] * len(ROTORS), down=0.0, breaks=None, synced=True)
    return flight


def lose(rotors, sky, what, k):
    """The part `what` (`heads.LOST`) of the rotor `k` lost now, as it flies; or its motor's position sensor stuck where it reads."""
    if what == SENSOR:
        rotors[k]['stuck'] = rotors[k].get('placed', (0.0,))[0]
    else:
        sky.lose(what, k)


def _broken(rotors, sky, flight, clock):
    """What was asked to break (`flight`'s 'breaks'), broken now that it flies, on the rotor the `clock` happens to have. A craft that has lost something loses no more; a sensor that stuck is
    changed as it stands on its pad."""
    whole = flight['wreck'] is None and not any(sky.heads.lost)
    if flight['breaks'] and whole and sky.state(False)['h'] > OFF_M:
        lose(rotors, sky, flight['breaks'], int(round(clock / qflight.STEP_S)) % len(ROTORS))
        flight['breaks'] = None
    flight['breaks'] = flight['breaks'] if whole else None
    for rotor in rotors if drives.standing(rotors) else ():
        rotor.pop('stuck', None)


def _nothing():
    """A board whose stage is as it was."""


def _told(rotors, sky):
    """Each rotor's own turning, for the page: how fast and how far round its blades are, as their motor's, and what is 'gone' of it."""
    own = sky.whirls if sky.heads.crippled else [rotor['w'] for rotor in rotors]
    for rotor, w, slip, gone in zip(rotors, own, sky.heads.slipped, sky.heads.lost):
        rotor.update(own=(w, (rotor['angle'] + slip) % ANGLE_WRAP), gone=gone or (SENSOR if 'stuck' in rotor else None))


def _borne(rotors, sky, flight):
    """Each motor with what turns with it yet - a rotor off its belt is no more its own, nor blades that are gone -, a lost drive's board tripped, one that is whole again on."""
    was, flight['lost'] = flight['lost'], list(sky.heads.lost)
    for rotor, had, what in ((rotor, *pair) for rotor, *pair in zip(rotors, was, flight['lost']) if pair[0] != pair[1]):
        rig = rotor['rig']
        rig.board.drive.model.configure(j=heliquad.ROTOR.j - heads.TURNS * (what in BARE))
        rig.board.drive.configure(drv_i_trip=TRIPS_A if what == 'drive' else qflight.I_TRIP)
        {'drive': rig.gates.on}.get(had, _nothing)()


def _limped(rotors, sky, route, law, flight, clock, dt):
    """A crippled craft's `dt` s: home, a motor with nothing to turn let go; down, its rotors let go too; whole on its spot MENDED_S later."""
    lame = flight['core'].lame
    if lame.what in BARE:
        drives.freed(rotors[lame.k])
    if not lame.done:
        flown(rotors, sky, flight['core'], law, flight['row'], flight, dt)
        return LIMPS
    flight['down'] += dt
    flight['shaft'].let_go()
    if flight['down'] < MENDED_S:
        qflight.fallen(rotors, sky, flight, dt)
    else:
        flying.mended(rotors, sky, route, law, flight, clock, begun=begun)
    return DOWN


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the heliquad's flight by `dt` s from `clock` in steps of `STEP_S`."""
    return qflight.passed(rotors, sky, route, law, flight, clock, dt, step_fn=step)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the heliquad's flight."""
    sky.knocked = 0.0
    _broken(rotors, sky, flight, clock)
    _borne(rotors, sky, flight)
    whole = flight['core'].lame is None or flight['wreck'] is not None or sky.state(False)['hit']
    flight['shaft'].on = flight['synced']
    said = hflight.step(rotors, sky, route, law, flight, clock, dt, craft=heliquad) if whole else _limped(rotors, sky, route, law, flight, clock, dt)
    sky.rounds([rotor['angle'] for rotor in rotors])
    _told(rotors, sky)
    return said


def begun(law, flight):
    """Reset `law` and the heliquad's 3D `Core` back to the spot."""
    hflight.begun(law, flight, heliquad)
    flight['down'] = 0.0


def flown(rotors, sky, core, law, row, flight, dt):
    """Step the four drives, `heliquad.Core` and `heliquad.Sky`."""
    return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=heliquad)


EXPORTED = (KIND, reset)
