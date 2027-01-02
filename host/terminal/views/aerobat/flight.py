"""The AEROBAT page's flight: its PROP 63100 board armed, 3D monoplane stunts and course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # the PROP board
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies: the unlimited 3D aerobatic monoplane routine (`machine.aircraft.aerobat`),
the aerobat's one 63100 drive (`PROP`, driving the single tractor propeller) and its thermal observer
warmed on it, then its airfield's gate course (`machine.aircraft.airfield`).
"""
import functools
import math

from machine.aircraft import aerobat, airfield, compile as aircraft_compile, opening, repertoire, senses
from machine.aircraft.aerobat.torn import WING
from terminal.views.helicopter import flight as hflight
from terminal.views.quad import drives, flight as qflight, lamed
from terminal.views.quad.flight import reset

#: The aerobat's 63100 drives by name, as its airframe states them (`aerobat.DRIVES`).
ROTORS = tuple(name for name, _model in aerobat.DRIVES)
#: What each is, as the page's LINKING counts them.
KIND = 'drive'

#: The page's flights: the 3D aerobat routine, then two laps of the aerobat's airfield's course.
CARD, FIELD = aerobat.CARD + airfield.CARD, airfield
#: The aerobat's passes along the runway told by themselves (`machine.aircraft.repertoire`): (how far along the runway each begins, m, which way its nose is
#: there, up the runway or back, its rows of the show), from as high as the show's half turn before it leaves the aerobat, in gusts too (`skim`): lifted
#: for them it began its rolling harrier on 4.0 m for 2.5, dived for its line and struck, 3 flights of 6. The aerobat waits for a word on its wing,
#: round the runway (ROUNDS).
_NEAR, _FAR, ROUNDS = airfield.RUNWAY_ALONG[0], airfield.RUNWAY_ALONG[1], airfield.rounds
_UP, _BACK, _DASH = airfield.RUNWAY_RAD, airfield.RUNWAY_RAD + math.pi, ('dash', 'rifle-roll', 'wall-back')
_LOW = dict(facing=1.0, height=aerobat.STUNTS['box_turn']['height'], skim=1.0)
ALONE = {word: repertoire.strung(aerobat.CARD, dict(_LOW, **dict(zip('xz', airfield.placed(along, 0.0))), face=face), *rows)
         for word, (along, face, rows) in {
             'knife pass': (0.0, _UP, ('knife pass', 'wall')), 'rolling harrier': (opening.HARRIER_FROM_M, _BACK, ('rolling harrier', 'prop-hang')),
             'torque-roll': (_NEAR, _UP, ('prop-hang', 'torque-roll')), 'dash': (_FAR, _BACK, _DASH), 'rifle-roll': (_FAR, _BACK, _DASH),
             'inverted-harrier': (_NEAR, _UP, ('inverted-harrier', 'roll-out', 'wall'))}.items()}
#: What of its pack each takes (`quad.flight.NEEDS`): by flight 0.33 and 0.25, and a tenth over.
NEEDS = (0.37, 0.28)
#: What a key may break (`flying.Flight.apply`), and from how high, m: whichever way it points.
BREAKS, OFF_M, ANY_WAY = (WING,), 2.0, -1.0
#: What the ground holds a propeller by that has struck it, N m: it stops at once.
JAMS_NM = 50.0


def arm(rig, **kw):
    """A stand-in board armed (`quad.flight.arm`) under the tractor propeller's load: its inertia
    and its drag on the drive's model and its speed's loop."""
    rotor_m = kw.pop('rotor_m', aerobat.ROTOR)
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    return qflight.arm(rig, rotor_m=rotor_m, profile=aircraft_compile.motor_of('aerobat'), **kw)


def fresh():
    """The aerobat flights' own before the first."""
    flight = hflight.fresh(aerobat, NEEDS)
    flight.update(lamed.fresh())
    return flight


def passed(rotors, sky, route, law, flight, clock, dt):
    """Advance the aerobat flight by `dt` s from `clock` in steps of `STEP_S`."""
    return qflight.passed(rotors, sky, route, law, flight, clock, dt, step_fn=step)


def step(rotors, sky, route, law, flight, clock, dt):
    """One `dt` s step of the aerobat flight."""
    side = 1.0 - 2.0 * float(int(round(clock / qflight.STEP_S)) % 2)                # the one half or the other, as the clock has it
    lamed.broken(sky, flight, lambda what: sky.lose(what, side), lost=sky.stands, off_m=OFF_M, stands=ANY_WAY)
    if lamed.limps(sky, flight):
        return WAY.on(rotors, sky, route, law, flight, clock, dt)
    return hflight.step(rotors, sky, route, law, flight, clock, dt, craft=aerobat)


def begun(law, flight):
    """Reset `law` and the aerobat's 3D `Core` back to the runway."""
    hflight.begun(law, flight, aerobat)
    flight['down'] = 0.0


def flown(rotors, sky, core, law, row, flight, dt):
    """Step the `PROP` 63100 drive, `aerobat.Core`, and `aerobat.Sky`; its propeller stopped against the ground, the core and the sky alone."""
    if not sky.jammed:
        return hflight.flown(rotors, sky, core, law, row, flight, dt, craft=aerobat)
    out = core.step(law, row, senses.told(flight.get('eyes'), sky.state(False), dt), dt, flight['pull'])
    qflight.ran(rotors, sky, flight, dt, aerobat.COOLING, functools.partial(drives.fallen, rubs=JAMS_NM))
    sky.step((0.0, 0.0, *out.controls), dt, flight.get('air'), driven=True)
    flight['controls'] = out.controls
    return out


def _cut(rotors, lame):
    """A motor that carries nothing any more, once it is cut."""
    if lame.cut:
        drives.pulled(rotors[0], 0.0)


#: What the page calls its way home on half a wing, and it down after that.
WAY = lamed.Way('one wing', 'scraped in', flown=flown, begun=begun, leads=_cut)
AERO_REEXPORTS = (reset,)
