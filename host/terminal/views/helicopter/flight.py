"""The HELICOPTER page's flight: two stand-in boards armed, a pass of 3D stunts and the course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # MAIN and TAIL boards
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies: the 3D aerobatics routine (`machine.aircraft.helicopter`), the helicopter's two
63100 drives (`MAIN` on the mast and `TAIL` on the boom) and their thermal observers warmed on it, then
the 16-gate course (`machine.aircraft.course`).
"""
import functools
import math
from typing import Any

from coaxial.model import inverter
from machine.aircraft import aerobatics, aerokin, budget, course, flightpack, helicopter, pull, repertoire, senses, sweep, weather
from terminal.views.helicopter import wreck
from terminal.views.quad import drives, flight as qflight, flying
from terminal.views.quad.flight import CRASHED, TICK_S, lined, step_bus_and_heat, step_drives

#: The helicopter's 63100 drives by name, as its airframe states them (`helicopter.DRIVES`).
ROTORS = tuple(name for name, _model in helicopter.DRIVES)
#: What each turns, as the page's LINKING counts them: a rotor, as the quad's.
KIND = qflight.KIND
#: The rotors from rest again, as the quad's page puts them: the flight apart asks each craft's module for them.
reset = qflight.reset

#: The page's flights: the 3D helicopter routine first, its blades down the runway after its sweep, then the 16-gate course.
CARD = sweep.opened(helicopter.CARD, helicopter.SWEEP) + helicopter.COURSE_CARD
#: Each flight is begun on a fresh pack, changed on its pad after the last: what of its charge that has at the least, and over the reserve (`quad.flight.NEEDS`).
FRESH = 0.98
#: So far over where it stands a craft is off the floor, m; under so much it is on its wheels yet.
OFF_M, STANDS_M = 0.05, 0.01
NEEDS = (FRESH - flightpack.RESERVE,) * 2
#: A craft's controls as it stands, where it has none of its own for that.
LEVEL = (0.0, 0.0, 0.0, 0.0)


def arm(rig, slot=0, **kw):
    """A stand-in board armed (`quad.flight.arm`) under the helicopter's own drive's (`slot`) reflected
    inertia and drag: its main rotor's and, on the belt, its tail's."""
    rotor_m = kw.pop('rotor_m', helicopter.DRIVE_ROTORS[slot])
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    return qflight.arm(rig, rotor_m=rotor_m, **kw)


def _none():
    """No speed of a propeller's on its own motor."""
    return 0.0


def geared(rotor):
    """An armed `rotor` whose motor turns its load by a gear or a belt."""
    rotor['washes'] = 0.0
    own: Any = rotor['rig']
    own.board.thermal.speed_of = _none
    return rotor


def fresh(craft=helicopter, needs=NEEDS, top=None):
    """The craft's flights' own before the first."""
    cells = flightpack.pack(getattr(craft, 'PACK', None))
    top = craft.K_THRUST * craft.W_TOP ** 2 / craft.MASS_KG if top is None else top
    card = craft.CARD + course.CARD
    return {'stage': card[0][0], 'apex': 0.0, 'share': 1.0, 'over': 0.0, 'lap': None,
            'owed': 0.0, 'read': 0.0, 'core': craft.Core(), 'top': top, 'stands': budget.Stands(),
            'pull': aerokin.HEADROOM * min(craft.PULL_MAX, top), 'row': dict(aerobatics.DOWN),
            'controls': getattr(craft, 'AT_REST', LEVEL), 'stood': 0.0, 'cells': cells, 'needs': needs,
            'peak': {'watts': 0.0, 'low': cells['volts']}, 'hands': qflight.SWAPPED_S / qflight.SWAP_S,
            'air': weather.air(), 'eyes': senses.eyes(), 'wreck': None, 'crashes': 0, 'lets': 1.0, 'opens': False, 'lands': False}


def shell(flight, rotors, craft=helicopter, need=0.0):
    """`(have, spent, fit)` as the two boards' thermal envelopes and pack charge leave the
    craft now, for a flight that takes `need` of the pack (`quad.flight.fitness`)."""
    hold, clamp = min([pull.I_WEP] + [(r['budget'] or {}).get('hold_amps', pull.I_WEP) for r in rotors]), getattr(craft, 'CLAMP_A', pull.I_MAX)
    have = aerokin.HEADROOM * min(craft.PULL_MAX, getattr(craft, 'holds', functools.partial(_turned, craft, len(rotors)))(min(clamp, hold), flight['cells']['left']))
    flat, fit = qflight.fitness(flight, hold, need, clamp)
    return have, flat or have < aerokin.LEAST * craft.GRAVITY, fit


def _turned(craft, rotors, amps, left):
    """The pull, m/s^2, of a craft whose `rotors` are not governed."""
    return craft.lifted(pull.top(left, amps, getattr(craft, 'ROTOR', pull.ROTOR), rotors, pack=getattr(craft, 'PACK', None)))


def _planned(have, top, rotors, told, was_lined, craft):
    """(the pull a row has, what of it its line is planned on, its drives' whole then), m/s^2."""
    if not was_lined:
        have = getattr(craft, 'going', _whole)(have, math.hypot(float(told['vel'][0]), float(told['vel'][2])))
        return have, have, top
    bends = getattr(craft, 'bends', _whole)
    have, top = bends(have, rotors[0]['w']), bends(top, getattr(craft, 'GOV_RAD_S', rotors[0]['w']))
    return have, min(have, getattr(craft, 'course_sphere', _all)(have)), top


def _spun(flight, rotors, craft):
    """Whether its rotors are driven, and as fast as its craft leaves its pad on."""
    least = getattr(craft, 'spun', _unspun)(flight['cells']['left'])
    return all(r['run'] == drives.DRIVEN and r['w'] >= least for r in rotors)


def passed(rotors, sky, route, law, flight, clock, dt, *, craft=helicopter):
    """Advance the flight by `dt` s from `clock` in steps of `STEP_S`, yielding `(clock, frame)`
    after each step."""
    return qflight.passed(rotors, sky, route, law, flight, clock, dt,
                          step_fn=lambda r, s, rt, l, f, cl, d: step(r, s, rt, l, f, cl, d, craft=craft))


def step(rotors, sky, route, law, flight, clock, dt, *, craft=helicopter):
    """One `dt` s step of the flight: advance the card's figure, run the 3D controller and the
    two 63100 drives (`flown`), or handle crash and recovery."""
    frame = sky.state(False)
    need = qflight.coming(flight, route)
    have, spent, fit = shell(flight, rotors, craft, need)
    was_lined, was_on = lined(route), aerobatics.ground(route)
    sky.stand(was_lined)
    if flight.get('wreck') is None and frame['hit']:
        flight['wreck'] = {'what': frame['hit'], 'for': 0.0}
        flight['crashes'] += 1
    if flight.get('wreck') is not None:
        flying.wrecked(rotors, sky, route, law, flight, clock, dt, begun=functools.partial(begun, craft=craft), falls=flight.get('whipped', wreck.whipped) if sky.whips else None)
        return CRASHED
    told: Any = senses.told(flight.get('eyes'), frame)
    share = have / (aerokin.HEADROOM * flight['top'])
    have, sphere, top = _planned(have, flight['top'], rotors, told, was_lined, craft)
    route['seen'] = dict(aerokin.seen(law, told, dt, sphere, top), spent=spent, spares=min(1.0, share))
    figure = not was_lined and route['card'][route['row']][0] not in budget.PLAIN
    flight['stands'], holds = budget.weighed(flight['stands'], share, figure and hasattr(craft, 'SPARES_M'), qflight.words(law, spent, fit), getattr(craft, 'SPARES_M', 0.0), dt)
    was = route['card'][route['row']][0]
    name, row = aerobatics.fly(route, clock, holds, _spun(flight, rotors, craft), drives.standing(rotors))
    if name == repertoire.LIFT != was:
        flight.update(lets=float(not hasattr(craft, 'LIFTS_S')), opens=hasattr(craft, 'BRAKED'))       # a head's pitch alone is let in, a throttle opened on wheels
    if aerobatics.ground(route) != was_on:
        sky.stand(lined(route))
        flying.stood(sky, route, law, flight, functools.partial(begun, craft=craft))
        qflight.rested(rotors)
    flight.update(pull=have, share=share, row=budget.raised(row, flight['stands'].up), lands=name == repertoire.WAY_DOWN[-1])
    waits = aerobatics.waited(route)
    if qflight.readied(rotors, sky, flight, waits, dt, craft) or _braked(rotors, sky, law, flight, waits, dt, craft):
        flight.get('shaft', APART).let_go()
    else:
        flown(rotors, sky, flight['core'], law, row, flight, dt, craft=craft)
    if 'fit' in waits and not fit:
        return qflight.waiting(flight, need)
    return aerokin.FALL if name == 'burn' and law['doing'] == aerokin.FALL else name


def begun(law, flight, craft=helicopter):
    """Reset `law` and the craft's 3D `Core` back to the spot."""
    law.clear()
    law.update(aerokin.fresh())
    core = flight.get('core')
    if core is not None and hasattr(core, 'reset'):
        core.reset()
    else:
        core = craft.Core()
    flight.update(core=core, row=dict(aerobatics.DOWN),
                  controls=getattr(craft, 'AT_REST', LEVEL),
                  eyes=senses.eyes() if flight.get('eyes') else None)


def _braked(rotors, sky, law, flight, waits, dt, craft):
    """A craft held on its wheels `dt` s on, its drive run up (`craft.BRAKED`) where its card `waits` for that; its law stands there with it."""
    up = getattr(craft, 'BRAKED', None)
    if up is None or 'turning' not in waits:
        return False
    qflight.ran(rotors, sky, flight, dt, craft.COOLING, functools.partial(drives.run_up, up=up))
    sky.rests()
    flight['core'].step(law, flight['row'], senses.told(flight.get('eyes'), sky.state(False)), dt, flight['pull'])
    flight['controls'] = sky.controls = craft.AT_REST
    return True


def _all(have):
    """A line's on all there is."""
    return have


def _least(flight, craft, up):
    """The least a craft's drive is asked, rad/s, by what it was: no less as it opens up, `up` m off its wheels, or as it winds down to land."""
    flight['opens'] = flight['opens'] and up < STANDS_M
    down = TICK_S * (getattr(craft, 'WINDS_DOWN_RAD_S2', math.inf) if flight['lands'] else math.inf)
    return _all if flight['opens'] else lambda was: max(craft.IDLE_RAD_S, was - down)


def _softly(craft, up):
    """The most a craft's drive is run up by, rad/s^2 at a speed of it, its middle `up` m over the floor."""
    head, steady = getattr(craft, 'RUN_UP', None), getattr(craft, 'RUNS_UP_RAD_S2', math.inf)
    if (head is None and steady == math.inf) or up >= craft.SKID_M + craft.FOOT_M + OFF_M:
        return _unbound
    return head.quick if head else lambda _w: steady


def _let_in(flight, craft, dt):
    """How much of its pitch a head has `dt` s on, a share: all but as it lifts off its pad, `LIFTS_S` till then."""
    flight['lets'] = min(1.0, flight['lets'] + dt / craft.LIFTS_S) if flight['lets'] < 1.0 else 1.0
    return aerobatics.ease(flight['lets'])


def _unspun(_left):
    """No least speed of a rotor's but its being driven."""
    return -math.inf


def _unbound(_left):
    """No bound on a rotor's speed but its volts'."""
    return math.inf


def _whole(rotor, _load):
    """`rotor` at its whole drag, whatever it is loaded: one of a fixed pitch."""
    return rotor


class Apart:

    """Rotors with no shaft between them."""

    def caught(self, rotors):
        """Nothing is laid where the `rotors` are."""

    def let_go(self):
        """Nothing holds them."""

    def eased(self, softly):
        """Each drive's own limit has what they are run up by at the most."""

    def limits(self, limits):
        """The drives' own `limits`, rad/s, as the law is told them."""
        return limits

    def asked(self, _rotors, answer, _dt):
        """The law's `answer`'s own speeds, rad/s."""
        return answer.speeds

    def tells(self, _rotors, _told):
        """Nothing more of its drives than the law is told."""
        return {}


#: The shafts of a flight that has laid none.
APART = Apart()


def _shafts(rotors, drive_rotors, scales, volts):
    """What turns against each motor's shaft now (`stand.SHAFT`), by its share of `scales`."""
    told = []
    for rotor, rm, sc in zip(rotors, drive_rotors, scales):
        slope = rm.drag * abs(rotor['w']) * (sc != 0.0)     # a motor with nothing on it: its bearings alone
        told += (rm.b + 2.0 * slope, (sc - 2.0) * slope * rotor['w'], volts)
    return told


def flown(rotors, sky, core, law, row, flight, dt, *, craft=helicopter):
    """Step the two 63100 drives, the 3D controller (`core.step`)."""
    cells, air, eyes = flight['cells'], flight.get('air'), flight.get('eyes')
    volts, clamp = cells['volts'], pull.I_WEP
    holds = [0.0 if r['fault'] else min(clamp, (r['budget'] or {}).get('hold_amps', clamp))
             for r in rotors]
    turned = getattr(craft, 'ROTOR', pull.ROTOR)
    drive_rotors = getattr(craft, 'DRIVE_ROTORS', (turned,) * len(rotors))
    # a governed head's top is its blades' flat, or where its pack still has all it may order of it, and its reach what they take of its drive now
    kept = getattr(craft, 'governed', _unbound)(cells['left'])
    tops = [min(kept, pull.ceiling(volts, clamp, rm)) for rm in getattr(craft, 'LIGHT_ROTORS', drive_rotors)]
    count, out = max(1, int(round(dt / TICK_S))), None
    along = core.plan(law, row, senses.told(eyes, sky.state(False)), dt, flight['pull'])
    laden = getattr(craft, 'laden', _whole)
    borne = [laden(rm, sc) for rm, sc in zip(drive_rotors, sky.loads())]
    softly, least = _unbound if flight.get('limps') else _softly(craft, sky.state(False)['h']), _least(flight, craft, sky.state(False)['h'])
    periods, shaft = int(round(TICK_S * inverter.FSW)), flight.get('shaft', APART)
    shaft.caught(rotors)
    shaft.eased(softly)
    for _ in range(count):
        step_drives(rotors, periods, _shafts(rotors, drive_rotors, sky.loads(), volts))
        limits = [max(craft.IDLE_RAD_S,
                      min(top, r['ask'] + min(softly(r['ask']), pull.slew(clamp, r['w_hat'], rm),
                                              pull.reach(r['w_hat'], volts, hold, rm)) * TICK_S))
                  for r, rm, top, hold in zip(rotors, borne, tops, holds)]
        sky.turning(rotors[d]['w'] for d in sky._turns)
        told: dict[str, Any] = senses.told(eyes, sky.state(False), TICK_S)
        told['given'] = min(pull.given(r['w_hat'], volts, hold, rm) for r, rm, hold in zip(rotors, drive_rotors, holds))
        told.update(shaft.tells(rotors, told))
        out = core.step(law, row, told, TICK_S, flight['pull'], shaft.limits([limits[d] for d in sky._turns]), along)
        for rotor, speed in zip(rotors, shaft.asked(rotors, out, TICK_S)):
            rotor['ask'] = max(least(rotor['ask']), speed)
        if air is not None:
            weather.blown(air, TICK_S)
        coll, *rest = out.controls
        sky.step(tuple(rotors[d]['w'] for d in sky._turns) + (coll * _let_in(flight, craft, TICK_S), *rest), TICK_S, air, driven=True)
    assert out is not None
    flight['controls'] = out.controls
    step_bus_and_heat(rotors, sky, flight, dt, craft.COOLING)
    return out


EXPORTED = (arm,)
