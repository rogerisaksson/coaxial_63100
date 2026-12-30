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
from machine.aircraft import aerobatics, aerokin, course, flightpack, helicopter, pull, senses, sweep, weather
from terminal.views.quad import drives, flight as qflight, flying
from terminal.views.quad.flight import CRASHED, TICK_S, lined, observers, step_bus_and_heat, step_drives, struck

#: The helicopter's 63100 drives by name, as its airframe states them (`helicopter.DRIVES`).
ROTORS = tuple(name for name, _model in helicopter.DRIVES)
#: What each turns, as the page's LINKING counts them: a rotor, as the quad's.
KIND = qflight.KIND
#: The rotors from rest again, as the quad's page puts them: the flight apart asks each craft's module for them.
reset = qflight.reset

#: The page's flights: the 3D helicopter routine first, its blades down the runway after its sweep, then the 16-gate course.
CARD = sweep.opened(helicopter.CARD, helicopter.SWEEP) + helicopter.COURSE_CARD
#: What of its pack each takes (`quad.flight.NEEDS`): by flight 0.29 and 0.20, and a tenth over.
NEEDS = (0.32, 0.22)


def arm(rig, slot=0, **kw):
    """A stand-in board armed (`quad.flight.arm`) under the helicopter's own drive's (`slot`) reflected
    inertia and drag: its main rotor's and, on the belt, its tail's."""
    rotor_m = kw.pop('rotor_m', helicopter.DRIVE_ROTORS[slot])
    kw.setdefault('speed_hz', qflight.GOVERNED_HZ)
    return qflight.arm(rig, rotor_m=rotor_m, **kw)


def fresh(craft=helicopter, needs=NEEDS, top=None):
    """The craft's flights' own before the first: stage, apex, controls, the pack's cells and
    peaks, the wind (`weather.air`), the law's instruments (`senses.eyes`), and the 3D `craft.Core`; `top` the pull
    its drives hold on a full pack, m/s^2, its rotors' at their steady top where none is told."""
    cells = flightpack.pack(getattr(craft, 'PACK', None))
    top = craft.K_THRUST * craft.W_TOP ** 2 / craft.MASS_KG if top is None else top
    card = craft.CARD + course.CARD
    return {'stage': card[0][0], 'apex': 0.0, 'share': 1.0, 'over': 0.0, 'lap': None,
            'owed': 0.0, 'read': 0.0, 'core': craft.Core(), 'top': top,
            'pull': aerokin.HEADROOM * min(craft.PULL_MAX, top), 'row': dict(aerobatics.DOWN),
            'controls': (0.0, 0.0, 0.0, 0.0), 'stood': 0.0, 'cells': cells, 'needs': needs,
            'peak': {'watts': 0.0, 'low': cells['volts']},
            'air': weather.air(), 'eyes': senses.eyes(), 'wreck': None, 'crashes': 0}


def shell(flight, rotors, craft=helicopter, need=0.0):
    """`(have, spent, fit)` as the two boards' thermal envelopes and pack charge leave the
    craft now, for a flight that takes `need` of the pack (`quad.flight.fitness`)."""
    hold = min([pull.I_WEP] + [(r['budget'] or {}).get('hold_amps', pull.I_WEP) for r in rotors])
    w_top = pull.top(flight['cells']['left'], min(getattr(craft, 'CLAMP_A', pull.I_MAX), hold), getattr(craft, 'ROTOR', pull.ROTOR), len(rotors), pack=getattr(craft, 'PACK', None))
    have = aerokin.HEADROOM * min(craft.PULL_MAX, craft.lifted(w_top))
    flat, fit = qflight.fitness(flight, hold, need)
    return have, flat or have < aerokin.LEAST * craft.GRAVITY, fit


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
        flying.wrecked(rotors, sky, route, law, flight, clock, dt, begun=functools.partial(begun, craft=craft))
        return CRASHED
    told: Any = senses.told(flight.get('eyes'), frame)
    # The laps planned on what the craft's law leaves of what `have` holds at their pace, the figures on all it holds as fast as it goes.
    sphere_fn, share, top = getattr(craft, 'course_sphere', None), have / (aerokin.HEADROOM * flight['top']), flight['top']
    if was_lined:
        bends = getattr(craft, 'bends', _whole)
        have, top = bends(have, rotors[0]['w']), bends(top, getattr(craft, 'GOV_RAD_S', rotors[0]['w']))
    else:
        have = getattr(craft, 'going', _whole)(have, math.hypot(float(told['vel'][0]), float(told['vel'][2])))
    sphere = min(have, sphere_fn(have)) if was_lined and sphere_fn is not None else have
    route['seen'] = dict(aerokin.seen(law, told, dt, sphere, top), spent=spent)
    spun = all(r['run'] == drives.DRIVEN and r['w'] >= getattr(craft, 'SPUN_RAD_S', -math.inf) for r in rotors)
    name, row = aerobatics.fly(route, clock, qflight.words(law, spent, fit), spun, drives.standing(rotors))
    if aerobatics.ground(route) != was_on:
        sky.stand(lined(route))
        flying.stood(sky, route, law, flight, functools.partial(begun, craft=craft))
        qflight.rested(rotors)
    flight.update(pull=have, share=share, row=row)
    waits = aerobatics.waited(route)
    if not qflight.readied(rotors, sky, flight, waits, dt, craft):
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
                  controls=(0.0, 0.0, 0.0, 0.0),
                  eyes=senses.eyes() if flight.get('eyes') else None)


def _whole(rotor, _load):
    """`rotor` at its whole drag, whatever it is loaded: one of a fixed pitch."""
    return rotor


def flown(rotors, sky, core, law, row, flight, dt, *, craft=helicopter):
    """Step the two 63100 drives, the 3D controller (`core.step`), and the MuJoCo airframe
    (`sky.step`) across `dt` s in substeps of `TICK_S`, no rotor asked slower than its idle."""
    cells, air, eyes = flight['cells'], flight.get('air'), flight.get('eyes')
    volts, clamp = cells['volts'], pull.I_WEP
    holds = [0.0 if r['fault'] else min(clamp, (r['budget'] or {}).get('hold_amps', clamp))
             for r in rotors]
    turned = getattr(craft, 'ROTOR', pull.ROTOR)
    drive_rotors = getattr(craft, 'DRIVE_ROTORS', (turned,) * len(rotors))
    # a governed head's top is its blades' flat, and its reach what they take of its drive now
    tops = [pull.ceiling(volts, clamp, rm) for rm in getattr(craft, 'LIGHT_ROTORS', drive_rotors)]
    count, out = max(1, int(round(dt / TICK_S))), None
    along = core.plan(law, row, senses.told(eyes, sky.state(False)), dt, flight['pull'])
    scales, laden = sky.loads(), getattr(craft, 'laden', _whole)
    borne = [laden(rm, sc) for rm, sc in zip(drive_rotors, scales)]
    for rotor, rm, sc in zip(rotors, drive_rotors, scales):
        w = rotor['w']
        rotor['rig'].board.drive.model.configure(
            b=rm.b + 2.0 * rm.drag * abs(w),
            load=(sc - 2.0) * rm.drag * w * abs(w), vdc=volts)
    periods = int(round(TICK_S * inverter.FSW))
    for _ in range(count):
        step_drives(rotors, periods)
        limits = [max(craft.IDLE_RAD_S,
                      min(top, r['ask'] + min(pull.slew(clamp, r['w_hat'], rm),
                                              pull.reach(r['w_hat'], volts, hold, rm)) * TICK_S))
                  for r, rm, top, hold in zip(rotors, borne, tops, holds)]
        sky.turning(rotors[d]['w'] for d in sky._turns)
        out = core.step(law, row, senses.told(eyes, sky.state(False), TICK_S), TICK_S, flight['pull'],
                        [limits[d] for d in sky._turns], along)
        for rotor, speed in zip(rotors, out.speeds):
            rotor['ask'] = max(craft.IDLE_RAD_S, speed)
        if air is not None:
            weather.blown(air, TICK_S)
        sky.step(tuple(rotors[d]['w'] for d in sky._turns) + tuple(out.controls), TICK_S, air, driven=True)
    assert out is not None
    flight['controls'] = out.controls
    step_bus_and_heat(rotors, sky, flight, dt, craft.COOLING)
    return out


EXPORTED = (arm, observers, struck)
