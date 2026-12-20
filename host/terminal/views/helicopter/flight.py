"""The HELICOPTER page's flight: two stand-in boards armed, a pass of 3D stunts and the course.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # MAIN and TAIL boards
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):
        ...

`CARD` is what the page flies: the 3D aerobatics routine (`machine.aircraft.helicopter`), the helicopter's two
63100 drives (`MAIN` on the mast and `TAIL` on the boom) and their thermal observers warmed on it, then
the 16-gate course (`machine.aircraft.course`).
"""
from coaxial.model import inverter
from machine.aircraft import aerobatics, aerokin, course, flightpack, helicopter, pull, sweep, weather
from terminal.views.quad import flight as qflight
from terminal.views.quad.flight import (CRASHED, CRASH_S, TICK_S, step_bus_and_heat, step_drives,
                                        fallen, lined, observers, reset, spun, struck)

#: The helicopter's 63100 drives by name, as its airframe states them (`helicopter.DRIVES`).
ROTORS = tuple(name for name, _model in helicopter.DRIVES)
#: What each turns, as the page's LINKING counts them: a rotor, as the quad's.
KIND = qflight.KIND

#: The page's flights: the 3D helicopter routine first, then the 16-gate race course.
CARD = sweep.opened(helicopter.CARD) + helicopter.COURSE_CARD


def arm(rig, slot=0, **kw):
    """A stand-in board armed (`quad.flight.arm`) under the helicopter's own drive's (`slot`) reflected
    inertia and drag: its main rotor's and, on the belt, its tail's."""
    rotor_m = kw.pop('rotor_m', helicopter.DRIVE_ROTORS[slot])
    return qflight.arm(rig, rotor_m=rotor_m, **kw)


def fresh(craft=helicopter):
    """The craft's flights' own before the first: stage, apex, controls, the pack's cells and
    peaks, the wind (`weather.air`), and the 3D `craft.Core`."""
    cells = flightpack.pack()
    top = craft.K_THRUST * craft.W_TOP ** 2 / craft.MASS_KG
    card = craft.CARD + course.CARD
    return {'stage': card[0][0], 'apex': 0.0, 'share': 1.0, 'over': 0.0, 'lap': None,
            'owed': 0.0, 'read': 0.0, 'core': craft.Core(), 'top': top,
            'pull': aerokin.HEADROOM * min(craft.PULL_MAX, top), 'row': dict(aerobatics.DOWN),
            'controls': (0.0, 0.0, 0.0, 0.0), 'stood': 0.0, 'cells': cells,
            'peak': {'watts': 0.0, 'low': cells['volts']},
            'air': weather.air(), 'wreck': None, 'crashes': 0}


def shell(flight, rotors, craft=helicopter):
    """`(have, spent, fit)` as the two boards' thermal envelopes and pack charge leave the
    craft now."""
    left = flight['cells']['left']
    hold = min([pull.I_WEP] + [(r['budget'] or {}).get('hold_amps', pull.I_WEP) for r in rotors])
    w_top = pull.top(left, min(pull.I_MAX, hold), getattr(craft, 'ROTOR', pull.ROTOR), len(rotors))
    have = aerokin.HEADROOM * min(craft.PULL_MAX, craft.K_THRUST * w_top * w_top / craft.MASS_KG)
    flat = left <= flightpack.RESERVE
    return have, flat or have < aerokin.LEAST * craft.GRAVITY, not flat and hold >= pull.I_MAX


def passed(rotors, sky, route, law, flight, clock, dt, *, craft=helicopter):
    """Advance the flight by `dt` s from `clock` in steps of `STEP_S`, yielding `(clock, frame)`
    after each step."""
    return qflight.passed(rotors, sky, route, law, flight, clock, dt,
                          step_fn=lambda r, s, rt, l, f, cl, d: step(r, s, rt, l, f, cl, d, craft=craft))


def _wrecked(rotors, sky, route, law, flight, clock, dt, *, craft):
    """A struck craft `dt` s on (`fallen`): CRASH_S on, the craft on its spot, its rotors spun up again and its flight begun
    from its last row a fit craft flies."""
    wreck = flight['wreck']
    wreck['for'] += dt
    again = wreck['for'] >= CRASH_S
    if again:
        row = max((k for k in range(route['row'] + 1)
                   if 'fit' in route['card'][k][4].split()), default=0)
        route.update(row=row, at=clock, was=dict(route['card'][row][1]), holds=())
        route.pop('lap', None)
        sky.reset()
        begun(law, flight, craft)
        reset(rotors)
        flight['wreck'] = None
    fallen(rotors, sky, flight, dt, not again)


def _driven(rotors, sky, law, flight, name, dt, *, craft):
    """The card's row `name` flown `dt` s on: parked with every rotor stopped, started where one is cut, or the craft's
    law's passes (`flown`)."""
    from terminal.views.quad import flying
    if name == 'idle' and all(r['cut'] and r['w'] <= 0.0 for r in rotors):
        flying.parked(rotors, sky, flight, dt, craft)
    elif name == 'spool' and any(r['cut'] for r in rotors):
        flying.start_step(rotors, sky, flight, dt, craft)
    else:
        # started, a rotor idles its spool out: the law's row asks none there, and cut it to be started again
        flown(rotors, sky, flight['core'], law, flight['row'], flight, dt, craft=craft,
              least=craft.IDLE_RAD_S * float(name == 'spool'))


def step(rotors, sky, route, law, flight, clock, dt, *, craft=helicopter):
    """One `dt` s step of the flight: advance the card's figure, run the 3D controller and the
    two 63100 drives (`flown`), or handle crash and recovery."""
    frame = sky.state(False)
    have, spent, fit = shell(flight, rotors, craft)
    was_lined = lined(route)
    sky.stand(was_lined)
    if flight.get('wreck') is None and frame['hit']:
        flight['wreck'] = {'what': frame['hit'], 'for': 0.0}
        flight['crashes'] += 1
    if flight.get('wreck') is not None:
        _wrecked(rotors, sky, route, law, flight, clock, dt, craft=craft)
        return CRASHED
    # The laps planned on what the craft's law leaves of `have`, the figures on all it has.
    sphere_fn = getattr(craft, 'course_sphere', None)
    sphere = min(have, sphere_fn(have)) if was_lined and sphere_fn is not None else have
    route['seen'] = dict(aerokin.seen(law, frame, dt, sphere, flight['top']), spent=spent)
    name, row = aerobatics.fly(route, clock, [word for word, holds in (
        ('held', law['held']), ('spent', spent), ('fit', fit)) if holds])
    now_lined = lined(route)
    if now_lined != was_lined:
        from terminal.views.quad import flying
        sky.stand(now_lined)
        sky.reset()
        begun(law, flight, craft)
        flying.park(rotors)
    flight.update(pull=have, share=have / (aerokin.HEADROOM * flight['top']), row=row)
    _driven(rotors, sky, law, flight, name, dt, craft=craft)
    if 'fit' in route['card'][route['row']][4].split() and not fit:
        return 'swap' if flight['cells']['left'] <= flightpack.RESERVE else 'cool'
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
                  controls=(0.0, 0.0, 0.0, 0.0))


def throttled(rotor, speed):
    """A rotor the craft's law asks `speed`, rad/s: cut where asked none - its loop off, its bridge off
    (`_step_drives`), run down on its propeller's drag -, spun from rest (`spun`) where a cut one
    is asked to turn."""
    if speed <= 0.0 and not rotor['cut']:
        rotor['rig'].board.ctrl.off()
        rotor['rig'].board.drive.write(iq_ref=0.0)
        rotor['cut'] = True
    elif speed > 0.0 and rotor['cut']:
        spun(rotor)


def flown(rotors, sky, core, law, row, flight, dt, *, craft=helicopter, least=0.0):
    """Step the two 63100 drives, the 3D controller (`core.step`), and the MuJoCo airframe
    (`sky.step`) across `dt` s in substeps of `TICK_S`."""
    cells, air = flight['cells'], flight.get('air')
    volts, clamp = cells['volts'], pull.I_WEP
    holds = [0.0 if r['fault'] else min(clamp, (r['budget'] or {}).get('hold_amps', clamp))
             for r in rotors]
    turned = getattr(craft, 'ROTOR', pull.ROTOR)
    drive_rotors = getattr(craft, 'DRIVE_ROTORS', (turned,) * len(rotors))
    tops = [pull.ceiling(volts, clamp, rm) for rm in drive_rotors]
    count, out = max(1, int(round(dt / TICK_S))), None
    along = core.plan(law, row, sky.state(False), dt, flight['pull'])
    scales = craft.drive_loads(sky.controls, getattr(sky, 'share', 1.0))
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
                  for r, rm, top, hold in zip(rotors, drive_rotors, tops, holds)]
        sky.turning(rotors[d]['w'] for d in sky._turns)
        out = core.step(law, row, sky.state(False), TICK_S, flight['pull'], [limits[d] for d in sky._turns], along)
        for rotor, speed in zip(rotors, (max(least, w) for w in out.speeds)):
            throttled(rotor, speed)
            rotor['ask'] = speed
        if air is not None:
            weather.blown(air, TICK_S)
        sky.step(tuple(rotors[d]['w'] for d in sky._turns) + tuple(out.controls), TICK_S, air, driven=True)
    assert out is not None
    flight['controls'] = out.controls
    step_bus_and_heat(rotors, sky, flight, dt, craft.COOLING)
    return out


EXPORTED = (arm, observers, struck)


