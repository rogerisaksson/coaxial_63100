"""The QUAD page's flight: four stand-in boards armed, a pass of it, what they hold of its pull.

    rotor = arm(Coaxial63100(execution_mode=SIMULATED).open())     # a board for flight, four times
    flight, law = fresh(), aerokin.fresh()                         # the flights' own, on the floor
    for clock, frame in passed(rotors, sky, route, law, flight, clock, dt):   # a pass, its steps
        ...

`CARD` is what the page flies, flight after flight: the routine (machine.aircraft.aerobatics), the quad's
boards and their observers warmed on it, then the course (machine.aircraft.course). A step is the quad's
card's row made a payload (machine.aircraft.aerokin) and the core's passes on it (aero/), each rotor's loop
after the thrust it is given.
"""
import ctypes
import functools
import math

from coaxial.comm.hostclock import Told
from coaxial.control.commission import Commissioning
from coaxial.model import inverter
from coaxial.model.thermal import MOTOR
from coaxial.simulated.sto import PILOT_VOLTS
from machine.body import heat as mheat
from machine.aircraft import (aerobatics, aerokin, compile as aircraft_compile, course, flightpack, line_rows, planned, pull, quad,
                              repertoire, senses, weather)
from machine.rig.controller import Feedback
from machine.rig.parts import Gain, Slew, SpeedPI
from terminal.views.quad import drives
from tools.cores import aero, stand

_LIB = stand.library()
FAULTS = {0: None, 1: 'overcurrent', 2: 'stage', 3: 'supply'}

#: What each of the quad's boards turns, as its page's LINKING counts them.
KIND = 'rotor'

#: The page's flights, one after the other and again: the routine first - the boards warm and
#: their observers out of UNCERTAIN before the course asks its lean of them.
CARD = aerobatics.CARD + course.CARD

#: The quad's figures by themselves (`machine.aircraft.repertoire`), each a line of its own from over the pad back to there: cut out of the
#: show's one line a figure is come to at speed.
ALONE = {word: planned.stages(word) for word in line_rows.LINES if word in repertoire.SAID}

#: What of its pack each of the card's flights takes, the routine's and the course's: by flight on stand-in boards 0.31 and
#: 0.33, and a tenth over. Begun on less than that over its reserve, a flight ended on 0.06 of its pack.
NEEDS = (0.34, 0.37)

#: Each rotor's machine and its trip for a flight, A, the board's rating (`machine.aircraft.pull`).
PROFILE, I_TRIP = aircraft_compile.MOTOR, 100.0

#: The rotors' speed loop, Hz (`GOVERNED_HZ` on governed crafts), ticked `LOOP_HZ` a second.
SPEED_HZ, GOVERNED_HZ, LOOP_HZ = 16.0, 3.0, 1000

#: A rotor's speed is come to no faster than this, rad/s^2 - its loop's own slew (`pull.slew`).
SPOOL_RAD_S2 = pull.slew(pull.I_WEP)

#: A rotor is asked no slower than this while the quad flies, rad/s: its idle.
LEAST_RAD_S = quad.IDLE_RAD_S
#: The motor's flux linkage, Wb, where none is told.
LAMBDA_WB = 0.002

#: The observers' states out of UNCERTAIN, the margin off its floor.
GO = ('CONVERGING', 'STABLE')

#: A spent pack is changed on the floor in this long, s.
SWAP_S = 3.0

#: How long that takes a pair of hands, s: what a helicopter's boards cool as its pack is changed (`helicopter.flight`).
SWAPPED_S = 90.0

#: The flight is stepped this long, s (`tools/sim/quad_race.py`).
STEP_S = 0.02

#: The boards' observers are read this often by the flight's clock, s.
THERMAL_S = 0.1

#: The core's pass (aero/), s: the world's step, STEP_S / TICK_S of them a step of the flight.
TICK_S = quad.STEP_S

#: An ask goes to its board as this many rows, a tick of its loop each (`asked`).
ROWS = int(round(TICK_S * LOOP_HZ))

#: Struck, a flight is over: its stage this, its rotors stopped and the wreck left for CRASH_S.
CRASHED, CRASH_S = 'crashed', 4.0

#: What the craft struck, in words (`quad.Sky.hit`); a gate by its number.
STRUCK = {'tree': 'into a tree', 'house': 'into a house', 'car': 'into a car',
          'mast': 'into the mast', 'floor': 'on the floor'}

#: What a board is mounted in: its finned aluminium heatsink (`tools/render/board_sink.py`)
#: in its rotor's wash and flight airstream (`thermal_app.c`).
APPLICATION = 'air_sink'


def arm(rig, clock=1, warm_s=100.0, room='bench', rotor_m=pull.ROTOR, go=None, stood=None,
        *, profile=PROFILE, speed_hz=SPEED_HZ):
    """A stand-in board's stage and drive for flight: its gates on the master's pilot as the board
    reads its chain up (`GateStage.on`), the 63100's model under the propeller's inertia, a flight's
    clamp, its record's gains commissioning's arithmetic on that motor - on the record's placeholders
    the board's law trips at the first torque -, its own loop on the rotor's speed laid - a slew, the
    pole pairs, the speed's PI -, the rotor at its idle (`drives.started`) once `go` returns: the flight's
    command, every board of a side-by-side arming armed (`armed.armed`). An emulated board's bus
    piloted by `stood` - every board's STO armed, then the bus's pilot once -, else its own; motor
    profile `profile` (defaulting to the shared `PROFILE`).
    The thermal observer runs on `clock` thermal seconds a second (1 for the flight's own
    seconds), warmed `warm_s` s at idle on the floor so the observers are out of UNCERTAIN
    before a first flight."""
    if not getattr(rig, 'simulated', True):
        from terminal.views.quad import emulated
        return emulated.arm_emulated(rig, clock, warm_s, room, rotor_m, go, stood, profile=profile,
                                     speed_hz=speed_hz)
    board = rig.board
    # The board's own seconds and its heat's the flight's from here (`drives.hosted`): on the wall's until the first
    # pass, four boards armed took a run's own seconds of it, and a flight run again was another.
    board.host_clock = Told()
    board.thermal.fast_forward(0.0)
    # In its rotor's wash, and the stand-in's truth laid on that: the observer and the board it
    # watches in the same air from the first pass.
    board.thermal.configure(application=APPLICATION, clock=clock)
    board.thermal.situation(room or 'bench')
    board.afe.on()
    rig.pilot(PILOT_VOLTS)
    rig.gates.on()
    drive = board.drive
    drive.configure(profile=profile)
    drive.configure(drv_i_max=pull.I_WEP, drv_i_trip=I_TRIP)
    drive.model.configure(j=rotor_m.j, b=rotor_m.b, load=0.0, vdc=flightpack.open_volts(1.0))
    drive.configure(source='model')
    Commissioning(rig).gains()
    params = drive.params()
    pairs = max(1.0, params.get('motor_pole_pairs') or 1.0)
    kt = 1.5 * pairs * (params.get('motor_lambda') or LAMBDA_WB)
    board.ctrl.load(Feedback(SpeedPI(speed_hz, pull.I_WEP, kt, rotor_m.j, rotor_m.b, rotor_m.drag),
                             prefilter=Slew(pull.slew(pull.I_WEP, math.inf, rotor_m)), measure=Gain(1.0 / pairs)))
    board.ctrl.wire('omega_hat', 'iq_ref', LOOP_HZ)
    rotor = {'rig': rig, 'rotor': rotor_m, 'pairs': pairs, 'w': 0.0, 'w_hat': 0.0, 'iq': 0.0,
             'amps': 0.0, 'angle': 0.0, 'ask': 0.0, 'run': drives.REST, 'fault': None,
             'budget': {}, 'ident': {}, 'board_c': None,
             'cooling': mheat.cooling_state(cooling=quad.COOLING),
             'slot': drive._slot, 'buf': (ctypes.c_double * 5)()}
    if go is not None:
        go()
    drives.started(rotor, quad.IDLE_RAD_S)
    if warm_s:
        from terminal.views.quad import flying
        board.thermal.fast_forward(warm_s, live=True)
        flying.step_sink(rotor, 0.0, flightpack.open_volts(1.0), warm_s, 0.0, quad.COOLING)
    return rotor


def asked(rotor, speed):
    """A rotor's loop asked `speed`, rad/s, by the core's next pass: ROWS rows along the line
    from its last ask, none for the same again."""
    was, rotor['ask'] = rotor['ask'], speed
    if speed != was:
        rotor['rig'].board.ctrl.rows([(1.0 / LOOP_HZ, was + (speed - was) * (k + 1.0) / ROWS)
                                      for k in range(ROWS)])


def fresh():
    """The flights' own before the first: the stage, the apex, the share of the clamp's pull
    its rows have, the lap, how long a spent pack has stood, the pack's cells and a flight's
    peaks of them, the air they are flown in (`weather.air`), the law's instruments
    (`senses.eyes`), the wreck of one struck - what it struck, how long ago - and how many
    were; the seconds a rotor was over the flight's clamp, on WEP's; the seconds a pass
    owes its next step, the clock its observers were read at; the frame's core, what the
    flight's clamp pulls a kg and the pull its row has (`shell`), m/s^2, the row flown."""
    cells = flightpack.pack()
    top = pull.thrust(pull.TOP) / quad.MASS_KG
    return {'stage': CARD[0][0], 'apex': 0.0, 'share': 1.0, 'over': 0.0, 'lap': None,
            'owed': 0.0, 'read': 0.0, 'core': aero.Core(), 'top': top,
            'pull': aerokin.HEADROOM * top, 'row': dict(aerobatics.DOWN),
            'stood': 0.0, 'cells': cells, 'needs': NEEDS, 'peak': {'watts': 0.0, 'low': cells['volts']},
            'air': weather.air(), 'eyes': senses.eyes(), 'wreck': None, 'crashes': 0}


def fitness(flight, hold, need=0.0, clamp=pull.I_MAX):
    """(whether the flight's pack is at its reserve; whether the craft is fit for a flight that takes `need` of it: that
    over the reserve, and every board holding the flight's `clamp`, `hold` the least of them)."""
    left = flight['cells']['left']
    return left <= flightpack.RESERVE, left > flightpack.RESERVE + need and hold >= clamp


def coming(flight, route):
    """What of its pack the flight the card is on, or waits to begin, takes (`needs`)."""
    flights = sum('fit' in waits for waits in route['plan']['waits'][:route['row'] + 1])
    return flight['needs'][max(1, min(flights, len(flight['needs']))) - 1]


def waiting(flight, need):
    """What a craft not fit for a flight that takes `need` waits for: its pack changed, or its boards cool."""
    return 'swap' if flight['cells']['left'] <= flightpack.RESERVE + need else 'cool'


def shell(flight, rotors, need=0.0):
    """(the pull a row has, m/s^2 a kg; whether the flight is spent; whether it is fit) as
    the action space has it now: the rotors' top on the clamp the board with the least in it
    holds (`thermal.budget`'s `hold_amps`) - the flight's at the most - and on the pack's
    charge, HEADROOM of it; spent with its pack at its reserve or that pull under what the
    frame is sped up on at the least, fit (`fitness`) for a flight that takes `need`. Each board holds its own clamp to
    what it may carry, and no
    node of it comes to its throttle: asked by a rule on the envelopes' room, read ten times
    a second, full tilt had the four at 57 A for 0.1 s, then each throttled on its own - 33,
    8, 32 and 18 A - and the frame went over to 83 degrees."""
    hold = min([pull.I_WEP] + [(r['budget'] or {}).get('hold_amps', pull.I_WEP) for r in rotors])
    have = aerokin.HEADROOM * pull.thrust(pull.top(flight['cells']['left'], min(pull.I_MAX, hold))) / quad.MASS_KG
    flat, fit = fitness(flight, hold, need)
    return have, flat or have < aerokin.LEAST * quad.GRAVITY, fit


def struck(flight):
    """What the flight's wreck struck, in words, or ''."""
    what = (flight.get('wreck') or {}).get('what') or ''
    return STRUCK.get(what, what.replace('gate', 'into gate '))


def steps(owed):
    """(the steps of STEP_S `owed` s holds, the seconds still owed)."""
    count = int(owed / STEP_S + 1e-9)
    return count, max(0.0, owed - count * STEP_S)


def passed(rotors, sky, route, law, flight, clock, dt, *, step_fn=None):
    """The flight a pass of `dt` s on from `clock` - what it owed before -, (its clock, the
    frame) after each of its steps: what its boards hold, the card's row flown, its lap where
    the row is a line's, a spent pack changed where it has stood to be; the boards' observers
    read every THERMAL_S."""
    run_step = step if step_fn is None else step_fn
    count, flight['owed'] = steps(flight['owed'] + dt)
    for part in [STEP_S] * count:
        clock += part
        row = route['row']
        for rotor in rotors:
            drives.hosted(rotor, part)
            rotor['budget'] = rotor['rig'].board.thermal.budget()
        name = flight['stage'] = run_step(rotors, sky, route, law, flight, clock, part)
        flight['lap'] = route.get('lap') if callable(route['card'][route['row']][1]) else None
        frame = sky.state()
        flight['stood'] = kept(flight, flight['stood'], name, route['row'] != row
                               and 'fit' in route['card'][row][4].split(), frame, part)
        if clock - flight['read'] >= THERMAL_S - 1e-9:
            flight['read'] = clock
            for rotor in rotors:
                rotor['budget'], rotor['ident'], rotor['board_c'] = warmth(rotor['rig'])
        yield clock, frame


def readied(rotors, sky, flight, waits, dt, craft=quad):
    """Whether the rotors were not flown this pass of `dt` s, for the row's `waits`: on the pad - waiting to be fit, or landed - each is
    let run down and rests (`drives.rested`); off it, one not driven yet is started, the others kept turning (`drives.spooled`):
    the card leaves its spool once all are driven, and none is started in the air."""
    if 'fit' in waits or 'down' in waits:
        ran(rotors, sky, flight, dt, craft.COOLING, drives.rested)
    elif any(r['run'] != drives.DRIVEN for r in rotors):
        ran(rotors, sky, flight, dt, craft.COOLING, functools.partial(drives.spooled, idle=craft.IDLE_RAD_S))
    else:
        return False
    return True


def ran(rotors, sky, flight, dt, cooling, each):
    """The rotors `dt` s on, `each` (rotor, volts, s) theirs, the core none of it: the pack's bus, the boards' heat and the
    air with them."""
    for rotor in rotors:
        each(rotor, flight['cells']['volts'], dt)
    step_bus_and_heat(rotors, sky, flight, dt, cooling)
    if flight.get('air') is not None:
        weather.blown(flight['air'], dt)


def words(law, spent, fit):
    """What the card is told holds: the craft held, its flight spent, the craft fit to fly."""
    return [word for word, holds in (('held', law['held']), ('spent', spent), ('fit', fit)) if holds]


def step(rotors, sky, route, law, flight, clock, dt):
    """The flight `dt` s on, its stage: the card's row for now - taken down, spent - made a
    payload of the frame as it flies (`aerokin.step`) on the pull the action space has for
    it (`shell`), and flown (`flown`): the core's passes on it, each rotor's loop after the
    thrust it is given within what its board holds, the frame in MuJoCo in the flight's air
    among what stands - the course's gates for its flights alone. Where the card waits to be
    fit a spent pack is changed and the boards cool.
    Struck (`quad.Sky.hit`), the quad is CRASHED: its rotors stopped (`fallen`), and CRASH_S on the
    frame on its spot and its flight begun again."""
    from terminal.views.quad import flying
    frame = sky.state(False)
    need = coming(flight, route)
    have, spent, fit = shell(flight, rotors, need)
    was_on = aerobatics.ground(route)
    sky.stand(lined(route))
    if flight.get('wreck') is None and frame['hit']:
        flight['wreck'] = {'what': frame['hit'], 'for': 0.0}
        flight['crashes'] += 1
    if flight.get('wreck') is not None:
        flying.wrecked(rotors, sky, route, law, flight, clock, dt, begun=begun)
        return CRASHED
    told = senses.told(flight.get('eyes'), frame)
    route['seen'] = dict(aerokin.seen(law, told, dt, flight['pull'], flight['top']),
                         spent=spent)
    name, row = aerobatics.fly(route, clock, words(law, spent, fit), all(r['run'] == drives.DRIVEN for r in rotors), drives.standing(rotors))
    if aerobatics.ground(route) != was_on:
        sky.stand(lined(route))
        flying.stood(sky, route, law, flight, begun)
        rested(rotors)
    flight.update(pull=have, share=have / (aerokin.HEADROOM * flight['top']), row=row)
    waits = aerobatics.waited(route)
    if not readied(rotors, sky, flight, waits, dt):
        core = flight['core']
        spool = tuple(max(s) for s in zip(*[aerokin.spooled(
            r['w'], quad.speed_for(have * quad.MASS_KG / 4.0), LEAST_RAD_S) for r in rotors]))
        flown(rotors, sky, core, aero.payload(aerokin.step(
            law, row, told, dt, have, tuple(core.out.head), route['seen']['pitch'], spool=spool)), flight, dt)
    if 'fit' in waits and not fit:
        return waiting(flight, need)
    return name


def begun(law, flight):
    """The law, the frame's core and its instruments as before a first pass: the frame put back
    on its spot."""
    law.clear()
    law.update(aerokin.fresh())
    core = flight.get('core')
    if core is not None and hasattr(core, 'reset'):
        core.reset()
    else:
        core = aero.Core()
    flight.update(core=core, row=dict(aerobatics.DOWN),
                  eyes=senses.eyes() if flight.get('eyes') else None)


def fallen(rotors, sky, flight, dt):
    """A wreck `dt` s on: its rotors let go (`drives.fallen`), the pack's bus and the boards' heat with them, the frame where
    it falls in the flight's air."""
    ran(rotors, sky, flight, dt, quad.COOLING, drives.fallen)
    speeds = [r['w'] for r in rotors]
    if hasattr(sky, '_rotors'):
        sky.step(speeds, dt, flight.get('air'), driven=True)
    else:
        sky.step(speeds, dt, flight.get('air'))


def step_drives(rotors, periods):
    """Advance each stand-in drive by `periods` 50 kHz ticks in C (`world_drives_pass`)."""
    stand.drives_pass(rotors, periods, TICK_S, FAULTS)


def step_bus_and_heat(rotors, sky, flight, dt, cooling=quad.COOLING):
    """Advance the pack bus, WEP seconds, thermal observers, and heatsink cooling after `dt`; what a pack's change is drawn shorter by (`hands`) in them."""
    cells, air = flight['cells'], flight.get('air')
    volts = cells['volts']
    watts = sum(pull.watts(r['w'], r['iq'], r['amps'], r.get('rotor', pull.ROTOR)) for r in rotors)
    flightpack.drawn(cells, watts, dt)
    flight['over'] += dt * float(max(rotor['amps'] for rotor in rotors) > pull.I_MAX)
    told, through = (math.hypot(speed, sky.wash()) for speed in weather.airspeeds(sky.state(False), air))
    from terminal.views.quad import flying
    for rotor in rotors:
        heat = rotor['rig'].board.thermal
        gone = dt * heat.haste * (flight.get('hands', 1.0) if flight.get('stage') == 'swap' else 1.0)
        heat.airspeed(told, truth=through)
        heat.fast_forward(gone, live=True)
        flying.step_sink(rotor, rotor.get('amps') or 0.0, volts, gone, through, cooling,
                         switching=rotor['run'] not in (drives.REST, drives.FREE))


def flown(rotors, sky, core, payload, flight, dt):
    """The flight `dt` s on on `payload` (aero/), the core's passes of TICK_S: each board's
    rotor read; its reach from the speed its loop is asked - the loop's slew either way, up no
    faster than the current its board holds - WEP's clamp at the most - and its link's volts
    leave it gives (`pull.reach`: none of it on a tripped drive), under its link's ceiling -;
    the core's thrusts asked of the loops; the frame on the rotors' speeds in the flight's
    air. Then the step's own: the pack's bus, the seconds a rotor was over the flight's
    clamp, the boards' heat and their airspeed. The core's last answer.
    A propeller's torque is laid a step, K w |w| as its slope about the speed it turns at:
    laid a pass, a tenth of a flight's cost. A rotor's cap counted from its speed and its
    loop's slew, one behind what it was asked had its next ask cut to that, and the laps were
    0.3 s the longer."""
    cells, air = flight['cells'], flight.get('air')
    volts, clamp = cells['volts'], pull.I_WEP
    holds = [0.0 if r['fault'] else min(clamp, (r['budget'] or {}).get('hold_amps', clamp))
             for r in rotors]
    top, count, out = pull.ceiling(volts, clamp), max(1, int(round(dt / TICK_S))), None
    for rotor in rotors:
        rotor['rig'].board.drive.model.configure(
            b=pull.ROTOR.b + 2.0 * quad.K_DRAG * abs(rotor['w']),
            load=-quad.K_DRAG * rotor['w'] * abs(rotor['w']), vdc=volts)
    periods = int(round(TICK_S * inverter.FSW))
    eyes = flight.get('eyes')
    read_buf = getattr(core, 'read', None)
    for _ in range(count):
        step_drives(rotors, periods)
        most = [pull.reach(r['w_hat'], volts, hold) for r, hold in zip(rotors, holds)]
        slews = [pull.slew(clamp, r['w_hat']) for r in rotors]
        out = core.step(payload, aero.reading(
            senses.told(eyes, sky.state(False), TICK_S), *aero.reach(
                [r['ask'] for r in rotors], [r['w_hat'] for r in rotors], TICK_S, slews,
                LEAST_RAD_S, top, most), TICK_S, into=read_buf))
        for rotor, speed in zip(rotors, aero.speeds(out.thrust)):
            rotor['ask'] = speed
        if air is not None:
            weather.blown(air, TICK_S)
        sky.step([r['w'] for r in rotors], TICK_S, air)
    step_bus_and_heat(rotors, sky, flight, dt, quad.COOLING)
    return out


def kept(flight, stood, stage, off, frame, dt):
    """The flight's own after a pass at `stage`, seen `frame`: a spent pack changed where it
    has `stood` SWAP_S to be - those seconds back -, a flight's peaks, its seconds over
    its clamp and its apex from where it is `off` that floor."""
    cells, peak = flight['cells'], flight['peak']
    stood = stood + dt if stage == 'swap' else 0.0
    if stood >= SWAP_S:
        cells.update(flightpack.pack(cells['of']))
    if off:
        peak.update(watts=0.0, low=cells['volts'])
        flight.update(over=0.0, apex=0.0)
    peak.update(watts=max(peak['watts'], cells['watts']), low=min(peak['low'], cells['volts']))
    flight['apex'] = max(flight['apex'], frame['h'])
    return stood


def lined(route):
    """Whether the flight `route` is on flies its course: a lap held till `lapped` among the rows
    between two that wait to be fit. The aerobat's opening is a line held till `passed`, a figure:
    read as the course's it put its routine on the course's sphere, its gates up, chased."""
    card, row = route['card'], route['row']
    plan = route.get('plan')
    if plan is not None and plan.get('_card') is card and 0 <= row < len(plan['lined']):
        return plan['lined'][row]
    floors = [k for k, figure in enumerate(card) if 'fit' in figure[4].split()] + [len(card)]
    first = max((k for k in floors if k <= row), default=0)
    return any('lapped' in figure[4].split() for figure in card[first:min(k for k in floors if k > row)])


def ways(card):
    """The `ways` (`True` if none) the lap's giver in `card` flies."""
    return next((getattr(f[1], 'ways', None) or True for f in card if 'lapped' in f[4].split()), True)


def rested(rotors):
    """The craft put on its pad, its rotors at rest (`drives.put`)."""
    for rotor in rotors:
        drives.put(rotor)


def reset(rotors):
    """... and their boards' strips cool: the flights begun again."""
    rested(rotors)
    for rotor in rotors:
        if 'cooling' in rotor:
            rotor['cooling'] = mheat.cooling_state(cooling=quad.COOLING)


def warmth(rig):
    """(budget, identification, the board's hottest node C) of a rotor's thermal observer."""
    thermal = rig.board.thermal
    nodes = thermal.state().get('nodes') or {}
    board = [c for n, c in nodes.items() if n not in MOTOR and c is not None]
    return thermal.budget(), thermal.identification(), max(board) if board else None


def observers(rotors):
    """The four observers in a row's words: who is stable, who converges, of how many where
    one is UNCERTAIN yet. `4 of 4 converging` it said whatever they were."""
    states = [(r['ident'] or {}).get('state') for r in rotors]
    known, stable = sum(s in GO for s in states), states.count('STABLE')
    if stable == len(states):
        return '%d of %d stable' % (stable, len(states))
    return '%d stable, %d converging%s' % (
        stable, known - stable, ' of %d' % len(states) if known < len(states) else '')
