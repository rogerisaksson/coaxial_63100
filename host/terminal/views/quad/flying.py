"""A craft's flight stepped apart as the robot's body is: in its own process, played back by its page.

The flight's boards, its sky, its law and its card stepped STEP_S at a time (`machine.process.apart`), paced
to the wall and no further than its lead past what the page has shown; each step said as the page draws
it: the frame, its rotors, the flight's instruments. The page plays them back steady
(`terminal.views.playback`, `blend`): in real time or slower, never run ahead.

    flying = Flying(machine.aircraft.helicopter, terminal.views.helicopter.flight, 1)
    said = flying.first()                  # the states said before the first frame
    said = flying.said()                   # since the last; the page shows them and says so:
    flying.shown(t)
    flying.send(reset=True) | flying.send(wind=True)
    flying.close()
"""
import importlib
import math
import os
import sys
import traceback
from contextlib import suppress

from coaxial import Coaxial63100
from coaxial.comm.hostclock import WALL
from machine.rig.links import EMULATOR_URL
from coaxial.errors import LINK_FAULTS
from machine.errors import each
from machine.process import apart
from machine.aircraft import aerobatics, aerokin, flightpack, gimbal, grounds, pull, weather
from machine.rig.modes import EMULATED, SIMULATED
from terminal.views.quad import flight as qflight
from terminal.views.quad.warming import warm_core, warm_tracks
from terminal.views.quad import armed as arming
from terminal.views.quad.emulated import Mirrored

#: The flight's loop's least turn while it waits, s.
REST_S = 0.004

#: What a state carries of a rotor, of the flight and of its air: what the page draws.
ROTOR = ('w', 'angle', 'amps', 'fault', 'budget', 'board_c', 'cooling', 'ident')
FLIGHT = ('stage', 'apex', 'share', 'over', 'lap', 'row', 'cells', 'peak', 'controls', 'wreck',
          'crashes')
AIR = ('kind', 'kept', 'for', 'come', 'blows', 'wind', 'steady')

#: A flight's longest silence linking, s: Renode's start to its board on the bus 10.5 s quiet, 20.8 loaded.
FIRST_S = 120.0
#: The shutdown's share spent closing board links before stopping Renodes.
_CLOSE_SHARE = 0.45
#: How long between two looks for the flight's first state, s.
LOOK_S = 0.02
#: The bar of a flight's linking, its shares as a Renode quad's 40.7 s went - 20 to Renode's start, 2 to the buses, 17
#: to the arming -: at the start, the buses' first and theirs, the sky laid, the core warm, the arming's first and its
#: own - the boards armed last, the flight's first step straight after.
STARTED, BUSES_FROM, BUSES_SHARE, SKY_LAID, CORE_WARMED = 0.02, 0.50, 0.06, 0.57, 0.59
ARMED_FROM, ARMED_SHARE = 0.59, 0.41
#: The bar of its end: the mirror stopped, and the stand-ins' boards closed.
MIRROR_STOPPED, CLOSED_SHARE = 0.05, 0.95
#: An emulated bus of as many nodes, the first its number, some held to one core.
EMULATED_URL, ONE_CORE = EMULATOR_URL + '?nodes=%d&first=%d%s', '&cores=1'


def _copy(val):
    if isinstance(val, dict):
        return {k: _copy(v) for k, v in val.items()}
    if isinstance(val, list):
        return [_copy(v) for v in val]
    if isinstance(val, tuple):
        return tuple(_copy(v) for v in val)
    return val.copy() if hasattr(val, 'copy') else val


def park(rotors):
    """Shut every rotor completely off (0 rpm, 0 A, stationary blades) without disturbing thermal state."""
    for r in rotors:
        board = r['rig'].board
        board.ctrl.off()
        board.ctrl.drop()
        board.drive.off()
        board.drive.model.reset()
        board.drive.set_theta(0.0)
        r.update(w=0.0, w_hat=0.0, iq=0.0, amps=0.0, ask=0.0, cut=True, spin_t=None)


def board_airflow(rotor, through):
    """Effective airflow across the 17 g board heatsink strip (m/s): flight airspeed plus rotor wash."""
    from coaxial.model import thermal_app
    rpm = abs(float(rotor.get('w') or 0.0)) * 60.0 / math.tau
    wash = thermal_app.WASH_M_S_PER_KRPM[thermal_app.APPLICATIONS.index(qflight.APPLICATION)] * rpm / 1000.0
    return math.hypot(max(0.0, float(through)), wash)


def step_sink(rotor, amps, volts, dt, through, cooling, switching=True):
    """Step a rotor board's 17 g finned aluminium heatsink strip in combined flight airspeed and wash."""
    if 'cooling' not in rotor:
        return
    from machine.body import heat as mheat
    mheat.step_board_cooling(
        rotor['cooling'], amps, volts, dt, board_airflow(rotor, through), cooling, switching=switching)


def parked(rotors, sky, flight, dt, craft=None):
    """Hold the craft dead-off and stationary on the pad while advancing pack, weather, and thermal observers."""
    if craft is None:
        from machine.aircraft import quad as craft
    if any(not r['cut'] for r in rotors):
        park(rotors)
    cells, air = flight['cells'], flight.get('air')
    flightpack.drawn(cells, 0.0, dt)
    told, through = weather.airspeeds(sky.state(False), air)
    for r in rotors:
        heat = r['rig'].board.thermal
        heat.airspeed(told, truth=through)
        heat.fast_forward(dt * heat.haste, live=True)
        step_sink(r, 0.0, cells['volts'], dt * heat.haste, through, craft.COOLING, switching=False)
    if air is not None:
        weather.blown(air, dt)


def start_s(rotor):
    """Open-loop stepper ramp duration scaled by rotor inertia so pull-out torque margin matches the quad."""
    rm = rotor.get('rotor', pull.ROTOR)
    return qflight.START_S * max(1.0, rm.j / pull.ROTOR.j)


def spun(rotor):
    """A rotor from rest to its idle, its board's loop on it there: started as a stepper is -
    its vector turned up to the idle -, the law's estimate on the back-EMF by the time the
    loop has it."""
    from coaxial.control.motion import started
    from machine.aircraft import quad
    board, idle = rotor['rig'].board, quad.IDLE_RAD_S * rotor['pairs']
    drive, loop = board.drive, board.ctrl
    loop.off()
    loop.drop()
    started(drive, lambda seconds: (drive.paced(seconds), drive.state()), qflight.START_A, idle,
            start_s(rotor))
    loop.rows([(0.0, quad.IDLE_RAD_S)])
    loop.on()
    rotor.update(ask=quad.IDLE_RAD_S, cut=False)


def start_step(rotors, sky, flight, dt, craft=None):
    """Advance sensorless open-loop align+ramp from 0 rpm in real-time `dt` increments without blocking."""
    from coaxial.control.motion import SETTLE_S
    if craft is None:
        from machine.aircraft import quad as craft
    idle_w = float(craft.IDLE_RAD_S)
    cells, air, watts = flight['cells'], flight.get('air'), 0.0
    for r in rotors:
        board = r['rig'].board
        drive, loop = board.drive, board.ctrl
        rm = r.get('rotor', pull.ROTOR)
        amps = pull.caught(r['w'], rm, qflight.START_A, drive.params()['drv_w_hi'])
        if not r['cut'] or (r.get('spin_t') is None and amps > pull.I_MAX):
            qflight.turned(r, dt)
            watts += qflight.stated(r)
            drive.model.configure(b=rm.b, vdc=cells['volts'], load=rm.drag * r['w'] * abs(r['w']))
            continue
        idle, ramp_s = idle_w * r['pairs'], start_s(r)
        st = r.get('spin_t')
        if st is None:
            loop.off()
            loop.drop()
            drive.model.configure(b=rm.b, load=0.0, vdc=cells['volts'])
            drive.write(id_ref=amps, iq_ref=0.0, theta=drive.state()['theta_hat'],
                        omega_target=idle, accel=idle / (0.75 * ramp_s))
            drive.hold()
            st = 0.0
        nxt = st + dt
        if st < ramp_s <= nxt:
            drive.paced(ramp_s - st)
            drive.write(id_ref=0.0)
            drive.on('sensorless')
            if nxt - ramp_s > 1e-9:
                drive.paced(nxt - ramp_s)
            motor = drive.model.read()
            r['w'], r['w_hat'] = motor['omega'] / r['pairs'], (motor.get('omega_hat') or 0.0) / r['pairs']
            r['angle'] = (r['angle'] + r['w'] * dt) % qflight.ANGLE_WRAP
        else:
            qflight.turned(r, dt)
        watts += qflight.stated(r)
        load = rm.drag * r['w'] * abs(r['w']) if nxt >= ramp_s else 0.0
        drive.model.configure(b=rm.b, vdc=cells['volts'], load=load)
        r['spin_t'] = nxt
        if nxt >= ramp_s + SETTLE_S - 1e-9:
            loop.rows([(0.0, idle_w)])
            loop.on()
            r.update(ask=idle_w, cut=False, spin_t=None)
    flightpack.drawn(cells, watts, dt)
    told, through = weather.airspeeds(sky.state(False), air)
    for r in rotors:
        heat = r['rig'].board.thermal
        heat.airspeed(told, truth=through)
        heat.fast_forward(dt * heat.haste, live=True)
        step_sink(r, r.get('amps') or 0.0, cells['volts'], dt * heat.haste, through, craft.COOLING)
    if air is not None:
        weather.blown(air, dt)


def wrecked(rotors, sky, route, law, flight, clock, dt, *, begun):
    """The wreck `dt` s older where it lies, its rotors stopped (`flight.fallen`); CRASH_S on, the craft on its spot and
    its flight `begun` (law, flight) again at the card's last row that waits to be fit, its first where none does."""
    flight['wreck']['for'] += dt
    again = flight['wreck']['for'] >= qflight.CRASH_S
    if again:
        row = max((k for k in range(route['row'] + 1) if 'fit' in route['card'][k][4].split()), default=0)
        route.update(row=row, at=clock, was=dict(route['card'][row][1]), holds=())
        route.pop('lap', None)
        sky.reset()
        begun(law, flight)
        qflight.reset(rotors)
        flight['wreck'] = None
    qflight.fallen(rotors, sky, flight, dt, not again)


def _buses(port, count, sim_placed):
    """Each of `count` boards' bus at the emulated `port` - Renodes of its own laid as the host has cores free, Windows'
    and the SIM's (`sim_placed`) left alone, some held to one -, none for stand-ins, or where no core is free."""
    if not str(port or '').startswith(EMULATOR_URL):
        return []
    if port != EMULATOR_URL:
        return [str(port)] * count
    from tools.emu.probes import renode_cores, split
    free, out = renode_cores(sim_running=sim_placed), []
    for first, nodes in split(count, free) if free > 0 else ():
        out += [EMULATED_URL % (nodes, first, ONE_CORE if nodes > 1 and free < count else '')] * nodes
    return out


def _untold(_share, _words):
    """No one to tell."""


def _models(craft, count):
    """The motor and propeller on each of the `craft`'s `count` boards: a board a drive, a count the craft's drives
    are not refused by name - two boards on the helicopter's one armed one and held it for the other."""
    if not hasattr(craft, 'DRIVES'):
        return (getattr(craft, 'ROTOR', pull.ROTOR),) * count
    if len(craft.DRIVES) != count:
        raise ValueError('the %s drives %s, a board each: %d boards asked' % (
            craft.__name__.rpartition('.')[2], ', '.join(name for name, _model in craft.DRIVES), count))
    return [model for _name, model in craft.DRIVES]


def _linked(opened, buses, count, told):
    """Into `opened` `count` boards, each opened on its bus of `buses` - their Renodes started first -, stand-ins where
    there is none."""
    urls = sorted(set(buses))
    told(STARTED, 'STARTING %d RENODE: %d STM32H753' % (len(urls), count) if buses else '%d STAND-IN BOARDS' % count)
    if buses:
        from tools.emu import protocol_emulator
        protocol_emulator.started(urls)
    for u in range(1, count + 1):
        opened.append(Coaxial63100(port=buses[u - 1], unit=u, execution_mode=EMULATED).open()
                      if buses else Coaxial63100(execution_mode=SIMULATED).open())
        told(BUSES_FROM + BUSES_SHARE * u / count, 'BOARD %d OF %d ON THE BUS' % (u, count))


class Flight:

    """A craft's flight as `apart.paced` steps it: its time `t`, its `epoch` - begun again each
    reset -, a command applied, a step of STEP_S, its state `said`. The flight's linking `told`
    (share, words) as it goes: Renode's start, each board on its bus, its sky, its core, each board armed - last:
    armed before the sky and a cold core's builds, an emulated board's stage lapsed its lease before the first ask."""

    def __init__(self, craft, flown, count, port=None, told=None, sim_placed=False):
        told = told or _untold
        self.flown, self.rotors, self.mirror = flown, [], None
        models, buses = _models(craft, count), _buses(port, count, sim_placed)
        self.buses, opened = sorted(set(buses)), []
        try:
            _linked(opened, buses, count, told)
            self.sky = craft.Sky(grounds.world(getattr(flown, 'FIELD', None)))
            told(SKY_LAID, 'SKY IN MUJOCO')
            self.route, self.law, self.flight = aerobatics.routine(flown.CARD), aerokin.fresh(), flown.fresh()
            warm_tracks(flown, self.flight)
            warm_core(self.flight['core'], self.sky, self.law, self.flight, models)
            told(CORE_WARMED, 'CORE WARMED')
            self.rotors, failed = arming.armed(flown, opened, models, bool(buses), lambda k, n: told(
                ARMED_FROM + ARMED_SHARE * k / n, '%d OF %d BOARDS ARMED' % (k, n)))
            if failed is not None:
                raise failed
            rigs = [r['emu'] for r in self.rotors if r.get('emu') is not None]
            self.mirror = Mirrored(rigs) if rigs else None
            self.t, self.epoch, self.aim, self.frame = 0.0, 0, gimbal.REST, self.sky.state()
            self.origin = self.rotors[0].get('origin') or self.rotors[0]['rig'].origin
        except BaseException:
            armed = {id(r.get('emu') or r['rig']) for r in self.rotors}
            for rig in opened:
                if id(rig) not in armed:
                    with suppress(Exception):
                        rig.close()
            self.close()
            raise

    def apply(self, command):
        """{'reset': True}: the flight begun again on its spot, a new epoch; {'wind': True}: the
        air it flies in kept."""
        flight = self.flight
        if command.get('wind'):
            weather.kept(flight['air'])
        if command.get('reset'):
            self.sky.reset()
            self.route.pop('lap', None)
            self.route.update(aerobatics.routine(self.flown.CARD), at=self.t)
            self.flown.begun(self.law, flight)
            self.flown.reset(self.rotors)
            flight['cells'].update(flightpack.pack())
            flight.update(apex=0.0, share=1.0, over=0.0, gone=0.0, stood=0.0, wreck=None)
            self.frame, self.epoch = self.sky.state(), self.epoch + 1

    def step(self):
        """A step of STEP_S, its frame and the carried camera's aim after it; nothing left out
        of the pace. Emulated boards are handed the rotors' asks after it (`Mirrored`)."""
        for self.t, self.frame in self.flown.passed(self.rotors, self.sky, self.route, self.law,
                                                    self.flight, self.t, qflight.STEP_S):
            self.aim = gimbal.step(self.aim, self.frame['turn'], self.frame['vel'], qflight.STEP_S)
        if self.mirror is not None:
            self.mirror.asked(self.rotors)
        return 0.0

    def said(self, _ratio, _headroom=1.0):
        """The flight as the page draws it, copied whole: its process goes on stepping."""
        air = self.flight.get('air') or {}
        return {'t': self.t, 'epoch': self.epoch, 'frame': self.frame, 'aim': self.aim,
                'heading': tuple(self.law['heading']), 'lined': qflight.lined(self.route),
                'origin': self.origin, 'renodes': len(self.buses),
                'rotors': [_copy({k: r.get(k) for k in ROTOR}) for r in self.rotors],
                'flight': _copy(dict({k: self.flight.get(k) for k in FLIGHT},
                                     air={k: air.get(k) for k in AIR}))}

    def close(self, told=None):
        """Stop mirror thread, disarm/close rotor boards, and stop Renode processes via `told`."""
        told = told or (lambda _share, _words: None)
        if self.mirror is not None:
            self.mirror.close()
            told(MIRROR_STOPPED, 'MIRROR STOPPED')
        n = len(self.rotors)
        end = _CLOSE_SHARE if self.buses else CLOSED_SHARE
        tag = 'STM32H753' if self.buses else 'BOARDS'
        def closed(k, rotor):
            """A rotor's boards' drive and gates off and each closed, each tried whatever another raised: a drive
            refusing its off left the gates on and the rotors after it armed."""
            rigs = [rig for rig in (rotor.get('emu'), rotor['rig']) if rig is not None]
            try:
                each([off for rig in rigs for off in (rig.board.drive.off, rig.gates.off)]
                     + [rig.close for rig in rigs], quiet=LINK_FAULTS)
            finally:
                told(MIRROR_STOPPED + (end - MIRROR_STOPPED) * k / max(1, n), 'CLOSING %d OF %d %s' % (k, n, tag))
        try:
            each([lambda k=k, rotor=rotor: closed(k, rotor) for k, rotor in enumerate(self.rotors, 1)])
        finally:
            if self.buses:
                from tools.emu import protocol_emulator
                protocol_emulator.release_urls(self.buses, told=told, span=(_CLOSE_SHARE, 1.0))
            else:
                told(1.0, '%d OF %d BOARDS CLOSED' % (n, n))


def run(commands, states, shown, craft, flown, count, asked=(None, None)):
    """The flight apart (`apart.paced`), no further than its lead past what the page has `shown`;
    `asked` what it is laid with: (a function, its arguments) run on its flight's module first, its
    boards' port; its own prints kept off the page's terminal, a fault said as {'error': its trace}."""
    null = os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 1)
    os.dup2(null, 2)
    os.close(null)
    with open(os.devnull, 'w', encoding='utf-8') as sink:
        sys.stdout = sys.stderr = sink
        flight, (setup, port) = None, asked
        try:
            from machine.process import placed
            sim_placed = placed.placed()
            flown = importlib.import_module(flown)
            if setup is not None:
                setup[0](flown, *setup[1])
            flight = Flight(importlib.import_module(craft), flown, count, port=port, sim_placed=sim_placed,
                            told=lambda share, words: apart.put(states, {'linking': (share, words)}))
            apart.paced(flight, commands, states, shown=shown, rest_s=REST_S)
        except Exception:
            apart.put(states, {'error': traceback.format_exc()})
        finally:
            if flight is not None:
                flight.close(lambda share, words: apart.put(states, {'unlinking': (share, words)}))


def flight_spec(craft, flown, count, args):
    """A craft's flight's arguments as its page lays it: its craft's and its flight's modules by name, its boards,
    Renode's port on the EMU tier (`emulator://`, not simulated), none for the stand-ins - the front page's hover
    keeps one of the same (`terminal.ui.worlds`)."""
    port = args.port
    asked = not args.simulated and str(port or '').startswith(EMULATOR_URL)
    return craft, flown, count, port if asked else None


def made_flight(spec):
    """A craft's flight of `spec` (`flight_spec`)."""
    craft, flown, count, port = spec
    return Flying(importlib.import_module(craft), importlib.import_module(flown), count, port=port)


class Flying(apart.Apart):

    """A craft's flight apart (`run`) for its page: the states it has said since asked, the first
    awaited, what the page has shown told it, keys sent it; `setup` (a function, its arguments)
    run on its flight's module in its process before it flies - a card, a pack of its own."""

    def __init__(self, craft, flown, count, setup=None, port=None):
        super().__init__(run, craft.__name__, flown.__name__, count, (setup, port), states=64, shown=0.0)

    #: The last step its closing said (`close`), and the flight's own words for what it did at 1.0.
    unlinked = None

    def said(self, told=None):
        """Every state said since the last asked, its linking's steps `told` (share, words); a fault
        in the flight raised as RuntimeError."""
        out = []
        self.latest(into=out)
        for state in out:
            if 'error' in state:
                raise RuntimeError('the flight: ' + state['error'].strip().splitlines()[-1])
            if 'linking' in state and told is not None:
                told(*state['linking'])
        return [state for state in out if 'linking' not in state]

    def first(self, wait_s=FIRST_S, told=None, clock=None):
        """The states said up to the first, waited for while the flight says its linking's steps (`told` share,
        words), `wait_s` s of silence at the most on `clock`'s seconds (`hostclock`: the wall's where none is given,
        or a stand-in's told, `Told`)."""
        clock = WALL if clock is None else clock
        heard = clock.perf()

        def step(share, words):
            nonlocal heard
            heard = clock.perf()
            if told is not None:
                told(share, words)
        while clock.perf() < heard + wait_s:
            out = self.said(step)
            if out:
                return out
            if not self.alive():
                raise RuntimeError('the flight ended before saying a state')
            clock.sleep(LOOK_S)
        raise RuntimeError('the flight went silent %.0f s while linking' % wait_s)

    def close(self, wait=1.0, heard=None, told=None):
        """The flight stopped (`apart.Apart.close`), waited on while its closing says its steps - each
        `told` (share, words) and the last kept (`unlinked`); `heard`, the world's own, asked of each state too."""
        def hearing(state):
            step = state.get('unlinking') if isinstance(state, dict) else None
            if step is not None:
                self.unlinked = step
                if told is not None:
                    told(*step)
            return step is not None or (heard is not None and bool(heard(state)))
        super().close(wait, heard=hearing)
