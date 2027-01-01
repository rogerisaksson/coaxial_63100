"""A craft's flight stepped apart as the robot's body is: in its own process, played back by its page.

The flight's boards, its sky, its law and its card stepped STEP_S at a time (`machine.process.apart`), paced
to the wall and no further than its lead past what the page has shown; each step said as the page draws
it: the frame, its rotors, the flight's instruments. The page plays them back steady
(`terminal.views.playback`, `blend`): in real time or slower, never run ahead.

    flying = Flying(machine.aircraft.helicopter, terminal.views.helicopter.flight, 1)
    said = flying.first()                  # the states said before the first frame
    said = flying.said()                   # since the last; the page shows them and says so:
    flying.shown(t)
    flying.send(reset=True) | flying.send(wind=True) | flying.send(told='roll')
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
from machine.aircraft import aerobatics, aerokin, flightpack, gimbal, grounds, pull, repertoire, weather
from machine.rig.modes import EMULATED, SIMULATED
from terminal.views.quad import flight as qflight
from terminal.views.quad.warming import warm_core, warm_tracks
from terminal.views.quad import armed as arming
from terminal.views.quad.emulated import Mirrored

#: The flight's loop's least turn while it waits, s.
REST_S = 0.004

#: What a state carries of a rotor, of the flight and of its air: what the page draws.
ROTOR = ('w', 'angle', 'amps', 'fault', 'budget', 'board_c', 'cooling', 'ident', 'own', 'gone')
FLIGHT = ('stage', 'apex', 'share', 'over', 'lap', 'row', 'cells', 'peak', 'controls', 'wreck',
          'crashes', 'synced')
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


def board_airflow(rotor, through):
    """Effective airflow across the 17 g board heatsink strip (m/s): flight airspeed plus rotor wash - its own motor's speed's where that turns the
    propeller over it, none a geared one's, whose disc's is told with the airspeed (`Sky.wash`)."""
    from coaxial.model import thermal_app
    rpm = abs(float(rotor.get('w') or 0.0)) * rotor.get('washes', 1.0) * 60.0 / math.tau
    wash = thermal_app.WASH_M_S_PER_KRPM[thermal_app.APPLICATIONS.index(qflight.APPLICATION)] * rpm / 1000.0
    return math.hypot(max(0.0, float(through)), wash)


def step_sink(rotor, amps, volts, dt, through, cooling, switching=True):
    """Step a rotor board's finned aluminium heatsink in combined flight airspeed and wash."""
    if 'cooling' not in rotor:
        return
    from machine.body import heat as mheat
    mheat.step_board_cooling(
        rotor['cooling'], amps, volts, dt, board_airflow(rotor, through), cooling, switching=switching)


def stood(sky, route, law, flight, begun):
    """The craft on the spot the `route`'s row stands on - the runway's pad for a show, the course's under its first gate -,
    still, its law and its flight `begun` (law, flight) there."""
    begun(law, flight)
    law.update(aerokin.stood(sky, route['card'][route['row']][1]))


def wrecked(rotors, sky, route, law, flight, clock, dt, *, begun, falls=None):
    """The wreck `dt` s older where it lies, its rotors let go (`flight.fallen`, or as `falls` has it); CRASH_S on, the craft is `mended`."""
    flight['wreck']['for'] += dt
    if flight['wreck']['for'] < qflight.CRASH_S:
        (falls or qflight.fallen)(rotors, sky, flight, dt)
        return
    mended(rotors, sky, route, law, flight, clock, begun=begun)


def mended(rotors, sky, route, law, flight, clock, *, begun):
    """The craft whole on its spot, its rotors at rest and its flight `begun` (law, flight) again at the card's last row that waits to be fit, its first where none does."""
    pads = [k for k, waits in enumerate(route['plan']['waits'][:route['row'] + 1]) if 'fit' in waits]
    aerobatics.begun(route, max(pads, default=0), clock)
    stood(sky, route, law, flight, begun)
    qflight.reset(rotors)
    flight.update(wreck=None, apex=0.0)


def _anew(there, row, _now):
    """The scene cut: the craft of the flight `there` put on the spot its card's `row` stands on, its rotors at rest, a new epoch."""
    qflight.rested(there.rotors)
    aerobatics.begun(there.route, row, there.t)
    stood(there.sky, there.route, there.law, there.flight, there.flown.begun)
    there.flight.update(lap=None, apex=0.0, share=1.0, over=0.0, stood=0.0, wreck=None, stage=there.route['card'][row][0])
    there.frame, there.epoch = there.sky.state(), there.epoch + 1


def _off_again(there, row, now):
    """Off its pad from where it stands; off its spot there - rolled out down a runway - put on that."""
    at, spot = there.sky.state(False)['at'], there.route['card'][row][1]
    on_it = math.hypot(float(at[0]) - spot['x'], float(at[2]) - spot['z']) <= aerokin.HELD_SPOT_M
    (_anew, lambda there, row, now: aerobatics.begun(there.route, row, now))[int(on_it)](there, row, now)


def _returned(there, row, _now):
    """In its program again, on the row it is on there: another flight than the one before, a new epoch."""
    there.route.update(row=row)
    there.epoch += 1


def _called_back(there, row, now):
    """The landing given up, `row` eased in from what it flies. Held where its landing had it, the craft is not held at this one yet: still told
    so, a quad called back as it touched its pad began its next line from there, and struck."""
    there.route.update(row=row, at=now, was=dict(there.route['flown']), holds=(), landed=0)
    there.law.update(held=False)


#: How a `repertoire.Move` takes a flight's route to a row of its card, (the flight, the row, its time), by its `how`.
TAKEN = {repertoire.ON: lambda there, row, _now: there.route.update(row=row), repertoire.CUT: _anew, repertoire.OFF: _off_again,
         repertoire.RETURNED: _returned, repertoire.BACK: _called_back}


def moved(there, move):
    """The flight `there` moved as `move` has it (`repertoire.Move`): what its craft is told, the card of that and its table, what
    each of its flights takes of a pack, and the row it is on."""
    card, again, needs = repertoire.laid(there.repertoire, move.told)
    there.told = move.told
    there.route.update(card=card, plan=aerobatics.laid(card, again))
    there.flight.update(needs=needs)
    TAKEN[move.how](there, move.row, there.t)


def went_on(there):
    """The flight `there` moved on where a pass has flown something it was told, or all of it (`repertoire.went`)."""
    move = repertoire.went(there.repertoire, there.told, there.route)
    if move is not None:
        moved(there, move)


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
            self.repertoire, self.told = repertoire.of(flown), None
            warm_tracks(flown, self.flight, craft)
            warm_core(self.flight['core'], self.sky, self.law, self.flight, models)
            stood(self.sky, self.route, self.law, self.flight, flown.begun)
            told(CORE_WARMED, 'CORE WARMED')
            self.rotors, failed = arming.armed(flown, opened, models, bool(buses), lambda k, n: told(
                ARMED_FROM + ARMED_SHARE * k / n, '%d OF %d BOARDS ARMED' % (k, n)))
            if failed is not None:
                raise failed
            rigs = [r['emu'] for r in self.rotors if r.get('emu') is not None]
            self.mirror = Mirrored(rigs) if rigs else None
            self.t, self.epoch, self.aim, self.turn_was, self.frame = 0.0, 0, gimbal.REST, None, self.sky.state()
            self.seat = gimbal.seated(craft.__name__.rpartition('.')[2])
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
        """{'reset': True}: the craft's program begun again on its spot, a new epoch; {'told': a word of its repertoire's
        `acts`}: that flown, after what it was told before (`repertoire.heard`); {'wind': True}: the air it flies in kept;
        {'breaks': a part}: that of it broken as it flies, and {'sync': True}: its rotors held in step no more, or again, of a craft that has such (`heliquad.flight`)."""
        if command.get('breaks') and 'breaks' in self.flight:
            self.flight['breaks'] = command['breaks']
        if command.get('sync') and 'synced' in self.flight:
            self.flight['synced'] = not self.flight['synced']
        if command.get('wind'):
            weather.kept(self.flight['air'])
        if command.get('reset'):
            self.flown.reset(self.rotors)
            self.flight['cells'].update(flightpack.pack(self.flight['cells']['of']))
            moved(self, repertoire.Move(None, repertoire.CUT, 0))
        if command.get('told') in self.repertoire.acts:
            moved(self, repertoire.heard(self.repertoire, self.told, self.route, command['told']))

    def step(self):
        """A step of STEP_S, its frame and the carried camera's aim after it; nothing left out
        of the pace. Emulated boards are handed the rotors' asks after it (`Mirrored`)."""
        for self.t, self.frame in self.flown.passed(self.rotors, self.sky, self.route, self.law,
                                                    self.flight, self.t, qflight.STEP_S):
            turn, was = self.frame['turn'], self.turn_was
            self.aim = self.frame['aim'] = gimbal.step(self.aim, turn, self.frame['vel'], qflight.STEP_S, self.seat, was)
            self.turn_was = turn.copy()                                    # the frame's own is written over, a step on
            went_on(self)
        if self.mirror is not None:
            self.mirror.asked(self.rotors)
        return 0.0

    def said(self, _ratio, _headroom=1.0):
        """The flight as the page draws it, copied whole: its process goes on stepping."""
        air = self.flight.get('air') or {}
        return {'t': self.t, 'epoch': self.epoch, 'frame': self.frame, 'aim': self.aim,
                'heading': tuple(self.law['heading']), 'lined': qflight.lined(self.route),
                'told': () if self.told is None else self.told.queue, 'origin': self.origin, 'renodes': len(self.buses),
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
            if step is None:
                return step is not None or (heard is not None and bool(heard(state)))
            self.unlinked = step
            if told is not None:
                told(*step)
            return step is not None or (heard is not None and bool(heard(state)))
        super().close(wait, heard=hearing)
