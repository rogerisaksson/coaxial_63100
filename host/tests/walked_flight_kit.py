"""A craft's flight walked whole: a rotor's drive, and the card with its pack, its boards, its wreck.

The drive keeps what it is written, the frame flies nowhere: what is walked is `terminal.views.quad.drives`, the page's
`readied`, `passed` and `step` (`terminal.views.quad.flight`, the helicopter's) and the reset's `apply`, as they stand."""
import copy
import math
import types

from coaxial.comm.hostclock import Told
from machine.aircraft import aerobatics, aerokin, flightpack, pull, quad, repertoire
from terminal.views.helicopter import flight as hflight
from terminal.views.quad import drives, flight as qflight, flying
from walked_kit import Machine, walked

#: A word's pass, s, half a start and a little; the kit's rotor's fall let go, rad/s^2; the pull its rows are flown on.
PASS_S, FALL_RAD_S2, IDLE = 0.21, 120.0, quad.IDLE_RAD_S
#: How a rotor turns, told by kind.
STILL, SLOW, IDLING, FLYING = 'still', 'slow', 'idling', 'flying'
ON, CUT, HELD = 'sensorless', 'its bridge cut', 'its vector held'
LEVEL = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


class Drive:

    """A drive that keeps what it is written: off, a vector held and turned up open loop, or on its estimate; its loop on
    it or not. A rotor at the loop's ask at once, let go it falls."""

    def __init__(self):
        self.mode, self.amps, self.w, self.to, self.accel, self.loop, self.ask = CUT, 0.0, 0.0, 0.0, 0.0, False, 0.0
        self.model, self._mech = self, 0.0

    def write(self, id_ref=None, iq_ref=None, omega_target=None, accel=None, **_theta):
        self.amps = abs(id_ref) if id_ref is not None else self.amps if iq_ref is None else abs(iq_ref)
        if omega_target is not None:
            self.to, self.accel = omega_target, accel

    def on(self, mode):
        self.mode = mode

    def hold(self):
        self.mode = HELD

    def off(self):
        self.mode, self.amps = CUT, 0.0

    def reset(self):
        self.w = 0.0

    def set_theta(self, _theta):
        """The rotor's angle: none kept."""

    def configure(self, **_laid):
        """The model's load and its bus: none here."""

    def params(self):
        return {'drv_w_hi': math.inf}

    def state(self):
        return {'theta_hat': 0.0, 'omega_hat': self.w, 'fault': None, 'iq': 0.0, 'id': self.amps}

    def read(self):
        return {'omega': self.w, 'omega_hat': self.w}

    def paced(self, dt):
        if self.mode == HELD and self.amps:
            self.w = min(self.to, self.w + self.accel * dt)
        elif self.mode == ON and self.loop:
            self.w = self.ask
        else:
            self.w = max(0.0, self.w - FALL_RAD_S2 * dt)
        self._mech += self.w * dt


class Loop:

    """The board's speed loop on its `drive`."""

    def __init__(self, drive):
        self.drive = drive

    def on(self):
        self.drive.loop = True

    def off(self):
        self.drive.loop = False

    def drop(self):
        """The loop's rows: none waits here."""

    def rows(self, rows):
        self.drive.ask = rows[-1][1]


class Heat:

    """A board's thermal observer: what it holds, told."""

    haste, hold = 1.0, pull.I_WEP

    def budget(self):
        return {'hold_amps': self.hold}

    def identification(self):
        return {}

    def state(self):
        return {}

    def airspeed(self, *_told, **_truth):
        """The air on the board: none."""

    def fast_forward(self, *_s, **_live):
        """The board's own seconds: none kept."""


def rotor(heat=None):
    """A rotor at rest on a `Drive`."""
    drive = Drive()
    board = types.SimpleNamespace(drive=drive, ctrl=Loop(drive), thermal=heat or Heat(), host_clock=Told(),
                                  gate_drivers=types.SimpleNamespace(renew=lambda: None))
    return {'rig': types.SimpleNamespace(board=board), 'rotor': pull.ROTOR, 'pairs': 1.0, 'w': 0.0, 'w_hat': 0.0, 'iq': 0.0,
            'amps': 0.0, 'angle': 0.0, 'zero': 0.0, 'ask': 0.0, 'run': drives.REST, 'fault': None, 'budget': {}, 'ident': {}}


def _flags(r):
    """How a rotor and its drive stand."""
    drive, run = r['rig'].board.drive, r['run']
    return {'run': 'started %.2f' % run if isinstance(run, drives.Start) else run, 'mode': drive.mode, 'loop': drive.loop,
            'amps': bool(drive.amps), 'turns': STILL if not r['w'] else SLOW if r['w'] < 0.9 * IDLE else IDLING
            if r['w'] < 1.1 * IDLE else FLYING}


#: What stands with where a rotor's drive stands: its bridge, its loop, its current.
ROTOR_STANDS = (
    ('at rest, and not still or not off', lambda s: s['run'] != drives.REST or (s['turns'] == STILL and s['mode'] == CUT)),
    ('driven, its loop not on its estimate', lambda s: s['run'] != drives.DRIVEN or (s['loop'] and s['mode'] == ON)),
    ('being started, and not by its vector or its loop alone', lambda s: not s['run'].startswith('started') or (s['mode'] == HELD) != s['loop']),
    ('its loop on, and its rotor at rest or let go', lambda s: not s['loop'] or s['run'] not in (drives.REST, drives.FREE)),
    ('a current through a rotor at rest or let go', lambda s: s['run'] not in (drives.REST, drives.FREE) or not s['amps']),
    ('its vector held, and not being started', lambda s: s['mode'] != HELD or s['run'].startswith('started')),
)


def _copied(r):
    """A rotor's own and its drive's, copied."""
    drive = {k: v for k, v in vars(r['rig'].board.drive).items() if k != 'model'}
    return drive, copy.deepcopy({k: v for k, v in r.items() if k not in ('rig', 'rotor')})


def _laid(r, kept):
    """A rotor as `_copied` kept it."""
    vars(r['rig'].board.drive).update(kept[0])
    r.update(copy.deepcopy(kept[1]))


class Rotor(Machine):

    """A rotor through the page's `readied`, its flight's asks, a strike, its craft put back."""

    WORDS = {
        'a pass on the pad': lambda m: m.passed(('fit',)),
        'a pass of its spool': lambda m: m.passed(('turning',)),
        'a pass in the air': lambda m: m.passed(()),
        'struck, a pass on': lambda m: m.fallen(),
        'its craft put back': lambda m: qflight.rested([m.r]),
    }
    ONCE, HOME, REST = ('its craft put back',), ('its craft put back',), ('run', 'mode', 'loop', 'amps', 'turns')
    STANDS = ROTOR_STANDS
    AFTER = {word: (('its speed jumps, and nothing turned it', lambda was, now, _no: not now['_jumped']),)
             for word in ('a pass on the pad', 'a pass of its spool', 'a pass in the air', 'struck, a pass on')}
    AFTER['struck, a pass on'] += (('struck, and driven on', lambda _was, now, _no: now['run'] in (drives.REST, drives.FREE)),)

    def __init__(self):
        self.r, self.jumped = rotor(), False
        self.sky = types.SimpleNamespace(state=lambda *_drawn: {'vel': (0.0, 0.0, 0.0), 'turn': LEVEL}, step=lambda *_a, **_k: None, wash=lambda: 0.0,
                                         rests=lambda: None)
        self.flight = {'cells': flightpack.pack(), 'air': None, 'over': 0.0}

    def state(self):
        return dict(_flags(self.r), _jumped=self.jumped)

    def save(self):
        return _copied(self.r)

    def load(self, kept):
        self.r, self.jumped = rotor(), False
        _laid(self.r, kept)

    def moved(self, was, seconds):
        """Whether the rotor's speed changed by more than a start, its loop or its drag gives in `seconds`."""
        turned = {drives.DRIVEN: 4.0 * IDLE}.get(self.r['run'], (drives.eased(0.5)[1] * IDLE / drives.START_S + FALL_RAD_S2) * seconds)
        self.jumped = abs(self.r['w'] - was) > turned + 1e-6

    def passed(self, waits):
        was = self.r['w']
        if not qflight.readied([self.r], self.sky, self.flight, waits, PASS_S):
            self.r['ask'] = self.r['rig'].board.drive.ask = 3.0 * IDLE
            drives.turned(self.r, PASS_S)
        self.moved(was, PASS_S)

    def fallen(self):
        was = self.r['w']
        qflight.fallen([self.r], self.sky, self.flight, PASS_S)
        self.moved(was, PASS_S)


class Sky:

    """A frame that lies where it is told: what it struck, whether its gates stand."""

    whips = 0.0

    def __init__(self):
        self.hit, self.gates = None, False

    def state(self, _drawn=True):
        return {'hit': self.hit, 'at': (0.0, 0.0, 0.0), 'vel': (0.0, 0.0, 0.0), 'turn': LEVEL, 'spin': (0.0, 0.0, 0.0),
                'acc': (0.0, 0.0, 0.0), 'h': 0.0, 'v': 0.0}

    def wash(self):
        return 0.0

    def rests(self):
        """The frame stands: nothing kept."""

    def stand(self, on):
        self.gates = bool(on)

    def reset(self, _at=(0.0, 0.0)):
        self.hit = None

    def step(self, *_speeds, **_driven):
        """The frame on its rotors: it flies nowhere."""


def _line(route, _now):
    """A line's row: over, or more than its rotors have, once the kit says so."""
    route['lap'] = {'laps': 0}
    route['holds'] = ('past', 'lapped') * route['seen']['over'] + ('weak',) * route['seen']['weak']
    return dict(aerobatics.HOVER)


#: Two flights of a card, each row left by its word alone.
_FLIGHT = (('idle', aerobatics.DOWN, 0.0, 0.0, 'fit'), ('spool', aerobatics.PRESSED, 0.0, 0.0, 'turning'),
           ('hover', aerobatics.HOVER, 0.0, 0.0, 'held'))
_DOWN = (('descend', aerobatics.OVER, 0.0, 0.0, 'held'), ('land', aerobatics.PRESSED, 0.0, 0.0, 'held'))
CARD = _FLIGHT + (('line', _line, 0.0, 0.0, 'past'),) + _DOWN + _FLIGHT + (('lap', _line, 0.0, 0.0, 'lapped'),) + _DOWN
#: What each takes of its pack; a pack by its name, its charge.
NEEDS = (0.3, 0.4)
PACKS = {'full': 1.0, 'low': flightpack.RESERVE + 0.35, 'short': flightpack.RESERVE + 0.2, 'spent': 0.5 * flightpack.RESERVE}


def _pack(left):
    """A pack's name by its charge."""
    return min(PACKS, key=lambda name: abs(PACKS[name] - left))


class Flown(Machine):

    """The page's flight on `CARD`: a pass, its craft held, its line over, its pack, its boards, a strike, the reset."""

    WORDS = dict({
        'a pass': lambda m: m.passed(),
        'the craft held': lambda m: m.passed(held=True),
        "its line's end": lambda m: m.passed(over=True),
        'too weak for its line': lambda m: m.weakened(),
        'its boards hot': lambda m: m.heated(0.5 * pull.I_MAX),
        'its boards cool': lambda m: m.heated(pull.I_WEP),
        'struck': lambda m: m.struck(),
        "a wait's time": lambda m: m.waited(),
        'begun again': lambda m: m.reset(),
    }, **{'its pack %s' % name: (lambda name: lambda m: m.charged(name))(name) for name in PACKS})
    HOME, REST = ('begun again',), ('row', 'run', 'wreck', 'pack', 'gates', 'left', 'landed')
    STANDS = ROTOR_STANDS + (
        ('in the air, and a rotor not driven', lambda s: s['row'] in (0, 1, 6, 7) or s['wreck'] or s['landed'] or s['run'] == drives.DRIVEN),
        ('landed, and not on its landing or a rotor driven', lambda s: not s['landed'] or (s['row'] in (5, 11) and s['run'] in (drives.REST, drives.FREE))),
        ('a wreck, and a rotor driven', lambda s: not s['wreck'] or not s['loop']),
        ('the gates up off their flight, or down on it', lambda s: s['gates'] == (s['row'] >= 6)),
        ('a lap told off a line', lambda s: not s['lap'] or s['row'] in (3, 9)),
    )
    AFTER = {word: (('off its pad unfit', lambda was, now, _no: not (was['row'] in (0, 6) and now['row'] in (1, 7)) or (
        not was['hot'] and PACKS[was['pack']] > flightpack.RESERVE + NEEDS[was['row'] // 6])),
        ('spent, and off its pad', lambda was, now, _no: was['pack'] != 'spent' or not (was['row'] in (0, 6) and now['row'] in (1, 7))),
        ('back on a pad but from its landing, a wreck, or its spool spent', lambda was, now, _no: now['row'] not in (0, 6)
         or was['row'] in (now['row'], 5, 11) or was['wreck'] or (was['row'] in (1, 7) and was['pack'] == 'spent'))) for word in ('a pass', 'the craft held', "its line's end")}
    AFTER['too weak for its line'] = (('too weak for its line, and not on its way down', lambda was, now, _no: was['row'] not in (3, 9)
                                       or was['wreck'] or now['row'] == was['row'] + 1),)
    for _word in ('a pass', "its line's end", 'too weak for its line', 'struck', "a wait's time"):
        AFTER[_word] = AFTER.get(_word, ()) + (('told landed, and not held there', lambda was, now, _no: was['landed'] or not now['landed']),)
    AFTER['begun again'] = (('begun again, and not as it began', lambda _was, now, _no: now['row'] == 0 and now['run'] == drives.REST
                             and not now['wreck'] and now['pack'] == 'full'),)

    def __init__(self, page=qflight, craft=quad):
        self.page, self.craft, self.heat = page, craft, Heat()
        self.rotors, self.sky, self.law, self.t = [rotor(self.heat)], Sky(), aerokin.fresh(), 0.0
        self.route = aerobatics.routine(CARD)
        self.flight = dict(page.fresh(), stage=CARD[0][0], needs=NEEDS, air=None, eyes=None)
        self.told = {'over': False, 'weak': False}

    def state(self):
        row, run = self.route['row'], self.route.get('run')
        return dict(_flags(self.rotors[0]), row=row, wreck=self.flight['wreck'] is not None, pack=_pack(self.flight['cells']['left']),
                    hot=self.heat.hold < pull.I_MAX, gates=self.sky.gates, lap=bool(self.flight['lap']), left=run is not None,
                    landed=bool(self.route['landed']))

    def save(self):
        kept = {k: v for k, v in self.flight.items() if k != 'core'}
        route = {k: v for k, v in self.route.items() if k not in ('card', 'plan', 'seen')}
        return (_copied(self.rotors[0]), copy.deepcopy(kept), copy.deepcopy(route), copy.deepcopy(self.law), self.t,
                self.heat.hold, dict(vars(self.sky)))

    def load(self, kept):
        turned, flight, route, law, self.t, self.heat.hold, sky = kept
        _laid(self.rotors[0], turned)
        self.flight.update(copy.deepcopy(flight))
        plan, card = self.route['plan'], self.route['card']
        self.route.clear()
        self.route.update(copy.deepcopy(route), plan=plan, card=card)
        self.law.clear()
        self.law.update(copy.deepcopy(law))
        vars(self.sky).update(sky)

    def passed(self, held=False, over=False, weak=False):
        self.law['held'], self.told = held, {'over': over, 'weak': weak}
        for self.t, _frame in self.page.passed(self.rotors, self.sky, self.route, self.law, self.flight, self.t, qflight.STEP_S,
                                               **({} if self.page is qflight else {'craft': self.craft})):
            pass

    def weakened(self):
        """A pass of a line its rotors have not the pull for, and the next."""
        self.passed(weak=True)
        self.passed()

    def heated(self, hold):
        self.heat.hold = hold

    def charged(self, name):
        self.flight['cells']['left'] = PACKS[name]

    def struck(self):
        self.sky.hit = 'tree'
        self.passed()

    def waited(self):
        """What the flight waits out, waited out: a start, a wreck, a pack's change."""
        if self.flight['wreck'] is not None:
            self.flight['wreck']['for'] = qflight.CRASH_S
        self.flight['stood'] = qflight.SWAP_S * (self.flight['stage'] == 'swap')
        for _ in range(1 + 2 * isinstance(self.rotors[0]['run'], drives.Start)):
            self.passed()

    def reset(self):
        craft = types.SimpleNamespace(CARD=CARD, NEEDS=NEEDS, begun=lambda law, _flight: (law.clear(), law.update(aerokin.fresh())), reset=qflight.reset)
        there = types.SimpleNamespace(flown=craft, flight=self.flight, sky=self.sky, route=self.route, law=self.law, rotors=self.rotors,
                                      t=self.t, frame=None, epoch=0, repertoire=repertoire.of(craft), told=None)
        flying.Flight.apply(there, {'reset': True})
        self.sky.stand(False)


class _Still:

    """The page's flight with nothing of the frame's in it: the core, the payload, the heat of a strip."""

    def __init__(self, machine):
        self.machine = machine

    def _flown(self, rotors, *_args, **_craft):
        """A step of the rotors at a flight's speed."""
        for r in rotors:
            r['ask'] = r['rig'].board.drive.ask = 3.0 * IDLE
            drives.turned(r, qflight.STEP_S)

    def _seen(self, _law, _frame, dt, *_pull):
        return dict(self.machine.told, dt=dt, pitch=1.0)

    def __enter__(self):
        self.was = (qflight.flown, hflight.flown, aerokin.seen, aerokin.step, qflight.aero.payload, flying.step_sink)
        qflight.flown = hflight.flown = self._flown
        aerokin.seen, aerokin.step = self._seen, lambda *_a, **_k: None
        qflight.aero.payload, flying.step_sink = (lambda payload: payload), (lambda *_a, **_k: None)
        return self

    def __exit__(self, *_exc):
        (qflight.flown, hflight.flown, aerokin.seen, aerokin.step, qflight.aero.payload, flying.step_sink) = self.was


def test_a_rotors_drive_walked(report):
    """A rotor told a pass on its pad, of its spool, in the air, struck and put back, in every state it comes to."""
    sink, flying.step_sink = flying.step_sink, lambda *_a, **_k: None
    try:
        walk = walked(Rotor())
    finally:
        flying.step_sink = sink
    report.check("a rotor's drive: at rest, started, driven, let go, and no other way between them", walk.right, walk.said())


def test_a_flight_walked(report):
    """The quad's page and the governed crafts', on a card of two flights: every word in every state."""
    from machine.aircraft import helicopter
    for name, page, craft in (("the quad's", qflight, quad), ("the governed crafts'", hflight, helicopter)):
        machine = Flown(page, craft)
        with _Still(machine):
            walk = walked(machine)
        report.check('%s flight: off its pad fit alone, its rotors driven in the air, its wreck let go, its reset whole' % name,
                     walk.right, walk.said())


def test_a_held_row_is_all_in(report):
    """Every craft's card: a row that waits to be `held` is eased in by its seconds. Held while it is eased is held where the
    easing is, not where the row goes: a stand 1.2 m under a line's end was passed in a step."""
    from terminal.views.aerobat import flight as aflight
    from terminal.views.heli700 import flight as h7flight
    from terminal.views.heliquad import flight as hqflight
    from terminal.views.ornithopter import flight as oflight
    rows = [(name, *row) for name, page in (('quad', qflight), ('heliquad', hqflight), ('helicopter', hflight), ('heli700', h7flight), ('ornithopter', oflight),
                                            ('aerobat', aflight))
            for row in page.CARD]
    held = [(name, stage, seconds, over) for name, stage, _give, seconds, over, waits in rows if 'held' in waits.split()]
    late = [row for row in held if row[3] > row[2]]
    report.check("each of the cards' rows that waits to be held is all in by then", len(held) >= 20 and not late,
                 '%d such rows of %d, %s' % (len(held), len(rows), late or 'none left in its ramp'))


TESTS = (test_a_rotors_drive_walked, test_a_flight_walked, test_a_held_row_is_all_in)
