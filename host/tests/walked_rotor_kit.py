"""The rotor's demo walked whole: a burst, the board off and on, its stages - `motions`' view[]."""
import copy
import types
from typing import Any

from terminal.views.rotor import motions
from walked_kit import Machine, walked

#: A word's time, s; a rotor's speed that reads as lost, rad/s electrical; the motor's pole pairs here.
TICK_S, LOST_RAD_S, PAIRS = 0.5, 1e5, 7.0
#: How a stage drives, told by kind: held or stepped by hand, coasting, spooled by its loop.
HAND, COAST, SPOOLED = 'by hand', 'coasting', 'spooled'


class _Clock:

    def __init__(self, t):
        self.t = t

    def now(self):
        return self.t


def _kind(stage):
    """How the cycle's `stage` drives (`motions.sweep`)."""
    _index, _segment, _name, _into, _seconds, rpm, _load, how = stage
    return HAND if how in ('hold', 'step') else COAST if rpm is None else SPOOLED


class Demo(Machine):

    """`motions.turn_the_handle` on a drive that keeps what it is written and a clock of the kit's own: `motions`' view[]
    told a frame, a burst, the board off and on, the demo on and off, a stage's end and a lost estimate, a frame after each."""

    WORDS = {
        'a frame': lambda m: m.frame(),
        'a burst asked': lambda m: m.burst(),
        "the burst's time passes": lambda m: m.burnt(),
        'the board off': lambda m: m.board('off'),
        'the board on': lambda m: m.board('sensorless'),
        'the demo on or off': lambda m: m.demo(),
        "a stage's end": lambda m: m.stage_ends(),
        'the estimate lost': lambda m: m.lost(),
    }
    STANDS = (
        ("the burst drives, its time past or its board off", lambda s: s['driving'] != motions.BURST or (s['on'] and s['bursts'])),
        ('the board off, and the shaft driven', lambda s: s['on'] or s['driving'] in (motions.UNDRIVEN, motions.CUT)),
        ('the board on, and nothing drives', lambda s: not s['on'] or s['driving'] in (motions.BURST, motions.DEMO)),
        ("a burst the board went off amid, its time running still", lambda s: s['driving'] != motions.CUT or not s['bursts']),
        ('the board off, and the loop said to have run or a stage held', lambda s: s['on'] or (not s['looped'] and s['stage'] is None)),
        ('the loop said to have run in a stage that is held, stepped or coasting', lambda s: not s['looped'] or s['kind'] == SPOOLED),
    )
    AFTER = {word: (
        ("a burst's current written, and no burst driving or just ended",
         lambda was, now, _no: now['_iq'] is None or abs(now['_iq']) < motions.BURST_HOLD_A or now['driving'] == motions.BURST
         or (was['driving'] == motions.BURST and now['driving'] == motions.DEMO)),
    ) for word in WORDS}
    AFTER['the estimate lost'] += (
        ('the estimate lost in a stage its loop drives, and the cycle not begun again',
         lambda was, now, _no: not (was['driving'] == motions.DEMO and now['driving'] == motions.DEMO and was['spin'] and was['kind'] in (COAST, SPOOLED))
         or now['stage'] == 0),)

    def __init__(self):
        self.wrote: list[dict[str, float]] = []
        self.view: dict[str, Any] = {
            'state': {'mode': 'sensorless', 'vdc': 24.0, 'omega_hat': 0.0, 'theta_hat': 0.0}, 'clock': _Clock(100.0),
            'burst_until': 0.0, 'driving': motions.UNDRIVEN, 'load': False, 'spin': False, 'spin_at': 100.0, 'iq': 0.0,
            'source': 'model', 'j': 2e-4, 'b': 1e-5, 'said': '', 'stage': None,
            'params': {'motor_lambda': motions.LAMBDA_WB, 'motor_pole_pairs': PAIRS, 'drv_w_hi': 0.0, 'drv_i_max': 40.0}}
        model = types.SimpleNamespace(configure=lambda **_laid: None, read=lambda: {'omega': 0.0})
        self.rig = types.SimpleNamespace(board=types.SimpleNamespace(drive=types.SimpleNamespace(
            write=lambda **told: self.wrote.append(told), hold=lambda: None, on=lambda _mode: None, model=model)))

    def frame(self, seconds=TICK_S):
        self.view['clock'].t += seconds
        motions.turn_the_handle(self.rig, self.view)

    def _word(self):
        del self.wrote[:]

    def burst(self):
        """B, as the page's key asks it (`keys._key_burst`)."""
        now = self.view['clock'].now()
        self.view['burst_at'], self.view['burst_until'] = now, now + motions.BURST_S + motions.BURST_HOLD_S
        self.frame()

    def burnt(self):
        """Time to the burst's burn, a frame there, and past its end: a page's frames come many a second."""
        left = self.view['burst_until'] - self.view['clock'].now()
        if left > 0.5 * motions.BURST_HOLD_S:
            self.frame(left - 0.5 * motions.BURST_HOLD_S)
        self.frame(max(0.0, self.view['burst_until'] - self.view['clock'].now()) + TICK_S)

    def board(self, mode):
        self.view['state']['mode'] = mode
        self.frame()

    def demo(self):
        """The demo's key (`keys._key_spin`)."""
        view = self.view
        view['spin'], view['spin_at'], view['entered'] = not view['spin'], view['clock'].now(), None
        if not view['spin']:
            self.rig.board.drive.write(omega_target=0.0, iq_ref=0.0)
        self.frame()

    def stage_ends(self):
        stage = motions.stage_at(self.view, self.view['clock'].now())
        self.frame(stage[4] - stage[3] + 1e-3)

    def lost(self):
        self.view['state']['omega_hat'] = LOST_RAD_S
        self.frame()
        self.view['state']['omega_hat'] = 0.0

    def tell(self, word):
        self._word()
        return super().tell(word)

    def state(self):
        view, now = self.view, self.view['clock'].now()
        on, runs = view['state']['mode'] != 'off', view['spin'] and view['driving'] == motions.DEMO
        stage = motions.stage_at(view, now)
        iq = [told['iq_ref'] for told in self.wrote if 'iq_ref' in told]
        return {'driving': view['driving'], 'on': on, 'bursts': now < view['burst_until'], 'spin': view['spin'],
                'looped': (view.get('entered') or motions.NOWHERE)[1], 'stage': (view.get('entered') or motions.NOWHERE)[0], 'kind': _kind(stage) if runs else None,
                '_iq': max(iq, key=abs) if iq else None}

    def save(self):
        kept = {k: v for k, v in self.view.items() if k != 'clock'}
        return copy.deepcopy(kept), self.view['clock'].now()

    def load(self, kept):
        view, now = copy.deepcopy(kept)
        self.view = dict(view, clock=_Clock(now))


def test_the_rotors_demo_in_every_order(report):
    """A frame, a burst, the board off and on, the demo on and off, a stage's end and a lost estimate, in every order: one of
    the three drives and none with the board off; a burst the board goes off amid is over, and no burst's current is
    written but by a burst or as it ends; the board off, the cycle's stage and its loop are let go. Kept as a flag the
    burst set, a burst cut by the board was still on 20 s later as the board came on, and its 80 A were written."""
    walk = walked(Demo())
    report.check("the rotor's demo told anything in any order: a burst's current is written by a burst alone, and the board "
                 'off lets all go', walk.right, walk.said())
    kept, motions.driven = motions.driven, lambda was, on, bursts: (motions.UNDRIVEN if not on and was != motions.BURST else was if not on
                                                                    else motions.BURST if bursts or was == motions.BURST and not on else motions.DEMO)
    try:
        blind = walked(Demo())
    finally:
        motions.driven = kept
    report.check('a burst kept through the board off is told by the walk', not blind.right, blind.said())


TESTS = (test_the_rotors_demo_in_every_order,)
