"""The tour: the robot's scenes one after another, commanded as an agent commands it.

Each step lays a scene and sends what a player's keys or an agent send - a twist, a verb, a
push - at its seconds; the view looks where it is told. Nothing in it presses a key.
"""
import bisect
import itertools
import math
from typing import Any

from machine import libm
from machine.body import peripherals

_T = peripherals.world()['tour']
#: (twists, m/s and rad/s) a walk, a stop, an arc each way (`peripherals.world()['tour']`).
WALK = (_T['walk_m_s'], 0.0, 0.0)
STOP = (0.0, 0.0, 0.0)
LEFT = (_T['walk_m_s'], 0.0, _T['yaw_rad_s'])
RIGHT = (_T['walk_m_s'], 0.0, -_T['yaw_rad_s'])

#: (label, seconds, [(at s, kind, value)]): kind 'scene', 'twist', 'say', 'push' (N, from
#: the view's side), 'look' ((yaw, pitch) deg).
STEPS = [
    ('Look round the lodge', 4.0, [
        (0.0, 'scene', 'lodge'), (0.5, 'look', (205.0, 8.0)), (2.0, 'look', (155.0, 8.0)),
        (3.5, 'look', (180.0, 8.0))]),
    ('Sit on the chair and rise', 14.0, [
        (0.0, 'scene', 'flat'), (0.5, 'say', 'sit_chair'), (8.5, 'say', 'rise_chair')]),
    ('Lie on the bed and rise', 15.0, [
        (0.0, 'scene', 'flat'), (0.5, 'say', 'lie_bed'), (9.5, 'say', 'rise_bed')]),
    ('Lie on the mattress and rise', 22.0, [
        (0.0, 'scene', 'mattress'), (0.5, 'say', 'lie_floor'), (11.0, 'say', 'rise_floor')]),
    ('Out through the door', 10.0, [(0.0, 'scene', 'flat'), (0.5, 'say', 'exit_door')]),
    ('Over the rug', 9.0, [(0.0, 'scene', 'rug'), (0.5, 'twist', WALK), (5.5, 'twist', STOP)]),
    ('Over the sill', 9.0, [(0.0, 'scene', 'sill'), (0.5, 'twist', WALK), (5.5, 'twist', STOP)]),
    ('Into the wall', 9.0, [(0.0, 'scene', 'wall'), (0.5, 'twist', WALK), (4.5, 'twist', STOP)]),
    ('Into the tree', 9.0, [(0.0, 'scene', 'tree'), (0.5, 'twist', WALK), (4.5, 'twist', STOP)]),
    ('On ice', 10.0, [(0.0, 'scene', 'ice'), (0.5, 'twist', WALK), (6.5, 'twist', STOP)]),
    ('On snow', 10.0, [(0.0, 'scene', 'snow'), (0.5, 'twist', WALK), (6.5, 'twist', STOP)]),
    ('Through the hole', 9.0, [(0.0, 'scene', 'hole'), (0.5, 'twist', WALK), (5.5, 'twist', STOP)]),
    ('Up the stairs', 14.0, [(0.0, 'scene', 'stairs'), (0.5, 'twist', WALK), (10.5, 'twist', STOP)]),
    ('Down the stairs', 14.0, [
        (0.0, 'scene', 'stairs_down'), (0.5, 'twist', WALK), (10.5, 'twist', STOP)]),
    ('Weave', 10.0, [
        (0.0, 'scene', 'flat'), (0.5, 'twist', WALK), (1.5, 'twist', LEFT), (2.5, 'twist', WALK),
        (3.5, 'twist', RIGHT), (4.5, 'twist', WALK), (5.5, 'twist', STOP)]),
    ('Shoved, %.0f N' % _T['push_n'], 6.0, [(0.0, 'scene', 'flat'), (1.0, 'push', _T['push_n'])]),
]


_SAY_THOUGHTS = {
    'sit_chair': 'Walk over to the chair and sit down.',
    'rise_chair': 'Stand back up from the chair.',
    'lie_bed': 'Walk over to the bed and lie down.',
    'rise_bed': 'Sit up and rise from the bed.',
    'lie_floor': 'Lower onto the floor mattress and rest.',
    'rise_floor': 'Push up and rise from the mattress.',
    'exit_door': 'Walk to the doorway, push the door open and go out.',
    'hop': 'Charge and execute a two-footed jump.',
    'hop_up_chair': 'Hop up onto the chair seat.',
    'hop_down_chair': 'Hop down from the chair seat.',
    'crouch': 'Lower into a balanced crouch.',
    'stand': 'Settle into a quiet upright stand.',
}

_CMD_FMT = {
    'twist': lambda v: 'twist=(%+.2f,%+.2f,%+.2f)' % (float(v[0]), float(v[1]), float(v[2])),
    'push': lambda v: 'push=%.0fN' % float(v),
    'look': lambda v: 'look=(%.0f,%.0f)' % (float(v[0]), float(v[1])),
    'entries': lambda v: 'play=%s' % ','.join(str(e[0]) for e in v),
}

_TWIST_THOUGHTS = {
    STOP: 'Brake and settle to a stand.',
    LEFT: 'Arc left around the room.',
    RIGHT: 'Arc right around the room.',
}


def format_cmd(kind, value=None) -> str:
    """Format a dispatched agent/LLM command for the viewport and HUD feed."""
    return {
        True: lambda k, _v: ' '.join('%s=%s' % (key, format_cmd(key, val).split('=', 1)[-1]) for key, val in k.items()),
        False: lambda k, v: _CMD_FMT.get(k, lambda val: '%s=%s' % (k, val))(v),
    }[isinstance(kind, dict)](kind, value)


def _twist_thought(value, label):
    vx, vy = float(value[0]), float(value[1])
    fallback = next(filter(lambda ct: ct[0], (
        (vx > _T['sprint_thought_m_s'], 'Sprint forward across the floor.'),
        (vx > 0.0, 'Walk forward (%s).' % (label.lower() or 'steady gait')),
        (vx < 0.0, 'Walk backward carefully.'),
        (bool(vy), 'Sidestep laterally.'),
        (True, 'Turn in place.'),
    )))[1]
    return _TWIST_THOUGHTS.get(tuple(value)) or fallback


_KIND_THOUGHTS = {
    'say': lambda v, lbl: _SAY_THOUGHTS.get(v, lbl or ('say %s' % v)),
    'twist': _twist_thought,
    'scene': lambda v, lbl: 'Prepare room scene: %s (%s).' % (v, lbl.lower() or v),
    'push': lambda v, _lbl: 'Apply %.0f N external disturbance.' % float(v),
    'look': lambda v, _lbl: 'Pan stereo gaze to yaw %.0f deg.' % float(v[0]),
}


def thought_for(kind, value, label=''):
    """Natural-language LLM directive describing `(kind, value)` within `label`."""
    return _KIND_THOUGHTS.get(kind, lambda v, lbl: lbl or ('%s %s' % (kind, v)))(value, label)


_RISE_WORDS = ('rise', 'up', 'stand', 'wake')
_DOING_RISE = {
    'seated': 'rise_chair', 'sit_chair': 'rise_chair', 'approach': 'rise_chair', 'lower': 'rise_chair',
    'bed_rest': 'rise_bed', 'lie_bed': 'rise_bed', 'sit_edge': 'rise_bed', 'recline': 'rise_bed',
    'floor_rest': 'rise_floor', 'lie_floor': 'rise_floor', 'kneel': 'rise_floor',
}


def _say_plan(verb):
    return {'thought': _SAY_THOUGHTS[verb], 'cmds': [{'say': verb}], 'tour': False}


def _stop_plan(_q, now):
    verb = _DOING_RISE.get(str((now or {}).get('doing', '')), 'stand')
    cmd = {'stand': {'twist': STOP, 'say': 'stand'}}.get(verb, {'say': verb})
    return {'thought': _SAY_THOUGHTS.get(verb, _SAY_THOUGHTS['stand']), 'cmds': [cmd], 'tour': False}


def _rise_or(q, down, up):
    return (down, up)[any(w in q for w in _RISE_WORDS)]


def _strafe_plan(q, _now):
    side, sgn = (('left', 1.0), ('right', -1.0))['right' in q]
    return {'thought': 'Sidestepping %s at %.2f m/s.' % (side, _T['strafe_m_s']),
            'cmds': [{'twist': (0.0, sgn * _T['strafe_m_s'], 0.0)}], 'tour': False}


def _turn_plan(q, _now):
    side, sgn = (('left', 1.0), ('right', -1.0))['right' in q]
    return {'thought': 'Turning %s in place.' % side,
            'cmds': [{'twist': (0.0, 0.0, sgn * _T['yaw_rad_s'])}], 'tour': False}


PROMPT_RULES = (
    (('tour', 'bustle', 'explore', 'around the room', 'show me'),
     lambda _q, _n: {'thought': 'Starting autonomous LLM tour of the room.', 'cmds': [], 'tour': True}),
    (('door', 'exit', 'outside', 'leave', 'go out'),
     lambda _q, _n: _say_plan('exit_door')),
    (('armchair', 'chair', 'sit'),
     lambda q, _n: _say_plan(_rise_or(q, 'sit_chair', 'rise_chair'))),
    (('mattress', 'floor'),
     lambda q, _n: _say_plan(_rise_or(q, 'lie_floor', 'rise_floor'))),
    (('bed', 'lie', 'sleep', 'rest'),
     lambda q, _n: _say_plan(_rise_or(q, 'lie_bed', 'rise_bed'))),
    (('jump', 'hop', 'leap'),
     lambda q, _n: {'thought': _SAY_THOUGHTS['hop'],
                    'cmds': [{'charge': float(not ('short' in q or 'small' in q)), 'say': 'hop'}], 'tour': False}),
    (('crouch', 'squat', 'duck'),
     lambda _q, _n: _say_plan('crouch')),
    (('run', 'sprint', 'jog'),
     lambda _q, _n: {'thought': 'Sprinting forward at %.2f m/s.' % _T['sprint_m_s'],
                     'cmds': [{'twist': (_T['sprint_m_s'], 0.0, 0.0)}], 'tour': False}),
    (('back', 'reverse'),
     lambda _q, _n: {'thought': 'Walking backward at %.2f m/s.' % _T['back_m_s'],
                     'cmds': [{'twist': (-_T['back_m_s'], 0.0, 0.0)}], 'tour': False}),
    (('sidestep', 'strafe'), _strafe_plan),
    (('turn', 'spin'), _turn_plan),
    (('stop', 'halt', 'stand', 'rise', 'get up'), _stop_plan),
)


def _knows(q, words):
    """Whether a rule's `words` name the prompt `q`: a phrase within it, a word among its words -
    'run' within 'runt' sprinted the robot at a prompt that said nothing it knows."""
    toks = q.split()
    return any(w in (toks, q)[' ' in w] for w in words)


_UNKNOWN_PROMPT = lambda _q, _n: {
    'thought': 'No words I know in that - the chat hint lists what I take.', 'cmds': [], 'tour': False}


def compile_prompt(text, now=None):
    """Compile an operator prompt into LLM thought and structured gynoid commands - English words;
    the operator's own language is englished before this (`coaxial_ollama.gynoid_words`). Words no
    rule knows move nothing: the unmatched default walked the robot's 0.69 m/s into the wall."""
    q = (text or '').strip().lower()
    fn = next(filter(lambda wf: _knows(q, wf[0]), PROMPT_RULES), (None, _UNKNOWN_PROMPT))[1]
    return fn(q, now)


from machine.errors import noop as _noop

#: Doing required (with no joint program playing) before a tour rise verb fires, and after it before the step ends.
_WAIT_BEFORE: dict[Any, Any] = {'rise_chair': 'seated', 'rise_bed': 'bed_rest'}
_WAIT_AFTER: dict[Any, Any] = {'rise_chair': ('stand', 'rest'), 'rise_bed': ('stand', 'rest')}
_NO_BEFORE = (math.inf, None, '')
_NO_AFTER = (None, ())


class HouseTour:

    """The tour's precompiled 1D timeline, LLM thought stream, and dispatched event log."""

    def __init__(self, steps=None, loop=False):
        self.steps = list(steps or STEPS)
        self.loop = loop
        self._ends = tuple(itertools.accumulate(float(s[1]) for s in self.steps))
        self._starts = (0.0,) + self._ends[:-1]
        self.total_s = (self._ends or (0.0,))[-1]
        self._events = tuple(
            (t0 + float(at), (s_idx, e_idx), label, kind, val)
            for s_idx, (t0, (label, _dur, evs)) in enumerate(zip(self._starts, self.steps))
            for e_idx, (at, kind, val) in enumerate(evs)
        )
        self._before = dict(map(
            lambda ev: (ev[1][0], (ev[0], ev[1], _WAIT_BEFORE[ev[4]])),
            filter(lambda ev: ev[3] == 'say' and ev[4] in _WAIT_BEFORE, self._events)))
        self._after = dict(map(
            lambda ev: (ev[1][0], (ev[1], _WAIT_AFTER[ev[4]])),
            filter(lambda ev: ev[3] == 'say' and ev[4] in _WAIT_AFTER, self._events)))
        self.t = 0.0
        self.done = False
        self._dwell = 0.0
        self._hold = 0.0
        self._dispatched = set()
        self.history = []
        self.last_thought = 'Starting autonomous LLM tour of the room.'
        self.last_cmd = 'tour=start'

    @property
    def step_idx(self):
        active = min(bisect.bisect_right(self._ends, self.t - 1e-5), max(0, len(self.steps) - 1))
        return (active, len(self.steps))[self.done]

    def _step_label(self, idx):
        return self.steps[idx][0]

    def _idle_label(self, _idx):
        return ('IDLE', 'TOUR COMPLETE')[self.done]

    def current_label(self):
        """The step under way."""
        idx = self.step_idx
        in_range = (not self.done) and (0 <= idx < len(self.steps))
        return (self._idle_label, self._step_label)[in_range](idx)

    def reset(self):
        """From the start."""
        self.t, self.done, self._dwell, self._hold = 0.0, False, 0.0, 0.0
        self._dispatched.clear()

    def _emit(self, key, label, kind, value, state):
        self._dispatched.add(key)
        th, cm = thought_for(kind, value, label), format_cmd(kind, value)
        self.last_thought, self.last_cmd = th, cm
        hist_cap, chat_cap = int(_T['history_cap']), int(_T['chat_rows_cap'])
        self.history = (self.history + [(th, cm)])[-hist_cap:]
        state['llm_last'] = (th, cm)
        state['llm_feed'] = (state.get('llm_feed', []) + [(th, cm)])[-hist_cap:]
        rows: list = list(state.get('chat_rows') or ())
        rows.extend([('label', '  tour [%s]: %s' % (label, cm)), (None, th)])
        state['chat_rows'] = rows[-chat_cap:]
        sent(kind, value, state)

    def _gate(self, idx, t_end, state, dt):
        raw = state.get('now')
        d_now = ({}, raw)[isinstance(raw, dict)]
        live = ('t' in d_now) and (not bool(d_now.get('fallen')))
        doing, playing = d_now.get('doing'), d_now.get('playing')
        ev_at, ev_key, target = self._before.get(idx, _NO_BEFORE)
        pre_need = live and (ev_key is not None) and (ev_key not in self._dispatched) and (self.t + dt >= ev_at - 1e-4)
        af_key, af_targets = self._after.get(idx, _NO_AFTER)
        post_need = (live and (not pre_need) and (af_key is not None) and (af_key in self._dispatched)
                     and (self.t + dt >= t_end - 1e-4))
        active = pre_need or post_need
        matched = (doing in af_targets, doing == target)[pre_need]
        # a rise is over with its leave: told by the stand alone, the tour went on as the robot's tread off its bed began
        ready = (playing is None) and matched and not d_now.get('leaving')
        cap = (_T['rise_wait_cap_s'], _T['seat_wait_cap_s'])[pre_need]
        dwell_next = (0.0, self._dwell + dt)[active and ready]
        hold_next = (0.0, self._hold + dt)[active]
        holding = active and (dwell_next < _T['seat_dwell_s']) and (hold_next < cap)
        self._dwell = (0.0, dwell_next)[holding]
        self._hold = (0.0, hold_next)[holding]
        limit = (t_end - 1e-4, ev_at - 1e-4)[pre_need]
        return holding, limit

    def _advance(self, state, dt):
        idx = self.step_idx
        t_end = self._ends[idx]
        due = filter(lambda ev: ev[1][0] == idx and ev[0] <= self.t + 1e-9 and ev[1] not in self._dispatched,
                     self._events)
        for _at, key, label, kind, value in due:
            self._emit(key, label, kind, value, state)
        holding, limit = self._gate(idx, t_end, state, dt)
        t_next = (self.t + dt, min(self.t + dt, limit))[holding]
        at_edge = (t_next >= t_end - 1e-5) and (self.t < t_end - 1e-5)
        self.t = (t_next, t_end)[at_edge]
        over = self.t >= self.total_s - 1e-5
        self.done = over and not self.loop
        (_noop, self.reset)[over and self.loop]()

    def step(self, state, dt):
        """`dt` s on: query the flat timeline table for due events and advance `self.t`."""
        (self._advance, _noop)[self.done or not self.steps](state, dt)


def _send_scene(value, state):
    state['scenario'] = value
    state['body'].send(scenario=value)


def _send_push(value, state):
    yaw = math.radians(state.get('yaw', 180.0))
    state['body'].send(push=(-value * libm.sin(yaw), 0.0, -value * libm.cos(yaw)), seconds=_T['push_s'])


def _send_look(value, state):
    state['yaw'], state['pitch'] = value


_SENT_DISPATCH = {
    'scene': _send_scene,
    'twist': lambda v, st: st['body'].send(twist=v),
    'say': lambda v, st: st['body'].send(say=v),
    'push': _send_push,
    'look': _send_look,
}


def sent(kind, value, state):
    """One of a step's commands: a scene, a twist, a verb or a push to the robot's body; a look to the
    view."""
    _SENT_DISPATCH[kind](value, state)
