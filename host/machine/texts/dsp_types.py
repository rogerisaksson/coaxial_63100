"""Shared AST/value types, alias tables, and gait modulation helpers for `machine.texts.dsp`."""
import collections
import copy
import operator
from typing import Any

from machine.errors import MachineError

#: An op on a param, `(:scale 1.2)`; a bare value sets. Clamped, an unset param takes the bound;
#: scaled or added, it keeps the op for the robot's own value.
Op = collections.namedtuple('Op', 'name value')
OPS: dict[str, Any] = {'set': lambda old, v: v, 'scale': operator.mul, 'add': operator.add,
       'clamp-min': lambda old, v: v if old is None else max(old, v),
       'clamp-max': lambda old, v: v if old is None else min(old, v)}
#: A law or a datum the robot's world resolves as it goes, `(:wrench-proportional :max-share 0.18)`,
#: `(:active-obstacle-handle-se3)`: its name and its params ({key: value}) or values (a tuple).
Law = collections.namedtuple('Law', 'name args')
#: Stage forms threaded from the gait they are given later: `(-> (lock-horizon-gaze) ..)`.
Pipeline = collections.namedtuple('Pipeline', 'forms env')
#: A stage: its parameters, its keys' default forms, its body; a transition's ops its body.
Stage = collections.namedtuple('Stage', 'name params keys body')
#: A function of the text's Common Lisp (`defun`): its lambda list, its body.
Defun = collections.namedtuple('Defun', 'name params body')
#: A lambda list's words.
LAMBDA = ('&optional', '&key')
#: A transition from a gait (to a gait): its sync trigger, its clock's slew, its bands, its bars,
#: its other acts as events.
Morph = collections.namedtuple('Morph', 'source target sync clock bands bars acts')
#: The runway's nodes and params by the suite's names; a param said of two.
NODE_ALIASES = {'clock': 'oscillator', 'sacroiliac-z': 'com-dynamics'}
ALIASES = {'target-bpm': 'bpm', 'swing-gate': 'even-step-swing-offset', 'flexion-cushion-rad': 'stance-yield-rad',
           'lfo-amp-rad': 'lfo-amplitude-rad', 'wave': 'waveform', 'width': 'stereo-width',
           'vertical-bounce-mm': 'vertical-oscillation-mm', 'damping': 'damping-ratio',
           'offset-rad': 'dc-offset-rad', 'cutoff-hz': 'lpf-cutoff-hz', 'slope-db': 'lpf-slope-db',
           'lag-rad': 'phase-lag-rad', 'headroom-rad': 'angular-ceiling-rad', 'ceiling-rad': 'angular-ceiling-rad',
           'velocity-sensitivity': 'velocity-gain', 'duck-depth-mm': 'modulation-depth-mm',
           'key-input': 'trigger-source', 'saturation-mode': 'saturation'}
SPLIT = {'stance-duty-pwm': ('duty-factor-l', 'duty-factor-r')}
#: The runway's transient shaper's params that land on its soft-clip node, the knee.
CLIP = ('stance-yield-rad', 'compliance')
#: The runway's filter bank: each filter modulates its :target's params.
FILTERS = ('dc-bias', 'butterworth-lpf', 'phase-delay', 'hard-mute')


def node(key):
    """A node's name, the suite's."""
    return NODE_ALIASES.get(key.lstrip(':'), key.lstrip(':'))


def pairs(args):
    """[(param, form)] of `:key form ..` args, the suite's names."""
    if len(args) % 2 or not all(isinstance(k, str) and k.startswith(':') for k in args[::2]):
        raise MachineError('keyword pairs wanted, %r found' % (args,))
    return [(ALIASES.get(str(k)[1:], str(k)[1:]), form) for k, form in zip(args[::2], args[1::2])]


def applied(old, v, where):
    try:
        kept = isinstance(v, Op) and old is None and v.name in ('scale', 'add')
        return v if kept or not isinstance(v, Op) else OPS[v.name](old, v.value)
    except TypeError as error:
        raise MachineError('%s: (:%s %r) of %r' % (where, v.name, v.value, old)) from error


def modulated(g, node_name, said):
    """A copy of gait `g`, `node_name`'s params `said` ({param: value or Op}) applied: that node copied,
    the rest - its trace's transitions among them - shared."""
    g = dict(g)
    at = g[node_name] = copy.deepcopy(g.get(node_name, {}))
    for param, v in said.items():
        for p in SPLIT.get(param, (param,)):
            at[p] = applied(at.get(p), v, '%s.%s' % (node_name, p))
    return g


def keyed(args):
    """How many of `args` lead as keyword pairs."""
    return next((k for k in range(0, len(args), 2) if not (isinstance(args[k], str) and args[k].startswith(':'))),
                len(args))
