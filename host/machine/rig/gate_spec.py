"""A gate's spec told whole before it is armed: its window, its count, its streams and its file."""
import math
import typing

from machine.process import introspect
from machine.rig.gated import named

#: The longest a gate's window reaches either side of its trigger, s (`arm` refuses past it): the robot's rings are
#: laid as deep as its gates' windows (`gate.Scope._laid`), so this bounds what they hold.
GATE_MAX_WINDOW_S = 600.0


def windowed(spec):
    """A gate's `spec` with each of its fields told, its window's and its streams' seconds numbers; refused by name where one is
    none, past GATE_MAX_WINDOW_S, or a stream the robot has not (`_named`)."""
    from machine.errors import MachineError
    from machine.texts import takes
    half = float(takes.ENTER_S)
    spec = typing.cast(typing.Any, dict({'triggers': None, 'tag': None, 'pre_s': half, 'post_s': half, 'count': None,
                                         'streams': None, 'every_s': None, 'file': None},
                                        **{k: v for k, v in (spec or {}).items() if v is not None}))
    try:
        pre_s, post_s = float(spec['pre_s']), float(spec['post_s'])
        every_s = None if spec['every_s'] is None else float(spec['every_s'])
    except (TypeError, ValueError) as exc:
        raise MachineError('gate window seconds must be numeric') from exc
    if not (math.isfinite(pre_s) and math.isfinite(post_s)
            and 0.0 <= pre_s <= GATE_MAX_WINDOW_S and 0.0 <= post_s <= GATE_MAX_WINDOW_S):
        raise MachineError('gate pre_s and post_s must lie in [0, %g]' % GATE_MAX_WINDOW_S)
    if every_s is not None and not (math.isfinite(every_s) and every_s > 0.0):
        raise MachineError('gate every_s must be finite and positive')
    spec['pre_s'], spec['post_s'], spec['every_s'] = pre_s, post_s, every_s
    return _named(_counted(spec))


def _counted(spec):
    """A gate's `spec`, its count a whole number of windows, one or more, or none; refused where it is not: a 0 wrote one
    window all the same, and a word stood until the first window was written, in the robot's loop."""
    from machine.errors import MachineError
    count = spec['count']
    if count is not None and (type(count) is not int or count < 1):
        raise MachineError('gate count must be a whole number of windows, one or more: %r' % (count,))
    return spec


def _named(spec):
    """A gate's `spec`, its streams the robot's and its file a name in the recordings' folder (`gated.named`); refused by name
    where either is not."""
    from machine.errors import MachineError
    from machine.rig import streams
    unknown = sorted(set(spec['streams'] or ()) - set(streams.NAMES))
    if unknown:
        raise MachineError('no stream %s; the robot\'s streams: %s' % (', '.join(unknown), ', '.join(streams.NAMES)))
    if spec['file'] is not None and not named(spec['file']):
        raise MachineError('a gate\'s file is a name in %s, no folder and no device: %r' % (introspect.RECORDINGS, spec['file']))
    return spec
