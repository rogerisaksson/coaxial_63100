"""The robot's telemetry reduced: analyzers firing sparse events on its body's own triggers.

    w = watch.Watch()                       # every analyzer in machine/analyzers, or a folder given
    events = w.step(snap)                   # a snapshot (`introspect.Tap`) in, its events out
    python -m machine.process.introspect --attach PORT --events    # a page's events, a JSON line each
    python -m machine.process.introspect --attach PORT --gate      # a gate armed on those marked capture
    watch.recorded(s, 'humanoid_<time>')    # introspect.RECORDINGS/<name>.jsonl: 60 Hz, captures whole

An analyzer is a file of its folder: `laid(meta) -> state` and `step(state, snap) -> [event, ..]`,
most passes none; `meta` the robot's code's own numbers (`meta`): its joints, each drive's rated
speed, its weight, its natural time. The folder is read again as a file there is saved, added
or taken away - while the robot runs: a file changed is loaded anew, its state laid again; one removed is
dropped; one that raises is told once and held off till its file changes, the rest firing on. Each event
carries the pass's time and its analyzer's name.

An event an analyzer marks `capture` is a trigger for a gate armed without triggers of its own
(`machine.rig.gate`): the robot's streams on their own clocks over the half swing of its leg before it
and after (`takes.ENTER_S`, pi sqrt(leg/g)) written to a file, the gate armed again.
"""
import glob
import importlib.util
import os
import time
from typing import Any

from machine.body import stamped

#: Where the robot's analyzers are, one a file.
FOLDER = os.path.join(os.path.dirname(os.path.dirname(__file__)), 'analyzers')
#: How often the folder is read again, s of the wall: a file saved is in within it.
RESCAN_S = 1.0


def meta() -> dict[str, Any]:
    """The robot's code's own numbers an analyzer weighs by: its joints (`figure.JOINTS`), each drive's rated
    speed, deg/s (its manifest's), its weight, N, its natural time, s (`takes.TICK_S`: sqrt(leg/g)),
    the surety its brace takes it over below (`motion.BRACE_SURETY`)."""
    from machine.body import defrobot
    from machine.law import motion
    from machine.texts import takes
    from machine.body.figure import JOINTS
    r = defrobot.read() or {'drives': {}, 'body': {'weight': float('nan')}}
    return {'joints': list(JOINTS), 'rated': {j: float(r['drives'][j]['speed']) for j in JOINTS if j in r['drives']},
            'weight': float(r['body']['weight']), 'natural_s': float(takes.TICK_S), 'brace': motion.BRACE_SURETY}


class Watch:

    """The analyzers of `folder` over the robot's snapshots, read again as its files change."""

    def __init__(self, folder=FOLDER, laid_meta=None):
        self.folder, self.meta = folder, laid_meta if laid_meta is not None else meta()
        self.on, self.read_at, self.epoch = {}, -float('inf'), None

    def _load(self, path, text=None):
        """(module, its state) of the analyzer file at `path`, laid anew from its bytes `text` (read where none) -
        never from a bytecode cache, which tells a source by its second and size: rewritten at its size in that
        second, a reload ran the old."""
        spec = importlib.util.spec_from_file_location('analyzer_' + os.path.basename(path)[:-3], path)
        if spec is None or spec.loader is None:
            raise ImportError('no analyzer at %s' % path)
        if text is None:
            with open(path, 'rb') as f:
                text = f.read()
        mod = importlib.util.module_from_spec(spec)
        exec(compile(text, path, 'exec'), vars(mod))
        return mod, mod.laid(self.meta)

    def scan(self, t):
        """The folder read again: [event] of each analyzer loaded, reloaded, dropped or failing - a file told changed
        by its stat, by its bytes too while that cannot vouch for them (`stamped.settled`)."""
        out, files = [], {os.path.basename(p)[:-3]: p for p in glob.glob(os.path.join(self.folder, '*.py'))
                          if not os.path.basename(p).startswith('_')}
        for name in set(self.on) - set(files):
            del self.on[name]
            out.append({'t': t, 'analyzer': name, 'event': 'dropped'})
        for name, path in files.items():
            (st,), vouched = stamped.settled((path,), self.folder)
            stamp, was = (st.st_size, st.st_mtime_ns), self.on.get(name)
            # the bytes its stat was kept with (None: that vouched), False where the stat moved or none was kept
            told = was['text'] if was is not None and was['stamp'] == stamp else False
            if told is None:
                continue
            with open(path, 'rb') as f:
                text = f.read()
            kept = None if vouched else text
            if told == text:
                self.on[name]['text'] = kept
                continue
            try:
                mod, state = self._load(path, text)
                self.on[name] = {'mod': mod, 'state': state, 'stamp': stamp, 'text': kept, 'failed': False}
                out.append({'t': t, 'analyzer': name, 'event': 'reloaded' if was else 'loaded'})
            except Exception as exc:
                self.on[name] = {'mod': None, 'state': None, 'stamp': stamp, 'text': kept, 'failed': True}
                out.append({'t': t, 'analyzer': name, 'event': 'error', 'error': '%s: %s' % (type(exc).__name__, exc)})
        return out

    def step(self, snap):
        """[event] of every analyzer on the snapshot `snap`, the folder read again where due."""
        t, out = float(snap.get('t', 0.0)), []
        if time.monotonic() - self.read_at >= RESCAN_S:
            self.read_at = time.monotonic()
            out.extend(self.scan(t))
        epoch = snap.get('body', {}).get('epoch')
        if self.epoch is not None and epoch != self.epoch:
            # a new epoch laid: the robot's time from 0 again, every analyzer's state laid anew
            for name, on in self.on.items():
                on['state'] = None if on['failed'] else on['mod'].laid(self.meta)
            out.append({'t': t, 'analyzer': 'watch', 'event': 'relaid', 'epoch': epoch})
        self.epoch = epoch
        fired = []
        for name, on in self.on.items():
            if on['failed']:
                continue
            try:
                fired.extend({'t': t, 'analyzer': name, **event} for event in on['mod'].step(on['state'], snap) or ())
            except Exception as exc:
                on['failed'] = True
                fired.append({'t': t, 'analyzer': name, 'event': 'error', 'error': '%s: %s' % (type(exc).__name__, exc)})
        return out + fired


def recorded(s, name):
    """The robot's session `s` recorded to `introspect.RECORDINGS`/`name`.jsonl (`gate.Scope`, `every_s`):
    every stream a sample each of its page's frames (`sprung.SAY_S`), and whole at its own clock over
    each window a capture the robot's analyzers mark opens - a transition, a hand-over to what bears the
    robot, a stumble, a fall -; a hook on its passes, on its snapshots (`introspect.Tap`).
    None, the recording under way ended, its last written."""
    from machine.process import introspect, sprung
    from machine.rig import gate, gate_writer
    was = s.pop('recording', None)
    if was is not None:
        was['on'] = False
        was['scope'].disarm(s, was['key'])
        # the recording's writer and hook let go with it: kept, each recording's writer ran on, a process and two
        # threads, and its hook stayed on the robot's passes holding its Tap, Watch and Scope, for the session's life
        was['scope'].close()
        s['let_go'] = was['scope'].writer.closing     # a next recording of the same name written after it
        s['each'].remove(was['hook'])
    if not name:
        return None
    scope, tap, w = gate.Scope(s.get('let_go')), introspect.Tap(), Watch()

    def told(notice):
        """What its writer never wrote said on the robot's page; its other notices nobody's."""
        if notice['event'] == gate_writer.LOST:
            s['refused'] = 'recording %s: its writer ended, its last not written' % name

    try:
        key = scope.arm(s, {'tag': 'record', 'file': name, 'every_s': sprung.SAY_S}, told)
    except BaseException:
        scope.close()
        raise
    r: dict[str, Any] = {'scope': scope, 'on': True, 'key': key}

    def hook(s):
        if not r['on']:
            return
        try:
            scope.passed(s)
            snap = tap.passed(s)
            if snap is not None:
                scope.fired(r['key'], w.step(snap))
            scope.closed(s)
        except Exception as exc:
            r['on'], s['refused'] = False, 'recording %s: %s: %s' % (name, type(exc).__name__, exc)
            scope.dropped(s)
    r['hook'] = hook
    s['each'].append(hook)
    s['recording'] = r
    return r


def unrecorded(s):
    """The robot's session's recording ended, where one is under way, and its writer waited for, WRITTEN_S at the most:
    whether it is written whole. Asked what was pending as it was let go, nothing was, and its file was read half written."""
    from machine.rig import gate_writer
    scope = (s.get('recording') or {}).get('scope')
    recorded(s, None)
    return scope is None or scope.writer.waited(gate_writer.WRITTEN_S)
