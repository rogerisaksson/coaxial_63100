"""The robot's streams gated to a file as a scope acquires: a trigger, the windows around it, re-armed.

    scope = gate.Scope()                          # the robot's streams' rings, laid while a gate is armed
    key = scope.arm(s, spec, told)                # a gate: triggers, tag, pre_s, post_s, count, streams
    scope.passed(s); scope.fired(key, events); scope.closed(s)   # each pass; its analyzers' events
    scope.disarm(s, key)                          # taken off, an open window written as it stands
    gates = gate.read(path)                       # a file's gates: meta, trailer, each stream's samples
    python -m machine.rig.gate FILE [--field felt.QD]  # a file's gates told, a JSON line each

Armed, a gate waits for a trigger: an event of its analyzers its spec names ('analyzer.event'),
else one its analyzer marks capture. Fired, it takes its streams (`streams.STREAMS`) over [t -
pre_s, t + post_s] - half the robot's leg's swing each way unless told (`takes.ENTER_S`) -, written once
the post has passed; armed again till `count` gates are written (None, unbounded), a trigger
while its window is open held off and told in its trailer. The file, one an arming, is gate after
gate: a metadata line {'gate': its trigger's name, tag, event and time, the commit, the window, each stream
expected - what makes it and its words, its kind, period, the most it fits and fields -}; its records {'t',
's', 'v'} in time, the streams interleaved - one instant's in the robot's pass's order -, an aperiodic
stream's last before the window first: the value it held; a trailer {'gated': each stream's count, the
triggers held off, a cut}. A gate of `every_s` records between its windows too: its streams a
sample each `every_s` (the robot's page's 60 Hz), written a block a `post_s` behind it by `pre_s` - its
metadata named 'every', the span written its window -, a trigger's window whole at full rate
between them, drawn on a `post_s` past each trigger it holds off (cut 'continued' where it outlasts
its rings, opened on); `file` names its file. A vector's 'v' holds its fields at their offsets ('at', 'n'; 'of' the
names its entries are, 'each' their components, names-major); a record's is the record. The robot's loop
copies a window's samples and hands them on; a process of the scope's, fed through a pipe, encodes
and writes them - encoded beside its loop, a gate's JSON held its passes 0.4 s; handed on, 36 ms -
and ends as its pipe closes. The robot's page's worker is a daemon: a multiprocessing child it may not start.
"""
import collections
import itertools
import json
import math
import os
import queue
import re
import subprocess
import sys
import threading
import time
import typing

from machine.process import introspect
from machine.rig.gated import close_writer, named, piped as _piped, read, told, writer_argv, writes as _writes, written

_REEXPORT = (written,)

#: Where gates are written, a file an arming (`introspect.RECORDINGS`).
CAPTURES = introspect.RECORDINGS
#: The longest a gate's window reaches either side of its trigger, s (`arm` refuses past it): the robot's rings are
#: laid as deep as its gates' windows (`_laid`), so this bounds what they hold.
GATE_MAX_WINDOW_S = 600.0


def _ring(row, lay, span, s):
    """A stream's ring over `span` s of the robot: a vector's times and samples laid once, as deep as the
    span holds its periods; a record's a deque its samples past the span leave."""
    import numpy as np
    period = None if row.period is None else row.period(s)
    depth = 0 if lay is None else int(math.ceil(span / period)) + 1
    return {'key': None, 'lay': lay, 'span': span, 'period': period, 't': np.full(depth, np.nan),
            'v': np.empty((depth, (lay or {}).get('n', 0))), 'k': 0, 'd': collections.deque()}


def _append(ring, t, record):
    """`record` at `t` onto a record stream's ring; those past its span gone, the last before it kept."""
    d = ring['d']
    d.append((t, record))
    while len(d) > 1 and d[1][0] < t - ring['span']:
        d.popleft()


def _put(ring, t, row, s):
    """This pass's sample of `row` at `t` into its ring."""
    if ring['lay'] is None:
        return _append(ring, t, row.take(s, None, None))
    k = ring['k'] % len(ring['t'])
    row.take(s, ring['lay'], ring['v'][k])
    ring['t'][k], ring['k'] = t, ring['k'] + 1


def _window(ring, lo, hi, held=True):
    """(times, samples) of `ring` within [lo, hi] in time: a vector's rows copied; a record's
    records, an aperiodic one's last before `lo` first where `held` - the value it held."""
    import numpy as np
    if ring['lay'] is not None:
        idx = np.flatnonzero((ring['t'] >= lo) & (ring['t'] <= hi))
        idx = idx[np.argsort(ring['t'][idx], kind='stable')]
        return ring['t'][idx].tolist(), ring['v'][idx]
    held = [x for x in ring['d'] if x[0] < lo][-1:] if held and ring['period'] is None else []
    got = held + [x for x in ring['d'] if lo <= x[0] <= hi]
    return [t for t, _r in got], [r for _t, r in got]


def _thinned(ring, lo, hi, shut, every, last):
    """(times, samples) of `ring` in (lo, hi] - (lo, hi) where not `shut` -, a periodic stream's
    first each `every` s past the bucket `last[0]` it last gave, which it moves on; a record's whole."""
    import numpy as np
    t = ring['t'] if ring['lay'] is not None else np.array([x[0] for x in ring['d']], float)
    idx = np.flatnonzero((t > lo) & ((t <= hi) if shut else (t < hi)))
    idx = idx[np.argsort(t[idx], kind='stable')]
    if ring['period'] is not None and len(idx):
        b = np.floor(t[idx] / every)
        keep = np.r_[True, b[1:] != b[:-1]] & (b > last[0])
        idx, last[0] = idx[keep], float(b[keep][-1]) if keep.any() else last[0]
    if ring['lay'] is not None:
        return t[idx].tolist(), ring['v'][idx]
    return [float(t[i]) for i in idx], [ring['d'][i][1] for i in idx]


def _described(row, lay, s):
    """A stream as a gate's metadata tells it: what makes it, its words, kind, period, fields."""
    from machine.process import introspect
    from machine.rig import streams
    period = row.period(s) if row.period is not None else None
    of = {f['of'] for f in (lay or {}).get('fields', {}).values() if 'of' in f}
    names = dict({q: list(introspect.names_of(q)) for q in of if '.' in q}, **(lay or {}).get('names', {}))
    return {'by': row.by, 'says': streams.said(row.by), 'kind': 'record' if lay is None else 'vector',
            'period_s': period, **({} if lay is None else {'n': lay['n'], 'fields': lay['fields'], 'names': names})}


def _windowed(spec):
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
    return _named(spec)


def _named(spec):
    """A gate's `spec`, its streams the robot's and its file a name in CAPTURES (`gated.named`); refused by name
    where either is not."""
    from machine.errors import MachineError
    from machine.rig import streams
    unknown = sorted(set(spec['streams'] or ()) - set(streams.NAMES))
    if unknown:
        raise MachineError('no stream %s; the robot\'s streams: %s' % (', '.join(unknown), ', '.join(streams.NAMES)))
    if spec['file'] is not None and not named(spec['file']):
        raise MachineError('a gate\'s file is a name in %s, no folder and no device: %r' % (CAPTURES, spec['file']))
    return spec


class Scope:

    """The robot's streams' rings and the gates armed on them, in its loop's thread; a writer's process."""

    def __init__(self):
        self.gates: dict[int, typing.Any] = {}
        self.rings: dict[str, typing.Any] = {}
        self.polled: list[typing.Any] = []
        self.last: typing.Any = None
        self.clock: typing.Any = None
        self.epoch: typing.Any = None
        self.was: typing.Any = None
        self.jobs: typing.Any = None
        self.keys, self.writer, self.pending = itertools.count(), None, {}
        self._threads: tuple[threading.Thread, ...] = ()
        #: The last writer let go beside the loop (`dropped`): a next writer's pipe begins once it has ended.
        self._closing: threading.Thread | None = None

    def arm(self, s, spec, told):
        """A gate of `spec` - {triggers, tag, pre_s, post_s, count, streams, every_s, file}, each optional - armed in
        the robot's session `s`; `told(notice)` hears it armed and each gate written. The gate's key."""
        from machine.rig import streams
        spec = _windowed(spec)
        key = next(self.keys)
        os.makedirs(CAPTURES, exist_ok=True)
        path = os.path.join(CAPTURES, (spec['file'] or '%s_%s' % (time.strftime('%Y%m%d_%H%M%S'),
                                                                   re.sub(r'\W+', '_', spec['tag'] or 'gate'))) + '.jsonl')
        names = [n for n in streams.NAMES if spec['streams'] is None or n in spec['streams']]
        self.gates[key] = {'spec': spec, 'streams': names, 'told': told, 'path': path, 'armed': True, 'open': None, 'n': 0,
                           'from': float(s['g']['t']), 'buckets': {}}
        self._laid(s)
        told({'t': float(s['g']['t']), 'analyzer': 'gate', 'event': 'armed', 'streams': names, **spec, 'file': path})
        return key

    def disarm(self, s, key):
        """The gate `key` taken off, its open window written as it stands; the last gone, the rings."""
        g = self.gates.get(key)
        if g is None:
            return
        if g['open'] is not None:
            self._gated(s, key, 'disarmed')
        if g['spec']['every_s']:
            self._every(key, math.inf, True)
        del self.gates[key]
        if not self.gates:
            s['heard'], self.was, self.rings, self.polled, self.last = self.was, None, {}, [], None

    def dropped(self, s):
        """Every gate dropped, none written - a fault in the robot's telemetry -; its commands heard as
        before. The writer let go in a thread of its own, the gates queued to it written as `close` writes them: let
        go in the robot's loop, its threads waited for held the loop's pass seconds."""
        s['heard'] = self.was if self.was is not None else s['heard']
        self.gates, self.rings, self.polled, self.was, self.last, self.clock = {}, {}, [], None, None, None
        let_go = (self.writer, self.jobs, self._threads, self.pending)
        self.writer, self.jobs, self._threads, self.pending = None, None, (), {}
        closing = threading.Thread(target=close_writer, args=let_go, name='gate writer let go', daemon=False)
        try:
            closing.start()
        except RuntimeError:  # no thread to be had (the interpreter ending): let go here, as before
            close_writer(*let_go)
            return
        self._closing = closing

    def _laid(self, s):
        """The rings the robot's gates' streams need, as deep as the longest window and a law pass: those
        laid already kept where deep enough; its commands heard through the scope."""
        from machine.rig import streams
        span = max(g['spec']['pre_s'] + g['spec']['post_s'] for g in self.gates.values()) + streams.law(s)
        wanted = {n for g in self.gates.values() for n in g['streams']}
        old, self.rings = self.rings, {}
        for row in streams.STREAMS:
            keep = row.name in old and old[row.name]['span'] >= span
            self.rings.update({row.name: old[row.name] if keep else _ring(row, row.laid and row.laid(s), span, s)}
                              if row.name in wanted else {})
            self.rings[row.name]['meta'] = _described(row, self.rings[row.name]['lay'], s) if row.name in wanted else None
        for g in self.gates.values():
            g.setdefault('events', dict(_ring(streams.STREAMS[-1], None, span, s),
                                        meta=_described(streams.STREAMS[-1], None, s)))['span'] = span
        if self.was is None:
            self.was, s['heard'] = s['heard'], lambda entry: self._heard(s, entry)
        self.epoch = s['epoch']
        self.polled = [(row, self.rings[row.name]) for row in streams.STREAMS
                       if row.name in self.rings and row.due is not streams.pushed]

    def _heard(self, s, entry):
        """A command heard (epoch, pass, t, command): told on, and into the heard stream at its time."""
        self.was(entry)
        if entry[0] != self.epoch:
            self._rolled(s)
        ring = self.rings.get('heard')
        if ring is not None:
            _append(ring, float(entry[2]), entry[3])

    def _rolled(self, s):
        """A new epoch, the robot's time from its start: each open window written as it stands; the rings
        anew."""
        for key in [k for k, g in self.gates.items() if g['open'] is not None]:
            self._gated(s, key, 'epoch')
        for key in [k for k, g in self.gates.items() if g['spec']['every_s'] and 'events' in g]:
            self._every(key, math.inf, True)
        self.rings, self.last = {}, None
        for g in self.gates.values():
            g.pop('events', None)
            g['from'], g['buckets'] = -math.inf, {}
        self._laid(s)

    def passed(self, s):
        """A pass of the robot's session `s`: each stream its own clock says has a new sample takes it."""
        if not self.gates:
            return
        from machine.rig import streams
        if s['epoch'] != self.epoch:
            self._rolled(s)
        c = self.clock = streams.clock(s, self.last)
        self.last = streams.seen(s)
        for row, ring in self.polled:
            due = row.due(s, c)
            if due is None or due[0] == ring['key']:
                continue
            ring['key'] = due[0]
            if not c['fresh']:
                _put(ring, due[1], row, s)

    def fired(self, key, events):
        """The analyzers' `events` to the gate `key`: each into its events stream; the first of its
        triggers while armed opens its window, those while it is open held off."""
        g = self.gates.get(key)
        if g is None:
            return
        for e in events:
            _append(g['events'], float(e['t']), e)
            name, triggers = '%s.%s' % (e.get('analyzer'), e.get('event')), g['spec']['triggers']
            if not (name in triggers if triggers else bool(e.get('capture'))):
                continue
            t, sp = float(e['t']), g['spec']
            if g['open'] is not None:
                g['open']['held_off'].append({'name': name, 't': t})
                g['open']['last'] = {'t': t, 'name': name, 'event': e}
                g['open']['until'] = max(g['open']['until'], t + sp['post_s']) if sp['every_s'] else g['open']['until']
            opened = g['open'] is None and g['armed']
            g['open'] = g['open'] or ({'t': t, 'name': name, 'event': e, 'held_off': [], 'lo': t - sp['pre_s'],
                                       'until': t + sp['post_s']} if g['armed'] else None)
            g['armed'] = g['armed'] and g['open'] is None
            if opened and sp['every_s']:
                self._every(key, t - sp['pre_s'], False)

    def closed(self, s):
        """Each window its post has passed - this pass begun at or after its end - written; a gate of
        `every_s` with none open, what lies `pre_s` behind the robot once a `post_s` of it is unwritten; its
        window a trigger held off has drawn on past what its rings hold, written so far and opened on."""
        if self.clock is None:
            return
        t0 = float(self.clock['t0'])
        for key, g in list(self.gates.items()):
            sp, o = g['spec'], g['open']
            if o is not None and t0 >= o['until']:
                self._gated(s, key, None)
            elif o is not None and sp['every_s'] and t0 - o['lo'] >= sp['pre_s'] + sp['post_s']:
                self._gated(s, key, 'continued')
                g['open'], g['armed'] = dict(o, **o.pop('last', {}), held_off=[], lo=math.nextafter(g['from'], math.inf)), False
            elif g['open'] is None and sp['every_s'] and t0 - sp['pre_s'] - g['from'] >= sp['post_s']:
                self._every(key, t0 - sp['pre_s'], True)

    def _every(self, key, hi, shut):
        """The gate `key`'s streams since what it last wrote up to `hi` - `shut`, `hi` with them -, a
        sample each `every_s`, to the writer as a block named 'every'; none there, nothing."""
        g = self.gates[key]
        sp, lo = g['spec'], g['from']
        if hi <= lo:
            return
        rings = dict(self.rings, events=g['events'])
        taken = {n: _thinned(rings[n], lo, hi, shut, sp['every_s'], g['buckets'].setdefault(n, [-math.inf]))
                 for n in g['streams']}
        times = [t for ts, _v in taken.values() for t in ts]
        g['from'] = hi if math.isfinite(hi) else max(times, default=lo)
        if not times:
            return
        window = [min(times), max(times)]
        meta = {'n': g['n'], 'name': 'every', 'tag': sp['tag'], 't': window[0], 'event': None, 'window': window,
                'every_s': sp['every_s'], 'pre_s': sp['pre_s'], 'post_s': sp['post_s'], 'epoch': self.epoch,
                'streams': {n: dict(rings[n]['meta'], expected=None) for n in g['streams']}}
        trailer = {'n': g['n'], 'name': 'every', 'tag': sp['tag'], 'held_off': [], 'cut': None, 'to': window[1],
                   'armed': g['armed']}
        job, jobs = next(self.keys), self._writer()
        self.pending[job] = (g['told'], {'t': window[1], 'analyzer': 'gate', 'event': 'every', 'tag': sp['tag'],
                                         'window': window, 'file': g['path']})
        jobs.put((job, g['path'], meta, taken, trailer))

    def _gated(self, s, key, cut):
        """The gate `key`'s window as the rings hold it to the writer, the gate armed again while its
        count allows; `cut` why it ends before its post, None where it does not."""
        g = self.gates[key]
        o, sp = g['open'], g['spec']
        lo, hi = o['lo'], min(o['until'], float(self.clock['t0'])) if cut and self.clock else o['until']
        lo = max(lo, math.nextafter(g['from'], math.inf)) if sp['every_s'] else lo
        rings = dict(self.rings, events=g['events'])
        taken = {n: _window(rings[n], lo, hi, not sp['every_s']) for n in g['streams']}
        g['n'], g['open'] = g['n'] + 1, None
        g['armed'] = sp['count'] is None or g['n'] < sp['count']
        most = lambda p: None if p is None else int(math.floor((hi - lo) / p)) + 1
        streams_meta = {n: dict(rings[n]['meta'], expected=most(rings[n]['period'])) for n in g['streams']}
        meta = {'n': g['n'], 'name': o['name'], 'tag': sp['tag'], 't': o['t'], 'event': o['event'], 'window': [lo, hi],
                'pre_s': sp['pre_s'], 'post_s': sp['post_s'], 'epoch': self.epoch, 'streams': streams_meta}
        trailer = {'n': g['n'], 'name': o['name'], 'tag': sp['tag'], 'held_off': o['held_off'], 'cut': cut,
                   'to': self.clock['t0'] if cut and self.clock else hi, 'armed': g['armed']}
        g['from'] = trailer['to']
        if sp['every_s']:
            g['buckets'] = {n: [math.floor(g['from'] / sp['every_s'])] for n in g['streams']}
        job, jobs = next(self.keys), self._writer()
        self.pending[job] = (g['told'], {'t': trailer['to'], 'analyzer': 'gate', 'event': 'gated', 'n': meta['n'],
                                         'name': meta['name'], 'tag': meta['tag'], 'at': meta['t'], 'file': g['path'],
                                         'held_off': trailer['held_off'], 'cut': cut, 'armed': g['armed']})
        jobs.put((job, g['path'], meta, taken, trailer))

    def _writer(self):
        """The writer's queue, its process started where none runs (`python -m machine.rig.gate --writes`):
        a thread pickles each gate into its pipe, another hears each written. Asked before a gate is laid
        pending: a dead writer's restart (`close`) empties `pending`, and a gate laid there first was never told."""
        if self.writer is None or self.writer.poll() is not None:
            if self.writer is not None or self.jobs is not None:
                self.close()
            self.writer = subprocess.Popen(writer_argv(),
                                           cwd=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
                                           stdin=subprocess.PIPE, stdout=subprocess.PIPE)
            self.jobs = queue.Queue()
            p_thr = threading.Thread(target=_piped, args=(self.writer, self.jobs, self._closing), daemon=True)
            t_thr = threading.Thread(target=self._told, args=(self.writer, self.pending), daemon=True)
            self._threads = (p_thr, t_thr)
            p_thr.start()
            t_thr.start()
        return self.jobs

    def _told(self, writer, pending):
        """Each gate written, told to its client with the records it holds, from `pending` - its writer's own, so
        one let go (`dropped`) tells its own beside the next's -; the writer's pipe closed (`close`)."""
        try:
            for line in writer.stdout:
                job, n = json.loads(line)
                entry = pending.pop(job, None)
                if entry is not None:
                    told_fn, notice = entry
                    told_fn(dict(notice, records=n))
        finally:
            try:
                writer.stdout.close()
            except OSError:
                pass

    def close(self):
        """The writer let go: its queue ended, `_piped` closing the pipe after the gates queued, the writer's
        process ending once they are written (`_writes`) and both threads with it - left open, every recording's
        Scope kept a process and two threads for the robot's session."""
        writer, jobs, threads = self.writer, self.jobs, self._threads
        self.writer, self.jobs, self._threads = None, None, ()
        close_writer(writer, jobs, threads, self.pending)


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('file', nargs='?', help='a gate file (recordings/*.jsonl)')
    parser.add_argument('--field', action='append', default=[], help="'stream.FIELD': its largest entry each gate")
    parser.add_argument('--writes', action='store_true', help="a scope's writer: gates piped in, written")
    parser.add_argument('--git-s', type=float, help="a writer's git's time to tell HEAD, s (commit.GIT_S)")
    args = parser.parse_args(argv)
    if args.writes:
        return _writes(sys.stdin.buffer, sys.stdout, args.git_s)
    for g in read(args.file):
        sys.stdout.write(json.dumps(told(g, args.field)) + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
