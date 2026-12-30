"""A gate's file read back: its gates and their streams' samples, each gate told short.

    gates = gated.read(path)                      # a file's gates: meta, trailer, each stream's samples
    said = gated.told(gates[0], ('felt.QD',))     # a gate told short, a field's largest entry by name
"""
import json
import pickle
import re
import subprocess
import sys
import threading
from contextlib import suppress


#: What a gate's file may be named (`named`): no separator, no drive, '.' never first - a name in the
#: recordings folder (`gate.CAPTURES`).
FILE_NAME = re.compile(r'[A-Za-z0-9_-][A-Za-z0-9_.-]*\Z')
#: The names Windows opens as devices whatever the folder or the extension: COM4 is the board's port.
DEVICES = frozenset(['CON', 'PRN', 'AUX', 'NUL'] + ['%s%d' % (kind, k) for kind in ('COM', 'LPT') for k in range(10)])

#: The longest a writer let go is waited for, s - a cold Python on a machine with every core taken, git's word and its gates'
#: lines -, and one ended, or each of its threads.
WRITTEN_S, REAPED_S = 60.0, 1.0
#: What a gate its writer never wrote is told as, in place of 'gated'.
LOST = 'lost'


def named(name):
    """Whether `name` names a gate's file in the recordings folder: letters, digits, '_', '-' and '.', the dot
    never first; no folder, no device (FILE_NAME, DEVICES). A client's or a terminal's name joined unchecked
    wrote anywhere the user may."""
    return (isinstance(name, str) and FILE_NAME.match(name) is not None
            and name.split('.', 1)[0].upper() not in DEVICES)


def read(path):
    """The gates of the file at `path`: [{'meta', 'trailer', 'streams': {name: (times, samples)}}] -
    a vector stream's samples an array (its count, its width), a record stream's a list."""
    import numpy as np
    gates = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            rec = json.loads(line)
            gates.extend([{'meta': rec['gate'], 'trailer': None, 'streams': {}}] if 'gate' in rec else [])
            gates[-1]['trailer'] = rec.get('gated', gates[-1]['trailer'])
            got = gates[-1]['streams'].setdefault(rec['s'], ([], [])) if 's' in rec else None
            if got:
                got[0].append(rec['t'])
                got[1].append(rec['v'])
    for g in gates:
        vector = {n for n, m in g['meta']['streams'].items() if m['kind'] == 'vector'}
        g['streams'] = {n: (np.array(ts), np.array(vs, float).reshape(len(ts), -1) if n in vector else vs)
                        for n, (ts, vs) in g['streams'].items()}
    return gates


def told(g, fields=()):
    """A gate read (`read`) told short: its trigger, tag, window, cut and held off; each stream's
    count against the expected; each of `fields` ('stream.FIELD') its largest entry, when, by name."""
    import numpy as np
    m, tr = g['meta'], g['trailer'] or {}
    out = {'n': m['n'], 'name': m['name'], 'tag': m['tag'], 't': m['t'], 'window': m['window'], 'cut': tr.get('cut'),
           'held_off': tr.get('held_off'), 'records': {n: [len(g['streams'].get(n, ((), ()))[0]), d.get('expected')]
                                                       for n, d in m['streams'].items()}}
    for name in fields:
        stream, field = name.split('.', 1)
        if not len(g['streams'].get(stream, ((), ()))[0]):
            out[name] = None
            continue
        d, (ts, vs) = m['streams'][stream], g['streams'][stream]
        f = d['fields'][field]
        block = vs[:, f['at']:f['at'] + f['n']]
        i, j = np.unravel_index(int(np.nanargmax(np.abs(block))), block.shape)
        labels = d['names'].get(f.get('of'), [])
        out[name] = {'value': float(block[i, j]), 't': float(ts[i]),
                     'entry': labels[j // f.get('each', 1)] if labels else int(j)}
    return out


def piped(writer, jobs, after=None):
    """Each gate of `jobs` pickled into the writer's pipe, once `after` - the last writer's letting go, if any
    (`Scope.dropped`) - has ended: two writers never append to one file at once; the queue ended (`Scope.close`),
    the pipe closed."""
    try:
        if after is not None:
            after.join()
        for job in iter(jobs.get, None):
            try:
                pickle.dump(job, writer.stdin, protocol=pickle.HIGHEST_PROTOCOL)
                writer.stdin.flush()
            except OSError:
                break
    finally:
        try:
            writer.stdin.close()
        except OSError:
            pass


def writer_argv():
    """The writer's process's command line (`writes`), its git's time told it: `commit.GIT_S`, in a relay's job what
    is left of its limit as this process reckons it (`job_limit.bounded`) - the writer's own, younger, would reckon
    more than is left."""
    from machine.process import commit
    from tools.dev.job_limit import bounded
    return [sys.executable, '-X', 'utf8', '-m', 'machine.rig.gate', '--writes', '--git-s', repr(bounded(commit.GIT_S))]


def writes(pipe, done, git_s=None):
    """The writer's process: each gate its parent pipes in written (`written`), its metadata the commit
    HEAD stood at as the writer began (`commit.head`, `git_s` s at the most, `commit.GIT_S` untold: git apart from
    the robot's loop), its records told back a JSON line each; the pipe closed - its parent gone -, it ends."""
    from machine.process import commit
    sha = commit.head(commit.GIT_S if git_s is None else git_s)
    while True:
        try:
            job, path, meta, taken, trailer = pickle.load(pipe)
        except EOFError:
            return 0
        done.write(json.dumps([job, written(path, dict(meta, commit=sha), taken, trailer)]) + '\n')
        done.flush()


def written(path, meta, taken, trailer):
    """A gate's lines appended to `path`: its metadata, its records in time - one instant's in its
    streams' order -, its trailer. How many records."""
    from machine.process import introspect
    order = list(taken)
    keys = sorted((t, o, i) for o, name in enumerate(order) for i, t in enumerate(taken[name][0]))
    with open(path, 'a', encoding='utf-8') as f:
        f.write(json.dumps({'gate': introspect.plain(meta)}) + '\n')
        for t, o, i in keys:
            v = taken[order[o]][1][i]
            f.write(json.dumps({'t': t, 's': order[o],
                                'v': v.tolist() if hasattr(v, 'tolist') else introspect.plain(v)}) + '\n')
        f.write(json.dumps({'gated': dict(trailer, records={n: len(taken[n][0]) for n in order})}) + '\n')
    return len(keys)


def _reaped(writer):
    """The writer's process ended where it has not of itself: asked first, killed where it does not go."""
    if writer.poll() is None:
        with suppress(OSError):
            writer.terminate()
    try:
        writer.wait(timeout=REAPED_S)
    except subprocess.TimeoutExpired:
        with suppress(OSError):
            writer.kill()
        with suppress(OSError, subprocess.TimeoutExpired):
            writer.wait(timeout=REAPED_S)


def close_writer(writer, jobs, threads, pending):
    """A writer let go: its queue ended - `piped` closes its pipe after the last gate -, and its process waited for as it
    writes them and ends of itself, WRITTEN_S at the most. Each gate of `pending` it never told written is told LOST.
    Ended 4 s after it was let go, a recording's writer whose Python came up 6 s late on a loaded machine had not read a
    gate: the recording was gone, and nothing said so."""
    from tools.dev.job_limit import bounded
    jobs.put(None)
    with suppress(subprocess.TimeoutExpired):
        writer.wait(timeout=bounded(WRITTEN_S))
    _reaped(writer)
    for thread in threads:
        if thread is not threading.current_thread():
            thread.join(timeout=REAPED_S)
    for pipe in (writer.stdin, writer.stdout):
        with suppress(OSError):
            pipe.close()
    for told_fn, notice in [pending.pop(job) for job in list(pending)]:
        told_fn(dict(notice, event=LOST))
