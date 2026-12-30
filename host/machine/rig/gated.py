"""A gate's file read back: its gates and their streams' samples, each gate told short.

    gates = gated.read(path)                      # a file's gates: meta, trailer, each stream's samples
    said = gated.told(gates[0], ('felt.QD',))     # a gate told short, a field's largest entry by name
"""
import json
import pickle
import re

#: What a gate's file may be named (`named`): no separator, no drive, '.' never first - a name in the
#: recordings folder (`gate.CAPTURES`).
FILE_NAME = re.compile(r'[A-Za-z0-9_-][A-Za-z0-9_.-]*\Z')
#: The names Windows opens as devices whatever the folder or the extension: COM4 is the board's port.
DEVICES = frozenset(['CON', 'PRN', 'AUX', 'NUL'] + ['%s%d' % (kind, k) for kind in ('COM', 'LPT') for k in range(10)])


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
