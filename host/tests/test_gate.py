"""The robot's streams gated (`machine.rig.gate`) as its passes made them. Each gated section the same, sample for
sample and to the bit, as a harness recording each subsystem where it runs; the robot's triggers held off and
re-armed; the gate armed by a client of its telemetry."""
import json
import os
import socket
import sys
import tempfile
import time

from tools.dev.focus import chosen
from tools.dev.job_limit import bounded
from views_kit import Report

#: The robot's marks, s after the gate is armed: a trigger, one held off in its window, one re-armed, one past
#: the count.
MARKS = (1.0, 1.3, 2.5, 3.9)
#: How long a client's socket reads and its gate's command is waited for, s; a gate's last notice; a daemon's gate
#: written, its notices, its end; the writers of ended recordings gone - each by hand, in a relay's job what is left
#: of its limit (`job_limit.bounded`), a daemon's passed down to it.
READ_S, ASKED_S, GATED_S, DAEMON_S, NOTICES_S, ENDED_S, LET_GO_S = 30.0, 10.0, 60.0, 60.0, 300.0, 30.0, 30.0


def _harnessed(s):
    """The robot's subsystems recorded where they run, apart from the gate: {name: [(t, sample)]} - the robot's
    edge's array after each felt (in its drives' pass's C call, `tools.cores.beat`, or python's where it
    runs) and each contacts' read, the robot's law's layers after each control, its drives after each
    drives pass, the world after each step, its things after each look, its wear told, the
    commands heard -; and the undo."""
    import numpy as np
    from machine.world import physics
    from machine.senses import edge
    from machine.law import motion
    from machine.process import sprung
    from machine.identify import wear_told
    got = {k: [] for k in ('felt', 'read', 'law', 'drives', 'world', 'things', 'wear', 'heard')}
    def copied(v):   # this pass's: arrays copied in its tuples, lists and dicts too (the robot's turns are a compiled block's)
        return (v.copy() if isinstance(v, np.ndarray) else {k: copied(x) for k, x in v.items()} if isinstance(v, dict)
                else type(v)(copied(x) for x in v) if isinstance(v, (tuple, list)) else v)
    was = {(edge, 'felt'): edge.felt, (edge, 'contacted'): edge.contacted, (motion, 'control'): motion.control,
           (motion, 'drives'): motion.drives, (sprung, 'looked'): sprung.looked, (wear_told, 'told'): wear_told.told,
           (physics.World, 'advance'): physics.World.advance}
    t = lambda: float(s['g']['t'])

    def felt(world, y):
        out = was[edge, 'felt'](world, y)
        got['felt'].append((t(), y.copy()))
        return out

    def read(world, y):
        out = was[edge, 'contacted'](world, y)
        got['read'].append((t(), y.copy()))
        return out

    def control(g, dt):
        out = was[motion, 'control'](g, dt)
        got['law'].append((t(), {'st': g['st'].copy(), 'out': g['out'].copy(), 'a': g['a'].copy(), 'y': g['y'].copy(), 'fr': g['fr'].copy(),
                                 'grip': np.concatenate([g['grip'], g['est']['slip'], g['grip_seen'].ravel()]),
                                 'ask': copied(g.get('ask') or {}), 'got': copied(g.get('got') or {})}))
        return out

    def drives(g, dt, step):
        out = was[motion, 'drives'](g, dt, step)
        if got['law'] and got['law'][-1][0] == t():     # the robot's surety, stepped in its drives' tick after its law
            got['law'][-1][1]['surety'] = {'surety': float(g['surety']), 'vec': [float(x) for x in g.get('surety_vec', ())]}
        got['felt'].append((t(), g['sense'].copy()))      # the robot's felt this pass, in C before its drives' tick
        got['drives'].append((t(), {k: v.copy() for k, v in g['cmd'].items()}))
        return out

    def looked(g):
        out = was[sprung, 'looked'](g)
        got['things'].append((float(g['things_at']), list(g['things'])))
        return out

    def told(w):
        out = was[wear_told, 'told'](w)
        got['wear'].append((t(), out))
        return out

    def advance(world):
        out = was[physics.World, 'advance'](world)
        m, d = world.model, world.data
        got['world'].append((t(), {m.joint(i).name: (d.joint(i).qpos.copy(), d.joint(i).qvel.copy()) for i in range(m.njnt)}))
        return out

    for (owner, name), fn in zip(was, (felt, read, control, drives, looked, told, advance)):
        setattr(owner, name, fn)
    heard_was = s['heard']
    s['heard'] = lambda e: (got['heard'].append((float(e[2]), e[3])), heard_was(e))[1]
    return got, lambda: [setattr(owner, name, fn) for (owner, name), fn in was.items()]


def _plain(v):
    from machine.process import introspect
    return json.dumps(introspect.plain(v), sort_keys=True)


def _expected(stream, meta, sample):
    """The gated vector `stream`'s sample as the harness's `sample` gives it, field by field through
    the robot's code's own slices and names: the metadata's offsets checked as the values are."""
    import numpy as np
    from machine.senses import edge
    from machine.law import latent, modal
    from machine.senses import grip
    fields = meta['fields']
    v = np.full(meta['n'], np.nan)
    for name, f in fields.items():
        part = name.split('.')
        at = slice(f['at'], f['at'] + f['n'])
        v[at] = (sample[getattr(edge, name)] if stream in ('felt', 'read') else
                 (sample['out'][getattr(latent, part[1])] if part[0] == 'out' else
                  sample['st'][getattr(latent, part[0])][getattr(latent, part[1])] if len(part) == 2 else
                  sample['st'][getattr(latent, part[0])]) if stream == 'latent' else
                 sample['grip'][getattr(grip, name)] if stream == 'grip' else
                 sample['y'][getattr(modal, name)] if stream == 'modal' else
                 sample['fr'][getattr(modal, name)] if stream == 'frame' else
                 sample['a'][getattr(modal, name)] if stream == 'impedance' else
                 sample[name] if stream == 'drives' else
                 sample[part[1]][0 if part[0] == 'qpos' else 1])
    return v


def _sections(path, got, events):
    """Each gate of the file at `path` against the harness's samples `got` and the events served: per
    stream [k, matched] - a vector's samples equal to the bit, a record's as JSON, times the same,
    none missing -, and whether its records run in time."""
    import numpy as np
    from machine.rig import gate, streams
    harness = {'felt': got['felt'], 'read': got['read'], 'grip': got['law'], 'modal': got['law'], 'frame': got['law'], 'latent': got['law'], 'impedance': got['law'],
               'drives': got['drives'], 'world': got['world'], 'things': got['things'], 'wear': got['wear'],
               'heard': got['heard'], 'wrench': [(t, {'ask': x['ask'], 'got': x['got']}) for t, x in got['law']],
               'surety': [(t, x['surety']) for t, x in got['law'] if 'surety' in x],
               'events': [(e['t'], e) for e in events]}
    with open(path) as f:
        lines = [json.loads(line) for line in f]
    out = []
    for g in gate.read(path):
        lo, hi = g['meta']['window']
        verdict = {}
        for name, m in g['meta']['streams'].items():
            ts, vs = g['streams'].get(name, ([], []))
            h = [x for x in harness[name] if lo <= x[0] <= hi]
            held = [x for x in harness[name] if x[0] < lo][-1:] if m['period_s'] is None else []
            h = held + h
            same_t = list(ts) == [x[0] for x in h]
            same_v = same_t and all(
                np.array_equal(v, _expected(name, m, x[1]), equal_nan=True) if m['kind'] == 'vector' else
                _plain(v) == _plain(x[1]) for v, x in zip(vs, h))
            verdict[name] = [len(ts), bool(same_t and same_v)]
        out.append((g, verdict))
    order, each = {n: i for i, n in enumerate(streams.NAMES)}, []
    for r in lines:
        each.extend([[]] if 'gate' in r else [])
        each[-1].extend([(r['t'], order[r['s']])] if 's' in r else [])
    return out, len(each) == len(out) and all(keys == sorted(keys) for keys in each)


def test_each_gated_section_is_the_robots_passes_own(report):
    """The robot's lie on the floor with a gate armed by a client of its telemetry on a trigger of the
    robot's own (an analyzer saved for it): each gated section of every stream - the robot's edge's reads, the
    robot's law's latent, impedance and wrench, its drives, the world, its things, the robot's
    wear, the commands it heard, its events - the same samples at the same times as a harness
    recording each subsystem where it runs, none missing and none made up; the fields' names and offsets the
    robot's code's; the records in time, one instant's in its pass's order; the trigger in a window
    held off, the gate re-armed, none past its count."""
    from machine.process import introspect, introspect_client, worker
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    for _ in range(500):
        worker.stepped(s)
    t_arm = float(s['g']['t'])
    got, undo = _harnessed(s)
    with tempfile.TemporaryDirectory() as folder:
        with open(os.path.join(folder, 'mark.py'), 'w') as f:
            f.write("MARKS = %r\n\n\ndef laid(meta):\n    return {'done': set()}\n\n\ndef step(st, snap):\n"
                    "    due = [at for at in MARKS if snap['t'] >= at and at not in st['done']]\n"
                    "    st['done'].update(due)\n    return [{'event': 'mark', 'at': at, 'capture': True} for at in due]\n"
                    % [t_arm + m for m in MARKS])
        server = introspect.attach(s, 0)
        port = int(server.server_address[1])
        sock = socket.create_connection(('127.0.0.1', port), timeout=bounded(READ_S))
        try:
            sock.sendall(introspect_client.hello(port)
                         + json.dumps({'gate': {'tag': 'harnessed', 'count': 2, 'folder': folder}}).encode() + b'\n')
            t0, asked_s = time.monotonic(), bounded(ASKED_S)
            while server.commands.empty() and time.monotonic() - t0 < asked_s:
                time.sleep(0.01)
            worker.stepped(s)
            worker.apply(s, {'say': 'lie_floor'})
            for k in range(int(4.5 / worker.DT)):
                worker.stepped(s)
                if k == int(2.0 / worker.DT):
                    worker.apply(s, {})
            with sock.makefile('rb') as f:
                told, t0, gated_s = [], time.monotonic(), bounded(GATED_S)
                while not any(e['event'] == 'gated' and not e['armed'] for e in told) and time.monotonic() - t0 < gated_s:
                    rec = json.loads(f.readline())
                    told.extend([rec] if 'event' in rec else [])
        finally:
            undo()
            sock.close()
            server.shutdown()
            server.server_close()
    path = next(e['file'] for e in told if e['event'] == 'armed')
    events = [e for e in told if e.get('analyzer') != 'gate' and e['event'] != 'watching']
    sections, in_time = _sections(path, got, events)
    gated = [(round(g['meta']['t'] - t_arm, 3), [h['name'] for h in g['trailer']['held_off']]) for g, _v in sections]
    report.check('every gated section of every stream the robot\'s passes\' own, to the bit; in time',
                 sections and all(ok for _g, v in sections for _k, ok in v.values()) and in_time,
                 [{n: v for n, v in verdict.items()} for _g, verdict in sections])
    faults = [e for e in told if e['event'] == 'error']
    report.check('a gate a trigger, the one in its window held off, re-armed, none past its count; no fault',
                 len(gated) == 2 and abs(gated[0][0] - MARKS[0]) < 0.01 and gated[0][1] == ['mark.mark']
                 and abs(gated[1][0] - MARKS[2]) < 0.01 and gated[1][1] == [] and not faults,
                 (gated, faults))
    os.remove(path)


def _in_a_daemon(out, wait_s):
    """The robot's session in a daemon process, as its page's worker runs it: a gate armed,
    fired and its window written - its notices put on `out`, `wait_s` at the most for its gate's."""
    from machine.rig import gate
    from machine.process import worker
    s = worker.session()
    scope, told = gate.Scope(), []
    key = scope.arm(s, {'tag': 'daemon', 'count': 1, 'pre_s': 0.1, 'post_s': 0.1}, told.append)
    for k in range(400):
        worker.stepped(s)
        scope.passed(s)
        scope.fired(key, [{'t': float(s['g']['t']), 'analyzer': 'test', 'event': 'mark', 'capture': True}] if k == 200 else [])
        scope.closed(s)
    t0 = time.monotonic()
    while not any(n['event'] == 'gated' for n in told) and time.monotonic() - t0 < wait_s:
        time.sleep(0.05)
    out.put(told)


def test_a_gate_writes_from_a_daemon(report):
    """A gate fired in a daemon process - the robot's page's worker is one, and may start no multiprocessing
    child - written by its writer all the same."""
    import multiprocessing
    import queue
    ctx = multiprocessing.get_context('spawn')
    out = ctx.Queue()
    p = ctx.Process(target=_in_a_daemon, args=(out, bounded(DAEMON_S)), daemon=True)
    p.start()
    notices_s, told = bounded(NOTICES_S), None
    try:
        told = out.get(timeout=notices_s)
    except queue.Empty:
        told = []
    p.join(bounded(ENDED_S))
    gated = [n for n in told if n['event'] == 'gated']
    report.check('written from a daemon process: its gate and its records told',
                 len(gated) == 1 and gated[0]['records'] > 0 and os.path.exists(gated[0]['file']),
                 [(n['event'], n.get('records')) for n in told] or 'no notices in %.0f s' % notices_s)
    for n in gated:
        os.remove(n['file'])


def _writers(me):
    """The gate writers process `me` runs (`gate.Scope._writer`)."""
    import psutil
    out = []
    for child in me.children(recursive=True):
        try:
            out += [child] if 'machine.rig.gate' in ' '.join(child.cmdline()) else []
        except psutil.Error:
            pass
    return out


def test_a_recording_ended_lets_its_writer_go(report):
    """The robot's recordings begun and ended as its page's R does (`watch.recorded`), each a name in recordings as
    the page's are: each written, and each ended let go - its hook off the robot's passes, its writer's process
    ended. Kept, every recording left a process, two threads and a hook a pass for the robot's session."""
    import psutil
    from machine.process import introspect, worker
    me, s = psutil.Process(), worker.session()
    hooks, ran = len(s['each']), len(_writers(me))
    names = ['test_gate_%d_r%d' % (os.getpid(), k) for k in range(3)]
    paths = [os.path.join(introspect.RECORDINGS, name + '.jsonl') for name in names]
    try:
        for name in names:
            worker.apply(s, {'record': name})
            for _ in range(60):
                worker.stepped(s)
            worker.apply(s, {'record': None})
        t0, let_go_s = time.monotonic(), bounded(LET_GO_S)
        while len(_writers(me)) > ran and time.monotonic() - t0 < let_go_s:
            time.sleep(0.05)
        sizes = [os.path.getsize(path) for path in paths if os.path.exists(path)]
    finally:
        for path in paths:
            if os.path.exists(path):
                os.remove(path)
    report.check('three recordings written, each ended let go: its hook off the robot\'s passes, its writer ended',
                 len(sizes) == 3 and all(sizes) and len(s['each']) == hooks and len(_writers(me)) == ran,
                 (sizes, len(s['each']) - hooks, len(_writers(me)) - ran, 'waited %.0f s at the most' % let_go_s))


def test_a_gate_file_is_a_name_in_recordings(report):
    """A gate's file - a client's on the attach port, a terminal's recording sent on FuSta's wire - is a name in
    the recordings folder: one with a folder, a drive, a leading dot or a device's name (COM4, the board's port) is
    refused before anything is written; the names the robot's pages give are taken."""
    from machine.errors import MachineError
    from machine.rig import gate_spec

    def refused(name):
        try:
            gate_spec.windowed({'file': name})
        except MachineError:
            return True
        return False

    taken = ['humanoid_20261223_101500_efc1075', 'lie.v2', 'gate-1']
    wrong = ['..%sescaped' % os.sep, '../escaped', 'C:/Windows/x', '/tmp/x', 'a/b', 'a\\b', '.hidden', '', 'COM4',
             'com4.jsonl', 'NUL', 5]
    report.check("a gate's file with a folder, a drive, a leading dot or a device's name refused",
                 all(refused(name) for name in wrong), [name for name in wrong if not refused(name)])
    report.check("the names the robot's pages give taken", not any(refused(name) for name in taken),
                 [name for name in taken if refused(name)])


def test_a_gate_count_is_one_window_or_more(report):
    """A gate's count is a whole number of windows, one or more, or none: a 0 wrote one window all the same, and a word
    stood until the first window was written, where the robot's loop met it."""
    from machine.errors import MachineError
    from machine.rig import gate, gate_spec

    def refused(count):
        try:
            gate_spec.windowed({'count': count})
        except MachineError:
            return True
        return False

    wrong = [0, -1, 'x', 2.5, True]
    report.check('a gate count below one, or no whole number, refused before it is armed',
                 all(refused(count) for count in wrong), [count for count in wrong if not refused(count)])
    report.check('one, more, and none taken', not any(refused(count) for count in (1, 2, None)))
    g = {'spec': {'count': 2}, 'open': None, 'n': 0}
    armed = [gate._armed(dict(g, **at)) for at in ({}, {'open': {}}, {'n': 1}, {'n': 2}, {'n': 2, 'open': {}})]
    report.check('a gate waits for a trigger with no window open and fewer written than its count',
                 armed == [True, False, True, False, False], armed)


def test_a_gate_on_some_streams_holds_those_alone(report):
    """A gate armed on some of the robot's streams (its spec's `streams`): rings laid for those alone, its window
    written of them, and disarmed, none left. Armed so, the scope read the ring of the first stream left out and
    raised, the gate half armed."""
    from machine.process import worker
    from machine.rig import gate
    s, some = worker.session(), ['heard', 'felt']
    scope, told, laid, left = gate.Scope(), [], None, None
    try:
        key = scope.arm(s, {'tag': 'some', 'count': 1, 'pre_s': 0.1, 'post_s': 0.1, 'streams': some}, told.append)
        laid = sorted(scope.rings)
        for k in range(400):
            worker.stepped(s)
            scope.passed(s)
            scope.fired(key, [{'t': float(s['g']['t']), 'analyzer': 'test', 'event': 'mark', 'capture': True}] if k == 200 else [])
            scope.closed(s)
        until = time.monotonic() + bounded(NOTICES_S)
        while not any(n['event'] == 'gated' for n in told) and time.monotonic() < until:
            time.sleep(0.05)
        scope.disarm(s, key)
        left = sorted(scope.rings), len(scope.gates)
    finally:
        scope.close()
        worker.close_session(s)
    gated = [n for n in told if n['event'] == 'gated']
    written = [sorted(g['meta']['streams']) for n in gated for g in gate.read(n['file'])]
    report.check('a gate on two streams lays their rings alone, and disarmed leaves none',
                 laid == sorted(some) and left == ([], 0), (laid, left))
    report.check('its window is written of those two streams', len(gated) == 1 and gated[0]['records'] > 0
                 and written == [sorted(some)], ([(n['event'], n.get('records')) for n in told], written))
    for n in gated:
        os.remove(n['file'])


ROSTER = (test_each_gated_section_is_the_robots_passes_own, test_a_gate_writes_from_a_daemon,
          test_a_recording_ended_lets_its_writer_go, test_a_gate_file_is_a_name_in_recordings,
          test_a_gate_count_is_one_window_or_more, test_a_gate_on_some_streams_holds_those_alone)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
