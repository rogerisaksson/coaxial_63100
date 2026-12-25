"""The robot's loop's layers served live (`machine.process.introspect`); commands past the port's key.

The layouts generated from the robot's code, a pass's snapshot named, a client attached reading them, nothing paid
with none attached."""
import socket
import sys
import time

from tools.dev.focus import chosen
from tools.dev.job_limit import bounded
from views_kit import Report

#: How long a client's socket reads and its attaching are waited for, s by hand - in a relay's job what is left of
#: its limit (`job_limit.bounded`): the server's threads on a loaded host.
READ_S, ATTACHED_S = 10.0, 5.0


def test_the_layouts_are_the_robots_codes_own(report):
    """Each vector's fields generated from its module's constants: the ask's cover 0 to modal.ASK
    without a gap, latent out's to latent.OUT, a state row's to ortho.P; none written by hand."""
    from machine.process import introspect
    from machine.law import latent, modal
    from machine.texts import ortho
    cover = lambda f: sorted((sp.start, sp.stop) for sp in f.values())
    gapless = lambda f, n: cover(f)[0][0] == 0 and cover(f)[-1][1] == n and all(
        a[1] == b[0] for a, b in zip(cover(f), cover(f)[1:]))
    ask, out, row = (introspect.layout('machine.law.modal', 'ASK'), introspect.layout('machine.law.latent', 'OUT'),
                     introspect.layout('machine.law.latent', 'P', 'NOW'))
    report.check('the ask, latent out and a state row generated, each gapless to its size',
                 gapless(ask, modal.ASK) and gapless(out, latent.OUT) and gapless(row, ortho.P)
                 and {'STANCE', 'COM_ACC', 'LET_GO'} <= set(ask) and {'KS', 'MANIFOLDED'} <= set(out),
                 '%d ask, %d out, %d row fields' % (len(ask), len(out), len(row)))


def test_a_client_reads_the_robots_layers_live(report):
    """Attached to the robot's session, a client connected reads a snapshot each law pass - its latent
    rows by mode, the ask, the step's answer -; none connected, the hook makes none."""
    from machine.process import introspect, worker
    from machine.texts import ortho
    s = worker.session()
    made, was = [], introspect.snapshot
    introspect.snapshot = lambda s, peaks=None, lazy=False: (made.append(1), was(s, peaks, lazy))[1]
    server = None
    try:
        server = introspect.attach(s, 0)
        for _ in range(200):
            worker.stepped(s)
        idle = len(made)
        with socket.create_connection(('127.0.0.1', int(server.server_address[1])), timeout=bounded(READ_S)) as sock:
            t0, attached_s = time.monotonic(), bounded(ATTACHED_S)
            while not server.clients and time.monotonic() - t0 < attached_s:
                time.sleep(0.01)
            for _ in range(200):
                worker.stepped(s)
            import json
            with sock.makefile('rb') as f:
                snaps = [json.loads(f.readline()) for _ in range(3)]
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        introspect.snapshot = was
    k = snaps[-1]['latent']['state']['NOW']['K']
    report.check('none attached none made; attached, snapshots named by the robot\'s code: modes, ask, step',
                 idle == 0 and len(made) >= 3 and set(k) == set(ortho.MODES)
                 and 'STANCE' in snaps[-1]['impedance']['ask'] and 'tau' in snaps[-1]['wrench']
                 and snaps[-1]['t'] > snaps[0]['t'],
                 'idle %d, made %d, t %s' % (idle, len(made), [round(x['t'], 3) for x in snaps]))


def test_a_traced_pass_names_the_robots_calls_and_its_observer(report):
    """Traced (`calls.Calls`), a snapshot carries what the robot's law called since the last - its law pass and
    its C cores by name, none of its telemetry's -; its observer named by manifold against its skin; stopped,
    gone."""
    from machine.texts import calls
    from machine.process import introspect, worker
    from machine.senses import observer
    s = worker.session()
    for _ in range(200):
        worker.stepped(s)
    tap, tracer, snaps = introspect.Tap(), calls.Calls().start(s), []
    try:
        while len(snaps) < 3:
            worker.stepped(s)
            snaps += [snap for snap in (tap.passed(s),) if snap is not None]
        named = snaps[-1]['observer']
    finally:
        tracer.stop(s)
    called, soles = snaps[-1]['calls'], named['manifolds']['plantar-bilateral']
    report.check("the robot's law pass and its cores named, its telemetry's not; its observer by manifold, its soles felt and on its skin",
                 'law.motion.control' in called and any(k.startswith('c.') for k in called)
                 and not any(k.startswith(calls.QUIET) for k in called) and 'calls' not in s
                 and set(named['manifolds']) == set(observer.MANIFOLDS) and soles['felt'] > 0.0 and soles['skin'] > 0.0,
                 '%d called, soles felt %.0f N, skin %.0f N' % (len(called), soles['felt'], soles['skin']))


def test_the_robots_analyzers_reduce_as_the_probes_do(report):
    """The robot's lie on the floor reduced two ways from one session: its analyzers on the peak-held
    snapshots (`Tap`, `watch.Watch`) and every pass of its world (the probes' way): each closed phase's
    fastest joint and deg/s the same, the phases told in order, a few events where thousands of snapshots."""
    import numpy as np
    from machine.process import introspect, sprung, watch, worker
    from machine.body.figure import JOINTS
    s = worker.session()
    worker.apply(s, {'scenario': 'flat'})
    for _ in range(500):
        worker.stepped(s)
    w, tap, every, told, snaps = watch.Watch(), introspect.Tap(), {}, [], 0
    worker.apply(s, {'say': 'lie_floor'})
    world = s['g']['world']
    for _ in range(int(10.0 / worker.DT)):
        worker.stepped(s)
        v = np.degrees(np.abs(world.data.qvel[world.vadr]))
        doing = sprung.doing(s['g'])
        every[doing] = max(every.get(doing, (0.0, '')), (round(float(v.max()), 1), JOINTS[int(v.argmax())]))
        snap = tap.passed(s)
        snaps += snap is not None
        told.extend(w.step(snap) if snap is not None else ())
    motion = {e['phase']: (e['deg_s'], e['fastest']) for e in told if e['event'] == 'motion'}
    phases = [e['to'] for e in told if e['event'] == 'phase']
    report.check("each closed phase's fastest as every pass's; kneel, tip, floor_rest told in order",
                 motion and all(motion[p] == every[p] for p in motion) and phases[:3] == ['kneel', 'tip', 'floor_rest']
                 and len(told) < snaps / 100,
                 'analyzers %s, every pass %s, %d events of %d snapshots' % (
                     motion, {p: every[p] for p in motion}, len(told), snaps))


def test_the_analyzers_reload_as_the_robot_runs(report):
    """An analyzer saved, changed and removed while the snapshots run is loaded, reloaded and dropped;
    one that raises is told and the rest fire on."""
    import os
    import tempfile
    from machine.process import watch
    with tempfile.TemporaryDirectory() as folder:
        fire = os.path.join(folder, 'fire.py')
        with open(fire, 'w') as f:
            f.write("def laid(meta):\n    return {}\n\ndef step(st, snap):\n"
                    "    return [{'event': 'hit'}] if 0.3 <= snap['t'] < 0.34 else []\n")
        w = watch.Watch(folder, {'natural_s': 0.1})
        was, watch.RESCAN_S = watch.RESCAN_S, 0.0
        try:
            told = [e for k in range(100) for e in w.step({'t': 0.01 * k, 'body': {'epoch': 0}})]
            with open(fire, 'w') as f:
                f.write("def laid(meta):\n    return {}\n\ndef step(st, snap):\n    raise ValueError('a bug')\n")
            os.utime(fire, (1e9, 1e9))
            with open(os.path.join(folder, 'calm.py'), 'w') as f:
                f.write("def laid(meta):\n    return {}\n\ndef step(st, snap):\n    return [{'event': 'tick'}]\n")
            later = [e for k in range(100, 103) for e in w.step({'t': 0.01 * k, 'body': {'epoch': 0}})]
            os.remove(fire)
            gone = w.step({'t': 1.03, 'body': {'epoch': 0}})
        finally:
            watch.RESCAN_S = was
    events = lambda es, name: [e['event'] for e in es if e['analyzer'] == name]
    report.check('loaded and firing, reloaded, failing told, the rest firing on, dropped',
                 events(told, 'fire')[:1] == ['loaded'] and events(told, 'fire').count('hit') == 4
                 and events(later, 'fire')[:2] == ['reloaded', 'error'] and 'tick' in events(later, 'calm')
                 and 'dropped' in events(gone, 'fire'),
                 (events(told, 'fire'), events(later, 'fire'), events(gone, 'fire')))


def test_a_spasm_is_past_the_robots_own_walk(report):
    """`motion.WALK_DEG_S` is the robot's own flat walk's fastest driven joint, measured: 8 s of it every pass
    none past it and within 5 % of it - a spasm the analyzer tells is no gait of the robot's own."""
    import os
    import numpy as np
    from machine.process import watch, worker
    from machine.body.figure import JOINTS
    motion, _state = watch.Watch()._load(os.path.join(watch.FOLDER, 'motion.py'))
    s = worker.session()
    for _ in range(300):
        worker.stepped(s)
    worker.apply(s, {'twist': (0.69, 0.0, 0.0)})
    world, top = s['g']['world'], 0.0
    driven = np.array([j in watch.meta()['rated'] for j in JOINTS])
    for _ in range(int(8.0 / worker.DT)):
        worker.stepped(s)
        top = max(top, float(np.degrees(np.abs(world.data.qvel[world.vadr]))[driven].max()))
    report.check("the robot's walk's fastest driven joint within 5 % under WALK_DEG_S", 0.95 * motion.WALK_DEG_S <= top <= motion.WALK_DEG_S,
                 '%.1f deg/s against %.1f' % (top, motion.WALK_DEG_S))


#: The robot's slip walked into, s of its walk: it falls on the ice by 3.5 s at every start measured
#: (2.2 s here, 2.5 on CI's runners); a walk still up at 8 s went off the ice on its feet, no fall to record.
SLIP_S = 8.0


def test_a_recording_is_60_hz_and_whole_about_the_robots_stumble(report):
    """R's recording (`watch.recorded`) of the robot's slip: 60 Hz between its windows, its blocks one after
    another, its spasm, the robot's stumble and its fall each told and whole in a window, each gate marked
    with HEAD (`commit.head`), told (`tools/sim/recording.py`)."""
    import math
    import os
    import numpy as np
    from machine.process import commit, introspect, sprung, watch, worker
    from machine.rig import gate
    from tools.sim import recording
    s, name = worker.session(), 'test_introspect_%d' % os.getpid()
    worker.apply(s, {'scenario': 'slip'})
    for _ in range(300):
        worker.stepped(s)
    watch.recorded(s, name)
    worker.apply(s, {'say': 'walk'})
    t0, shoved = s['g']['t'], False
    while (s['fallen_at'] is None and s['g']['t'] < t0 + SLIP_S) or (
            s['fallen_at'] is not None and s['g']['t'] < s['fallen_at'] + 1.5):
        if not shoved and s['fallen_at'] is None and s['g']['t'] >= t0 + 4.0:
            worker.apply(s, {'push': (200.0, 0.0, 0.0)})
            shoved = True
        worker.stepped(s)
    scope = s['recording']['scope']
    watch.recorded(s, None)
    path = os.path.join(introspect.RECORDINGS, name + '.jsonl')
    for _ in range(200):
        if not scope.pending:
            break
        time.sleep(0.1)
    try:
        gates = gate.read(path)
        spans = sorted(g['meta']['window'] for g in gates)
        dts = np.concatenate([np.diff(g['streams']['world'][0]) for g in gates
                              if g['meta']['name'] == 'every' and len(g['streams'].get('world', ((),))[0]) > 1])
        events = [e for g in gates for e in g['streams'].get('events', ((), []))[1]]
        at = lambda name_: min((e['t'] for e in events if e['event'] == name_), default=math.inf)
        inside = lambda t: any(g['meta']['window'][0] <= t <= g['meta']['window'][1]
                                                 for g in gates if g['meta']['name'] != 'every')
        report.check('60 Hz between its windows, its blocks one after another',
                     len(dts) and abs(dts.mean() - sprung.SAY_S) < 1e-3 and dts.max() <= sprung.SAY_S + 1.5e-3
                     and all(b[0] > a[1] for a, b in zip(spans, spans[1:])),
                     'dt %.4f..%.4f s, %d blocks' % (dts.min(), dts.max(), len(spans)))
        report.check('the robot\'s spasm, its stumble and its fall each told, each in a window',
                     all(at(n) < math.inf and inside(at(n)) for n in ('spasm', 'stumble', 'fall')),
                     'spasm %s, stumble %s, fall %s' % (at('spasm'), at('stumble'), at('fall')))
        sha = commit.head(bounded(commit.GIT_S))
        report.check('each gate marked with the commit it was made at',
                     sha is not None and gates and all(g['meta'].get('commit') == sha for g in gates),
                     sorted({str(g['meta'].get('commit')) for g in gates}))
        text = recording.told(path, modes=True, kinematics=True)
        report.check('told: its windows, its stumble a row, modes and kinematics beside it',
                     'support.stumble' in text and '|tau| N m' in text and 'worst err' in text and 'v_way' in text,
                     text[:300])
    finally:
        if os.path.exists(path):
            os.remove(path)


def test_the_robots_modes_kinematics_and_drives_are_named(report):
    """`introspect.snapshot` names all measured modes (`z`, `zd`, `ref`, `err`), way-frame kinematics
    (`v_way_m_s`, `capture_way_m`, soles, legs) and driven joint commands (`drives`) matching `modal.read`."""
    import numpy as np
    from machine.law import modal
    from machine.process import introspect, worker
    from machine.texts import ortho
    s = worker.session(walks=True)
    for _ in range(300):
        worker.stepped(s)
    snap = introspect.snapshot(s)
    g = s['g']
    z, zd = modal.read(g['y'], g['fr'], g['a'][modal.STANCE])
    md, wy, dr = snap['modes'], snap['kinematics'], snap['drives']
    z_snap = np.array([md['z'][m] for m in ortho.MODES])
    zd_snap = np.array([md['zd'][m] for m in ortho.MODES])
    report.check('all modes named and matching modal.read bit for bit, way kinematics and drives present',
                 set(md['z']) == set(ortho.MODES) and np.allclose(z_snap, z, atol=0.0, rtol=0.0)
                 and np.allclose(zd_snap, zd, atol=0.0, rtol=0.0)
                 and {'left', 'right'} == set(wy['soles']) == set(wy['legs'])
                 and len(wy['v_way_m_s']) == 3 and len(wy['capture_way_m']) == 2
                 and len(dr['joints']) == len(g['joints']) and len(dr['knees_deg']) == 2,
                 'worst mode %s %.3f' % (md['worst_mode'], md['worst_err']))


def test_introspection_catches_walk_drift_spasm_and_turn_weave(report):
    """Introspection telemetry (`Tap`, `Watch`) catches lateral walk drift, floor-crash spasms, and asymmetric
    turning weave across flat walking and symmetric WA/WD cornering."""
    import numpy as np
    from machine.process import introspect, watch
    from machine.senses import edge
    from tools.sim import scenarios
    from tools.sim.player import played

    def probe(name, play_text, sample_fn):
        plan, secs = played(play_text)
        scenarios.SCENARIOS[name] = ('flat', plan, secs, 'stands', None)
        tap, judge, events = introspect.Tap(), watch.Watch(), []

        def laid(s):
            snap = tap.passed(s)
            if snap is None:
                return
            events.extend(judge.step(snap))
            sample_fn(s['g'], snap)

        try:
            res = scenarios.ran(name, laid=laid)
        finally:
            scenarios.SCENARIOS.pop(name, None)
        return res, events

    lat_samples = []
    res_w, ev_w = probe('_intro_walk', 'w6 -2', lambda _g, snap: (
        lat_samples.append(abs(float(snap['modes']['z']['lateral_shift']))) if 4.5 <= snap['t'] <= 6.0 else None))
    bad_w = [e for e in ev_w if e['event'] in ('fall', 'stumble')]
    spasms_w = [e for e in ev_w if e['event'] == 'spasm' and e.get('phase') == 'walk']
    past_w = [e for e in ev_w if e['event'] == 'past_rated']
    lat_mean = float(np.mean(lat_samples)) if lat_samples else 9.0
    report.check('walk holds lateral symmetry with zero falls, zero stumbles, zero past-rated spasms',
                 res_w['fell_at'] is None and not bad_w and not past_w and len(spasms_w) <= 3 and lat_mean < 0.25,
                 'fell=%s bad=%s past=%d spasms=%d lat_mean=%.3f' % (
                     res_w['fell_at'], [e['event'] for e in bad_w], len(past_w), len(spasms_w), lat_mean))

    yaw_l, yaw_r = [], []
    res_l, ev_l = probe('_intro_turn_l', 'w1.0 wa2.0 -1.5', lambda g, snap: (
        yaw_l.append((snap['t'], float(edge.yaw(g['sense']))))))
    res_r, ev_r = probe('_intro_turn_r', 'w1.0 wd2.0 -1.5', lambda g, snap: (
        yaw_r.append((snap['t'], float(edge.yaw(g['sense']))))))
    at_y = lambda seq, ts: float(np.degrees(np.unwrap([r[1] for r in seq]))[
        int(np.argmin(np.abs(np.array([r[0] for r in seq]) - ts)))]) if seq else 0.0
    left_deg, right_deg = at_y(yaw_l, 4.0) - at_y(yaw_l, 2.0), at_y(yaw_r, 4.0) - at_y(yaw_r, 2.0)
    ev_t = ev_l + ev_r
    bad_t = [e for e in ev_t if e['event'] in ('fall', 'stumble')]
    past_t = [e for e in ev_t if e['event'] == 'past_rated']
    report.check('WA/WD turns symmetrically without falls, stumbles, or past-rated spasms',
                 res_l['fell_at'] is None and res_r['fell_at'] is None and not bad_t and not past_t
                 and left_deg >= 15.0 and right_deg <= -15.0 and abs(abs(left_deg) - abs(right_deg)) <= 10.0,
                 'fell=(%s,%s) bad=%s past=%d left=%+.1f right=%+.1f deg' % (
                     res_l['fell_at'], res_r['fell_at'], [e['event'] for e in bad_t], len(past_t), left_deg, right_deg))

    from tools.sim import introspected
    rows_c, ev_c, fell_c = introspected.ran('', 'flat', [6.0, 15.0], introspected.FIELDS, errand='chair')
    bad_c = [e for e in ev_c if e['event'] in ('fall', 'stumble', 'past_rated')]
    report.check('introspected --errand chair sits and rises with zero falls, stumbles, or past-rated spasms',
                 fell_c is None and not bad_c and len(rows_c) == 2 and rows_c[-1]['doing'] in ('stand', 'rest'),
                 'fell=%s bad=%s rows=%s' % (fell_c, bad_c, [r['doing'] for r in rows_c]))


def test_cross_bus_crc_burst_keeps_setpoint_velocity_continuous(report):
    """Across a 3-frame CRC burst on one limb bus, the boards' spans (wbc_sil.c) keep the setpoint's velocity
    continuous: no zero-rate freeze, no catch-up spike when the next clean frame arrives."""
    import numpy as np
    from machine.world import physics
    from machine.senses import edge
    world = physics.World()
    sense = edge.laid(world)
    assert sense is not None
    idx = np.flatnonzero(world.driven).astype(np.int32)
    q0 = world.target[idx].copy()
    slope = 0.5
    dt = 0.001
    rates = []
    for k in range(1, 8):
        if k == 3:
            edge.burst(world, edge.LIMBS[0][0], 3)
        edge.drive(world, idx, target=q0 + slope * k * dt)
        world.data.time += dt
        world.advance()
        rates.append(float(world.rate[idx[0]]))
    world.close()
    err = max(abs(r - slope) for r in rates[1:])
    report.check('single-bus 3-frame CRC burst holds continuous setpoint rate without zeroing or catch-up spike',
                 err < 0.02, 'rates=%s err=%.4f' % ([round(r, 4) for r in rates], err))


def test_a_command_waits_for_the_ports_key(report):
    """A command on the attach port taken only after a line with the port's key, kept for this user alone: before
    it, or after another key, refused and told - a hot swap runs code, a checkpoint unpickles the file it names,
    and the loopback port is anyone's on this machine -; after it, the same command answered; the key gone with
    its server."""
    import json
    import os
    import queue
    from machine.process import introspect, introspect_client
    s = {'each': [], 'g': {'t': 0.0}}
    server = introspect.attach(s, 0)
    port = int(server.server_address[1])
    kept, told = introspect_client.keyed(port), {}
    asked = json.dumps({'checkpoint': {'action': 'list'}}).encode() + b'\n'
    try:
        with open(kept, encoding='ascii') as f:
            own = f.read() == server.key
        private = os.name == 'nt' or not os.stat(kept).st_mode & 0o077
        for who, lines in (('none', asked), ('another', b'{"key": "%s"}\n' % (b'0' * 32) + asked),
                           ('its own', introspect_client.hello(port) + asked)):
            with socket.create_connection(('127.0.0.1', port), timeout=10.0) as sock:
                sock.sendall(lines)
                taken, t0 = 0, time.monotonic()
                while taken < lines.count(b'\n') and time.monotonic() - t0 < 10.0:
                    try:
                        c, command = server.commands.get(timeout=0.5)
                    except queue.Empty:
                        continue
                    introspect._commanded(s, server.gate_scope, c, command)
                    taken += command is not None
                with sock.makefile('rb') as f:
                    told[who] = json.loads(f.readline() or b'{}')
    finally:
        server.shutdown()
        server.server_close()
    report.check("the port's key kept where this user alone reads it, the server's own", own and private,
                 'own %s, private %s' % (own, private))
    report.check('a command before the key, or after another, refused and told; none applied',
                 all(told.get(w, {}).get('event') == 'refused' for w in ('none', 'another'))
                 and told['none'].get('analyzer') == 'attach', told)
    report.check('after the key the same command answered, and the key gone with its server',
                 told.get('its own', {}).get('ok') is True and 'checkpoint' in told['its own']
                 and not os.path.exists(kept), told.get('its own'))


ROSTER = (test_the_layouts_are_the_robots_codes_own, test_a_client_reads_the_robots_layers_live,
          test_a_traced_pass_names_the_robots_calls_and_its_observer, test_the_robots_analyzers_reduce_as_the_probes_do,
          test_the_analyzers_reload_as_the_robot_runs, test_a_spasm_is_past_the_robots_own_walk,
          test_a_recording_is_60_hz_and_whole_about_the_robots_stumble,
          test_the_robots_modes_kinematics_and_drives_are_named,
          test_introspection_catches_walk_drift_spasm_and_turn_weave,
          test_cross_bus_crc_burst_keeps_setpoint_velocity_continuous, test_a_command_waits_for_the_ports_key)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
