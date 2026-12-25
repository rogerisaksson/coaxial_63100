"""Multi-node discovery, fitment, machine routines, live streaming and board-loop checks."""
import time

from coaxial import Coaxial63100
from controller_kit import Clock, Rotor, refused, speed
from machine.errors import MachineError
from machine.rig.modes import SIMULATED
from machine.rig.parts import PI
from machine.rig.sequencer import Sequencer
from tools.dev.job_limit import bounded

#: Four joints by the stand-in's wiring, named by hand.
LEGS = {'left_hip': 'LL_1', 'left_knee': 'LL_2', 'right_hip': 'RL_1', 'right_knee': 'RL_2'}
#: How long a live stream's event or its machine's rest is waited for by hand, s - in a relay's job what is left of
#: its limit (`job_limit.bounded`). The stream plays on its stand-ins' own seconds at the wall's pace
#: (`Machine.told`): on the wall's alone a starved host's rows timed out, the knees at 18 to 24 of 30 degrees.
LIVE_S = 30.0


def told(live, word, seconds):
    """The first of the stream's lines opening on `word` (`Live.wait`, each line told once in its order), `seconds`
    waited at most - the last told where none did: an HH alarm is told before the trip it raises."""
    end = time.monotonic() + seconds
    while True:
        line = live.wait(low=-1.0, timeout=max(0.0, end - time.monotonic()))
        if line.startswith(word) or time.monotonic() >= end:
            return line


def rested_at(machine, joint, within, seconds):
    """(whether `joint` stood within `within` degrees of 0, its last reading), `seconds` waited at most."""
    end = time.monotonic() + seconds
    while True:
        deg = machine.pose()[joint]
        if abs(deg) < within or time.monotonic() >= end:
            return abs(deg) < within, deg
        time.sleep(0.05)


def test_nodes_offer_then_configure(report):
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED)
    try:
        names = [n.name for n in nodes]
        report.check('every node on every bus, named by bus and unit; the pack and camera too',
                     len(nodes.of_type('bldc_inverter')) == 20 and 'LL_2' in names
                     and [n.type for n in nodes][-2:] == ['bms', 'camera'], names[-3:])
        bare = Nodes.discover(execution_mode=SIMULATED, families=())
        report.check('no family, no inverters: the stand-in peripherals alone',
                     [n.type for n in bare] == ['bms', 'camera'], [n.name for n in bare])
        caps = {c.name: c for c in nodes['LL_2'].capabilities('drive', 'angle')}
        report.check('a node says what it offers: ins with units, outs with ranges',
                     caps['LL_2.angle.degrees'].unit == 'deg'
                     and caps['LL_2.drive.iq_ref'].direction == 'out'
                     and caps['LL_2.drive.iq_ref'].high > 0,
                     caps['LL_2.drive.iq_ref'])
        card = Nodes(nodes.of_type('bldc_inverter')).card('angle', keys=('degrees',))
        report.check('the card is a line a node and direction',
                     card.count('\n') + 1 == 40 and 'LL_2.angle' not in card
                     and 'angle.degrees deg' in card, card.splitlines()[:2])
        loop = nodes.loop(inputs=['LL_2.angle'], outputs=['LL_2.drive'])
        loop.step(0.04)
        report.check('a loop over a node\'s modules reads its channels by dotted name',
                     'LL_2.angle.degrees' in loop.bus)
        refused(report, 'a module a node lacks is refused', lambda: nodes.loop(inputs=['LL_2.gears']), 'gears')
    finally:
        nodes.close()


def test_fitment_by_measurement(report):
    from machine import Machine
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED)
    try:
        humanoid = Machine(nodes, type='humanoid')
        where = {name: a.node.rig.board.system.version()['where'].replace(' ', '_')
                 for name, a in humanoid.actuators.items()}
        report.check('every joint lands where the stand-in put it, by a ring test alone',
                     len(where) == 20 and all(n == w for n, w in where.items()),
                     [(n, w, '%.1f Hz' % humanoid.actuators[n].node.identify()['hz'])
                      for n, w in where.items() if n != w])
        hz = [nodes['LL_%d' % u].identify()['hz'] for u in (1, 2, 3, 4)]
        report.check('down a leg each board rings higher: less carried outward',
                     hz == sorted(hz), ['%.1f' % h for h in hz])
        hip, knee = nodes['LL_1'], nodes['LL_2']
        jh, jk = hip.identify()['j'], knee.identify()['j']
        report.check('J reads within 5 % of the stand-in\'s',
                     abs(jh - 3.2e-5) < 1.6e-6 and abs(jk - 2.6e-5) < 1.3e-6, (jh, jk))
        hip.rig.drive.model.configure(j=2.6e-5)
        knee.rig.drive.model.configure(j=3.2e-5)
        hip.identify(again=True)
        knee.identify(again=True)
        swapped = Machine(nodes, type='humanoid')
        ah, ak = swapped.actuators['left_hip'].node, swapped.actuators['left_knee'].node
        report.check('two loads swapped: the names follow the measurement',
                     ah is knee and ak is hip, (ah.name, ak.name))
    finally:
        nodes.close()


def test_the_body_runs_a_program(report):
    from machine import Machine
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED)
    try:
        body = Machine(nodes, {j: nodes[n].actuator('joint') for j, n in LEGS.items()})
        told = body.prompt()
        report.check('the prompt: the grammar, then each joint and what reads it back',
                     'One step a line' in told and 'set  left_hip, left_knee, right_hip, '
                     'right_knee deg -90..90  (read back as <name>.deg)' in told
                     and 'read battery.pack.amps' in told
                     and 'set  battery.contactor 0..1' in told and len(told) < 1100, len(told))
        program = ('# a squat, twice\n'
                   '0.2 group=init left_hip=0 right_hip=0 left_knee=0 right_knee=0\n'
                   '2 label=down left_hip=-30 right_hip=-30 left_knee=60 right_knee=60\n'
                   '1 left_hip=0 right_hip=0 left_knee=0 right_knee=0 goto=down times=1\n'
                   '1 group=cleanup left_hip=0 right_hip=0 left_knee=0 right_knee=0\n')
        out = Sequencer.parse(program, init=body.arm, cleanup=body.disarm).run(body.loop)
        downs = [s for s in out.steps if s[1] == 'down']
        report.check('the squat runs twice, each down done on arrival, before its time',
                     out.status == 'done' and len(downs) == 2
                     and all(s[3] < 2.0 and s[2] == 'done' for s in downs), out.summary())
        report.check('the summary is a few lines', len(out.summary('left_knee.deg')
                                                        .splitlines()) <= 9)
        gaps = []
        for _ in range(3):
            again = body.run(program)
            gaps.append(max(abs(r[j + '.ref'] - r[j + '.deg']) for r in again.rows
                            for j in body.actuators))
        report.check('armed again and again, no joint slips a pole (worst gap under 10 deg)',
                     max(gaps) < 10.0, ['%.1f' % g for g in gaps])
    finally:
        nodes.close()


def test_the_body_loops_on_its_boards(report):
    """node_hz: each joint's feedback runs on its board once armed; the host forwards
    setpoints and reads the joints back through the same measure."""
    from machine import Machine
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED, peripherals=())
    try:
        body = Machine(nodes, {j: nodes[n].actuator('joint') for j, n in LEGS.items()},
                       node_hz=100)
        program = ('0.2 group=init left_hip=0 right_hip=0 left_knee=0 right_knee=0\n'
                   '2 label=down left_hip=-30 right_hip=-30 left_knee=60 right_knee=60\n'
                   '1 left_hip=0 right_hip=0 left_knee=0 right_knee=0\n'
                   '1 group=cleanup left_hip=0 right_hip=0 left_knee=0 right_knee=0\n')
        seen = {}

        def watch(loop):
            f = loop.feedbacks['left_knee']
            seen[type(f.regulator).__name__] = nodes['LL_2'].rig.ctrl.state()['running']
        out = Sequencer.parse(program, init=body.arm, cleanup=body.disarm).run(
            body.loop, watch=watch)
        down = [s for s in out.steps if s[1] == 'down']
        report.check('the squat runs on the boards, down done on arrival',
                     out.status == 'done' and down and down[0][2] == 'done', out.summary())
        report.check('armed, the host forwards: a pass-through, the board loop running',
                     seen.get('Direct') is True, seen)
        report.check('disarmed, the feedback is the host\'s again and the board loop stopped',
                     type(body.loop.feedbacks['left_knee'].regulator).__name__ == 'AngleHold'
                     and not nodes['LL_2'].rig.ctrl.state()['running'])
    finally:
        nodes.close()


def test_machine_types_and_routines(report):
    from machine import Machine
    from machine.rig.routines import TYPES
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED)
    try:
        for kind, program, back in (
                ('humanoid', '0 run=squat seconds=0.6\n0 run=look yaw=35', 'head.deg'),
                ('quad', '0 run=take_off seconds=0.6\n0 run=land seconds=0.6', 'rotor_fl.rpm'),
                ('fixed_wing', '0 run=take_off seconds=0.6\n0 run=bank deg=-15 seconds=0.6',
                 'aileron_l.deg'),
                ('ebike', '0 run=assist amps=3 seconds=0.6', 'assist.amps')):
            machine = Machine(nodes, type=kind)
            out = machine.run(program)
            report.check('%s: its routines run, its actuators read back' % kind,
                         out.status == 'done' and back in out.rows[-1], out.summary())
        humanoid = Machine(nodes, type='humanoid')
        rows = humanoid.run('0 run=look yaw=35\n0.4').rows      # the camera read before the head
        report.check('the camera sees what the head turned to', abs(
            rows[-1]['head_camera.vision.target.x'] - (40.0 - rows[-2]['head.deg']) / 30.0) < 1e-9)
        told = humanoid.prompt()
        report.check('the prompt names the type, its routines and what it reads',
                     'This machine (humanoid)' in told and 'walk(stride=20' in told
                     and 'head_camera.vision.target.x' in told, len(told))
        for text, want in (('0 run=wlak', 'did you mean walk'),
                           ('0 run=walk strides=3', 'walk takes stride'),
                           ('0 run=squat knee=120', 'outside -90..90')):
            try:
                humanoid.run(text)
                report.check('refused: %s' % want, False)
            except MachineError as exc:
                report.check('refused: %s' % want, want in str(exc), str(exc).splitlines()[-1])
        try:
            Machine(nodes, type='submarine')
            report.check('an unknown type is refused, the types named', False)
        except MachineError as exc:
            report.check('an unknown type is refused, the types named',
                         all(t in str(exc) for t in TYPES), exc)
        ebike = Machine.discover('ebike', execution_mode=SIMULATED)
        try:
            report.check('the factory: the family loaded, the type over what it found',
                         type(ebike.actuators['assist']).__module__ == 'coaxial.node'
                         and len(ebike.nodes) == len(nodes), list(ebike.actuators))
        finally:
            ebike.close()
    finally:
        nodes.close()


def test_live_from_a_stream(report):
    from machine.rig.live import Live
    from machine import Machine
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED)
    try:
        machine = Machine(nodes, {j: nodes[n].actuator('joint') for j, n in LEGS.items()})
        with machine.told(paced=True):
            live = Live(machine, failsafe='0.6 left_knee=0 right_knee=0', timeout=0.8,
                        horizon=1.0).start()
            said = [live.send('0.4 left_knee=20 right_knee=20'),
                    live.send('0.4 left_knee=4O'),
                    live.send('0.4 left_knee=30 right_knee=30'),
                    live.send('0.4 left_knee=40 right_knee=40')]
            report.check('chunks queue; a bad one is refused alone, in a line',
                         said[0] is None and 'left_knee=4O is not a number' in (said[1] or '')
                         and said[2] is None, said[1])
            report.check('past the horizon the writer is told to wait',
                         'send when it drains' in (said[3] or ''), said[3])
            # The stream's own events, waited for: slept 2.5 s of the wall, a starved host's knees stood at 18 of 30
            # degrees, the failsafe's row begun late.
            woke = told(live, 'failsafe', bounded(LIVE_S))
            rested, knee = rested_at(machine, 'left_knee', 5.0, bounded(LIVE_S))
            state = live.state()
            report.check('silence past the timeout plays the failsafe',
                         woke.startswith('failsafe') and state['status'] == 'failsafe' and state['played'] == 2
                         and rested, (woke.split(' | ')[0], 'left_knee %.1f' % knee, state))
            report.check('each chunk\'s wait is kept: the latency', state['wait_max'] is not None)
            # The writer back and gone again: its second silence is one as the first.
            live.send('0.4 left_knee=30 right_knee=30')
            again = told(live, 'failsafe', bounded(LIVE_S))
            rested, knee = rested_at(machine, 'left_knee', 5.0, bounded(LIVE_S))
            report.check('a second silence plays the failsafe again',
                         again.startswith('failsafe') and live.state()['played'] == 3 and rested,
                         (again.split(' | ')[0], 'left_knee %.1f' % knee, live.state()['status']))
            live.send('0.4 left_knee=20 right_knee=20')
            until = time.monotonic() + bounded(LIVE_S)
            while live.state()['played'] < 4 and time.monotonic() < until:
                time.sleep(0.02)
            resumed = live.state()
            report.check('taken up again it runs, no reason left of the silence before',
                         (resumed['status'], resumed['reason']) == ('running', None), resumed)
            live.stop()
            report.check('stopped as it runs it plays the failsafe first', abs(machine.pose()['left_knee']) < 5.0,
                         'left_knee %.1f' % machine.pose()['left_knee'])
            report.check('stop: stopped, and nothing more is taken',
                         live.state()['status'] == 'stopped'
                         and 'stopped' in (live.send('0.4 left_knee=10') or ''))
            machine.limits['left_knee.deg'] = {'HH': 15.0}
            live = Live(machine, failsafe='0.4 left_knee=0', timeout=5.0).start()
            live.send('0.8 left_knee=30')
            woke = told(live, 'tripped', bounded(LIVE_S))
            report.check('a trip stops the machine, the failsafe played, the reason kept',
                         live.state()['status'] == 'tripped'
                         and 'left_knee.deg' in live.state()['reason'], (woke.split(' | ')[0], live.state()['reason']))
            live.stop()
            machine.limits['left_knee.deg'] = {'H': 15.0}
            live = Live(machine, failsafe='0.4 left_knee=0', timeout=5.0).start()
            live.send('0.8 left_knee=30')
            woke = live.wait(low=-1.0, timeout=bounded(LIVE_S))
            report.check('an H alarm wakes the writer, in a line, and the machine runs on',
                         woke.startswith('alarm ') and 'H left_knee.deg' in woke
                         and live.state()['status'] == 'running', woke)
            live.stop()
            del machine.limits['left_knee.deg']
    finally:
        nodes.close()


def test_a_model_streams_and_is_woken(report):
    from machine import Machine
    from machine.rig.live import Live
    from machine.rig.nodes import Nodes
    nodes = Nodes.discover(execution_mode=SIMULATED)
    try:
        machine = Machine(nodes, {j: nodes[n].actuator('joint') for j, n in LEGS.items()},
                          failsafe='0.6 left_knee=0 right_knee=0')
        now = machine.status()
        report.check('now is one line, as a program writes it',
                     now.startswith('now t=') and 'left_knee=' in now
                     and 'battery.pack.volts=' in now and '\n' not in now, now)
        report.check('asked again, only what changed', 'left_hip=' not in
                     machine.status(changed=True), machine.status(changed=True))
        with machine.told(paced=True):
            live = Live(machine, timeout=2.0, horizon=2.0).start()
            answer = '0.6 left_knee=30 right_knee=30\n0.6 left_knee=0 right_knee=0\n'
            live.feed(answer[:20])
            unfinished = live.buffered()
            live.feed(answer[20:31])
            report.check('a line plays once finished, the rest of the answer still unwritten',
                         unfinished == 0.0 and live.buffered() > 0.3, live.buffered())
            report.check('the rest follows as it comes', live.feed(answer[31:]) == [])
            woke = live.wait(low=0.3, timeout=bounded(LIVE_S))
            report.check('wait: one line when the buffer runs low, and what moved',
                         woke.startswith('low') and 'now t=' in woke and '\n' not in woke, woke)
            before = live.buffered()
            live.feed('0.4 label=bend left_knee=10\n0.4 left_knee=0 goto=bend times=1\n')
            tied = live.buffered()
            live.feed('\n')
            report.check('lines tied by a jump wait for their blank line, then go whole',
                         tied <= before and live.buffered() >= 0.5, (before, tied, live.buffered()))
            woke = live.wait(low=-1.0, timeout=bounded(LIVE_S))
            report.check('silence past the timeout wakes the writer: the failsafe, in a line',
                         woke.startswith('failsafe: nothing sent'), woke)
            live.stop()
            report.check('an output no program set holds what it read: the pack stays closed',
                         'battery.pack.contactor=1' in machine.status(), machine.status()[-160:])
    finally:
        nodes.close()


def test_a_model_writes_lines(report):
    rotor = Rotor(noise=0.0)
    clock = Clock(rotor)
    loop = speed(rotor, rate_hz=50, clock=clock, sleep=clock.sleep)
    seq = Sequencer.parse('# lines, as a model answers\n'
                          '0 n=3 group=init\n'
                          '0.5 label=up w_target+=50 rotor.w.H=500\n'
                          '0 n+=-1 n.LE=0 then=stop else=up\n')
    out = seq.run(loop)
    report.check('lines parse like the csv: counters, levels, jumps',
                 out.status == 'done' and loop.bus['w_target'] == 150.0, out.summary())
    for text, want in (('1 w_targt=100', 'did you mean w_target'),
                       ('1 w_target=1 rotor.ww.H=5', 'no channel rotor.ww to test'),
                       ('1 w_target 5', 'neither seconds nor name=value')):
        try:
            Sequencer.parse(text).run(loop)
            report.check('refused: %s' % want, False)
        except MachineError as exc:
            report.check('refused: %s' % want, want in str(exc), exc)
    marker = Sequencer.parse('0.1 phase=2').run(loop)
    report.check('a name like no other is the program\'s own', marker.status == 'done'
                 and loop.bus['phase'] == 2.0)
    many = Sequencer.parse('0 label=a n+=1 n.GE=40 then=stop else=a').run(loop)
    report.check('a long run summarises in a dozen lines',
                 len(many.summary().splitlines()) == 13, len(many.steps))


def test_the_board_loops_a_joint(report):
    """A joint's feedback on device 12: rows streamed, played for their time, the last held."""
    from coaxial.devices.ctrl import dec
    from coaxial.errors import RigError
    from coaxial.node import Coaxial
    v = (0.735, -2e-5, 90.0, 314.159265, 0.0)
    back = [int.from_bytes(b[:4], 'big', signed=True) * 10.0 ** int.from_bytes(b[4:], 'big',
                                                                               signed=True)
            for b in (dec(x) for x in v)]
    report.check('a dec carries a parameter to float32 digits',
                 all(abs(b - x) <= 1e-7 * abs(x) for b, x in zip(back, v)), back)
    rig = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        paced = rig.board.drive.paced
        paced(0.0)
        joint = Coaxial(rig, name='knee').actuator('joint')
        f = joint.feedback('knee')
        joint.arm(f)
        joint.align(f)
        paced(0.3)
        f.measure.configure(zero=joint.zero())
        ctrl = rig.ctrl
        ctrl.load(f)
        ctrl.wire('angle', 'theta', 100)
        ctrl.write(0.0)
        ctrl.on()
        try:
            ctrl.slot('regulator', PI())
            report.check('a slot is refused while the loop runs', False)
        except RigError as exc:
            report.check('a slot is refused while the loop runs', 'off' in str(exc), exc)
        ctrl.rows([(0.8, 20.0), (0.8, -20.0)])
        paced(0.7)
        up = ctrl.state()
        paced(0.8)
        down = ctrl.state()
        paced(0.5)
        held = ctrl.state()
        report.check('the shaft follows the rows, 20 deg then -20',
                     abs(up['value'] - 20.0) < 1.0 and abs(down['value'] + 20.0) < 1.0,
                     (up['value'], down['value']))
        report.check('and holds the last once they run out',
                     held['rows'] == 0 and not held['playing'] and held['played'] == 3
                     and abs(held['value'] + 20.0) < 1.0, held)
        try:
            ctrl.rows([(0.1, 0.0)] * 64)
            ok = False
        except RigError as exc:
            ok = 'room' in str(exc) and ctrl.state()['rows'] == 0
        report.check('rows past the ring are refused, all of them', ok)
        ctrl.off()
        report.check('off stops the ticks', not ctrl.is_on())
    finally:
        joint.disarm()
        rig.close()
