#!/usr/bin/env python3
"""The controller: feedback loops over float channels, its parts, its panel, its sequencer."""
import importlib.util
import math
import os
import sys
import threading

from tools.dev.focus import chosen
from tempfile import TemporaryDirectory as _d
import time

from coaxial import Coaxial63100
from coaxial.comm.hostclock import Told
from machine.rig.controller import Feedback, Loop, Paced
from machine.errors import MachineError
from machine.rig.modes import SIMULATED
from machine.rig.parts import Gain, LowPass, PI, Slew, SpeedKalman, SpeedPI
from machine.rig.roles import Estimator, Regulator
from machine.rig.sequencer import Sequencer
from machine.rig.wiring import diagram, feedback
from gynoid_kit import Report
from controller_kit import B, DT, J, KT, Clock, Lockstep, refused, Rotor, served, speed, spread
from controller_machine_kit import (
    test_a_model_streams_and_is_woken, test_a_model_writes_lines,
    test_fitment_by_measurement, test_live_from_a_stream,
    test_machine_types_and_routines, test_nodes_offer_then_configure,
    test_the_board_loops_a_joint, test_the_body_loops_on_its_boards,
    test_the_body_runs_a_program,
)

def test_a_feedback_holds_a_speed(report):
    for regulator, estimator in ((PI(2e-3, 0.05, 2.0), None),
                                 (SpeedPI(3.0, 2.0, KT, J, B), SpeedKalman(KT, J, B, 1e4, 25.0))):
        rotor = Rotor()
        loop = speed(rotor, regulator, estimator)
        loop.write(w_target=200.0)
        served(rotor, loop, 3.0)
        report.check('%s%s holds 200 rad/s within 2 %%' % (
            type(regulator).__name__, ' over SpeedKalman' if estimator else ''),
            abs(rotor.w - 200.0) < 4.0, '%.1f' % rotor.w)


def test_every_channel_is_a_float(report):
    rotor = Rotor()
    loop = speed(rotor)
    loop.write(w_target=10, enable=True)
    row = loop.step(DT)
    report.check('ints and bools land as floats, a string never does',
                 all(isinstance(v, float) for v in row.values()) and row['enable'] == 1.0
                 and row['rotor.spinning'] == 0.0 and 'rotor.name' not in row, sorted(row))
    refused(report, 'a string setpoint is refused', lambda: loop.write(mode='hold'), 'float')


def test_parts_swap_in_place(report):
    rotor = Rotor()
    loop = speed(rotor, PI(2e-3, 0.05, 2.0))
    loop.write(w_target=100.0)
    served(rotor, loop, 2.0)
    f = loop.feedbacks['speed']
    f.regulator = SpeedPI(3.0, 2.0, KT, J, B)
    loop.add('speed', f)
    loop.write(w_target=150.0)
    served(rotor, loop, 3.0)
    report.check('the regulator swapped mid-run holds the new target',
                 abs(rotor.w - 150.0) < 3.0, '%.1f' % rotor.w)
    report.check('its parts step in slot order',
                 list(loop.parts) == ['speed/prefilter', 'speed/regulator'], list(loop.parts))
    loop.add('outer', Feedback(PI(1.0, 0.0, 500.0), setpoint='x_target', measured='rotor.w',
                               command='w_target'))
    report.check('a second loop cascades into the first by channel name',
                 loop.channel_of('outer/regulator', 'command') == 'w_target'
                 and 'outer/regulator' in loop.parts)
    loop.remove('outer')
    report.check('and comes out again, parts and all', 'outer' not in loop.feedbacks
                 and not any(p.startswith('outer/') for p in loop.parts))
    try:
        loop.wire(**{'speed/regulator.nothing': 'x'})
        report.check('a port that is not there is refused', False)
    except MachineError as exc:
        report.check('a port that is not there is refused', 'no port' in str(exc), exc)


def test_the_estimator_is_quieter(report):
    rotor = Rotor(noise=20.0)
    loop = speed(rotor, estimator=SpeedKalman(KT, J, B, 1e4, 400.0))
    loop.write(w_target=200.0)
    rows = served(rotor, loop, 3.0)[-500:]
    raw, est = spread([r['rotor.w'] for r in rows]), spread([r['w_hat'] for r in rows])
    report.check('the Kalman estimate spreads less than half the raw read', est < raw / 2,
                 '%.2f against %.2f rad/s' % (est, raw))


def test_filters(report):
    slew = Slew(400.0)
    y = [slew.step(0.01, x=200.0)['y'] for _ in range(10)][-1]
    report.check('Slew moves 400 a second from 0', abs(y - 40.0) < 1e-9, y)
    low = LowPass(0.1)
    for _ in range(100):
        y = low.step(0.001, x=1.0)['y']
    report.check('LowPass: 1 - 1/e after one tau', abs(y - 0.632) < 0.01, y)
    report.check('Gain scales', Gain(0.5).step(0.0, x=4.0) == {'y': 2.0})


def test_a_table_or_a_planner(report):
    rotor = Rotor(noise=0.0)
    clock = Clock(rotor)
    loop = speed(rotor, rate_hz=50, clock=clock, sleep=clock.sleep)
    loop.follow([(1.0, {'w_target': 100.0}), (1.5, {'w_target': 50.0})])
    report.check('a table: each row held for its seconds, the last one standing',
                 abs(rotor.w - 50.0) < 2.0, '%.1f at %.2f s' % (rotor.w, clock.t))
    asked = []

    def planner():
        while True:
            asked.append(loop.read()['w_ref'])
            if len(asked) == 4:
                return
            yield 0.5, {'w_target': asked[-1] + 20.0}

    loop.follow(planner())
    report.check('a generator plans: asked after each block, until it returns',
                 len(asked) == 4, asked)


def test_the_sequencer(report):
    import pandas
    hooks = []
    with _d() as d:
        p = os.path.join(d, 'steps.csv')
        with open(p, 'w', encoding='utf-8') as f:
            f.write('group,seconds,label,w_target,enable,w_ref.GE,goto,times\n'
                    'init,0.2,,0,false,,,\n'
                    ',0.5,start,100,true,,,\n'
                    ',3,,150,,120,,\n'
                    ',0.5,,50,,,start,2\n'
                    ',0.5,end,0,,,,\n'
                    'cleanup,0.2,,0,false,,,\n')
        seq = Sequencer.read(p, init=lambda _: hooks.append('init'),
                             cleanup=lambda _: hooks.append('cleanup'))
        xlsx = os.path.join(d, 'steps.xlsx')
        pandas.read_csv(p).to_excel(xlsx, index=False)
        again = Sequencer.read(xlsx)
    rotor = Rotor(noise=0.0)
    clock = Clock(rotor)
    loop = speed(rotor, rate_hz=50, clock=clock, sleep=clock.sleep)
    out = seq.run(loop)
    rows = [s[0] for s in out.steps]
    report.check('init, the goto block three times, end, cleanup',
                 rows == [0] + [1, 2, 3] * 3 + [4, 5] and out.status == 'done', rows)
    report.check('a test ends a step early, before its seconds',
                 all(s[2] == 'done' and s[3] < 3.0 for s in out.steps if s[0] == 2),
                 [(s[2], round(s[3], 2)) for s in out.steps if s[0] == 2])
    report.check('the hooks ran, init first, cleanup last', hooks == ['init', 'cleanup'])
    report.check('a blank cell holds its channel; true is 1',
                 all(r['enable'] == 1.0 for r in out.rows if int(r['step']) == 2))
    report.check('an xlsx reads as the csv does',
                 [repr(s) for g in again.groups.values() for s in g]
                 == [repr(s) for g in seq.groups.values() for s in g])
    hot = Sequencer([{'seconds': 3, 'w_target': 400.0},
                     {'group': 'cleanup', 'seconds': 0.5, 'w_target': 0.0}],
                    limits={'rotor.w': {'HH': 300.0}})
    out = hot.run(loop)
    report.check('HH trips the sequence, and cleanup still runs',
                 out.status == 'tripped' and 'rotor.w' in out.reason
                 and [s[0] for s in out.steps] == [0, 1], (out.status, out.reason))
    looped = Sequencer([{'seconds': 0.2, 'w_target': 10.0}], cycles=3)
    report.check('cycles repeat the main group', len(looped.run(loop).steps) == 3)
    forever = Sequencer([{'seconds': 0.2, 'label': 'a', 'goto': 'a', 'times': 'inf'}], limit=1.0)
    out = forever.run(loop)
    report.check('inf loops until the limit', out.status == 'limit' and 5 <= len(out.steps) <= 6,
                 len(out.steps))
    seq.jump('end')
    report.check('jump, back, forward move the next main row',
                 (seq.at, seq.back(), seq.forward()) == (3, 2, 3))
    refused(report, 'a goto to no label is refused',
            lambda: Sequencer([{'seconds': 1, 'goto': 'nowhere'}]), 'nowhere')


def test_a_program_as_data(report):
    """3 x 4 by counters: set, add, and branch on a level - a counter machine."""
    table = ('seconds,label,a,a+,c,c+,t,t+,a.LE,t.LE,then,else\n'
             '0,,3,,0,,,,,,,\n'
             '0,outer,,,,,,,0,,stop,\n'
             '0,,,,,,4,,,,,\n'
             '0,inner,,,,,,,,0,dec,\n'
             '0,,,,,1,,-1,,,inner,\n'
             '0,dec,,-1,,,,,,,outer,\n')
    with _d() as d:
        p = os.path.join(d, 'multiply.csv')
        with open(p, 'w', encoding='utf-8') as f:
            f.write(table)
        seq = Sequencer.read(p)
    rotor = Rotor(noise=0.0)
    loop = speed(rotor)
    out = seq.run(loop)
    report.check('the table multiplies: c = 12, and no time passed',
                 loop.bus['c'] == 12.0 and out.status == 'done' and loop.bus['t'] == 0.0,
                 (loop.bus['c'], out.status, len(out.steps)))
    endless = Sequencer([{'seconds': 0, 'label': 'spin', 'then': 'spin'}], max_steps=50)
    out = endless.run(loop)
    report.check('a program that never stops is stopped by max_steps',
                 out.status == 'limit' and len(out.steps) == 50, out.reason)
    refused(report, 'stop is not a label', lambda: Sequencer([{'seconds': 1, 'label': 'stop'}]), 'stop')


def test_the_table_refuses(report):
    """A row with no seconds, a group or a wait that is not one, a band not above 0,
    routines calling each other past 8 deep - each refused, saying which; the prompt is
    the grammar and the machine's card; a level on a channel the bus does not carry is
    left alone."""
    from machine.rig import sequencer
    from machine.rig.alarms import Alarms
    from machine.rig.routines import Routine

    said = {}
    for text, routines in (('w_target=100', None), ('1 group=later', None),
                           ('1 wait=never', None), ('1 w_target=100 band=0', None),
                           ('0 run=deep', {'deep': Routine('0 run=deep', {})})):
        try:
            Sequencer.parse(text, routines=routines)
            said[text] = None
        except MachineError as exc:
            said[text] = str(exc)
    report.check('a table is refused, saying why, for a row it cannot run',
                 'needs seconds' in (said['w_target=100'] or '')
                 and 'group later' in (said['1 group=later'] or '')
                 and 'wait=never' in (said['1 wait=never'] or '')
                 and 'band=0' in (said['1 w_target=100 band=0'] or '')
                 and '8 deep' in (said['0 run=deep'] or ''), str(said))
    rotor = Rotor(noise=0.0)
    told = sequencer.prompt(speed(rotor, rate_hz=50, clock=Clock(rotor)))
    report.check('the prompt: the grammar, then this machine',
                 told.startswith(sequencer.GRAMMAR) and 'This machine:' in told)
    alarms = Alarms({'rotor.x': {'H': 1.0}})
    alarms.check({'rotor.w': 5.0})
    report.check('a level on a channel the bus does not carry is left alone',
                 not alarms.active)


def test_the_alarm_handler(report):
    """machine.rig.alarms beside the sequencer: L and H logged once a step, LL and HH to cleanup,
    a row's level held from its row on, a timeout's alarm where the row does not branch, a
    stop from outside."""
    from machine.rig.alarms import Alarms

    def ran(text, watch=None, **kw):
        """`text` on a rotor at rest."""
        rotor = Rotor(noise=0.0)
        clock = Clock(rotor)
        loop = speed(rotor, rate_hz=50, clock=clock, sleep=clock.sleep)
        return Sequencer.parse(text, **kw).run(loop, watch=watch)

    alarms = Alarms({'rotor.w': {'H': 80.0}})
    out = ran('1 w_target=100 wait=time\n1 w_target=100 wait=time\n1 w_target=0 wait=time',
              alarms=alarms)
    came = [a for a in out.alarms if ': H rotor.w' in a]
    went = [a for a in out.alarms if ': ok H rotor.w' in a]
    report.check('H is logged as it comes and as it goes, once each; the run goes on',
                 out.status == 'done' and len(came) == 1 and came[0].startswith('row 0')
                 and len(went) == 1 and went[0].startswith('row 2') and not alarms.active,
                 out.alarms)
    hover = Alarms({'rotor.w': {'H': 100.0}})
    ran('3 w_target=100 wait=time', alarms=hover)
    report.check('a value on its bound does not chatter: the deadband holds it',
                 len(hover.log) <= 2, hover.log)
    hot = ran('2 w_target=100\n0.5 group=cleanup w_target=0',
              alarms=Alarms({'rotor.w': {'HH': 50.0}}))
    report.check('HH trips to cleanup, the trip in the log',
                 hot.status == 'tripped' and 'HH rotor.w' in (hot.reason or '')
                 and any('HH rotor.w' in a for a in hot.alarms) and hot.steps[-1][0] == 1,
                 (hot.status, hot.reason))
    held = ran('1 w_target=30 rotor.w.HH=60\n2 w_target=100')
    report.check("a row's level holds from its row on",
                 held.status == 'tripped' and 'HH rotor.w' in (held.reason or ''), held.reason)
    cleared = ran('1 w_target=30 rotor.w.HH=60\n2 w_target=100 rotor.w.HH=inf')
    report.check('and inf clears it', cleared.status == 'done', cleared.reason)
    late = ran('0.3 w_target=500')
    report.check('a step out of time logs its timeout and goes on',
                 late.status == 'done' and any('timeout after 0.3 s' in a for a in late.alarms),
                 late.alarms)
    asked = ran('0.3 label=a w_target=500 else=b\n0 label=b')
    report.check('a row that branches takes its timeout as its answer: no alarm',
                 asked.status == 'done' and asked.steps[0][2] == 'timeout'
                 and not any('timeout' in a for a in asked.alarms), asked.alarms)
    alarms, passes = Alarms(), [0]

    def operator(_loop):
        passes[0] += 1
        if passes[0] == 20:
            alarms.stop('operator')
    stopped = ran('3 w_target=100 wait=time\n0.2 group=cleanup w_target=0', operator,
                  alarms=alarms)
    report.check('a stop from outside ends the run at the next pass, to cleanup',
                 stopped.status == 'tripped' and stopped.reason == 'stop: operator'
                 and stopped.steps[-1][0] == 1 and 'stop: operator' in stopped.alarms[0],
                 (stopped.status, stopped.reason, stopped.alarms[:1]))


def test_save_and_load(report):
    rotor = Rotor()
    loop = speed(rotor, estimator=Paced(SpeedKalman(KT, J, B, 1e4, 25.0), 200))
    loop.write(w_target=120.0)
    loop.feedbacks['speed'].regulator.configure(hz=4.5)
    with _d() as d:
        path = os.path.join(d, 'loop.json')
        with loop.saving(path):
            pass
        again = Loop.load(path, {'rotor': rotor}, {'rotor': rotor})
    report.check('a saved loop loads with its loops, parameters, wires and setpoints',
                 again.config() == loop.config(), path)
    report.check('a paced part comes back paced',
                 isinstance(again.feedbacks['speed'].estimator, Paced))
    loop.off()
    again.off()


def test_a_fault_ends_the_loop(report):
    rotor = Rotor(fault='overcurrent')
    loop = speed(rotor)
    try:
        loop.step(DT)
        report.check('a source that reports a fault stops the loop', False)
    except MachineError as exc:
        report.check('a source that reports a fault stops the loop', 'overcurrent' in str(exc),
                     exc)


class Counted(Estimator):
    def __init__(self):
        self.n = 0

    def step(self, dt, measured=0.0, command=0.0):
        self.n += 1
        return {'estimate': measured}


def test_a_paced_part_keeps_its_own_rate(report):
    """The paced part's steps and the loop's passes in the seconds the two share in step (`Lockstep`): each its own
    rate's, whatever the host lets either thread run."""
    rotor = Rotor(noise=0.0)
    counted = Counted()
    clock = Lockstep(2)
    loop = speed(rotor, PI(1e-3, 0.0, 1.0),
                 Paced(counted, hz=400, feed=lambda: {'measured': rotor.state()['w']}, clock=clock,
                       sleep=clock.sleep),
                 rate_hz=20, clock=clock, sleep=clock.sleep)
    loop.write(w_target=10.0)
    rows = loop.run(0.4)
    steps = counted.n
    report.check('an estimator at 400 Hz steps many times a 20 Hz pass',
                 steps > 4 * len(rows), '%d steps, %d passes in %.3f s' % (steps, len(rows), clock()))
    clock.let_go()
    loop.off()
    stopped = counted.n
    time.sleep(0.05)
    report.check('off() stops its thread and the sink', counted.n == stopped and rotor.stopped)


#: How long a thread of this suite is waited for, on any host, s.
PATIENCE_S = 20.0


class Stuck:

    """A part whose step lasts until it is let go: the threads that have stepped it."""

    def __init__(self):
        self.go, self.by = threading.Event(), set()

    def step(self, dt, **_inputs):
        self.by.add(threading.get_ident())
        self.go.wait(PATIENCE_S)
        return {}


def test_a_part_stopped_amid_a_step_has_one_thread(report):
    """`stop` gives a step that will not end STOP_S; the part's next run is alone on it all the same. The flag that told the
    thread to end was the next run's to clear, and both then stepped the one part."""
    part = Stuck()
    paced = Paced(part, hz=1000)
    paced.STOP_S = 0.01
    first = threading.Thread(target=paced.step, args=(0.0,), daemon=True)
    first.start()
    while not part.by:
        time.sleep(0.001)
    paced.stop()
    part.go.set()
    paced.step(0.0)
    part.by.clear()
    steps = paced.steps
    while paced.steps < steps + 50:
        time.sleep(0.001)
    paced.stop()
    first.join(PATIENCE_S)
    report.check('a part stopped amid a step, and begun again, is stepped by one thread', len(part.by) == 1 and not first.is_alive(),
                 '%d threads' % len(part.by))


class Proportional(Regulator):
    PARAMS = ('kp',)

    def __init__(self, kp=1e-3):
        self.kp = kp

    def step(self, dt, setpoint=0.0, measured=0.0):
        return {'command': self.kp * (setpoint - measured)}


def test_the_pictures_and_the_panel(report):
    rotor = Rotor()
    loop = speed(rotor, estimator=SpeedKalman())
    text = feedback(loop, 'speed', colour=False)
    report.check('the feedback picture names its slots and channels',
                 all(s in text for s in ('prefilter Slew', 'regulator SpeedPI', '\u03a3', 'w_hat',
                                          'rotor.iq_ref', 'rotor.w')))
    report.check('the overview draws every part', all(p in diagram(loop, colour=False)
                                                     for p in loop.parts))
    if importlib.util.find_spec('ipywidgets') is None:
        report.skip('the panel', 'ipywidgets absent')
        return
    from machine.rig.panel import kinds, panel
    report.check('a part of your own is a kind the panel offers',
                 'Proportional' in kinds(Regulator) and 'Regulator' not in kinds(Regulator))
    with _d() as d:
        box = panel(loop, path=os.path.join(d, 'loop.json'))
        left = box.children[1].children[0]
        listing, named, (add, drop) = left.children[0], left.children[1].children[0], \
            left.children[2].children
        named.value = 'position'
        add.click()
        report.check('+ adds a loop and selects it', listing.value == 'position'
                     and 'position/regulator' in loop.parts)
        detail = box.children[2].children[0]
        slot = [c for c in detail.children if getattr(c, 'description', '') == 'kind']
        slot[0].value = 'LowPass'
        report.check('a slot\'s kind plugs that part in', 'position/prefilter' in loop.parts)
        drop.click()
        report.check('- takes it out', 'position' not in loop.feedbacks)


def test_velocity_is_a_feedback(report):
    device = Coaxial63100(execution_mode=SIMULATED).open()
    try:
        device.board.host_clock = Told(device.board.drive.paced)
        drive = device.drive
        drive.configure(source='model')
        drive.model.configure(j=J, b=B, load=0.0)
        device.gates.on(bypass_sto=True, ignore_interlock=True)
        lane = device.motion.velocity(2.0, estimator=SpeedKalman(1.5 * 7 * 0.005, J, B, 1e5, 100.0))
        rotor = []
        with lane:
            lane.rpm(1500.0, seconds=3.0, watch=lambda v: rotor.append(drive.model.read()['omega'] / v.poles))
        report.check('motion.velocity is a loop with one feedback, the estimator plugged in',
                     list(lane.loop.feedbacks) == ['speed']
                     and isinstance(lane.loop.feedbacks['speed'].estimator, SpeedKalman))
        held = [w * 30.0 / math.pi for w in rotor[len(rotor) * 2 // 5:]]
        report.check('and holds the rotor at 1500 rpm within 1 % past its ramp', max(abs(r - 1500.0) for r in held) < 15.0,
                     '%.0f-%.0f rpm' % (min(held), max(held)))
    finally:
        device.gates.off()
        drive.configure(source='adc')
        device.close()


ROSTER = (test_a_feedback_holds_a_speed, test_every_channel_is_a_float,
          test_parts_swap_in_place, test_the_estimator_is_quieter, test_filters,
          test_a_table_or_a_planner, test_the_sequencer, test_a_program_as_data,
          test_the_alarm_handler, test_the_table_refuses, test_save_and_load,
          test_a_fault_ends_the_loop, test_a_paced_part_keeps_its_own_rate,
          test_a_part_stopped_amid_a_step_has_one_thread,
          test_the_pictures_and_the_panel, test_velocity_is_a_feedback,
          test_nodes_offer_then_configure, test_fitment_by_measurement,
          test_the_body_runs_a_program, test_a_model_writes_lines,
          test_machine_types_and_routines, test_live_from_a_stream,
          test_a_model_streams_and_is_woken, test_the_board_loops_a_joint,
          test_the_body_loops_on_its_boards)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
