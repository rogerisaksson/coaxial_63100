"""The session dash's run: its keys (PAD), the plan, the sweep, the way out."""
import time

from coaxial import Coaxial63100
from coaxial.devices import imu
from machine.errors import MachineError
from machine.rig.modes import HARDWARE, SIMULATED
from terminal.ui import bindings
from terminal.ui.screen import park, QUIET, say, steady
from terminal.views.session.state import ACTIVITIES, DEFAULT_PHASES


#: Seconds the teardown list stays on screen before the process exits.
TEARDOWN_HOLD = 2.0
#: A rail's state in a teardown line, by whether the rail is on.
ON = ('off', 'on')

#: What one arrow press moves it. Coarse enough to get somewhere by hand,
#: fine enough that the step is not the experiment. One TIM1 tick of ARR 2375
#: is 0.042 %, so this is 119 ticks and nowhere near the resolution floor.
DUTY_STEP = 0.05
#: A step of the plan with no length told, s.
STEP_S = 30


def toggle_rail(session):
    """The rail, by name."""
    if 'switching' in session.running:
        session.note = 'switching owns the rail - stop switching first'
        return
    afe = session.rig.board.afe
    got = steady(afe.state)
    if got is None:
        return
    steady(afe.off if got['on'] else afe.on)
    session.note = ''


def _duty(by):
    """The act that moves the duty `by`."""
    return bindings.did(lambda session: session.set_duty(session.duty + by))


def _running(activity):
    """An activity's bar word: its name, [ON] while it runs."""
    return lambda session: activity.name.upper() + (' [ON]' if activity.name in session.running else '')


#: The dash's keys, rows of the terminal's one table (`terminal.ui.bindings`) on its session: an
#: activity's letter it, the rail, the duty - the arrows or + and -.
PAD = bindings.page(tuple(('RUN', act.key.upper(), 'the %s started, or stopped' % act.name, ((act.key.upper(), _running(act)),),
              bindings.cased(act.key, bindings.did(lambda session, act=act: session.toggle(act))))
             for act in ACTIVITIES) + (
    ('RIG', 'A', "the front end's rail on, or off", (('A', 'AFE'),), bindings.cased('a', bindings.did(toggle_rail))),
    ('RIG', 'UP DOWN / + -', 'the duty up, down %.0f %%' % (100 * DUTY_STEP),
     (('+ -', lambda session: 'DUTY %.0f%%' % (100 * session.duty)),),
     {**dict.fromkeys(('up', '+', '='), _duty(DUTY_STEP)), **dict.fromkeys(('down', '-', '_'), _duty(-DUTY_STEP))}),
), column=False)


class Plan:

    """A sequence of leg sets and duties, each for so many seconds."""

    def __init__(self, text, duty=None):
        self.steps = []
        for chunk in (c.strip() for c in text.split(',') if c.strip()):
            legs, _, seconds = chunk.partition(':')
            legs, _, at = legs.partition('@')
            legs = tuple(c for c in legs.upper() if c in DEFAULT_PHASES)
            self.steps.append((legs, float(at) if at else duty,
                               float(seconds or STEP_S)))
        self.at, self.started = 0, None

    def done(self):
        return self.at >= len(self.steps)

    def _begin(self, session, now):
        """The step at hand starts now: its duty when it names one, its
        legs."""
        legs, duty, _seconds = self.steps[self.at]
        self.started = now
        if duty is not None:
            session.duty = min(1.0, max(0.0, duty))
        session.set_legs(legs)

    def advance(self, session, now):
        """Apply the step that should be running, and say if it changed."""
        if self.done():
            return False
        if self.started is None:
            self._begin(session, now)
            return True
        _legs, _duty, seconds = self.steps[self.at]
        if now - self.started >= seconds:
            self.at, self.started = self.at + 1, None
            return self.advance(session, now)
        return False

    def caption(self, now):
        if self.done():
            return 'plan done'
        legs, duty, seconds = self.steps[self.at]
        left = seconds - (now - (self.started or now))
        return ('step %d/%d  %s at %.0f %%  %.0f s left'
                % (self.at + 1, len(self.steps), ''.join(legs) or 'none',
                   100.0 * (duty if duty is not None else 0.0),
                   max(0.0, left)))


def teardown(session, console, drawn, hold=True):
    """List what is being put back, under the last frame, and hold it there: a step the board refused said as
    failed, the rail and the board as read back."""
    park(drawn, console)
    say('wait', 'stopping', 'putting back what the session started')

    undone = None
    try:
        undone = session.stop_all()
    except (MachineError, OSError) as exc:
        # The library's raise, or the port's: the lines matter more than the
        # exception - this is the only place that says what was put back.
        say('fail', 'stopping', str(exc)[:60])

    for name, what in undone or ():
        say('fail' if what.startswith('FAILED') else 'ok', name, what)
    if undone == []:
        say('ok', 'nothing ran', 'no activity was started this session')

    if session.imu_started:
        try:
            session.rig.board.imu.configure({imu.ROTATION_VECTOR: 0})
            say('ok', 'rotation vector', 'disabled - as the session '
                                         'asked')
        except QUIET as exc:
            say('fail', 'rotation vector', 'FAILED: %s' % exc)

    _rail_back(session)
    still = _still(session.rig)
    if still is None:
        say('warn', 'board', 'did not say what is still running')
    elif still:
        say('fail', 'board', 'still on: %s' % ', '.join(still))
    else:
        say('ok', 'board', 'nothing the session started is still running')
    if console and hold:
        time.sleep(TEARDOWN_HOLD)


def _rail_back(session):
    """The front end's rail put back as the session found it, where the session read the rail then and nobody else
    holds the rail now; said as read back after."""
    # Put back, not just claimed: the session may have raised the rail on the
    # way in, or the user toggled it with A.
    afe, found = session.rig.board.afe, session.afe_found
    rail = steady(afe.state)
    others = [u for u in (rail or {}).get('users', ()) if u != 'host']
    if found is not None and rail is not None and rail['on'] != found and not others:
        steady(afe.on if found else afe.off)
        rail = steady(afe.state)
    if found is None or rail is None:
        say('warn', 'AFE_ON', 'the board did not say the rail %s' % ('as the session began' if found is None
                                                                    else 'on the way out'))
    elif rail['on'] == found:
        say('ok', 'AFE_ON', 'back as the session found the rail')
    elif others:
        say('warn', 'AFE_ON', 'held by %s - left alone, the rail is theirs' % ', '.join(others))
    else:
        say('fail', 'AFE_ON', 'still %s - %s as the session found the rail' % (ON[rail['on']], ON[found]))


def _still(rig):
    """What the session's activities leave running, as the board reads back - the stage armed, the acquisition on -;
    None where the board does not say."""
    gates, task = steady(rig.gates.state), steady(rig.board.daq.state)
    if gates is None or task is None:
        return None
    return [what for what, on in (('the gate stage armed', gates['pwm_enabled']),
                                  ('the acquisition running', task.get('running'))) if on]


def sweep(rig):
    """What the board still has running, stopped, as (name, what) pairs."""
    done = []

    gates = steady(rig.gates.state)
    if gates is not None and gates['pwm_enabled']:
        steady(rig.write, analog=dict.fromkeys(
            ['Phase %s' % leg for leg in DEFAULT_PHASES], 0.0))
        steady(rig.gates.off)
        done.append(('gate stage', 'was armed - duty to zero, MOE clear'))

    task = steady(rig.board.daq.state)
    if task is not None and task.get('running'):
        steady(rig.stop)
        done.append(('acquisition', 'was running - task stopped'))

    rails = steady(rig.board.power.state)
    afe = (rails or {}).get('afe') or {}
    held = [u for u in afe.get('users', ()) if u != 'host']
    if held:
        done.append(('AFE_ON', 'held by %s - left alone, the rail is theirs'
                     % ', '.join(held)))
    return done


def _ended_with_it(port):
    """Whether the board at `port` ended with the page that ran it: this host's own firmware or an emulator."""
    if port.startswith('native:'):
        from tools.cores import native
        return not native.opened(port)
    if port.startswith('emulator:'):
        from tools.emu import protocol_emulator
        return not protocol_emulator.running(port)
    return False


def leave(port, simulated):
    """Stop whatever the terminal left running, and say so - or say nothing. A native board is this process's own
    (`native.limb_for`): none opened, nothing on it was left running, and it is not built to be swept. An emulated
    one alike (`protocol_emulator.running`): none running here, none to sweep - opened to be swept, the terminal's
    way out started a Renode of its own for 20 s, the pages' own each stopped with its page."""
    if _ended_with_it(str(port)):
        return 0

    try:
        with Coaxial63100(port=port, execution_mode=SIMULATED if simulated else HARDWARE,
                          power_afe=False) as rig:
            found = sweep(rig)
    except QUIET as exc:
        say('warn', 'leaving', 'the board did not answer: %s' % str(exc)[:60])
        return 0
    except (MachineError, OSError) as exc:
        # A port another process holds, a broker socket: shown, and the
        # session still ends the way it should.
        say('warn', 'leaving', '%s: %s' % (type(exc).__name__, str(exc)[:50]))
        return 0

    if not found:
        return 0
    say('wait', 'leaving', 'the terminal left something running')
    for name, what in found:
        say('warn', name, what)
    say('ok', 'board', 'put back')
    return 0


def start_activities(session, names):
    """Toggle the activities named on the command line, before any
    keystroke: a session run in the background for somebody else to watch
    has nobody to press one."""
    by_name = dict((act.name, act) for act in ACTIVITIES)
    for name in (n.strip() for n in names.split(',') if n.strip()):
        if name not in by_name:
            say('fail', 'start', '%s is not an activity' % name)
            continue
        session.toggle(by_name[name])
