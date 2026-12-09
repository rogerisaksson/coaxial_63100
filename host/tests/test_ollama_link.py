#!/usr/bin/env python3
"""The serial link: ports, probing, diagnosis, recovery."""
import io
import sys

from coaxial.comm import ports

from ollama_link_pull_kit import test_fallback, test_pull_draws_the_daemons_numbers
from ollama_support import (ConnectError, ScriptedModel, SimulatedSession,
                            _Held, call, run_file, sessionmod, toolmod)


def test_power_check_cannot_halt(report):
    """Diagnosing the link must not be able to break it."""
    from tools.target import build_and_flash
    from tools.target import find_board
    import subprocess

    seen = {}

    class Done:
        stdout, stderr, returncode = 'Voltage     : 3.27V', '', 0

    def spy(argv, **kw):
        seen['argv'] = list(argv)
        seen['timeout'] = kw.get('timeout')
        return Done()

    # The question here is the shape of the call, not whether this host has
    # the programmer installed - a runner does not, and without the stub
    # check_power returns early and the spy never sees the argv.
    real_run = subprocess.run
    real_find = build_and_flash.find_programmer
    try:
        subprocess.run = spy
        build_and_flash.find_programmer = lambda path: 'STM32_Programmer_CLI'
        voltage, _ = find_board.check_power()
    finally:
        subprocess.run = real_run
        build_and_flash.find_programmer = real_find

    argv = seen.get('argv') or []
    report.check('check_power reads the voltage', voltage == 3.27, str(voltage))
    report.check('and never connects under reset',
                 'mode=UR' not in argv, ' '.join(argv[1:]) or 'no call made')
    report.check('it hotplugs instead - reset is never asserted, so a kill '
                 'cannot leave the core halted',
                 'mode=HOTPLUG' in argv, ' '.join(argv[1:]) or 'no call made')
    report.check('and it is still bounded, since that kill is what happens '
                 'on a wedged probe', bool(seen.get('timeout')),
                 str(seen.get('timeout')))


def test_port_state(report):
    """Why a port is not answering, not just that it is not."""
    from tools.target import find_board
    import serial

    real_serial = serial.Serial
    try:
        def denied(*a, **kw):
            # The message Windows produced here, Swedish locale and all.
            raise serial.SerialException(
                "could not open port 'COM4': PermissionError(13, "
                "'\u00c5tkomst nekad.', None, 5)")

        serial.Serial = denied
        report.check('a port another process holds is busy, not silent',
                     find_board.port_state('COM4') == ports.BUSY,
                     find_board.port_state('COM4'))

        def missing(*a, **kw):
            raise serial.SerialException(
                "could not open port 'COM99': FileNotFoundError(2, ...)")

        serial.Serial = missing
        report.check('a port that is not there is absent, not busy',
                     find_board.port_state('COM99') == ports.ABSENT,
                     find_board.port_state('COM99'))
    finally:
        serial.Serial = real_serial

    # The class name is what decides it: the OS message is localised, and
    # matching "Access is denied" would have read this one as absent.
    with open(ports.__file__, encoding='utf-8') as fh:
        ports_src = fh.read()
    report.check('and it is decided on the class name, not the OS wording',
                 'PermissionError' in ports_src)

    # The checklist stops guessing at it.
    box = toolmod.Toolbox(SimulatedSession())
    real_state = find_board.port_state
    real_power = find_board.check_power
    real_ports = find_board.list_ports
    try:
        find_board.port_state = lambda *a, **kw: ports.BUSY
        find_board.check_power = lambda *a, **kw: (3.27, 'stubbed')
        find_board.list_ports = lambda: ['COM_TEST']
        box.session = _Held()
        checklist = str(box.call('link_diagnose', {}))
    finally:
        find_board.port_state = real_state
        find_board.check_power = real_power
        find_board.list_ports = real_ports
    report.check('link_diagnose says the port is held, not that it might be',
                 'open in another process' in checklist,
                 checklist.splitlines()[-1][:56])


def test_link_recovery(report):
    """One screen, one verdict about the link."""
    from coaxial_ollama import debug

    # Deliberately not the real step-4 wording: that one is in
    # language.PHRASES, so the trace comes back in the session's language while
    # the fake's return value stays English, and the count then measures
    # localisation rather than duplication.
    STEP4_UP = 'DIAGNOSIS MARKER - the link is up'
    DEAD = 'ERR NoReplyError: unit 1, fc 0x47: silence'

    class Flapping:
        """A link that answers only once the stale handle is dropped - the
        shape of a VCP that re-enumerated under a replugged cable.
        """
        port = bus = unit = attached = None
        baud = 115200
        simulated = False

        def __init__(self, fails=1):
            self.fails, self.resets, self.calls = fails, 0, []
            self.session = self
            self.log = []

        def reset(self):
            self.resets += 1

        def call(self, name, args):
            self.calls.append(name)
            if name == 'link_diagnose':
                return 'a two-line checklist' + chr(10) + STEP4_UP
            if self.fails > 0:
                self.fails -= 1
                return DEAD
            return 'frames rx=12 tx=12'

    def probing(fails):
        chat = debug.Chat.__new__(debug.Chat)
        chat.toolbox = Flapping(fails)
        chat.history, chat.link_ok, chat.quiet = [], True, True
        return chat, chat._probe_link()

    chat, probe = probing(1)
    report.check('a link that answers after the reset is reported up, not '
                 'down', chat.link_ok is True, str(probe)[:40])
    report.check('and the reset happened exactly once',
                 chat.toolbox.resets == 1, str(chat.toolbox.resets))
    report.check('which cost one retry, not a loop',
                 chat.toolbox.calls == ['link', 'link'],
                 ', '.join(chat.toolbox.calls))

    chat, probe = probing(99)
    report.check('a link that stays silent is still reported down',
                 chat.link_ok is False, str(probe)[:40])
    report.check('and is not retried past the one the reset earned',
                 chat.toolbox.calls == ['link', 'link'],
                 ', '.join(chat.toolbox.calls))

    # `shown` means the checklist is already on screen from the trace.
    chat.toolbox.calls = []
    said = chat._link_down_message(DEAD, shown=True)
    report.check('with the checklist already traced, the answer does not '
                 'run link_diagnose again', 'link_diagnose'
                 not in chat.toolbox.calls, ', '.join(chat.toolbox.calls))
    report.check('and does not reprint it either',
                 STEP4_UP not in said, said[:46])
    report.check('but still says the question went unanswered, and by what',
                 said.startswith('link is down, not answered:')
                 and 'NoReplyError' in said, said[:46])

    said = chat._link_down_message(DEAD, shown=False)
    report.check('with nothing on screen above, the checklist comes with '
                 'the answer', STEP4_UP in said, said.splitlines()[-1][:46])

    # End to end, the shape of the transcript: the model calls link_diagnose
    # and then writes nothing, so the turn falls to the stale path.
    screen = io.StringIO()
    box = Flapping(99)
    talk = debug.Chat(ScriptedModel([
        call('link_diagnose'),
        {'role': 'assistant', 'content': ''},
    ]), box, out=screen)
    talk.toolbox = box                      # the fake stands in for both
    # Not a board order: board_switch intercepts that before the model is
    # reached, and this needs a question that runs a turn.
    answer = talk.ask('vad l\u00e4ser NTC:n?')
    whole = screen.getvalue() + chr(10) + answer
    report.check('one screen carries the checklist once, not twice',
                 whole.count(STEP4_UP) == 1, '%d copies' % whole.count(STEP4_UP))
    report.check('so it cannot say the link is up and down at once',
                 not (STEP4_UP in answer and 'link is down' in answer),
                 answer.splitlines()[0][:46] if answer else '<empty>')


def test_link_diagnose(report):
    """OS-level, not another board round trip - see tools.py's own docstring
    for why.
    """
    from coaxial.devices import board as boardmod
    from tools.target import find_board
    import serial.tools.list_ports as list_ports

    class FakePort:
        def __init__(self, device):
            self.device = device

    real_comports = list_ports.comports
    real_connect = boardmod.connect
    real_check_power = find_board.check_power
    real_port_state = find_board.port_state
    try:
        # Stubbed for the same reason as the other three: it opens a real port.
        find_board.port_state = lambda *a, **kw: ports.SILENT
        list_ports.comports = lambda: [FakePort('COM4'), FakePort('COM7')]
        boardmod.connect = lambda *a, **kw: (_ for _ in ()).throw(
            ConnectError('nothing answered'))
        find_board.check_power = lambda timeout=15: (3.30, 'fake: powered')

        missing = toolmod.Toolbox(sessionmod.Session(port='COM9', baud=115200, unit=1))
        result = str(missing.call('link_diagnose', {}))
        report.check('powered, but a configured port absent from the OS '
                     'list is named as such, not folded into a generic '
                     'error',
                     'COM9' in result and 'not among' in result, result)

        present = toolmod.Toolbox(sessionmod.Session(port='COM4', baud=115200, unit=1))
        result2 = str(present.call('link_diagnose', {}))
        report.check('powered and present, but silent, points at nothing '
                     'else having the port open, not the cable',
                     'COM4' in result2
                     and 'answers on COM4 right now: no' in result2, result2)

        boardmod.connect = lambda *a, **kw: []                # "answers"
        result2b = str(present.call('link_diagnose', {}))
        report.check('and a port that actually answers says the link is '
                     'up, not "silent" just because it exists',
                     'link is up' in result2b, result2b)

        list_ports.comports = lambda: []
        empty = toolmod.Toolbox(sessionmod.Session(port='COM4', baud=115200, unit=1))
        result3 = str(empty.call('link_diagnose', {}))
        report.check('no COM ports at all is named plainly',
                     'Nothing is enumerating' in result3, result3)

        find_board.check_power = lambda timeout=15: (0.0, 'fake: no power')
        unpowered = toolmod.Toolbox(sessionmod.Session(port='COM4', baud=115200, unit=1))
        result4 = str(unpowered.call('link_diagnose', {}))
        report.check('no target power stops the checklist at step 1, before '
                     'even listing COM ports - later steps cannot explain '
                     'more than the first one already does',
                     'no power sensed' in result4
                     and 'COM ports Windows sees' not in result4, result4)
        find_board.check_power = lambda timeout=15: (3.30, 'fake: powered')

        # The session names the stand-in it is actually on and the way off it.
        stood_in = str(toolmod.Toolbox(SimulatedSession()).call('link_diagnose', {}))
        report.check('a session with no port names the stand-in it is on, '
                     'and the way off it',
                     'simulated board' in stood_in and '/board auto' in stood_in,
                     stood_in[:52])
        report.check('and never claims a flag the operator did not type',
                     '--simulated' not in stood_in, stood_in[:52])
        from coaxial_ollama.debug import NoBoard
        refused = str(toolmod.Toolbox(NoBoard()).call('link_diagnose', {}))
        report.check('--no-board is the one case that did get the flag',
                     refused.startswith('--no-board this run')
                     and '/board auto' in refused, refused[:52])

        # Ungated: no --allow-writes, no --confirm, no --read-only.
        ro = toolmod.Toolbox(SimulatedSession(), allow_code=False)
        report.check('link_diagnose works even with --read-only',
                     not str(ro.call('link_diagnose', {})).startswith('ERR'))

        # The stand-in `open_session` actually returns, not the double at the
        # top of this file - that one has no `port` at all, so it reached the
        # branch above however the branch was written.
        from coaxial.simulated import SimulatedSession as FellBack
        probed = []
        find_board.check_power = lambda timeout=15: (probed.append(1),
                                                     (3.30, 'fake'))[1]
        fell_back = str(toolmod.Toolbox(FellBack()).call('link_diagnose', {}))
        report.check('the stand-in open_session returns is known by its own '
                     'marker, not by a port that happens to be None',
                     'simulated board' in fell_back, fell_back[:52])
        report.check('and no SWD probe is spent on a session with no SWD',
                     not probed, '%d call(s)' % len(probed))

        # Step 4's closing advice once opened with "Powered" whatever step 1
        # concluded: on a pulled cable it asserted the one thing that was
        # false and pointed at a busy port and a halted core instead.
        list_ports.comports = lambda: [FakePort('COM4')]
        boardmod.connect = lambda *a, **kw: (_ for _ in ()).throw(
            ConnectError('nothing answered'))
        find_board.check_power = lambda timeout=15: (None, 'fake: unknown')
        unsure = toolmod.Toolbox(sessionmod.Session(port='COM4', baud=115200, unit=1))
        result5 = str(unsure.call('link_diagnose', {}))
        report.check('a step 1 that could not check never closes by '
                     'asserting the board is powered',
                     'Power unconfirmed' in result5
                     and 'Powered and the port is right' not in result5,
                     result5.splitlines()[-1][:60])

        find_board.port_state = lambda *a, **kw: ports.BUSY
        held = toolmod.Toolbox(sessionmod.Session(port='COM4', baud=115200, unit=1))
        result6 = str(held.call('link_diagnose', {}))
        report.check('a port another process holds says so, rather than '
                     'guessing at a halted core',
                     'open in another process' in result6,
                     result6.splitlines()[-1][:58])
        find_board.port_state = lambda *a, **kw: ports.SILENT

        # check_power's own timeout path.
        from tools.target import build_and_flash
        import subprocess
        was = (subprocess.run, build_and_flash.find_programmer,
               build_and_flash.toolchain_path)
        try:
            build_and_flash.toolchain_path = lambda: None
            build_and_flash.find_programmer = lambda _path: 'fake-programmer'

            def killed_at_the_timeout(*_a, **_kw):
                raise subprocess.TimeoutExpired(
                    cmd='fake', timeout=15,
                    output='Board       : STLINK-V3SET' + chr(10)
                           + 'Voltage     : 0.00V' + chr(10)
                           + 'Error: Unable to get core ID')

            subprocess.run = killed_at_the_timeout
            volts, why = real_check_power(15)
            report.check('a programmer killed at its timeout still yields '
                         'the voltage it had already printed',
                         volts == 0.0, '%r - %s' % (volts, why.splitlines()[0]))
        finally:
            (subprocess.run, build_and_flash.find_programmer,
             build_and_flash.toolchain_path) = was
    finally:
        list_ports.comports = real_comports
        boardmod.connect = real_connect
        find_board.check_power = real_check_power
        find_board.port_state = real_port_state


ROSTER = (
    (test_power_check_cannot_halt, ('link',)),
    (test_port_state, ('link',)),
    (test_link_recovery, ('link', 'reply')),
    (test_link_diagnose, ('link',)),
    (test_fallback, ('link', 'bus')),
    (test_pull_draws_the_daemons_numbers, ('link',)),
)


if __name__ == '__main__':
    sys.exit(run_file(ROSTER))
