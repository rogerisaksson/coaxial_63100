#!/usr/bin/env python3
"""End-to-end test of the MCP server, plus a token accounting."""
import json
import re
import subprocess
import sys
import time

from mcp_person_kit import asks_a_person
from tools.dev.job_limit import bounded

PROTOCOL_VERSION = '2024-11-05'
#: How long the AFE's banner is waited for once it is off, by hand, s - in a relay's job what is left of its limit
#: (`job_limit.bounded`).
AFE_OFF_S = 8.0


def approx_tokens(text):
    """Rough but honest: ~4 characters per token for dense ASCII."""
    return max(1, len(text) // 4)


def _pipes(proc):
    """The three pipes Popen opened, which it types as optional."""
    if proc.stdin is None or proc.stdout is None or proc.stderr is None:
        raise RuntimeError('the server was started without its pipes')
    return proc.stdin, proc.stdout, proc.stderr

class ServerProcess:
    """A running MCP server, spoken to in newline-delimited JSON-RPC."""

    def __init__(self, args):
        self.proc = subprocess.Popen(
            [sys.executable, '-u', '-m', 'coaxial_mcp'] + args,
            stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, bufsize=1)
        self.stdin, self.stdout, self.stderr = _pipes(self.proc)
        self.next_id = 0

    def send(self, method, params=None, notify=False):
        message = {'jsonrpc': '2.0', 'method': method}
        if params is not None:
            message['params'] = params
        if not notify:
            self.next_id += 1
            message['id'] = self.next_id
        self.stdin.write(json.dumps(message) + '\n')
        self.stdin.flush()
        return None if notify else self.next_id

    def read(self, want_id, timeout=30.0):
        deadline = time.time() + timeout
        while time.time() < deadline:
            line = self.stdout.readline()
            if not line:
                raise RuntimeError('server closed stdout; stderr:\n%s'
                                   % self.stderr.read())
            message = json.loads(line)
            if message.get('id') == want_id:
                return message
        raise TimeoutError('no reply to request %d in %.0fs' % (want_id, timeout))

    def call(self, method, params=None, timeout=30.0):
        return self.read(self.send(method, params), timeout)

    def tool(self, name, arguments=None, timeout=30.0):
        reply = self.call('tools/call',
                          {'name': name, 'arguments': arguments or {}}, timeout)
        if 'error' in reply:
            raise RuntimeError('%s: %s' % (name, reply['error']))
        blocks = reply['result']['content']
        return '\n'.join(b['text'] for b in blocks if b['type'] == 'text')

    def close(self):
        try:
            self.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
        finally:
            for stream in (self.stdout, self.stderr):
                try:
                    stream.close()
                except OSError:
                    pass


class Report:
    def __init__(self):
        self.passed = 0
        self.failed = 0
        self.tokens = 0

    def check(self, name, condition, detail=''):
        if condition:
            self.passed += 1
            print('  PASS  %-34s %s' % (name, detail))
        else:
            self.failed += 1
            print('  FAIL  %-34s %s' % (name, detail))

    def result(self, name, text, must_contain=()):
        """Record a tool result, its size, and that it says what it should."""
        cost = approx_tokens(text)
        self.tokens += cost
        missing = [needle for needle in must_contain if needle not in text]
        first = text.splitlines()[0] if text else '<empty>'
        self.check(name, not missing and not text.startswith('ERR'),
                   '%3d tok  %s' % (cost, missing or first[:46]))
        return text


def handshake(server, report):
    reply = server.call('initialize', {
        'protocolVersion': PROTOCOL_VERSION,
        'capabilities': {},
        'clientInfo': {'name': 'test_mcp', 'version': '1'},
    })
    report.check('initialize', 'result' in reply,
                 reply.get('result', {}).get('serverInfo', reply.get('error')))
    server.send('notifications/initialized', notify=True)


def tool_list(server, report):
    reply = server.call('tools/list')
    tools = reply['result']['tools']
    blob = json.dumps(tools, separators=(',', ':'))

    # Compare against what the module declares rather than a number written
    # here, so adding a tool does not fail this test for the wrong reason.
    from coaxial_mcp.tools import HANDLERS
    served = {tool['name'] for tool in tools}
    report.check('tools/list matches the handler table', served == set(HANDLERS),
                 '%d tools, %d chars, ~%d tok for the whole list'
                 % (len(tools), len(blob), approx_tokens(blob)))
    for tool in tools:
        oversize = len(tool['description']) > 140
        report.check('desc fits: ' + tool['name'], not oversize,
                     '%d chars' % len(tool['description']))
    return tools


def exercise(server, report):
    print('\n-- tools, live against the board --')
    report.result('board_info', server.tool('board_info'),
                  ['coaxial_63100', 'sysclk', 'ch adc'])
    report.result('afe_power on', server.tool('afe_power', {'action': 'on'}),
                  ['on=1'])
    report.result('analog_read all', server.tool('analog_read'),
                  ['NTC', 'DCbus', 'C', 'V bus'])
    report.result('analog_read by name',
                  server.tool('analog_read', {'ch': ['NTC', 'DCbus'],
                                              'samples': 32}),
                  ['NTC', 'DCbus'])
    report.result('analog_read custom beta',
                  server.tool('analog_read', {'ch': ['NTC'], 'ntc_beta': 3950}),
                  ['NTC'])
    # render.angle() shadowed the coaxial.devices.angle module it converts with, and
    # both replies once raised AttributeError; the words below are
    # the module's arithmetic showing through.
    report.result('angle read', server.tool('angle'),
                  ['angle:', 'counts of 4096'])
    report.result('angle registers', server.tool('angle', {'op': 'registers'}),
                  ['ANG', 'TSEN', 'K', 'gauss'])
    report.result('test_gate open', server.tool('test_gate', {'enable': True}),
                  ['gate=1'])
    # Not E15: that is TIM1_BKIN, and the pin path reconfigures what it
    # touches, which would take the break off the timer for good.
    report.result('gpio_pin read',
                  server.tool('gpio_pin', {'op': 'read', 'pin': 'E14'}),
                  ['E14='])
    report.result('gpio_pin write',
                  server.tool('gpio_pin', {'op': 'write', 'pin': 'B2',
                                           'level': True}),
                  ['readback'])
    report.result('gpio_pin mode',
                  server.tool('gpio_pin', {'op': 'mode', 'pin': 'E14',
                                           'mode': 'input', 'pull': 'up'}),
                  ['mode=input'])
    report.result('gpio_port read',
                  server.tool('gpio_port', {'op': 'read', 'port': 'E'}),
                  ['GPIOE=0x'])
    # Writing 0 across all of GPIOB would clear PB10/PB11 and sever the link.
    wrote = report.result('gpio_port write masks reserved',
                          server.tool('gpio_port', {'op': 'write', 'port': 'B',
                                                    'mask': 0xFFFF, 'value': 0}),
                          ['GPIOB=0x', 'reserved:'])
    report.check('link survived the masked write',
                 'echo ok' in server.tool('link', {'op': 'echo', 'text': 'alive'}),
                 'PB10/PB11 held while the rest of GPIOB went low')
    # The write's own readback: on a board the rail's users take AFE_ON up again within
    # their lease, and an afe read behind the write said on=1 (the bench).
    port_b = re.search(r'GPIOB=0x([0-9A-Fa-f]+)', wrote)
    report.check('unreserved PB2 really was cleared',
                 port_b is not None and not int(port_b.group(1), 16) & 0x0004,
                 'the AFE switch is not reserved, so the write reached it')
    server.tool('afe_power', {'action': 'on'})
    report.result('link echo', server.tool('link', {'op': 'echo',
                                                    'text': 'hello mcp'}),
                  ['echo ok'])
    report.result('link state', server.tool('link', {'op': 'state'}),
                  ['bus_message='])
    # The thermal observer (device 8), three questions, each headed and its
    # one measurement named: the rule sends "how hot is the board" to
    # the local model, which has no other way to device 8.
    report.result('thermal state', server.tool('thermal', {'op': 'state'}),
                  ['thermal:', 'legs', 'room', 'ESTIMATE'])
    report.result('thermal budget', server.tool('thermal', {'op': 'budget'}),
                  ['budget: worst', 'clamp', 'ceiling'])
    report.result('thermal ident', server.tool('thermal', {'op': 'ident'}),
                  ['ident:', 'margin', 'room', 'innovation'])
    report.result('test_gate close', server.tool('test_gate', {'enable': False}),
                  ['gate=0'])


def programs(server, report):
    """Every node a joint, a program as text: what a small model writes."""
    report.result('program card', server.tool('program', {'op': 'card'}),
                  ['One step a line', 'left_knee', '-90..90', '<name>.deg'])
    report.result('program run', server.tool('program', {
        'op': 'run', 'text': '0.3 left_knee=20 right_knee=20\n0.3 left_knee=0 right_knee=0'}),
        ['done after', 'left_knee.deg'])
    refused = server.tool('program', {'op': 'run', 'text': '0.3 left_kne=20'})
    report.check('a program\'s typo comes back as the name meant',
                 'did you mean left_knee' in refused, refused.splitlines()[-1])
    # A line plays once checked; the model is woken with one line.
    early = server.tool('program', {'op': 'send', 'text': '0'})
    report.check('send before start: one line, the way out', 'op=start first' in early
                 and '\n' not in early, early)
    report.result('program start', server.tool('program', {'op': 'start'}),
                  ['started, failsafe 0 run=stand', 'now t='])
    report.result('program send', server.tool('program', {
        'op': 'send', 'text': '0.4 left_knee=20 right_knee=20\n0.4 left_knee=0 right_knee=0'}),
        ['queued', 's to play'])
    woke = server.tool('program', {'op': 'wait'})
    report.check('program wait: one line, low or an event, and what moved',
                 woke.startswith('low') and '| now t=' in woke and '\n' not in woke, woke[:90])
    report.result('program stop', server.tool('program', {'op': 'stop'}),
                  ['stopped', 'now t='])


def error_paths(server, report):
    print('\n-- errors are one terse, actionable line --')
    for name, args, expect in [
        ('unknown channel', {'ch': ['Vbat']}, 'unknown channel'),
        ('channel out of range', {'ch': ['99']}, 'out of range'),
    ]:
        text = server.tool('analog_read', args)
        report.check('analog_read ' + name,
                     text.startswith('ERR') and expect in text,
                     '%d tok  %s' % (approx_tokens(text), text[:52]))

    text = server.tool('gpio_pin', {'op': 'read', 'pin': 'ZZ'})
    report.check('bad pin name', text.startswith('ERR'), text[:60])

    text = server.tool('gpio_pin', {'op': 'write', 'pin': 'B10', 'level': True})
    report.check('reserved pin refused with a reason',
                 text.startswith('ERR') and 'USART3' in text, text[:70])

    # Not refused: labelled.
    server.tool('afe_power', {'action': 'off'})
    waited = bounded(AFE_OFF_S)
    deadline = time.monotonic() + waited
    while True:
        text = server.tool('analog_read')
        if text.startswith('AFE OFF') or time.monotonic() > deadline:
            break
        time.sleep(0.25)
    report.check('AFE off is labelled, not refused',
                 not text.startswith('ERR') and text.startswith('AFE OFF'),
                 '%d tok  %s%s' % (approx_tokens(text), text[:56],
                                   '' if text.startswith('AFE OFF') else ' - in the %.0f s waited' % waited))
    report.check('and the codes are actually there to read',
                 'NTC' in text and 'samples @' in text,
                 text.splitlines()[-1][:56])
    report.check('the label says how to make it a measurement',
                 'afe_power on' in text)
    server.tool('afe_power', {'action': 'on'})
    report.check('with the AFE on there is no banner',
                 not server.tool('analog_read').startswith('AFE OFF'))


    text = server.tool('nonexistent_tool')
    report.check('unknown tool', 'ERR unknown tool' in text, text[:50])


def weak_model_arguments(server, report):
    """An argument of the wrong type never reaches a handler here."""
    print('\n-- arguments of the wrong type --')
    for name, args in [
        ('a channel as a bare string', {'ch': 'ntc'}),
        ('samples as a string', {'samples': '32'}),
        ('samples as a word', {'samples': 'many'}),
    ]:
        text = server.tool('analog_read', args)
        report.check('analog_read refuses ' + name,
                     'not of type' in text or text.startswith('ERR'),
                     text[:60])


def main():
    # --auto, not --port alone: with no board on COM4 the server serves a
    # stand-in rather than failing every call, and this suite is then testing
    # the MCP layer - the schemas, the JSON-RPC, the argument coercion, the
    # render - which is all of it that does not need firmware.
    from coaxial.comm.session import open_session
    session, found = open_session('COM4', simulated=None)
    session.close()
    server = ServerProcess(['--port', found.port or 'COM4']
                           + ([] if found.real else ['--simulated']))
    print('-- against %s --'
          % (found.label if found.real else 'a SIMULATED board: nothing here '
             'says anything about the firmware'))
    report = Report()
    try:
        handshake(server, report)
        tools = tool_list(server, report)
        exercise(server, report)
        # The fleet is the stand-in's: a bench board is one node, and no test arms it.
        fleet = ServerProcess(['--simulated']) if found.real else server
        try:
            if fleet is not server:
                handshake(fleet, Report())
            programs(fleet, report)
        finally:
            if fleet is not server:
                fleet.close()
        weak_model_arguments(server, report)
        error_paths(server, report)
        print('\n-- a person asked --')
        asks_a_person(report)
        server.tool('link', {'op': 'release'})
    finally:
        server.close()

    blob = json.dumps(tools, separators=(',', ':'))
    print('\n-- token accounting --')
    print('  tool list          ~%4d tok  (paid once per turn)' % approx_tokens(blob))
    print('  all tool results   ~%4d tok  across %d calls'
          % (report.tokens, report.passed + report.failed))
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
