"""Table-retype silencing, dead-handle reset, call salvage and REPL crash-survival checks."""
import io
import sys

from coaxial_ollama import client as clientmod, debug, replies, tools as toolmod
from coaxial_ollama.client import OllamaError
from coaxial_ollama.sandbox import Scope, Shell
from ollama_support import CHANNELS, ScriptedModel, SimulatedSession, call


def check_debug_replies(report, box, chat):
    # ---- a table read is not typed out again as the answer -----------------
    report.check('the header row is not mistaken for a channel called smp',
                 'smp' not in replies.READING_ROW.findall(
                     '64 samples @2000Hz\n0  PhaseU  diff   1427.1  +0.1437V'))

    retype_session = SimulatedSession()
    retype_box = toolmod.Toolbox(retype_session, shell=Shell(['python']),
                                 scope=Scope())
    retyped = debug.Chat(ScriptedModel([
        call('afe_power', action='on'),
        call('analog_read', ch=['phA']),          # the bad guess from FINDINGS
        call('analog_read'),
        {'role': 'assistant', 'content':
            'PhaseU: +0.1398V, PhaseV: -0.8226V, '
            'NTC: 2.0567V (38.85C), DCbus: 1.1197V (26.518V)'}]), retype_box,
        out=io.StringIO())
    answer = retyped.ask('tabellera alla AFE-kanaler')
    report.check('a full retype of the table just shown is silenced, not '
                 'echoed back', answer == '', answer)

    # Measured on this bench: cut off by --words before naming every channel, a
    # markdown-table retype slipped past the all-channels-present check - the
    # shape SYSTEM forbids, printed because it never finished.
    truncated_session = SimulatedSession()
    truncated_box = toolmod.Toolbox(truncated_session, shell=Shell(['python']),
                                    scope=Scope())
    truncated = debug.Chat(ScriptedModel([
        call('afe_power', action='on'),
        call('analog_read'),
        {'role': 'assistant', 'content':
            '| Kanal | Typ | Raw | Volt |\n'
            '| :--- | :--- | :--- | :--- |\n'
            '| 0 | PhaseU | 911.6 | +0.0918V |\n'
            '| 1 | PhaseV | -8633.4 | -0.8695V |'}]),   # cut off: no NTC, DCbus
        truncated_box, out=io.StringIO())
    answer = truncated.ask('kan du tabellera alla analoga matvarden')
    report.check('a markdown table is silenced even cut off before every '
                 'channel is named', answer == '', answer)

    insight_session = SimulatedSession()
    insight_box = toolmod.Toolbox(insight_session, shell=Shell(['python']),
                                  scope=Scope())
    insight = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read'),
        {'role': 'assistant', 'content':
            'NTC is running warm at 38.9 C; DCbus looks nominal.'}]),
        insight_box, out=io.StringIO())
    answer = insight.ask('does anything look off?')
    report.check('a real finding that names a couple of channels survives',
                 'running warm' in answer, answer)

    one_session = SimulatedSession()
    one_box = toolmod.Toolbox(one_session, shell=Shell(['python']), scope=Scope())
    one = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read', ch=['ntc']),
        {'role': 'assistant', 'content': 'NTC is 24.9 C.'}]), one_box,
        out=io.StringIO())
    report.check('a single-channel question keeps its single-channel answer',
                 one.ask('what is the temperature?') == 'NTC is 24.9 C.')

    # ---- a turn that skips the tool call entirely is not taken on faith ----
    skip_session = SimulatedSession()
    skip_box = toolmod.Toolbox(skip_session, shell=Shell(['python']),
                               scope=Scope())
    skip = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read'),
        {'role': 'assistant', 'content':
            'PhaseU: +0.1398V, PhaseV: -0.8226V, '
            'NTC: 2.0567V (38.85C), DCbus: 1.1197V (26.518V)'}]), skip_box,
        out=io.StringIO())
    skip.ask('tabellera ADC-v\u00e4rdena')
    skip_hits = []
    real_skip_call = skip_box.call
    skip_box.call = lambda name, args: (
        skip_hits.append(name), real_skip_call(name, args))[1]
    skip.client.turns = [
        {'role': 'assistant', 'content':
            # A rewrite, not a copy - a model confabulating a fresh reading
            # does not retype the old numbers verbatim, which is exactly why
            # the verbatim-restate check above cannot be the thing that catches
            # this.
            'PhaseU: +0.1415V, PhaseV: -0.8232V, '
            'NTC: 2.0726V (39.45C), DCbus: 1.1195V (26.511V)'},
        call('analog_read')]     # the nudge, taken - a real reading follows
    skip.ask('tabellera ADC-v\u00e4rdena igen')
    report.check('a fresh-looking table with no tool call this turn is '
                 'nudged into a real one',
                 skip_hits == ['link', 'analog_read'], skip_hits)

    # ...and when the board really is unreachable, that refusal says so -
    # measured here: the generic "ask again" line was itself the complaint, on
    # a bench where the honest answer was "not connected or not powered".
    unplugged_session = SimulatedSession()
    unplugged_box = toolmod.Toolbox(unplugged_session, shell=Shell(['python']),
                                    scope=Scope())
    unplugged = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read'),
        {'role': 'assistant', 'content':
            'PhaseU: +0.1398V, PhaseV: -0.8226V, '
            'NTC: 2.0567V (38.85C), DCbus: 1.1197V (26.518V)'}]), unplugged_box,
        out=io.StringIO())
    unplugged.ask('tabellera ADC-v\u00e4rdena')
    unplugged_session.board.broken = True
    unplugged.client.turns = [{'role': 'assistant', 'content':
        'PhaseU: +0.1415V, PhaseV: -0.8232V, '
        'NTC: 2.0726V (39.45C), DCbus: 1.1195V (26.511V)'}]
    answer = unplugged.ask('tabellera ADC-v\u00e4rdena igen')
    report.check('a skipped call refuses correctly when the board is really gone',
                 answer.startswith('link is down, not answered:'), answer)

    # ---- the whole reported sequence: works, unplugged, replugged, works
    # again - not stuck repeating "ask again" forever.
    saga_session = SimulatedSession()
    saga_box = toolmod.Toolbox(saga_session, shell=Shell(['python']),
                               scope=Scope())
    saga_hits = []
    real_saga_call = saga_box.call
    saga_box.call = lambda name, args: (
        saga_hits.append(name), real_saga_call(name, args))[1]

    saga = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read')]), saga_box,
        out=io.StringIO())
    saga.ask('ger du mig en tabell over de analoga matvardena')  # 1) works

    saga_session.board.broken = True
    saga.client.turns = [call('link', op='state')]     # 2) it checks, fails
    answer = saga.ask('ger du mig en tabell over de analoga matvardena')
    report.check('unplugged: reported plainly, not guessed',
                 answer.startswith('link is down, not answered:'), answer)

    saga_session.board.broken = False                  # 3) replugged
    saga.client.turns = [
        {'role': 'assistant', 'content': 'Kommunikationen fungerar '
                                         'fortfarande inte.'},
        call('analog_read')]
    saga.ask('ger du mig en tabell over de analoga matvardena')
    report.check('replugged: measures again instead of looping "ask again"',
                 saga_hits[-2:] == ['link', 'analog_read'], saga_hits)

    # ---- a pulled cable can leave the cached handle dead - session.reset() is
    # what recovers it, not retrying.
    dead_session = SimulatedSession()
    dead_box = toolmod.Toolbox(dead_session, shell=Shell(['python']),
                               scope=Scope())
    dead_hits = []
    real_dead_call = dead_box.call
    dead_box.call = lambda name, args: (
        dead_hits.append(name), real_dead_call(name, args))[1]

    dead = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read')]), dead_box,
        out=io.StringIO())
    dead.ask('ger du mig en tabell over de analoga matvardena')  # 1) works

    dead_session.board.dead_handle = True                # 2) cable pulled
    dead.client.turns = [call('link', op='state')]
    answer = dead.ask('ger du mig en tabell over de analoga matvardena')
    report.check('a dead cached handle is reported plainly, same as any '
                 'other lost link',
                 answer.startswith('link is down, not answered:'), answer)
    report.check("debug.py itself calls session.reset() on that failure - "
                 'not left for a human to notice and type /reconnect',
                 dead_session.resets >= 1)
    report.check('and the reset is what actually cleared the dead handle, '
                 'not the cable coming back on its own',
                 dead_session.board.dead_handle is False)

    # 3) no further "replug" step needed - the automatic reset already fixed
    # it, so the very next question measures again on its own.
    dead.client.turns = [call('link', op='state'), call('analog_read')]
    dead.ask('ger du mig en tabell over de analoga matvardena')
    report.check('so the next question actually reaches analog_read, not '
                 'stuck retrying a dead handle forever',
                 dead_hits[-2:] == ['link', 'analog_read'], dead_hits)

    # ---- a multi-row result prints as rows, not one squashed line ----
    grid = io.StringIO()
    shown = debug.Chat(ScriptedModel([call('board_info')]), box, out=grid)
    shown.ask('what channels does this board have?')
    printed = grid.getvalue()
    report.check('every row of a table lands on its own line',
                 ' | ' not in printed and printed.count(chr(10)) >= len(CHANNELS),
                 printed[:120].replace(chr(10), ' / '))

    # ---- the trace is the table, not a header that clips it apart ----
    long_args = io.StringIO()
    traced = debug.Chat(ScriptedModel([
        call('analog_read', samples=100,
             ch=['dc_bus', 'ntc', 'phase_a', 'phase_b', 'phase_c'])]),
        box, out=long_args)
    traced.ask('read everything')
    printed = long_args.getvalue()
    report.check('a call with long arguments does not print a header at all',
                 'analog_read' not in printed.split(chr(10))[0]
                 and 'more characters cut' not in printed,
                 printed.splitlines()[:2])
    report.check('the result rows print whole, un-clipped by the call header',
                 'samples @' in printed or 'ERR' in printed, printed[:80])

    # ---- a call the model wrote as text is still a call ----
    pasted = ('CallCheckFunction' + chr(10)
              + '{"name": "analog_read", "arguments": {"ch": ["NTC"],'
                ' "rate_hz": 100, "samples": 10}}' + chr(10)
              + 'CallCheckFunction' + chr(10)
              + '{"name": "afe_power", "arguments": {"action": "read"}}')
    calls, rest = replies.salvage_calls(pasted)
    report.check('two calls written as text are both salvaged',
                 [c['function']['name'] for c in calls]
                 == ['analog_read', 'afe_power'] and rest == '',
                 '%d calls' % len(calls))
    report.check('and their nested arguments survive the parse',
                 calls[0]['function']['arguments'].get('samples') == 10,
                 str(calls[0]['function']['arguments']))

    one, rest = replies.salvage_calls(
        '<tool_call>{"name":"analog_read","arguments":{"ch":["NTC"]}}</tool_call>')
    report.check('a single tagged call still works',
                 len(one) == 1 and rest == '')

    for prose in ('The NTC reads 27.4 C.',
                  'I would call {"name": "docs"} but the front end is off.',
                  'Set it with board.afe.on() {no tool needed}.'):
        calls, rest = replies.salvage_calls(prose)
        report.check('an answer is never turned into a board command',
                     not calls and rest == prose, prose[:40])

    # gemma4:e4b's own, verbatim: the right tool and the right arguments, written.
    tools = {'devices': ('op', 'unit', 'name', 'bus'), 'self_test': (), 'build_firmware': ('action',), 'afe_power': ('action',),
             'board_info': ('kind',), 'run_python': ('code',), 'link': ('op',), 'link_diagnose': ()}
    for spelled, name, args in (
            ('devices op=buses', 'devices', {'op': 'buses'}),
            ('devices bus="RL" name="right knee" op="use"', 'devices', {'bus': 'RL', 'name': 'right knee', 'op': 'use'}),
            ("devices op=use name='left ankle'", 'devices', {'op': 'use', 'name': 'left ankle'}),
            ('devices()', 'devices', {}), ('self_test{}', 'self_test', {}), ('link_diagnose', 'link_diagnose', {}),
            ('afe_power{action: "on"}', 'afe_power', {'action': 'on'}),
            ('build_firmware{action:<|"|>flash<|"|>}', 'build_firmware', {'action': 'flash'}),
            ('board_info(kind="all")', 'board_info', {'kind': 'all'}),
            ('run_python{code:<|"|>import math\nprint(math.sqrt(2), "x")<|"|>}<tool_call|>', 'run_python',
             {'code': 'import math\nprint(math.sqrt(2), "x")'})):
        calls, rest = replies.salvage_calls(spelled, tools)
        report.check('a call spelled out is made: %s' % spelled[:40].splitlines()[0],
                     rest == '' and [c['function'] for c in calls] == [{'name': name, 'arguments': args}], calls)
    for prose in ('Turn it on with afe_power action=on.', 'devices are listed on the bus', 'link', 'devices color=red', 'devices op=buses and then more',
                  'self_test{} och sedan devices', 'afe_power{action:'):
        report.check('and one with a word beside it, or none of its own, is not', replies.salvage_calls(prose, tools) == ([], prose), prose)

    report.check('a stray closing tag is not an answer on its own',
                 replies.salvage_calls('done.</tool_call>') == ([], 'done.'))

    spoken = debug.Chat(ScriptedModel([
        {'role': 'assistant', 'content':
            'CallFunction' + chr(10)
            + '{"name": "afe_power", "arguments": {"action": "read"}}'},
        {'role': 'assistant', 'content': 'The front end is on.'}]),
        box, out=io.StringIO())
    answer = spoken.ask('is the front end on?')
    report.check('the prompt runs it rather than printing the JSON',
                 answer == 'The front end is on.'
                 and any(m.get('role') == 'tool' for m in spoken.history),
                 answer[:60])

    attached = debug.attach(['coaxial_ollama/plans/bringup.yaml'], 300)
    report.check('an attached file is clipped, and says so',
                 'characters cut' in attached and '300 attached' in attached,
                 attached.splitlines()[0][:60])

    # ---- a crashed model backend loses one turn, not the session ----------
    # Reported live: llama-server hit std::bad_alloc mid-conversation, ollama
    # answered 500, and the whole --repl process died with it - a single
    # OllamaError wasn't in repl()'s per-turn catch, so it rode all the way out
    # to main()'s handler.
    class Flaky(clientmod.Model):
        model = 'flaky'

        def __init__(self):
            self.calls = 0

        def chat(self, messages, tools=None):
            self.calls += 1
            if self.calls == 1:
                raise OllamaError('ollama: /api/chat 500: boom')
            return {'role': 'assistant', 'content': 'still here'}

        def usage(self):
            return {'calls': self.calls, 'prompt_tokens': 0, 'eval_tokens': 0}

    crash_out = io.StringIO()
    crashy = debug.Chat(Flaky(), box, out=crash_out)
    old_stdin, old_stdout = sys.stdin, sys.stdout
    sys.stdin = io.StringIO('first question\nsecond question\n')
    sys.stdout = crash_out
    try:
        debug.repl(crashy, hold=True)
    finally:
        sys.stdin, sys.stdout = old_stdin, old_stdout
    transcript = crash_out.getvalue()
    report.check('the crash is reported, not swallowed',
                 'OllamaError' in transcript and 'boom' in transcript)
    report.check('the loop survives it and answers the next question',
                 'still here' in transcript, transcript[-200:])
    report.check('and every question starts fresh - history is cleared '
                 'after each one, growing prompts being what feeds the '
                 'crash just recovered from',
                 crashy.history == [])

    # ---- confirmed on the ordinary path too, not just after a crash -------
    clean = chat([call('afe_power', action='on')])
    clean_out = io.StringIO()
    old_stdin, old_stdout = sys.stdin, sys.stdout
    sys.stdin = io.StringIO('turn one\n/tools\nturn two\n')
    sys.stdout = clean_out
    try:
        debug.repl(clean, hold=True)
    finally:
        sys.stdin, sys.stdout = old_stdin, old_stdout
    report.check('a clean answer clears history too, not only a recovered '
                 'crash, and a slash command in between (/tools) does not '
                 'stop it clearing on the question right after',
                 clean.history == [])
