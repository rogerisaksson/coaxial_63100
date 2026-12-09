#!/usr/bin/env python3
"""The plan runner, the sandbox, and the test tooling itself."""
import importlib.util
import json
import os
import sys
import tempfile

from coaxial_ollama import plan as planmod, runner as runmod, tools as toolmod
from coaxial_ollama.sandbox import Scope, Shell
from tools.dev import counts

from ollama_runner_client_kit import (
    test_chat_hands_the_card_back, test_keep_alive, test_local_only,
    test_out_of_memory, test_runner_crash_retry,
)
from ollama_runner_ui_kit import (
    test_capability, test_mouse, test_picker, test_the_terminal_keeps_the_mouse,
)
from ollama_support import BSLASH, TAGS, SimulatedBoard, build, call, run_file, select


# ---- the plan --------------------------------------------------------------

def test_plan(report):
    try:
        planmod.Plan({'product': 'x', 'revision': 'y', 'plan_version': 'z',
                      'tasks': [{'id': 'A', 'ask': 'do it'}]})
        report.check('plan without a study is refused', False, 'it loaded')
    except planmod.PlanError as exc:
        report.check('plan without a study is refused', 'study' in str(exc),
                     str(exc)[:40])

    try:
        planmod.Plan({'product': 'x', 'revision': 'y', 'plan_version': 'z',
                      'measurement_system_study': 'none', 'tasks': []})
        report.check('plan with no tasks is refused', False, 'it loaded')
    except planmod.PlanError:
        report.check('plan with no tasks is refused', True)

    task = planmod.Task('T1', 'n', 'measure it',
                        planmod.Limit(low=1.0, high=2.0, unit='V'))
    brief = task.brief()
    report.check('brief states the unit', 'number in V' in brief)
    report.check('brief hides the limit',
                 '1.0' not in brief and '2.0' not in brief, repr(brief[-30:]))
    report.check('a task with no limit records only',
                 planmod.Task('T2', 'n', 'a').record_only)

    shipped = planmod.Plan.load('coaxial_ollama/plans/bringup.yaml')
    analog = [t for t in shipped.tasks if t.id.startswith('A')]
    report.check('shipped plan judges no analog value',
                 all(t.record_only for t in analog),
                 '%d analog steps, all record_only' % len(analog))


# ---- the verdict -----------------------------------------------------------

def test_verdicts(report):
    limited = [{'id': 'T1', 'name': 'inside', 'ask': 'a',
                'limit': {'low': 0.0, 'high': 10.0, 'unit': 'V'}}]

    # Every scenario below touches the board (link state) before reporting - a
    # report with nothing behind it is refused, see test_misbehaviour.
    touch = call('link', op='state')

    runner, _, _ = build(limited, [touch, call('report', value=5.0, unit='V',
                                               note='measured')])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('inside the limit passes', record.verdict == 'pass',
                 record.line().strip())

    runner, _, _ = build(limited, [touch, call('report', value=11.0, unit='V',
                                               note='measured')])
    report.check('outside the limit fails',
                 runner.run_task(runner.plan.tasks[0]).verdict == 'fail')

    runner, _, _ = build(limited, [touch,
                                   call('report', unit='V', note='no reading')])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('a limited step with no number fails',
                 record.verdict == 'fail' and record.warnings,
                 record.warnings[0] if record.warnings else '')

    runner, _, _ = build([{'id': 'T1', 'name': 'record', 'ask': 'a',
                           'unit': 'degC', 'record_only': True}],
                         [touch,
                          call('report', value=1e6, unit='degC', note='odd')])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('a record_only step is never failed',
                 record.verdict == 'record' and record.value == 1e6)

    runner, _, _ = build(limited, [touch, call('report', value=5.0, unit='mV',
                                               note='wrong unit')])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('a unit mismatch is warned, not silently judged',
                 record.verdict == 'pass' and any('expects' in w
                                                  for w in record.warnings),
                 record.warnings[0] if record.warnings else 'no warning')


def test_model_never_sees_limits(report):
    tasks = [{'id': 'T1', 'name': 'dc link error', 'ask': 'measure the link',
              'limit': {'low': -0.25, 'high': 0.25, 'unit': 'V error'}}]
    runner, model, _ = build(tasks, [call('link', op='state'),
                                     call('report', value=0.1, unit='V error',
                                          note='ok')])
    runner.run_task(runner.plan.tasks[0])
    blob = json.dumps(model.prompts)
    report.check('the limit is absent from every prompt',
                 '0.25' not in blob and '-0.25' not in blob)
    report.check('the model is told it is not the judge',
                 'you are not the judge' in blob.lower()
                 and 'never say a value is good' in blob.lower())


# ---- a model behaving badly ------------------------------------------------

def test_misbehaviour(report):
    task = [{'id': 'T1', 'name': 'never reports', 'ask': 'a', 'max_turns': 3,
             'limit': {'high': 1.0, 'unit': 'V'}}]

    prose = {'role': 'assistant', 'content': 'The board looks healthy to me.'}
    runner, _, _ = build(task, [prose, prose, prose, prose])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('prose without a report ends unfinished',
                 record.verdict == 'unfinished', record.warnings[0])

    loop = call('link', op='state')
    runner, _, session = build(task, [loop] * 10)
    record = runner.run_task(runner.plan.tasks[0])
    report.check('a looping model is stopped by max_turns',
                 record.verdict == 'unfinished' and record.turns == 3,
                 '%d turns, %d calls' % (record.turns, len(record.calls)))

    runner, _, _ = build(task, [call('no_such_tool', x=1),
                                call('link', op='state'),
                                call('report', value=0.5, unit='V', note='n')])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('an unknown tool is an answer, not a crash',
                 record.verdict == 'pass' and 'no_such_tool' in record.calls)

    runner, _, _ = build(task, [
        call('link', op='state'),
        {'role': 'assistant', 'content': '',
         'tool_calls': [{'function': {
             'name': 'report',
             'arguments': '{"value": 0.4, "unit": "V"}'}}]}])
    record = runner.run_task(runner.plan.tasks[0])
    report.check('arguments as a JSON string are parsed',
                 record.verdict == 'pass' and record.value == 0.4)

    # A report with no board tool called this step is refused, not accepted -
    # the same class of fabrication debug.py hardened against, here gated
    # before it becomes a signed verdict.
    runner, _, _ = build(task, [call('report', value=9.0, unit='V',
                                     note='never measured')] * 3)
    record = runner.run_task(runner.plan.tasks[0])
    report.check('report with nothing behind it is refused, not accepted',
                 record.verdict == 'unfinished'
                 and 'no board measurement' in record.warnings[0],
                 record.warnings[0] if record.warnings else '')

    runner, model, _ = build(task, [
        {'role': 'assistant', 'content': 'hm',
         'thinking': 'a long private monologue',
         'tool_calls': [{'function': {'name': 'link',
                                      'arguments': {'op': 'state'}}}]},
        call('report', value=0.5, unit='V', note='n')])
    record = runner.run_task(runner.plan.tasks[0])
    logged = json.dumps(runner.transcript.events)
    fed_back = json.dumps(model.prompts[1])
    report.check('thinking is logged',
                 'monologue' in logged and record.verdict == 'pass')
    report.check('thinking is not fed back into the next turn',
                 'monologue' not in fed_back and 'thinking' not in fed_back)
    report.check('a tool result is labelled with its tool name',
                 'link: ' in fed_back, fed_back[-90:])


# ---- code and commands -----------------------------------------------------

def test_scope(report):
    scope = Scope(board=SimulatedBoard())

    report.check('the last expression is the result',
                 scope.run('2 + 3') == '5')
    scope.run('readings = [1, 2, 3]')
    report.check('the namespace persists between calls',
                 scope.run('sum(readings)') == '6')
    report.check('the board is in scope',
                 'True' in scope.run('board.afe.on()'))
    report.check('print output is captured',
                 scope.run('print("hello")') == 'hello')
    text = scope.run('round(board.analog.channels(), 2)')
    report.check('a traceback comes back as text, not an exception',
                 'TypeError' in text, text.splitlines()[-1][:60])
    report.check('the traceback blames the model code, not the runner',
                 'sandbox.py' not in text and '<bench>' in text)
    report.check('a syntax error is reported by line',
                 scope.run('def (:').startswith('SyntaxError'))
    report.check('model code cannot exit the runner',
                 'SystemExit' in scope.run('import sys; sys.exit(3)'))
    report.check('a statement with no value says so',
                 scope.run('x = 1') == '(no output)')
    report.check('long output is clipped',
                 'characters cut' in scope.run('print("x" * 20000)'))


def test_scope_repairs(report):
    """Code that arrived mangled, and imports that were never going to be here."""
    scope = Scope(board=SimulatedBoard())

    # Seen from the prompt: a whole program on one line with a literal
    # backslash-n where the newlines belonged.
    escaped = 'x = 1' + BSLASH + 'ny = 2' + BSLASH + 'nx + y'
    report.check('escaped newlines are repaired, once compilation has failed',
                 scope.run(escaped).strip() == '3', repr(scope.run(escaped)))

    # And never before: a working one-liner with an escape inside a string
    # literal must come out as it went in.
    printed = scope.run('print("a' + BSLASH + 'nb")')
    report.check('an escape inside a string literal is left alone',
                 printed.splitlines()[:2] == ['a', 'b'], repr(printed))
    report.check('a real syntax error is still a syntax error',
                 'SyntaxError' in scope.run('x = ('))

    # A package this host lacks: the sandbox imports whatever the host has.
    missing = scope.run('import ' + next(n for n in ('scipy', 'sklearn') if not importlib.util.find_spec(n)))
    report.check('a missing package says what is here instead',
                 'statistics' in missing and 'namespace holds' in missing,
                 missing.splitlines()[-1][:52])

    # The tool names and the method names are different words, and a model that
    # has called analog_read all session reaches for it here too.
    confused = scope.run('board.analog_read(ch=["ntc"])')
    report.check('a tool name used as a method is corrected',
                 'board.analog.read()' in confused,
                 confused.splitlines()[-1][:52])
    report.check('and the real method still works',
                 scope.run('board.afe.on()').strip() == 'True')


def test_shell(report):
    shell = Shell(['python'], timeout=60)

    out = shell.run('python -c "print(6*7)"')
    report.check('an allowed program runs', 'exit=0' in out and '42' in out,
                 out.replace('\n', ' ')[:40])

    for command, why in (('curl http://example.com', 'not allowed'),
                         ('python -c "print(1)" | findstr 1', 'a pipe'),
                         ('python -c "print(1)" > out.txt', 'a redirect'),
                         ('python x.py && rm -rf .', 'a chain')):
        try:
            shell.check(command)
            report.check('refused: %s' % why, False, command)
        except ValueError as exc:
            report.check('refused: %s' % why, True, str(exc)[:46])

    out = shell.run('python -c "raise SystemExit(4)"')
    report.check('a non-zero exit is reported, not raised', 'exit=4' in out, out)
    out = shell.run('python -c "a = 2; print(a * 3)"')
    report.check('punctuation inside an argument is not shell punctuation',
                 '6' in out, out.replace(chr(10), ' ')[:30])
    report.check('a missing program is an answer',
                 Shell(['nope']).run('nope --version').startswith('ERR'))

    # A build prints its command line first and its diagnosis last, so a
    # head-only cut keeps the banner and throws the answer away.
    from coaxial_ollama import sandbox
    long_run = sandbox.clip_ends('START\n' + 'noise\n' * 4000 + 'ERROR: END')
    report.check('a clipped process output keeps the end, where the verdict is',
                 long_run.endswith('ERROR: END') and long_run.startswith('START')
                 and len(long_run) < 4200
                 and 'cut from the middle' in long_run,
                 '%d chars' % len(long_run))
    report.check('a short output is not touched',
                 sandbox.clip_ends('exit=0') == 'exit=0')

    # The ceiling that matters is the one at the dispatch point: every tool
    # goes through it, including the three that run subprocesses of their own.
    report.check('no tool result may be larger than the ceiling',
                 len(toolmod.bounded('q' * 50000)) < toolmod.TOOL_LIMIT + 120)
    report.check('an ERR prefix survives the ceiling, or the loop stops '
                 'reading a failure as one',
                 toolmod.bounded('ERR ' + 'q' * 50000).startswith('ERR '))
    kept = toolmod.Reported(1.0, 'V', 'note')
    report.check('a report is not text and is not clipped',
                 toolmod.bounded(kept) is kept)


# ---- the record of it all --------------------------------------------------

def test_transcript(report):
    handle, path = tempfile.mkstemp(suffix='.jsonl')
    os.close(handle)
    try:
        tasks = [{'id': 'T1', 'name': 'first', 'ask': 'a', 'unit': 'V',
                  'limit': {'high': 1.0, 'unit': 'V'}},
                 {'id': 'T2', 'name': 'second', 'ask': 'b', 'record_only': True}]
        runner, _, _ = build(tasks, [call('link', op='state'),
                                     call('report', value=0.5, unit='V',
                                          note='one'),
                                     call('link', op='state'),
                                     call('report', value=2, note='two')],
                             transcript=path)
        summary = runner.run()

        with open(path, encoding='utf-8') as fh:
            events = [json.loads(line) for line in fh]
        kinds = [e['kind'] for e in events]

        report.check('every event is one flushed JSONL line',
                     len(events) == len(runner.transcript.events),
                     '%d events' % len(events))
        report.check('the run is bracketed and every step is bracketed',
                     kinds[0] == 'run_begin' and kinds[-1] == 'run_end'
                     and kinds.count('step_begin') == 2
                     and kinds.count('step_end') == 2, ','.join(kinds))
        report.check('the plan header is in the transcript',
                     events[0]['plan']['measurement_system_study']
                     == 'none, a unit test')
        report.check('a tool call records its arguments and its result',
                     any(e['kind'] == 'tool' and e['args'] == {'op': 'state'}
                         and 'unit_id' in e['result'] for e in events))
        report.check('both steps are counted',
                     summary['counts'] == {'pass': 1, 'record': 1},
                     summary['counts'])

        text = runmod.report_text(summary)
        report.check('the report shows the limit next to the verdict',
                     '<= 1 V' in text and 'PASS' in text)
        report.check('the report names the study',
                     'a unit test' in text)
        runner.transcript.close()
    finally:
        os.unlink(path)


def test_cli(report):
    from coaxial_ollama.__main__ import main, parse

    args = parse(['--plan', 'p.yaml', '--allow-writes'])
    report.check('the CLI defaults to COM4 and one program on the allowlist',
                 args.port == 'COM4' and args.allow == 'python'
                 and args.allow_writes)
    report.check('--list-tools needs neither board nor ollama',
                 main(['--list-tools']) == 0)

    ad_hoc = planmod.Plan.single('what does the NTC read?', unit='degC')
    report.check('an ad-hoc question can only record',
                 ad_hoc.tasks[0].record_only and 'NONE' in ad_hoc.study)


def _every_roster():
    """(test, tags) from all nine subject files, as one list."""
    import importlib

    whole = []
    for tag in sorted(TAGS):
        module = importlib.import_module('test_ollama_%s' % tag)
        whole.extend(module.ROSTER)
    return whole


def test_tag_roster(r):
    """The tags, the roster, and the random draw that covers the pick's gaps."""
    whole = _every_roster()
    named = {t for _, marks in whole for t in marks}

    r.check('every tag on the roster is in the catalogue',
            not (named - set(TAGS)), repr(sorted(named - set(TAGS))))
    r.check('every catalogue tag is on some test',
            not (set(TAGS) - named), repr(sorted(set(TAGS) - named)))
    r.check('there is a file per subject, and it owns its own roster',
            len(TAGS) == 9 and len(whole) >= 40,
            '%d subjects, %d groups' % (len(TAGS), len(whole)))

    listed = [t for t, _ in whole]
    r.check('no test is listed twice', len(listed) == len(set(listed)))

    here = {v for k, v in sorted(globals().items())
            if k.startswith('test_') and callable(v)}
    mine = {t for t, _ in ROSTER}
    r.check('every test in this file is on its own roster (%d)'
            % len(here), not (here - mine),
            repr(sorted(f.__name__ for f in here - mine)))
    r.check('and this roster names none that is gone',
            not (mine - here), repr(sorted(f.__name__ for f in mine - here)))

    # The draw exists because the picker can be wrong the expensive way - by
    # not thinking of a subject at all.
    marks_of = dict(whole)
    chosen = select(whole, {'reply'}, seed=1)
    covered = {t for t, marks in whole if 'reply' in marks}
    r.check('the pick itself is in the run', covered <= chosen)
    reached = {tag for f in chosen for tag in marks_of[f]}
    r.check('and every subject is reached, not just the picked one',
            set(TAGS) <= reached, repr(sorted(set(TAGS) - reached)))
    r.check('the same seed selects the same tests',
            select(whole, {'reply'}, 1) == select(whole, {'reply'}, 1))
    r.check('no pick means no selection - the file runs whole',
            select(whole, set(), 1) == set())

    # Every group measured: another suite records a few.
    sizes = counts.load().get('groups') or {}
    if all(t.__name__ in sizes for t, _ in whole):
        measured = float(sum(sizes.get(t.__name__, 0) for t, _ in whole))
        for pct in (25, 50, 75):
            got = select(whole, {'reply'}, 1, pct)
            share = 100.0 * sum(sizes.get(t.__name__, 0)
                                for t in got) / max(1.0, measured)
            r.check('%d%% asks for %d%% of the checks' % (pct, pct),
                    abs(share - pct) <= 12, '%.0f%%' % share)
        r.check('a budget cuts as well as fills',
                len(select(whole, {'reply'}, 1, 25))
                < len(select(whole, {'reply'}, 1, 75)))
        floor = select(whole, {'reply'}, 1, 1)
        r.check('and never below one test per uncovered subject',
                {tag for f in floor for tag in marks_of[f]} >= set(TAGS),
                repr(sorted(set(TAGS) - {tag for f in floor
                                         for tag in marks_of[f]})))


ROSTER = (
    (test_plan, ('runner',)),
    (test_verdicts, ('runner',)),
    (test_model_never_sees_limits, ('runner', 'prompt')),
    (test_misbehaviour, ('runner', 'reply')),
    (test_scope, ('runner',)),
    (test_scope_repairs, ('runner',)),
    (test_shell, ('runner',)),
    (test_transcript, ('runner',)),
    (test_cli, ('runner',)),
    (test_local_only, ('runner',)),
    (test_runner_crash_retry, ('runner',)),
    (test_out_of_memory, ('runner',)),
    (test_keep_alive, ('runner',)),
    (test_chat_hands_the_card_back, ('runner',)),
    (test_capability, ('runner',)),
    (test_picker, ('runner',)),
    (test_tag_roster, ('runner',)),
    (test_mouse, ('runner',)),
    (test_the_terminal_keeps_the_mouse, ('runner',)),
)


if __name__ == '__main__':
    sys.exit(run_file(ROSTER))
