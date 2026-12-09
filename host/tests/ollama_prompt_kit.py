"""Policy, model identity and context-window budget checks for test_ollama_prompt."""
import io
import json

from ollama_support import Scope, ScriptedModel, SimulatedSession, build, call, toolmod


def test_policy(report):
    task = [{'id': 'T1', 'name': 'poke a pin', 'ask': 'a', 'max_turns': 4,
             'record_only': True}]

    runner, _, _ = build(task, [call('gpio_pin', op='write', pin='B2',
                                     level=True),
                                call('report', note='refused')])
    runner.run_task(runner.plan.tasks[0])
    result = [e for e in runner.transcript.events if e['kind'] == 'tool'][0]
    report.check('a pin write is refused without --allow-writes',
                 'allow-writes' in result['result'], result['result'][:56])

    runner, _, _ = build(task, [call('run_python', code='board.afe.state()'),
                                call('report', note='ran it')])
    runner.run_task(runner.plan.tasks[0])
    result = [e for e in runner.transcript.events if e['kind'] == 'tool'][0]
    report.check('code runs by default - it is the point of the runner',
                 'pe15' in result['result'], result['result'][:40])

    runner, _, _ = build(task, [call('run_python', code='1+1'),
                                call('report', note='refused')],
                         allow_code=False)
    runner.run_task(runner.plan.tasks[0])
    result = [e for e in runner.transcript.events if e['kind'] == 'tool'][0]
    report.check('--read-only takes code away',
                 'disabled' in result['result'], result['result'][:46])

    asked = []

    def decline(name, args):
        asked.append(name)
        return False

    runner, _, _ = build(task, [call('run_command', cmd='python --version'),
                                call('report', note='declined')],
                         confirm=decline)
    runner.run_task(runner.plan.tasks[0])
    result = [e for e in runner.transcript.events if e['kind'] == 'tool'][0]
    report.check('--confirm can decline a command',
                 asked == ['run_command'] and 'declined' in result['result'],
                 result['result'][:50])

    runner, _, _ = build(task, [call('link', op='state'),
                                call('report', note='read')],
                         confirm=lambda n, a: False)
    runner.run_task(runner.plan.tasks[0])
    result = [e for e in runner.transcript.events if e['kind'] == 'tool'][0]
    report.check('a read is never put in front of the operator',
                 'bus_message=42' in result['result'], result['result'][:40])

    runner, _, _ = build([{'id': 'T1', 'name': 'needs writes', 'ask': 'a',
                           'needs_writes': True, 'record_only': True}], [])
    summary = runner.run()
    report.check('a step needing writes is skipped loudly',
                 summary['counts'] == {'skipped': 1}
                 and summary['records'][0]['warnings'], summary['counts'])

    # Told to turn the AFE off, then asked in a later, unrelated turn for a
    # reading, gemma4:12b turned it back on to "serve" the reading (measured):
    # what the system prompt says never to do.
    runner, _, _ = build(task, [])
    toolbox = runner.toolbox
    toolbox.afe_mentioned = False
    refused = str(toolbox.call('afe_power', {'action': 'on'}))
    report.check('afe_power is refused when nothing this turn mentioned the '
                 'AFE', 'ERR' in refused and 'analog_read instead' in refused,
                 refused)
    report.check('a plain state read is never gated by this - it changes '
                 'nothing',
                 not str(toolbox.call('afe_power', {'action': 'read'})
                        ).startswith('ERR'))
    toolbox.afe_mentioned = True
    report.check('and it goes through once the question actually mentioned '
                 'it',
                 not str(toolbox.call('afe_power', {'action': 'on'})
                        ).startswith('ERR'))


# ---- the model knows which model it is -------------------------------------

def test_identity(report):
    """Asked what it is, a model with nothing told to it answers out of its
    training - a name, a version and a maker, any of which can be wrong for a
    local tag somebody quantised last week."""
    from coaxial_ollama import debug

    box = toolmod.Toolbox(SimulatedSession(), scope=Scope())
    talk = debug.Chat(ScriptedModel([], model='gemma4:12b'), box,
                      tools='code', out=io.StringIO())
    talk.history = [{'role': 'user', 'content': 'which model are you?'}]
    system = talk.trim()[0]['content']
    report.check('the turn says which tag is actually running',
                 'gemma4:12b' in system, system.splitlines()[3][:60])
    report.check('and that it builds and programs this board itself',
                 'build system' in system and 'SWD' in system)

    # A tool set that cannot build must not claim it can - that is the same
    # invention this loop exists to prevent, just in the system prompt.
    reader = debug.Chat(ScriptedModel([], model='gemma4:12b'), box,
                        tools='read', out=io.StringIO())
    reader.history = [{'role': 'user', 'content': 'which model are you?'}]
    read_system = reader.trim()[0]['content']
    report.check('a set without build_firmware claims nothing about building',
                 'gemma4:12b' in read_system and 'build system' not in read_system)

    # One line in, in the operator's own language.
    from coaxial_ollama import language
    hello = language.greeting('gemma4:12b', 'Swedish')
    report.check('the prompt opens with one line, in the host language',
                 hello.count(chr(10)) == 0 and 'gemma4:12b' in hello
                 and '/help' in hello and 'expert' in hello, hello)
    report.check('a language with no greeting written falls back to English',
                 language.greeting('x', 'Turkish')
                 == language.greeting('x', 'English'))
    report.check('and this host resolves to a language it can print',
                 language.system_language() in language.LANGUAGE_NAMES,
                 language.system_language())
    report.check('/help carries what the banner no longer does',
                 all(part in (talk.command('/help') or '')
                     for part in ('gemma4:12b', 'terse', 'tok/turn',
                                  'analog_read', '/q')),
                 (talk.command('/help') or '').splitlines()[2][:60])


# ---- a prompt that does not fit is a prompt that is not sent ---------------

def test_context_budget(report):
    """What keeps a conversation inside num_ctx, which is the number the
    daemon actually allocates for.
    """
    from coaxial_ollama import context

    report.check('a client with no window to read enforces nothing',
                 context.budget_for(None) == 0
                 and context.budget_for({}) == 0
                 and context.budget_for({'num_ctx': 'nonsense'}) == 0)
    report.check('the reply cap comes out of the same window as the prompt',
                 context.budget_for({'num_ctx': 8192, 'num_predict': 300})
                 == int(8192 * context.CTX_SHARE) - 300)
    report.check('a tiny window still leaves room for a question',
                 context.budget_for({'num_ctx': 256})
                 == context.MIN_PROMPT_TOKENS)

    system = {'role': 'system', 'content': 'be brief'}
    log = 'analog_read: 3 rows\n' + 'x' * 20000

    fitted = context.fit([dict(system),
                          {'role': 'user', 'content': 'read the channels'},
                          {'role': 'tool', 'content': log},
                          {'role': 'assistant', 'content': 'done'},
                          {'role': 'user', 'content': 'and the NTC?'}],
                         budget=400)
    blob = json.dumps(fitted)
    report.check('an oversized tool result is stubbed to its first line',
                 'analog_read: 3 rows' in blob and 'xxxx' not in blob, blob[:70])
    report.check('the system prompt survives being over budget',
                 fitted[0]['content'] == 'be brief')
    report.check('and so does the question just asked',
                 fitted[-1]['content'] == 'and the NTC?')
    report.check('a prompt that fits is left exactly as it was',
                 context.fit([dict(system),
                              {'role': 'user', 'content': 'hi'}],
                             budget=400)
                 == [system, {'role': 'user', 'content': 'hi'}])

    # Mid-turn the last message is a tool result, not the question - so the
    # question is what a naive "drop from the front" would throw away while
    # keeping the reading taken to answer it.
    mid_turn = context.fit(
        [dict(system)]
        + [{'role': 'tool', 'content': 'old: ' + 'y' * 3000} for _ in range(6)]
        + [{'role': 'user', 'content': 'why is the NTC exactly 25.00?'},
           {'role': 'assistant', 'content': ''},
           {'role': 'tool', 'content': 'analog_read: ntc 25.00 C'}],
        budget=120)
    kept = [m['content'] for m in mid_turn]
    report.check('the question outlives the tool results taken to answer it',
                 'why is the NTC exactly 25.00?' in kept, len(mid_turn))
    report.check('and so does the result the model is waiting on',
                 kept[-1] == 'analog_read: ntc 25.00 C')
    report.check('the conversation is actually shortened, not just stubbed',
                 len(mid_turn) < 10, '%d messages' % len(mid_turn))

    # One message larger than the whole window: a pasted log, an attached file.
    huge = context.fit([dict(system),
                        {'role': 'user', 'content': 'z' * 40000}],
                       budget=600)
    report.check('one message bigger than the window is clipped, not dropped',
                 len(huge) == 2 and len(huge[1]['content']) < 40000
                 and 'more characters cut' in huge[1]['content'],
                 '%d chars' % len(huge[1]['content']))

    report.check('the tool schemas count against the same budget',
                 context.cost([dict(system)], extra_tokens=500)
                 - context.cost([dict(system)]) == 500)
