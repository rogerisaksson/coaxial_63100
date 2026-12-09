"""Debug-session trimming, slash-command, link-state, nudge and dedup checks."""
import io
import json

from coaxial_ollama import context, debug, runner as runmod, tools as toolmod, words
from coaxial_ollama.sandbox import Scope, Shell
from ollama_support import ScriptedModel, SimulatedSession, call


def check_debug_session(report, box, chat):
    # /2.5: at /3, SYSTEM sat one token under the line.
    report.check('the debug prompt is a fraction of the runner prompt',
                 context.approx_tokens(words.SYSTEM)
                 < context.approx_tokens(runmod.SYSTEM) / 2.5,
                 '%d tok against %d' % (context.approx_tokens(words.SYSTEM),
                                        context.approx_tokens(runmod.SYSTEM)))

    costs = {name: chat([], tools=name).tool_cost() for name in words.SETS}
    report.check('a tool subset costs less per turn than the whole set',
                 costs['read'] < costs['all'] / 1.5 and costs['none'] < 5,
                 ' '.join('%s=%d' % kv for kv in sorted(costs.items())))
    report.check('report is not offered to a debug session',
                 'report' not in chat([], tools='all').tool_names)

    try:
        chat([], tools='no_such_tool')
        report.check('an unknown tool name is refused', False)
    except ValueError as exc:
        report.check('an unknown tool name is refused', 'no such tool' in str(exc))

    # ---- trimming ----
    session = chat([], keep=2)
    session.history = [
        {'role': 'user', 'content': 'old question'},
        {'role': 'tool', 'tool_name': 'analog_read',
         'content': 'analog_read: 128 samples @2000Hz\n' + 'x' * 500},
        {'role': 'assistant', 'content': 'old answer'},
        {'role': 'user', 'content': 'new question'},
    ]
    sent = session.trim()
    blob = json.dumps(sent)
    report.check('the system prompt leads every turn',
                 sent[0]['role'] == 'system'
                 and sent[0]['content'].startswith(words.SYSTEM),
                 sent[0]['content'][-60:].replace('\n', ' '))
    report.check('an old tool result is stubbed to its first line',
                 '128 samples' in sent[2]['content'] and 'xxxx' not in blob,
                 sent[2]['content'][:44])
    report.check('the recent turns are sent whole',
                 sent[-1]['content'] == 'new question')
    # Measured against the system message this turn built, not against
    # SYSTEM plus a slack number: the hints, the language line and the model's
    # own tag are all in there, and a magic +40 tips over every time one of
    # them gains a sentence.
    whole = (context.approx_tokens(json.dumps(session.history))
             + session.tool_cost()
             + context.approx_tokens(session.trim()[0]['content']))
    report.check('trimming is what the cost estimate measures',
                 session.context_cost() < whole,
                 '%d tok trimmed against %d whole'
                 % (session.context_cost(), whole))

    # `keep` counts messages, and the recent ones are sent whole - so six
    # recent messages is a small prompt right up until one of them is a build
    # log.
    stuffed = chat([], keep=6, tools='all')
    stuffed.history = [{'role': 'tool', 'tool_name': 'run_command',
                        'content': 'run_command: exit=1\n' + 'e' * 20000}
                       for _ in range(6)]
    stuffed.history.append({'role': 'user', 'content': 'did it build?'})
    report.check('a turn full of build logs still fits the window',
                 stuffed.context_cost() <= stuffed.prompt_budget(),
                 '%d tok of %d' % (stuffed.context_cost(),
                                   stuffed.prompt_budget()))
    report.check('and the question is what survives it',
                 stuffed.trim()[-1]['content'] == 'did it build?')
    report.check('/ctx shows the budget the turn is being fitted to',
                 'of %d' % stuffed.prompt_budget() in (stuffed.command('/ctx') or ''),
                 stuffed.command('/ctx'))

    # The client evicts models and shrinks windows in silence, because a
    # library that prints is one nobody can embed.
    noisy = chat([{'role': 'assistant', 'content': 'ok'}])
    noisy.client.notes.append('out of memory: freed qwen2.5:14b (9.0 GB)')
    noisy.ask('read the ntc')
    report.check('what the client did to the host reaches the operator',
                 'freed qwen2.5:14b' in noisy.out.getvalue()
                 and not noisy.client.notes, noisy.out.getvalue()[:60])

    # ---- a turn ----
    session = chat([call('afe_power', action='on'),
                    {'role': 'assistant', 'content': 'The front end is on.',
                     'thinking': 'long deliberation'}])
    answer = session.ask('is the front end on?')
    report.check('a question runs its tools and then answers',
                 answer == 'The front end is on.' and session.turn_cost,
                 '%d turns' % len(session.turn_cost))
    report.check('thinking is dropped from the history',
                 'deliberation' not in json.dumps(session.history))

    # ---- the parts that cost nothing ----
    session = chat([])
    report.check('/py runs without asking the model',
                 '6' in (session.command('/py 2 * 3') or '')
                 and not session.client.prompts, 'no model call')
    report.check('/sh runs without asking the model',
                 'exit=0' in (session.command('/sh python -c "print(1)"') or ''))
    session.link_ok = False
    report.check('/reconnect reports success and flips the spinner back on',
                 session.command('/reconnect') == 'board: link is up'
                 and session.link_ok is True)

    broken = debug.Chat(ScriptedModel([]),
                        toolmod.Toolbox(debug.NoBoard(), scope=Scope()),
                        out=io.StringIO())
    report.check('/reconnect on a dead link says so and keeps the spinner red',
                 broken.command('/reconnect') ==
                 'board: this run was started with --no-board'
                 and broken.link_ok is False,
                 broken.command('/reconnect'))
    report.check('/tools reprices the turn',
                 'tok/turn' in (session.command('/tools read') or '')
                 and session.tool_names == words.SETS['read'])
    report.check('/ctx explains where the tokens go',
                 'of it tools' in (session.command('/ctx') or ''))
    report.check('/clear is the cheapest command there is',
                 session.command('/clear') == 'context cleared'
                 and session.history == [])
    report.check('a plain line is not a command',
                 session.command('read the ntc') is None)
    report.check('an unknown command does not become a question',
                 'no such command' in (session.command('/nope') or ''))
    try:
        session.command('/q')
        report.check('/q leaves', False)
    except SystemExit:
        report.check('/q leaves', True)

    # ---- budget ----
    spent = chat([{'role': 'assistant', 'content': 'hi'}], budget=1)
    spent.client.usage = lambda: {'calls': 1, 'prompt_tokens': 900,
                                  'eval_tokens': 200}
    report.check('a spent budget refuses instead of asking',
                 'budget' in spent.ask('another question')
                 and not spent.client.prompts)
    report.check('the cost line names the budget',
                 'of 1' in spent.cost_line(), spent.cost_line())

    # ---- no board ----
    offline = toolmod.Toolbox(debug.NoBoard(), scope=Scope())
    text = str(offline.call('analog_read', {}))
    report.check('--no-board answers instead of hanging on a serial port',
                 'no-board' in text, text[:60])

    # ---- link status tracks every call, not just /reconnect ----
    flaky_session = SimulatedSession()
    flaky_box = toolmod.Toolbox(flaky_session, shell=Shell(['python']),
                                scope=Scope())
    watch = debug.Chat(ScriptedModel([call('analog_read')]), flaky_box,
                       out=io.StringIO())
    flaky_session.board.broken = True
    down_answer = watch.ask('read everything')
    report.check('a cable pulled mid-turn turns the spinner red on its own',
                 watch.link_ok is False)
    report.check("the link-down answer carries link_diagnose's own finding, "
                 "not just the raw error",
                 'link is down, not answered' in down_answer
                 and len(down_answer.splitlines()) > 1, down_answer)

    flaky_session.board.broken = False
    watch.client.turns = [call('analog_read')]
    watch.ask('try again')
    report.check('and a call that succeeds turns it green again, no /reconnect',
                 watch.link_ok is True)

    # ---- asked again, a stale "it doesn't work" gets a fresh check ----
    # Measured on this bench: told the link was down, gemma4:12b answered
    # "again" with the same sentence from memory and no new tool call at all -
    # an honest answer, not a fabrication, but stale, and the operator had to
    # say "I plugged it back in" before it tried again.
    recover_session = SimulatedSession()
    recover_box = toolmod.Toolbox(recover_session, shell=Shell(['python']),
                                  scope=Scope())
    recovered = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read')]), recover_box,
        out=io.StringIO())
    recovered.ask('tabellera')            # succeeds first - sets last_channels

    recover_session.board.broken = True
    hits = []
    real_recover_call = recover_box.call

    def recover_call(name, args):
        hits.append(name)
        if name == 'link':
            recover_session.board.broken = False  # reconnected, right now
        return real_recover_call(name, args)
    recover_box.call = recover_call

    recovered.client.turns = [
        call('analog_read'),
        {'role': 'assistant', 'content': 'Jag kan inte lasa av kortet just nu.'},
        call('analog_read')]
    recovered.ask('tabellera igen')
    report.check('a stale refusal triggers a real check instead of repeating',
                 hits == ['analog_read', 'link', 'analog_read'], hits)
    report.check('and the link is marked up again from that check alone',
                 recovered.link_ok is True)

    # ----...and if it is still down, the fresh check says so, not the model --
    stuck_recover_session = SimulatedSession()
    stuck_recover_box = toolmod.Toolbox(stuck_recover_session,
                                        shell=Shell(['python']), scope=Scope())
    stuck_recover_session.board.broken = True
    stuck_recovered = debug.Chat(ScriptedModel([
        call('analog_read'),
        {'role': 'assistant', 'content': 'Det gar fortfarande inte att lasa.'}]),
        stuck_recover_box, out=io.StringIO())
    answer = stuck_recovered.ask('tabellera igen')
    report.check('still down: the fresh check speaks, not the stale sentence',
                 answer.startswith('link is down, not answered:')
                 and 'fortfarande' not in answer, answer)

    # ---- a blank answer with no call at all is not taken at face value ----
    # Measured on this bench: the second question asked (the first had already
    # succeeded) after the programmer was unplugged got a blank line and
    # nothing else - link_ok was still True right up to that turn (nothing had
    # failed yet to set it False), so the "stale refusal" check above never
    # triggered, and the model's own empty content, no call, printed as silence
    # with no error in sight.
    blank_session = SimulatedSession()
    blank_box = toolmod.Toolbox(blank_session, shell=Shell(['python']),
                                scope=Scope())
    blank = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read')]), blank_box,
        out=io.StringIO())
    blank.ask('ge mig en tabell')          # succeeds first - sets last_channels

    blank_session.board.broken = True
    blank.client.turns = [{'role': 'assistant', 'content': ''}]
    answer = blank.ask('ge mig en tabell igen')
    report.check('a blank answer with no call still gets a real check',
                 answer.startswith('link is down, not answered:')
                 and blank.link_ok is False, answer)

    # ----...and if the link turns out fine, the model gets a real turn ----
    blank_ok_session = SimulatedSession()
    blank_ok_box = toolmod.Toolbox(blank_ok_session, shell=Shell(['python']),
                                   scope=Scope())
    blank_ok = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('analog_read')]), blank_ok_box,
        out=io.StringIO())
    blank_ok.ask('ge mig en tabell')       # succeeds first - sets last_channels

    ok_hits = []
    real_blank_ok_call = blank_ok_box.call
    blank_ok_box.call = lambda name, args: (
        ok_hits.append(name), real_blank_ok_call(name, args))[1]
    blank_ok.client.turns = [
        {'role': 'assistant', 'content': ''}, call('analog_read')]
    blank_ok.ask('ge mig en tabell igen')
    report.check('a blank answer when the link is fine gets a real turn too',
                 ok_hits == ['link', 'analog_read'] and blank_ok.link_ok is True,
                 ok_hits)

    # ----...but an unrelated question with no call is never touched ----
    # Measured on this bench: link_ok can start False from the startup probe
    # alone, before any question at all - and without this gate, a plain "what
    # is 2+2" with no call and a perfectly good answer got discarded and
    # replaced with "link is down", because nothing had ever been read
    # successfully to make that check meaningful.
    untouched_session = SimulatedSession()
    untouched_box = toolmod.Toolbox(untouched_session, shell=Shell(['python']),
                                    scope=Scope())
    untouched_session.board.broken = True
    untouched = debug.Chat(ScriptedModel([
        {'role': 'assistant', 'content': '2+2 is 4.'}]), untouched_box,
        out=io.StringIO(), link_ok=False)
    answer = untouched.ask('what is 2+2?')
    report.check('an unrelated answer survives even if link_ok started False',
                 answer == '2+2 is 4.', answer)

    # ---- a blank first answer is checked even with nothing to compare it to
    # Measured on this bench: "ge mig en lista over matvardena" as the very
    # first question of a session got a blank line and nothing else - the gate
    # above correctly stayed out of the way (self.last_channels was None,
    # nothing stale to protect against), but a blank answer is never a
    # legitimate answer to anything, so it needs the same check regardless.
    first_blank_session = SimulatedSession()
    first_blank_box = toolmod.Toolbox(first_blank_session,
                                      shell=Shell(['python']), scope=Scope())
    first_blank_hits = []
    real_first_blank_call = first_blank_box.call
    first_blank_box.call = lambda name, args: (
        first_blank_hits.append(name), real_first_blank_call(name, args))[1]
    first_blank_out = io.StringIO()
    first_blank = debug.Chat(ScriptedModel([
        {'role': 'assistant', 'content': ''},
        call('afe_power', action='on'), call('analog_read')]),
        first_blank_box, out=first_blank_out)
    first_blank.ask('ge mig en lista over matvardena')
    report.check('a blank first answer is nudged into a real reading',
                 first_blank_hits == ['link', 'afe_power', 'analog_read'],
                 first_blank_hits)
    # The probe itself is plumbing, not a reading - measured here, its raw
    # counters ("unit_id=1 t15_ticks=...") printed on screen for a question
    # that only asked for a list of ADC values, nothing to do with the link.
    report.check('the probe itself is not traced - nobody asked for link state',
                 'unit_id=' not in first_blank_out.getvalue()
                 and 'samples @' in first_blank_out.getvalue(),
                 first_blank_out.getvalue())

    # ----...and if the board really is down from the start, that is what gets
    # reported - not silence.
    first_blank_down_session = SimulatedSession()
    first_blank_down_box = toolmod.Toolbox(first_blank_down_session,
                                           shell=Shell(['python']),
                                           scope=Scope())
    first_blank_down_session.board.broken = True
    first_blank_down = debug.Chat(ScriptedModel(
        [{'role': 'assistant', 'content': ''}]), first_blank_down_box,
        out=io.StringIO())
    answer = first_blank_down.ask('ge mig en lista over matvardena')
    report.check('a blank first answer with the board actually down says so',
                 answer.startswith('link is down, not answered:'), answer)

    # ---- naming a tool instead of calling it gets nudged into calling it ----
    # Measured on this bench: asked for a table, gemma4:12b answered "jeg ma
    # utfore en `analog_read`" and stopped - it named the exact call needed and
    # never made it.
    narrate_session = SimulatedSession()
    narrate_box = toolmod.Toolbox(narrate_session, shell=Shell(['python']),
                                  scope=Scope())
    narrate_hits = []
    real_narrate_call = narrate_box.call
    narrate_box.call = lambda name, args: (
        narrate_hits.append(name), real_narrate_call(name, args))[1]
    narrate = debug.Chat(ScriptedModel([
        {'role': 'assistant', 'content': 'Jeg ma utfore en `analog_read`.'},
        call('afe_power', action='on'), call('analog_read')]), narrate_box,
        out=io.StringIO())
    narrate.ask('ger du mig en tabell over matvarden')
    report.check('a narrated tool name is nudged into an actual call',
                 narrate_hits == ['afe_power', 'analog_read'], narrate_hits)

    # ----...but nudging is not an open invitation to loop forever ----
    stuck_narrate_session = SimulatedSession()
    stuck_narrate_box = toolmod.Toolbox(stuck_narrate_session,
                                        shell=Shell(['python']), scope=Scope())
    stuck_narrate = debug.Chat(ScriptedModel([
        {'role': 'assistant', 'content': 'Jeg ma utfore en `analog_read`.'}] * 3),
        stuck_narrate_box, out=io.StringIO())
    answer = stuck_narrate.ask('ger du mig en tabell over matvarden')
    report.check('two nudges and no more: the narration is left to stand',
                 answer == 'Jeg ma utfore en `analog_read`.', answer)

    # ---- a failed read is not answered from an old context ----
    stale_session = SimulatedSession()
    stale_box = toolmod.Toolbox(stale_session, shell=Shell(['python']),
                                scope=Scope())
    stale = debug.Chat(ScriptedModel([
        call('analog_read', ch=['NTC']),
        {'role': 'assistant', 'content': 'NTC is 24.9 C.'}]), stale_box,
        out=io.StringIO())
    stale.ask('what is the temperature?')

    stale_session.board.broken = True
    stale.client.turns = [
        call('analog_read', ch=['NTC']),
        # A model is free to write this; the runner does not have to believe
        # it, because the failed read in its own history already says
        # otherwise.
        {'role': 'assistant', 'content': 'NTC is still 24.9 C.'}]
    answer = stale.ask('what is the temperature now?')
    report.check('a link failure this turn overrides a stale-looking answer',
                 answer.startswith('link is down, not answered:')
                 and '24.9' not in answer, answer)
    report.check('and the spinner agrees',
                 stale.link_ok is False)

    # ---- an identical call repeated in one turn does not re-hit the board --
    spam_session = SimulatedSession()
    spam_box = toolmod.Toolbox(spam_session, shell=Shell(['python']),
                               scope=Scope())
    hits = []
    real_call = spam_box.call
    spam_box.call = lambda name, args: (hits.append(name), real_call(name, args))[1]
    spam = debug.Chat(ScriptedModel([
        call('afe_power', action='on'), call('afe_power', action='on'),
        call('afe_power', action='on'), call('afe_power', action='on'),
        call('analog_read'),
        {'role': 'assistant', 'content': 'table above'}]), spam_box,
        out=io.StringIO())
    spam.ask('tabulate everything')
    report.check('four identical afe_power calls reach the board once',
                 hits.count('afe_power') == 1, hits)
    report.check('a repeatable tool still reaches the board every time',
                 hits.count('analog_read') == 1, hits)
    report.check('the model is told plainly rather than shown the same line',
                 'unchanged this turn' in json.dumps(spam.history))

    # ----...but a dedup cannot launder a failure back into a success ------
    stuck_session = SimulatedSession()
    stuck_box = toolmod.Toolbox(stuck_session, shell=Shell(['python']),
                                scope=Scope())
    stuck_session.board.broken = True
    stuck = debug.Chat(ScriptedModel([
        {'role': 'assistant', 'content': '',
         'tool_calls': [{'function': {'name': 'analog_read', 'arguments': {}}}]},
        {'role': 'assistant', 'content': '',
         'tool_calls': [{'function': {'name': 'analog_read', 'arguments': {}}}]},
        {'role': 'assistant', 'content': 'reading holds at 24.9 C'}]), stuck_box,
        out=io.StringIO())
    answer = stuck.ask('read it again')
    report.check('a repeated failing call keeps failing, not clean the second time',
                 answer.startswith('link is down, not answered:')
                 and stuck.link_ok is False, answer)

    # ---- a call outside the plain question is not deduped across turns ----
    fresh = debug.Chat(ScriptedModel([call('afe_power', action='on')]), box,
                       out=io.StringIO())
    fresh.ask('turn the front end on')
    fresh.client.turns = [call('afe_power', action='on')]
    hits2 = []
    real2 = fresh.toolbox.call
    fresh.toolbox.call = lambda name, args: (hits2.append(name), real2(name, args))[1]
    fresh.ask('is it still on?')
    report.check('dedup is per question, not across the whole session',
                 hits2 == ['afe_power'], hits2)
