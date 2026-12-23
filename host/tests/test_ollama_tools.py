#!/usr/bin/env python3
"""The tool surface: schemas, arguments, which tool answers what."""
import io
import json
import os
import sys

from coaxial_mcp import detail
from coaxial_ollama import tools as toolmod
from coaxial_ollama.sandbox import Scope, Shell

from ollama_docs_kit import test_docs
from ollama_person_kit import test_mcp_person, test_person
from ollama_support import ScriptedModel, SimulatedSession, build, call, run_file
from ollama_tools_debug_kit import check_debug_session
from ollama_tools_replies_kit import check_debug_replies


# ---- the board gate drivers ------------------------------------------------------

def test_board_tools(report):
    tasks = [{'id': 'T1', 'name': 'measure the ntc', 'ask': 'a',
              'unit': 'degC', 'record_only': True, 'max_turns': 8}]
    runner, _, session = build(tasks, [
        call('analog_read', ch=['NTC']),                 # refused: front end off
        call('afe_power', action='on'),
        call('analog_read', ch=['NTC'], samples=128),
        call('self_test'),
        call('report', value=24.9, unit='degC', note='via analog_read'),
    ])
    record = runner.run_task(runner.plan.tasks[0])
    results = [e for e in runner.transcript.events if e['kind'] == 'tool']

    report.check('the MCP board tools are reachable unchanged',
                 record.verdict == 'record' and len(results) == 4,
                 ','.join(record.calls))
    # Labelled rather than refused.
    report.check('an analog read with the front end off is labelled, not refused',
                 results[0]['result'].startswith('AFE OFF')
                 and 'afe_power on' in results[0]['result'],
                 results[0]['result'][:52])
    report.check('and it still carries the codes it read',
                 'samples @' in results[0]['result'],
                 results[0]['result'].splitlines()[-1][:52])
    report.check('the front end switch is not write-gated',
                 'on=1' in results[1]['result'], results[1]['result'])
    report.check('a reading comes back in the compact renderer',
                 'NTC' in results[2]['result']
                 and 'samples @' in results[2]['result'],
                 results[2]['result'].splitlines()[0])
    report.check('self test reaches the renderer',
                 'PLL lock' in results[3]['result'],
                 results[3]['result'].splitlines()[0])
    # Counted against the MCP set rather than a number written here, so adding
    # a tool on that side does not fail this for the wrong reason.
    from coaxial_mcp.schema import TOOLS as MCP_TOOLS
    report.check('the tool surface is the MCP set plus six',
                 len(toolmod.TOOLS) == len(MCP_TOOLS) + 6,
                 '%d tools, MCP has %d' % (len(toolmod.TOOLS),
                                           len(MCP_TOOLS)))

    schemas = toolmod.schemas()
    shapes = all(s['type'] == 'function' and s['function']['parameters']['type']
                 == 'object' for s in schemas)
    report.check('every schema is an ollama function schema', shapes)
    from coaxial_ollama import words
    report.check('the thermal observer is a tool, and in the read and code '
                 'sets - the rule sends "how hot is the board" to the local '
                 'model, which had no way to device 8',
                 any(s['name'] == 'thermal' for s in MCP_TOOLS)
                 and 'thermal' in words.SETS['read']
                 and 'thermal' in words.SETS['code']
                 and 'thermal' not in words.SETS['pins'])


def test_corrections_are_reported(report):
    """A mistake in the question is answered, and said out loud."""
    from coaxial.simulated import SimulatedSession as Sim
    from coaxial_mcp import tools as mcp
    from coaxial_ollama import words

    session = Sim()
    mcp.HANDLERS['afe_power'](session, action='on')

    for asked, meant, corrected in (
            ('NTC', 'NTC', False),
            ('dc_bus', 'DCbus', False),      # a spelling, not a mistake
            ('temp', 'NTC', True),
            ('BUS_VOLT', 'DCbus', True),
            ('phase_a', 'PhaseU', True)):
        text = str(mcp.HANDLERS['analog_read'](session, ch=[asked], samples=8))
        head = text.splitlines()[0]
        report.check('ch=[%r] reads %s' % (asked, meant),
                     meant in text, head[:46])
        report.check('   ...and %s'
                     % ('says what it corrected' if corrected
                        else 'has nothing to correct'),
                     head.startswith('read as asked') is corrected, head[:46])

    # More than one, in one line, and the reading still arrives under it.
    both = mcp.HANDLERS['analog_read'](session, ch=['temp', 'bus'], samples=8)
    report.check('two corrections are named together',
                 both.splitlines()[0].count(' read as ') == 2,
                 both.splitlines()[0][:52])
    report.check('and the reading is still there under them',
                 'NTC' in both and 'DCbus' in both and 'samples @' in both)

    # A name that means nothing is still refused - correcting it would be
    # inventing, not reading what was meant.
    try:
        mcp.HANDLERS['analog_read'](session, ch=['not_a_channel'])
        report.check('a name that means nothing is refused, not corrected',
                     False, 'it read something')
    except ValueError as exc:
        report.check('a name that means nothing is refused, not corrected',
                     'unknown channel' in str(exc), str(exc)[:46])

    report.check('and the prompt says the same thing one layer up',
                 'a typo or a wrong fact' in words.SYSTEM
                 and 'answer what was meant' in words.SYSTEM,
                 [l for l in words.SYSTEM.splitlines()
                  if 'typo' in l][:1])


# ---- the debug CLI: the same board, at a fraction of the tokens ------------

def test_debug(report):
    from coaxial_ollama import debug

    box = toolmod.Toolbox(SimulatedSession(), shell=Shell(['python']), scope=Scope())

    def chat(turns, **kw):
        kw.setdefault('out', io.StringIO())
        return debug.Chat(ScriptedModel(turns), box, **kw)

    check_debug_session(report, box, chat)
    check_debug_replies(report, box, chat)


# ---- documentation sized for whoever is reading it -------------------------

def test_detail(report):
    """A frontier model over MCP can afford the whole description;
    gemma4:12b pays for it out of the same 8192 tokens the readings come
    out of.
    """
    from coaxial_ollama import debug
    from coaxial_ollama import words

    report.check('a tag that names its size decides on the size',
                 detail.parse_billions('gemma4:12b') == 12.0
                 and detail.parse_billions('llama3.1:8b') == 8.0
                 and detail.parse_billions('qwen2.5:14b') == 14.0)
    report.check('a version number is not a parameter count',
                 detail.parse_billions('qwen3.6:latest') is None
                 and detail.parse_billions('llama3.1') is None)
    report.check('the local sizes get terse, a cloud tag gets full',
                 detail.for_model('gemma4:12b') == detail.TERSE
                 and detail.for_model('qwen2.5:14b') == detail.TERSE
                 and detail.for_model('minimax-m3:cloud') == detail.FULL)
    report.check('an unrecognised tag is assumed small, since the local '
                 'daemon is where unnamed tags live',
                 detail.for_model('qwen3.6:latest') == detail.TERSE)
    report.check('a model at the threshold reads the whole thing',
                 detail.for_model('big:%gb' % detail.FULL_MODEL_B)
                 == detail.FULL)
    report.check('what the operator said beats what the model is',
                 detail.resolve(detail.FULL, model='gemma4:12b') == detail.FULL
                 and detail.resolve(detail.TERSE, model='x:70b')
                 == detail.TERSE)
    report.check('a caller with no model at all gets the full text',
                 detail.resolve() == detail.FULL)

    env, os.environ[detail.ENV] = os.environ.get(detail.ENV), 'terse'
    try:
        report.check('%s decides for the whole host' % detail.ENV,
                     detail.resolve('auto', model='x:70b') == detail.TERSE)
        report.check('and an explicit flag still beats the environment',
                     detail.resolve('full', model='x:70b') == detail.FULL)
        os.environ[detail.ENV] = 'nonsense'
        report.check('a typo in it is ignored, not raised',
                     detail.resolve('auto', model='gemma4:12b')
                     == detail.TERSE)
    finally:
        if env is None:
            del os.environ[detail.ENV]
        else:
            os.environ[detail.ENV] = env

    specs = [s for s in toolmod.TOOLS if s['name'] in words.SETS['code']]
    full = json.dumps(toolmod.schemas(specs, detail.FULL))
    terse = json.dumps(toolmod.schemas(specs, detail.TERSE))
    report.check('the default tool set costs meaningfully less terse',
                 len(terse) < len(full) * 0.8,
                 '%d tok against %d' % (len(terse) // 4, len(full) // 4))
    report.check('every tool is still offered, and named the same',
                 [t['function']['name'] for t in json.loads(terse)]
                 == [t['function']['name'] for t in json.loads(full)])
    report.check('no description is emptied by being shortened',
                 all(len(t['function']['description']) > 30
                     for t in json.loads(terse)))
    report.check('a property whose description IS the schema keeps it',
                 'README|CLAUDE' in json.dumps(
                     detail.apply([s for s in toolmod.TOOLS
                                   if s['name'] == 'docs'], detail.TERSE)))
    # Measured: terse dropped analog_read's "omit for all" and the model
    # started naming channels itself, inventing BUS_VOLT and reading five of
    # seven.
    report.check('and so does one that says how to leave the field out',
                 'omit for all' in json.dumps(
                     detail.apply([s for s in toolmod.TOOLS
                                   if s['name'] == 'analog_read'],
                                  detail.TERSE)))
    report.check('shortening never edits the shared TOOLS in place',
                 all('description_terse' in s or len(s['description']) > 0
                     for s in toolmod.TOOLS)
                 and toolmod.TOOLS[0]['description']
                 == detail.apply(toolmod.TOOLS[:1], detail.FULL)[0]['description'])

    # The whole point is that this is decided from the model, with no flag.
    small = debug.Chat(ScriptedModel([], model='gemma4:12b'),
                       toolmod.Toolbox(SimulatedSession(), scope=Scope()),
                       tools='code', out=io.StringIO())
    big = debug.Chat(ScriptedModel([], model='minimax-m3:cloud'),
                     toolmod.Toolbox(SimulatedSession(), scope=Scope()),
                     tools='code', out=io.StringIO())
    report.check('the bench model gets terse without being told',
                 small.detail == detail.TERSE
                 and small.tool_cost() < big.tool_cost(),
                 '%d tok against %d' % (small.tool_cost(), big.tool_cost()))
    report.check('and the toolbox knows too, so `docs` clips for the same '
                 'reader the schemas were shortened for',
                 small.toolbox.detail == detail.TERSE
                 and big.toolbox.detail == detail.FULL)
    report.check('/detail switches it live and reprices the turn',
                 'terse' in (small.command('/detail') or '')
                 and 'full' in (small.command('/detail full') or '')
                 and small.tool_cost() == big.tool_cost())
    report.check('/detail refuses a level that is not one',
                 'auto' in (small.command('/detail sideways') or '')
                 and small.detail == detail.FULL)

    # The clipper, against text written for the purpose.
    from coaxial_mcp import docs as docsmod
    nl = chr(10)
    made_up = '## Long' + nl + nl + 'x' * (docsmod.CLIP + 500) + nl
    was_read = docsmod.read
    docsmod.read = lambda path: made_up
    try:
        whole = docsmod.section('FINDINGS', 'Long', detail.FULL)
        short = docsmod.section('FINDINGS', 'Long', detail.TERSE)
        docsmod.read = lambda path: ('## Short' + nl + nl
                                      + 'under the limit.' + nl)
        intact = docsmod.section('FINDINGS', 'Short', detail.TERSE)
    finally:
        docsmod.read = was_read
    report.check('a section is clipped for the reader, not the document',
                 len(short) < len(whole),
                 '%d chars against %d' % (len(short), len(whole)))
    report.check('and it still says it was clipped, and how to ask for more',
                 'clipped at' in short and 'subsection' in short,
                 short[-70:])
    report.check('text inside the limit is passed through untouched',
                 'clipped at' not in intact and 'under the limit.' in intact)
    report.check('the index names every document, at either level',
                 all(name in docsmod.index(level)
                     for level in (detail.TERSE, detail.FULL)
                     for name in docsmod.paths()))


# ---- arguments as a weaker model spells them ------------------------------

def test_coerce(report):
    """A tool that is hard to call is a tool that gets guessed around."""
    from coaxial_mcp.schema import coerce

    got = coerce('analog_read', {'ch': 'ntc', 'samples': '100',
                                 'rate_hz': '1000', 'vref': '3.3'})
    report.check('a bare string channel is one channel', got['ch'] == ['ntc'])
    report.check('a numeric string becomes a number',
                 got == {'ch': ['ntc'], 'samples': 100, 'rate_hz': 1000.0,
                         'vref': 3.3})
    report.check('a list that arrived as text is a list',
                 coerce('analog_read', {'ch': "['NTC']"})['ch'] == ['NTC'])
    # The separator a model puts in a name is not information.
    from coaxial_mcp.names import channel_key
    report.check('the separator in a channel name is not information',
                 len({channel_key(n) for n in ('dc_bus', 'DC bus', 'dc-bus', 'DCbus',
                                        'dcbus', ' DCBUS ')}) == 1)
    report.check('and the same holds for the phases',
                 channel_key('phase_u') == channel_key('Phase U') == channel_key('PHASEU') == 'phaseu')
    report.check('an index is left alone', channel_key('4') == '4')

    # And the whole path, not just the key: the resolver has to turn every
    # spelling into the same channel index against a real channel table.
    from coaxial_mcp.names import resolve
    session = SimulatedSession()
    wanted = [resolve(session, [spelling])
              for spelling in ('dc_bus', 'DC bus', 'DCbus', 'dcbus')]
    report.check('every spelling of the DC link resolves to one channel',
                 len({tuple(w) for w in wanted}) == 1, str(wanted[0]))

    # A/B/C and U/V/W are two conventions for the same three phases, and both
    # appear in the same datasheets.
    class ThreePhase:
        def info(self, refresh=False):
            names = ['Phase U', 'Phase V', 'Phase W', None, 'NTC', 'DC bus', None]
            return None, None, [{'index': i, 'signal': n}
                                for i, n in enumerate(names)]

    board = ThreePhase()
    report.check('A, B and C are U, V and W',
                 resolve(board, ['phase_a', 'phase_b', 'phase_c'])
                 == resolve(board, ['phaseu', 'phasev', 'phasew'])
                 == [0, 1, 2])
    report.check('and so are the bare letters, in either convention',
                 resolve(board, ['A', 'B', 'C']) == resolve(board, ['u', 'v', 'w'])
                 == [0, 1, 2])
    report.check('the call that failed now resolves whole',
                 resolve(board, ['ntc', 'dc_bus', 'phase_a', 'phase_b', 'phase_c'])
                 == [4, 5, 0, 1, 2])

    # The alias must never invent a channel: a board without a Phase W has no
    # Phase C either, and saying otherwise would return somebody else's data.
    try:
        resolve(session, ['phase_c'])       # the fixture has U and V only
        report.check('an alias cannot point at a channel that is absent', False)
    except ValueError as exc:
        report.check('an alias cannot point at a channel that is absent',
                     'unknown channel' in str(exc), str(exc)[:46])

    # A near miss that can only mean one channel reads it, rather than refusing
    # with the name it meant printed in the refusal.
    report.check('a name that can only mean one channel reads that one',
                 resolve(board, ['dcbusvoltage']) == resolve(board, ['bus'])
                 == resolve(board, ['dcbus']))
    report.check('and a word for what it measures resolves too',
                 resolve(board, ['temp']) == resolve(board, ['ntc']))
    try:
        resolve(board, ['phas'])
        report.check('a name that could mean several names them', False)
    except ValueError as exc:
        report.check('a name that could mean several names them',
                     'could be' in str(exc) and 'phaseu' in str(exc),
                     str(exc)[:70])

    report.check('a mixed list still resolves in order',
                 resolve(session, ['phase_u', 'NTC', 'dc-bus'])
                 == resolve(session, ['phaseu', 'ntc', 'dcbus']))
    try:
        resolve(session, ['not_a_channel'])
        report.check('a name that is not a separator away is still refused', False)
    except ValueError as exc:
        report.check('a name that is not a separator away is still refused',
                     'unknown channel' in str(exc), str(exc)[:50])

    report.check('a comma separated string is several',
                 coerce('analog_read', {'ch': 'ntc,dcbus'})['ch']
                 == ['ntc', 'dcbus'])
    report.check('a boolean spelled as a word',
                 coerce('board_info', {'refresh': 'true'})['refresh'] is True
                 and coerce('board_info', {'refresh': 'no'})['refresh'] is False)
    report.check('null stays null - it means "use the default"',
                 coerce('analog_read', {'ntc_beta': None})['ntc_beta'] is None)
    report.check('what the schema does not name is passed through',
                 coerce('analog_read', {'nonsense': object}) is not None)

    # The point of all of it: what cannot be converted has to say so by name,
    # because the alternative measured here was a TypeError deep in the handler
    # and a model answering from memory.
    for args in ({'samples': 'many'}, {'vref': 'three'}, {'samples': True}):
        try:
            coerce('analog_read', args)
            report.check('a bad argument is refused by name', False, repr(args))
        except ValueError as exc:
            report.check('a bad argument is refused by name',
                         'analog_read' in str(exc) and 'should be' in str(exc),
                         str(exc)[:58])


ROSTER = (
    (test_board_tools, ('tools', 'board')),
    (test_corrections_are_reported, ('tools', 'prompt')),
    (test_debug, ('tools', 'reply')),
    (test_detail, ('tools', 'prompt')),
    (test_coerce, ('tools',)),
    (test_docs, ('tools', 'runner')),
    (test_person, ('tools',)),
    (test_mcp_person, ('tools',)),
)


if __name__ == '__main__':
    sys.exit(run_file(ROSTER))
