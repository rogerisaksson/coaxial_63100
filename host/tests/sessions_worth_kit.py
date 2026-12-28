"""A session's log as `sessions_worth.py` counts it: each row by what held its rule then."""
import datetime
import json
import os
import tempfile

#: The hours a log laid here is written at: before a rule's words, with them alone, and with its hook.
BEFORE, ALONE, HOOKED = 1, 3, 5


def _at(hour):
    """A day's `hour`, as a log writes a time."""
    return datetime.datetime(2000, 1, 1, hour, tzinfo=datetime.timezone.utc)


def _said(hour, text, ended=True):
    """An answer's row."""
    return {'type': 'assistant', 'timestamp': _at(hour).isoformat(),
            'message': {'stop_reason': 'end_turn' if ended else 'tool_use', 'content': [{'type': 'text', 'text': text}]}}


def _ran(hour, command, tool='Bash'):
    """A command's row."""
    return {'type': 'assistant', 'timestamp': _at(hour).isoformat(),
            'message': {'stop_reason': 'tool_use', 'content': [{'type': 'tool_use', 'name': tool, 'input': {'command': command}}]}}


def test_a_sessions_rows_are_counted_by_what_held_the_rule(report):
    """A log of nine rows over three hours, the rule's words come at the second and its hook at the fourth: an answer
    with no state before the words, one with and one without while they stand alone, one the hook sends back; a suite
    asked straight and refused, one through the relay; a finder's call and a search; the hook's words quoted in an
    answer are no row of the hook's."""
    from tools.dev import relay_first, sessions_worth, state_header
    sent = '%s: %s' % (sessions_worth.SENT, state_header.REASON % '[STATE 0: INTENT]')
    refused = {'type': 'tool_result', 'content': '%sBash hook error: %s' % (sessions_worth.REFUSED, relay_first.REASON)}
    rows = [_said(BEFORE, 'The robot stands.'), _said(ALONE, '[STATE 1: BASELINE]\n\nRead.'), _said(ALONE, 'Done.'),
            _said(HOOKED, 'Done. ' + sent), {'type': 'user', 'timestamp': _at(HOOKED).isoformat(), 'message': {'content': sent}},
            _ran(HOOKED, 'cd host && python -X utf8 tests/test_floor.py'),
            {'type': 'user', 'timestamp': _at(HOOKED).isoformat(), 'message': {'content': [refused]}},
            _ran(HOOKED, 'python -X utf8 host/tools/dev/run_tests.py --file test_floor.py'),
            _ran(HOOKED, 'python docs/structure.py --find mocap joints'), _ran(HOOKED, '', tool='Grep')]
    held = {rule: ([(_at(BEFORE + 1), True)], [(_at(ALONE + 1), True)] if hook else [])
            for rule, _words, hook in sessions_worth.RULES}
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'session.jsonl')
        with open(path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(json.dumps(row) for row in rows) + '\nnot a row\n')
        got = sessions_worth.counted([path], held)
    line, relay = "the state's line", 'a suite on the relay'
    before, alone, hooked = (got[name] for name in sessions_worth.PHASES)
    report.check('an answer counts by what held the line: none on a state before the words, one of two with them, the '
                 'hook sends one back',
                 (before[line, 'ended a turn'], before[line, 'opened on a state'], alone[line, 'ended a turn'],
                  alone[line, 'opened on a state'], hooked[line, 'ended a turn'], hooked[line, 'sent back']) == (1, 0, 2, 1, 1, 1),
                 str({name: dict(got[name]) for name in got}))
    report.check('a suite asked straight is one, refused once; the relay named once',
                 (hooked[relay, 'asked straight'], hooked[relay, 'refused'], hooked[relay, 'named the relay']) == (1, 1, 1),
                 str(dict(hooked)))
    words = sessions_worth.PHASES[1]
    report.check('the finder asked once beside one search; three python calls, two that say utf8',
                 (got[words]['found by its words', 'asked --find'], got[words]['found by its words', 'searched by a pattern'],
                  got[words]['python -X utf8', 'python calls'], got[words]['python -X utf8', 'said it']) == (1, 1, 3, 2),
                 str(dict(got[words])))
    report.check('a rule is held by its hook where that stands, by its words where they do, by nothing before',
                 [sessions_worth.phase(_at(hour), [(_at(2), True)], [(_at(4), True), (_at(6), False)]) for hour in (1, 3, 5, 7)]
                 == [sessions_worth.PHASES[i] for i in (0, 1, 2, 1)], '')
