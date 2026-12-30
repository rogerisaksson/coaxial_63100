"""The hooks an agent's settings name, each proven: it refuses its breach and nothing else."""
import json
import os
import subprocess
import sys

from tools import REPO

SETTINGS = os.path.join(REPO, '.claude', 'settings.json')
#: By hook: an event it answers, and the same said right.
TOLD = {
    'relay_first.py': (
        ({'tool_name': 'Bash', 'tool_input': {'command': 'cd host && python -X utf8 tests/test_floor.py'}},),
        ({'tool_name': 'Bash', 'tool_input': {'command': 'python -X utf8 host/tools/dev/run_tests.py --file test_floor.py'}},
         {'tool_name': 'Bash', 'tool_input': {'command': 'git add host/tools/dev/ci.py host/tests/test_floor.py'}}),
    ),
    'solver_first.py': (
        ({'tool_name': 'Bash', 'tool_input': {'command': "python -X utf8 - <<'E'\nfrom scipy.sparse.linalg import splu\nsplu(k).solve(f)\nE"}},
         {'tool_name': 'PowerShell', 'tool_input': {'command': 'python -c "import gmsh; gmsh.initialize()"'}},
         {'tool_name': 'Bash', 'tool_input': {'command': 'cd /c/x && ccx bracket'}}),
        ({'tool_name': 'Bash', 'tool_input': {'command': "python - <<'E'\nfrom scipy.sparse.linalg import splu\nfrom tools.render import mesh_checked\nmesh_checked.bricks(p, t, held)\nsplu(k)\nE"}},
         {'tool_name': 'Bash', 'tool_input': {'command': 'grep -rn "from scipy.sparse.linalg import splu" host/tools'}},
         {'tool_name': 'Bash', 'tool_input': {'command': 'python -X utf8 host/tools/render/face_plates.py'}},
         {'tool_name': 'Bash', 'tool_input': {'command': 'python -X utf8 host/tools/render/topo_solve.py; echo done with gmsh'}}),
    ),
    'state_header.py': (
        ({'last_assistant_message': 'The robot stands.'}, {'last_assistant_message': '[STATE 9: DREAM]\n\nThe robot stands.'}),
        ({'last_assistant_message': '[STATE 1: BASELINE]\n\nThe robot stands.'}, {'last_assistant_message': '**[STATE 4: FALSIFICATION]** Done.'},
         {'last_assistant_message': 'The robot stands.', 'stop_hook_active': True}, {'last_assistant_message': ''}),
    ),
}


def _hooks():
    """[(its event, its command, the script it runs)] of the settings."""
    with open(SETTINGS, encoding='utf-8') as f:
        laid = json.load(f)['hooks']
    return [(event, hook['command'], hook['command'].rstrip('"').rsplit('/', 1)[-1])
            for event, rows in laid.items() for row in rows for hook in row['hooks']]


def _answered(script, event):
    """What the hook `script` prints told `event`, parsed; None where it is silent."""
    ran = subprocess.run([sys.executable, '-X', 'utf8', os.path.join(REPO, 'host', 'tools', 'dev', script)], input=json.dumps(event),
                         capture_output=True, text=True, encoding='utf-8', check=True, timeout=60.0,
                         env=dict(os.environ, CLAUDE_PROJECT_DIR=REPO))
    return json.loads(ran.stdout) if ran.stdout.strip() else None


def test_the_agents_hooks_refuse_their_breach(report):
    """Every hook the settings name is in the tree and proven here: it refuses its breach, and lets the same said right by; an
    answer sent back once is not sent back again."""
    laid = {script for _event, _command, script in _hooks()}
    report.check('each hook of the settings is proven here, and each here is laid', laid == set(TOLD), sorted(laid ^ set(TOLD)))
    blind = [(script, event) for script, (breaches, _right) in TOLD.items() for event in breaches if _answered(script, event) is None]
    loud = [(script, event) for script, (_breaches, right) in TOLD.items() for event in right if _answered(script, event) is not None]
    report.check('each refuses its breach', not blind, blind)
    report.check('and lets the same said right by', not loud, loud)


def test_an_answer_is_read_off_the_transcript(report):
    """An event that does not tell the answer names its transcript: the last words there are the answer's."""
    import tempfile
    rows = [{'type': 'assistant', 'message': {'content': [{'type': 'text', 'text': '[STATE 0: INTENT] Read.'}]}},
            {'type': 'user', 'message': {'content': 'Go on'}},
            {'type': 'assistant', 'message': {'content': [{'type': 'text', 'text': 'Done.'}, {'type': 'tool_use', 'name': 'Bash'}]}}]
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'session.jsonl')
        with open(path, 'w', encoding='utf-8') as f:
            f.write('\n'.join(map(json.dumps, rows)))
        told = _answered('state_header.py', {'transcript_path': path})
        gone = _answered('state_header.py', {'transcript_path': path + '.none'})
    report.check('the last words of the transcript are judged, and none where there is none',
                 bool(told) and told['decision'] == 'block' and gone is None, (told, gone))


TESTS = (test_the_agents_hooks_refuse_their_breach, test_an_answer_is_read_off_the_transcript)
