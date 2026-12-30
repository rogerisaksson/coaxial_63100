"""A desk's heavy tools take turns (`tools.dev.heavy`): two at once are one after the other."""
import os
import re
import subprocess
import sys
import tempfile
import time

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
#: How long each of the tools here holds its turn, s, and the most any of them may take to be done.
HELD_S, DONE_S = 1.0, 60.0
TOOL = '''import sys, time
sys.path.insert(0, %r)
from tools.dev import background, heavy
background.guarded(1.0, alone=True)
print('from %%.3f' %% time.time(), flush=True); time.sleep(float(sys.argv[1])); print('to %%.3f' %% time.time(), 'its own', heavy.turn(1.0, 'again'), flush=True)
''' % HOST


def _begun(folder, seconds, **more):
    """A heavy tool started as by hand, on a ledger of its own in `folder`."""
    script = os.path.join(folder, 'tool.py')
    with open(script, 'w', encoding='utf-8') as f:
        f.write(TOOL)
    env = {k: v for k, v in os.environ.items() if k not in ('CI', 'COAXIAL_HEAVY_TURN')}
    return subprocess.Popen([sys.executable, '-X', 'utf8', script, str(seconds)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=HOST,
                            env=dict(env, LOCALAPPDATA=folder, **more))


def _spans(tools):
    """[(from, to)] of when each of the `tools` had its turn, and all they said."""
    said = [tool.communicate(timeout=DONE_S)[0] for tool in tools]
    found = [[float(x) for x in re.findall(r'(?:from|to) ([\d.]+)', text)] for text in said]
    return sorted(tuple(row) for row in found if len(row) == 2), said


def test_heavy_tools_take_turns(report):
    """Two started at once hold the desk one after the other, whoever was last told whom it waits for; one ended by force leaves its turn; one a tool with the turn
    starts needs none. A drawing tool that guards itself and asks no turn is refused at the commit."""
    from tools.dev import background, memory_static
    line, path = 'from tools.dev import background\nbackground.guarded(%s)\n', 'host/tools/render/drawn.py'
    report.check('a drawing tool with no turn is refused, one with it is not', len(memory_static.found(path, line % '8.0')) == 1
                 and not memory_static.found(path, line % '8.0, alone=True') and not memory_static.found('host/tools/sim/flown.py', line % '8.0')
                 and not memory_static.found(path, 'from tools.render import arm_worn\narm_worn.guarded()\n'))
    if background.runner():
        report.skip('the turn itself', "a runner is nobody's desk")
        return
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as folder:
        spans, said = _spans([_begun(folder, HELD_S) for _ in range(3)])
        report.check('three heavy tools at once are one after the other', len(spans) == 3 and all(b[0] >= a[1] - 0.05 for a, b in zip(spans, spans[1:])), spans or said)
        report.check('and one with its turn is not made to wait for itself', all('its own False' in text for text in said), said)
        first = _begun(folder, DONE_S)
        time.sleep(0.1)
        line = first.stdout.readline() if first.stdout else ''
        waits = _begun(folder, 0.0)
        time.sleep(HELD_S)
        waited = waits.poll() is None
        inside = _spans([_begun(folder, 0.0, COAXIAL_HEAVY_TURN='1')])[0]
        first.kill()
        first.communicate(timeout=DONE_S)
        after, text = _spans([waits])
        report.check('one waits while another has the turn, and is told whose', line.startswith('from') and waited and 'waits for its turn' in text[0], text)
        report.check('one ended by force leaves the turn', len(after) == 1, text)
        report.check('what a tool with the turn starts goes on at once', len(inside) == 1, inside)
