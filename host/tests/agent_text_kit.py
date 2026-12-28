"""What an agent is told in words: short, true of the tree, and nothing a module says of itself."""
from agent_hooks_kit import TESTS as HOOKS
from sessions_worth_kit import test_a_sessions_rows_are_counted_by_what_held_the_rule

#: The words a job is known by and the tool that does it: the tools CLAUDE.md told of one by one, 35 paragraphs of them.
#: `docs/structure.py --find` has to come to each.
JOBS = {
    'run test suites': 'host/tools/dev/run_tests.py', 'green CI run commit': 'host/tools/dev/ci.py',
    'ledger cores booked': 'host/tools/dev/ledger.py', 'lint markdown': 'host/tools/dev/lint.py',
    'memory leak audit': 'host/tools/dev/leak_audit.py', 'deadlock hang audit': 'host/tools/dev/hang_audit.py',
    'magic constants audit': 'host/tools/dev/magic_audit.py', 'requirements pinned': 'host/tools/dev/pinned.py',
    'target firmware map': 'host/tools/dev/target_map.py', 'system atlas': 'host/tools/dev/atlas.py',
    'pace real time loop': 'host/tools/sim/pace.py', 'mocap take walk': 'host/tools/sim/mocap.py', 'take G-code': 'host/tools/sim/gcode.py',
    'stunts take judged': 'host/tools/sim/stunts.py', 'stunt similarity': 'host/tools/sim/stunt_similarity.py',
    'engram Monte Carlo': 'host/tools/sim/engram_mc.py', 'keys drive lodge faults': 'host/tools/sim/ail.py',
    'wear against another tree': 'host/tools/sim/wearing.py', 'offered F errand': 'host/tools/sim/offered.py',
    'trace scenario pass': 'host/tools/sim/trace.py', 'drive demand': 'host/tools/sim/demand.py',
    'terminal page png': 'host/tools/render/page.py', 'face round pictures': 'host/tools/render/face_round.py',
    'numpy orders': 'host/tools/cores/orders.py', 'terms movements': 'host/tools/cores/terms.py',
    'dimensions page drives': 'host/tools/sim/dimensions.py', 'checkpoint restore': 'host/machine/process/checkpoint.py',
    'generated files written anew': 'host/tools/dev/mirrors.py'}


def test_the_agents_text_is_short_and_true(report):
    """What an agent reads with every request is within its size and names only what the tree holds, a tool's flags with it;
    no row of the architecture's pages says again what its module says of itself."""
    from tools.dev import agent_text, readme
    tree = readme.Tree()
    found = agent_text.faults(tree)
    report.check("the agent's text is short, true, and says nothing twice (tools/dev/agent_text.py)", not found, '; '.join(found[:4]))
    lies = agent_text.unheld(tree, 'Run `host/tools/dev/gone.py` and `host/tools/dev/run_tests.py --nowhere`.')
    report.check('a tool or a flag the tree does not hold is found', len(lies) >= 2, lies)


def test_the_tool_for_a_job_is_found_by_its_words(report):
    """Each job's tool is among the files its words find (`docs/structure.py --find`): what a list told by hand."""
    import os
    import sys

    from tools import REPO
    sys.path.insert(0, os.path.join(REPO, 'docs'))
    import structure
    folders = structure.tracked()
    lost = [(words, tool) for words, tool in JOBS.items() if tool not in [path for path, _said in structure.found(folders, words.split())]]
    report.check('the tool for each of %d jobs is found by its words' % len(JOBS), not lost, lost)


def test_what_was_measured_is_found_by_its_words(report):
    """The findings are what an agent reads most, 1 300 tokens to 9 000 a page: the passage that answers is among the three the
    words find (`docs/structure.py --find`), for each measured thing `tools/dev/pages_worth.py` asks a model."""
    import os
    import re
    import sys

    from tools import REPO
    from tools.dev import pages_worth
    sys.path.insert(0, os.path.join(REPO, 'docs'))
    import structure
    asked = pages_worth.rows(('found',))
    lost = [question for _kind, question, want, _page, words in asked
            if not any(re.search(want, text, re.I) for _at, _section, text in structure.measured(words.split()))]
    report.check('the passage that answers each of %d questions is found by its words' % len(asked), not lost, lost)


TESTS = (test_the_agents_text_is_short_and_true, test_the_tool_for_a_job_is_found_by_its_words,
         test_what_was_measured_is_found_by_its_words, *HOOKS, test_a_sessions_rows_are_counted_by_what_held_the_rule)
