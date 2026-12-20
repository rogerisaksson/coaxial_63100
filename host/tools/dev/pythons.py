"""The Pythons CI runs host/ on, read off its workflow: what setup takes and a shell looks for."""
import os
import re

from tools import REPO

#: The gate's workflow, in .github/workflows; its list in the workflow job's environment: PYTHONS: ${{ ... || '3.12 3.14' }}.
WORKFLOW, STATED = 'gate.yml', re.compile(r"PYTHONS:.*?'([\d. ]+)'")


def gate():
    """[(major, minor)] CI runs host/ on, the floor first, the newest last; none where the workflow states none."""
    with open(os.path.join(REPO, '.github', 'workflows', WORKFLOW), encoding='utf-8') as f:
        told = STATED.search(f.read())
    return sorted(tuple(map(int, v.split('.'))) for v in told.group(1).split()) if told else []
