#!/usr/bin/env python3
"""Setup on new machines each tenth push to main: asked of setup.yml where none ran in the last ten.

    python3 host/tools/dev/tenth.py      # the gate's `tenth` job, on a push to main (GITHUB_TOKEN, GITHUB_REPOSITORY)

Setup from nothing takes a runner a system half an hour and breaks from outside far more often than by a push, so no
push starts it. The gate asks GitHub instead, and keeps no count anywhere: the newest run of setup.yml on main, by
whatever asked it - the week's, one by hand, one of this tool's -, and the gate's newest EVERY runs for a push to
main. Where every one of them was made after that setup run, or there is none, a run is asked (MACHINES); else
nothing, the count said. A setup run queued or under way is one that ran: no second is asked; so is a cancelled or
a red one - it is read, not run again by this; and a gate run a newer push cancelled is still a push. GitHub not
answering asks nothing this time and never fails the gate. Standard library alone.
"""
import json
import os
import sys
import urllib.error
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev.ci import BRANCH  # noqa: E402
from tools.dev.pythons import WORKFLOW  # noqa: E402
from tools.dev.runner_guard import API_ROOT, HTTP_TIMEOUT_S  # noqa: E402

#: Setup is asked each so many pushes to main (`ci.BRANCH`); the machines of a run this rare: one a system and
#: Windows on Arm (`fresh_machines.TENTH`).
EVERY, MACHINES = 10, 'tenth'
#: The workflow asked; the gate's (`pythons.WORKFLOW`), whose runs for a push count the pushes.
SETUP = 'setup.yml'


def due(newest_setup, pushes):
    """(whether setup is asked, the pushes since it ran): `newest_setup` when setup.yml's newest run on main was
    made (GitHub's created_at; None: it never ran), `pushes` when the gate's newest runs for a push to main were,
    EVERY of them at most. Asked where EVERY pushes came after it, or it never ran."""
    since = [made for made in pushes if newest_setup is None or made > newest_setup]
    return newest_setup is None or len(since) >= EVERY, len(since)


def _api(method, path, token, body=None):
    """GitHub's answer to `method` `path` as JSON; None where it has no body."""
    request = urllib.request.Request(API_ROOT + path, method=method, data=None if body is None else json.dumps(body).encode(),
                                     headers={'Accept': 'application/vnd.github+json', 'Authorization': 'Bearer ' + token})
    with urllib.request.urlopen(request, timeout=HTTP_TIMEOUT_S) as answer:
        said = answer.read()
    return json.loads(said) if said else None


def _made(repo, token, workflow, asked, count):
    """When the newest `count` runs of `workflow` on main were made, `asked` narrowing them (an event)."""
    runs = _api('GET', '/repos/%s/actions/workflows/%s/runs?branch=%s&per_page=%d%s' % (repo, workflow, BRANCH, count, asked), token)
    return [run['created_at'] for run in (runs or {})['workflow_runs']]


def main():
    repo, token = os.environ.get('GITHUB_REPOSITORY'), os.environ.get('GITHUB_TOKEN')
    if not repo or not token:
        print('tenth: GITHUB_REPOSITORY and GITHUB_TOKEN tell where and by whom', file=sys.stderr)
        return 2
    try:
        asked, since = due(next(iter(_made(repo, token, SETUP, '', 1)), None), _made(repo, token, WORKFLOW, '&event=push', EVERY))
        if asked:
            _api('POST', '/repos/%s/actions/workflows/%s/dispatches' % (repo, SETUP), token,
                 {'ref': BRANCH, 'inputs': {'machines': MACHINES}})
    except (urllib.error.URLError, TimeoutError, OSError, KeyError, ValueError) as fault:
        print('::notice::tenth: GitHub did not answer (%s): no setup asked this push' % fault)
        return 0
    print('::notice::tenth: %d pushes to %s since setup ran, asked each %d: %s' % (
        since, BRANCH, EVERY, 'setup.yml asked for %s' % MACHINES if asked else 'none asked'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
