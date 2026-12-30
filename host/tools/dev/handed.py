#!/usr/bin/env python3
"""What the gate that ran this very commit compiled, for the next gate of it.

    python3 tools/dev/handed.py KEY SHA OUT     # what a run of SHA kept for machines of KEY (carried.py key) laid in OUT

A commit is gated on its branch, then lands, and main's gate runs it again: GitHub shows a run the caches of its own branch and
of main alone, so what the first had compiled the second compiled too. Each run that keeps its builds uploads each machine
kind's set (gate.yml, SET); here the newest of this commit's, of this repository's own runs, is taken - a fork's runs lie in the
same list - and a file OUT holds is left. None there, or GitHub not answering, is said and no fault: it is built. Standard
library alone.
"""
import io
import os
import sys
import urllib.parse
import zipfile

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import github  # noqa: E402

#: What a set is uploaded as, its machines' key after it.
SET = 'set-'


def newest(artifacts, sha):
    """The newest of GitHub's `artifacts` a run of this repository's own uploaded for the commit `sha`, still there; None."""
    ours = [a for a in artifacts if not a['expired'] and a['workflow_run']['head_sha'] == sha
            and a['workflow_run']['head_repository_id'] == a['workflow_run']['repository_id']]
    return max(ours, key=lambda a: a['created_at'], default=None)


def laid(packed, out):
    """The files of the archive `packed`, bytes, laid in the folder `out`, one there already left: how many."""
    with zipfile.ZipFile(io.BytesIO(packed)) as archive:
        new = [name for name in archive.namelist() if not os.path.exists(os.path.join(out, name))]
        archive.extractall(out, new)
    return len(new)


def main(argv=None):
    key, sha, out = sys.argv[1:] if argv is None else argv
    token, repository = os.environ.get('GH_TOKEN', ''), os.environ.get('GITHUB_REPOSITORY', '')
    asked = '/repos/%s/actions/artifacts?per_page=%d&name=%s' % (repository, github.PER_PAGE, urllib.parse.quote(SET + key))
    try:
        found = newest(github.asked('GET', asked, token)['artifacts'], sha)
        said = ('no run of %s kept a set for %s' % (sha[:9], key) if found is None else 'run %d of %s: %d files for %s' % (
            found['workflow_run']['id'], sha[:9],
            laid(github.data('/repos/%s/actions/artifacts/%d/zip' % (repository, found['id']), token), out), key))
    except (*github.UNANSWERED, zipfile.BadZipFile) as fault:
        said = 'GitHub gave no set: %s' % fault
    print('handed: ' + said, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
