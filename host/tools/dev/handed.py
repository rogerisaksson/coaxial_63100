#!/usr/bin/env python3
"""What an earlier gate compiled, for the next one.

    python3 tools/dev/handed.py KEY SHA OUT     # what a run of SHA, else the newest, kept for machines of KEY (carried.py key), in OUT

A commit is gated on its branch, then lands, and main's gate runs it again: GitHub shows a run the caches of its own branch and
of main alone, so what the first had compiled the second compiled too. Each gate uploads each machine kind's set (gate.yml,
SET); here this commit's newest is taken, else the newest of any: a library is named by its code, its flags and its compiler,
so one of another commit's is as good or lies unread. Of this repository's own runs - a fork's lie in the same list -, and a
file OUT holds is left. None there, or GitHub not answering, is said and no fault: it is built. Standard library alone.
"""
import calendar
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
    """Of GitHub's `artifacts` a run of this repository's own uploaded, still there, the commit `sha`'s newest, else the newest; None."""
    ours = [a for a in artifacts if not a['expired'] and a['workflow_run']        # none: its run is being deleted
            and a['workflow_run']['head_repository_id'] == a['workflow_run']['repository_id']]
    return max(ours, key=lambda a: (a['workflow_run']['head_sha'] == sha, a['created_at']), default=None)


def laid(packed, out):
    """The files of the archive `packed`, bytes, laid in the folder `out`, one there already left: how many. Each with the time it
    was last used (`kept_libs.used`), a runner's clock's: laid as new, one no gate asks for would never go for room."""
    with zipfile.ZipFile(io.BytesIO(packed)) as archive:
        new = [each for each in archive.infolist() if not os.path.exists(os.path.join(out, each.filename))]
        for each in new:
            at = calendar.timegm((*each.date_time, 0, 0, 0))
            os.utime(archive.extract(each, out), (at, at))
    return len(new)


def main(argv=None):
    key, sha, out = sys.argv[1:] if argv is None else argv
    token, repository = os.environ.get('GH_TOKEN', ''), os.environ.get('GITHUB_REPOSITORY', '')
    asked = '/repos/%s/actions/artifacts?per_page=%d&name=%s' % (repository, github.PER_PAGE, urllib.parse.quote(SET + key))
    try:
        found = newest(github.asked('GET', asked, token)['artifacts'], sha)
        said = ('no run kept a set for %s' % key if found is None else 'run %d of %s: %d files for %s' % (
            found['workflow_run']['id'], found['workflow_run']['head_sha'][:9],
            laid(github.data('/repos/%s/actions/artifacts/%d/zip' % (repository, found['id']), token), out), key))
    except (*github.UNANSWERED, zipfile.BadZipFile) as fault:
        said = 'GitHub gave no set: %s' % fault
    print('handed: ' + said, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
