"""What one gate of a commit compiled, taken by the next of it (test_spread)."""
import io
import os
import pathlib
import tempfile
import zipfile


def test_a_commit_s_set_is_handed_on(report):
    """`tools.dev.handed`: a commit lands and main's gate runs it again, its branch's cache not main's to read; the set its
    first gate uploaded is taken, and gate.yml uploads each it saves."""
    from tools.dev import handed
    gate = (pathlib.Path(__file__).resolve().parents[2] / '.github' / 'workflows' / 'gate.yml').read_text(encoding='utf-8')

    def of(at, sha='a1', repo=1, expired=False):
        """An artifact as GitHub lists it."""
        return {'expired': expired, 'created_at': at, 'workflow_run': {
            'id': 7, 'head_sha': sha, 'head_repository_id': repo, 'repository_id': 1}}
    given = [of('2026-01-01'), of('2026-01-02'), of('2026-01-03', repo=2), of('2026-01-04', 'b2'), of('2026-01-05', expired=True)]
    with tempfile.TemporaryDirectory() as top, io.BytesIO() as packed:
        with zipfile.ZipFile(packed, 'w') as archive:
            for name in ('wbc_aaaaaaaaaaaa.so', 'wbc_bbbbbbbbbbbb.so'):
                archive.writestr(name, 'handed')
        with open(os.path.join(top, 'wbc_aaaaaaaaaaaa.so'), 'w', encoding='utf-8') as f:
            f.write('here')
        new = handed.laid(packed.getvalue(), top)
        with open(os.path.join(top, 'wbc_aaaaaaaaaaaa.so'), encoding='utf-8') as f:
            left = f.read()
    report.check("this commit's newest set of this repository's own runs is taken, no fork's, no other commit's, none gone; what "
                 'is here is left', handed.newest(given, 'a1') is given[1] and handed.newest(given, 'c3') is None
                 and new == 1 and left == 'here', (handed.newest(given, 'a1'), new, left))
    report.check('gate.yml asks for it in each job with suites and uploads each set it saves, its token let read the runs',
                 gate.count('tools/dev/handed.py "${{ steps.carried.outputs.key }}" "$GITHUB_SHA"') == 2
                 and gate.count('          name: set-${{ steps.') == 3 and '\n  actions: read ' in gate)
