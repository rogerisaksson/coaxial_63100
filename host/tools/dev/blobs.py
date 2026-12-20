"""What a rule reads of each of git's blobs, the index's and a commit's, kept between commits.

    from tools.dev import blobs
    now, was = blobs.listed(None, ('.py',)), blobs.listed('HEAD', ('.py',))     # {path: blob id}, the index's and HEAD's
    held = blobs.texts(now.values())                                            # {blob id: text}, git asked once
    got = blobs.read('hot_numpy', [__file__], fn, [now, was])                   # [{path: fn(path, text)} a tree]
    more = blobs.grown({'a': 2}, [{'a': 1}])                                    # {'a': 1}: what a commit adds, net

A rule that judges what a commit adds reads two whole trees: all but the files changed are the same blobs, so each
(path, blob) is read once and kept by the rule's own source - a rule rewritten reads anew - under the .cache/ of the
checkout all the repository's worktrees share: a blob reads the same in each.
"""
import contextlib
import hashlib
import json
import os
import subprocess
import threading

from tools import REPO


def _git(*args, given=None):
    return subprocess.run(['git', *args], cwd=REPO, capture_output=True, input=given)


def git(*args):
    """What git says to `args`, its text."""
    return _git(*args).stdout.decode('utf-8', 'replace')


def listed(ref, ends, under='host'):
    """{path: blob id} of the files under `under` ending in one of `ends`: commit `ref`'s, the index's where None;
    {} where there is no such commit."""
    done = _git('ls-files', '-s', '-z', '--', under) if ref is None else _git('ls-tree', '-r', '-z', ref, '--', under)
    rows = [row.split('\t', 1) for row in done.stdout.decode('utf-8').split('\0') if row]
    return {path: told.split()[1 if ref is None else 2] for told, path in rows if path.endswith(ends)}


def texts(ids):
    """{blob id: text} of `ids`, read off git in one pass."""
    ids = sorted(set(ids))
    held, at, found = _git('cat-file', '--batch', given=''.join(i + '\n' for i in ids).encode('ascii')).stdout, 0, {}
    for i in ids:
        end = held.index(b'\n', at)                                               # '<blob> blob <size>'
        size = int(held[at:end].split()[2])
        found[i] = held[end + 1:end + 1 + size].decode('utf-8', 'replace')
        at = end + size + 2
    return found


def _shared():
    """The .cache/ beside the .git every worktree of this repository shares; this tree's own where git tells none."""
    top = git('rev-parse', '--path-format=absolute', '--git-common-dir').strip()
    return os.path.join(os.path.dirname(top) if top else REPO, '.cache')


def read(name, sources, fn, trees):
    """[{path: fn(path, text)}] of each of `trees` (`listed`): what `fn` made of a (path, blob) before taken from
    <name>/ of `_shared`, kept by the digest of `sources`, the files `fn` is written in. `fn` gives what JSON holds."""
    told = hashlib.sha256()
    for source in sources:
        with open(source, 'rb') as f:
            told.update(f.read())
    kept = os.path.join(_shared(), name, told.hexdigest() + '.json')
    try:
        with open(kept, encoding='utf-8') as f:
            known = json.load(f)
    except (OSError, ValueError):
        known = {}
    wanted = {'%s %s' % (blob, path): (path, blob) for tree in trees for path, blob in tree.items()}
    missed = {key: told for key, told in wanted.items() if key not in known}
    if missed:
        held = texts(blob for _path, blob in missed.values())
        known = {key: known[key] for key in wanted if key in known}
        known.update({key: json.loads(json.dumps(fn(path, held[blob]))) for key, (path, blob) in missed.items()})
        os.makedirs(os.path.dirname(kept), exist_ok=True)
        laid = '%s.%d.%d' % (kept, os.getpid(), threading.get_ident())     # two rules of one commit read side by side
        try:
            with open(laid, 'w', encoding='utf-8') as f:
                json.dump(known, f)
            os.replace(laid, kept)
        except PermissionError:                # another worktree's hook holds it open this moment: read anew the next time
            with contextlib.suppress(OSError):
                os.remove(laid)
    return [{path: known['%s %s' % (blob, path)] for path, blob in tree.items()} for tree in trees]


def grown(now, before):
    """{key: how many more} of the counts `now` holds over each of `before` (the parents', the first the one stood on):
    {} where as many went from the first, so what is moved or swapped for another is no growth."""
    more = {key: n - max(was.get(key, 0) for was in before) for key, n in now.items()}
    more = {key: n for key, n in more.items() if n > 0}
    gone = sum(max(0, n - now.get(key, 0)) for key, n in before[0].items())
    return more if sum(more.values()) > gone else {}


def parents():
    """What the next commit is judged against: HEAD, and the branch a merge under way brings in."""
    merging = _git('rev-parse', '-q', '--verify', 'MERGE_HEAD').stdout.decode('ascii').strip()
    return ['HEAD'] + [merging] * bool(merging)
