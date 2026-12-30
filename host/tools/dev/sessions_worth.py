#!/usr/bin/env python3
"""What the words and the hooks did in this machine's sessions: a rule a row, by what held it then.

    python -X utf8 host/tools/dev/sessions_worth.py              # every session of this tree and its worktrees
    python -X utf8 host/tools/dev/sessions_worth.py --logs DIR   # those logged under DIR instead

An agent's session is kept on this machine as a log, a row a line, in a folder named by the tree's path
(`~/.claude/projects`); the logs are read here and nothing leaves the machine. A rule of CLAUDE.md a row, each of its
rows counted by what held the rule as the row was written - before its words stood in CLAUDE.md, while they stood
there alone, and while its hook stood in `.claude/settings.json` (git tells each):

    the state's line      of the answers that ended a turn, those that open on a state (`state_header.OPENS`), and the
                          answers the Stop hook sent back
    a suite on the relay  the commands that asked a suite straight (`relay_first.SUITE_RE`), those of them the hook
                          refused, and the commands that named the relay
    found by its words    `docs/structure.py --find` asked, beside the searches by a pattern (the Grep tool, grep, rg)
    python -X utf8        the python calls that said it, of all

docs/findings/agent_text.md has what the counts came to.
"""
import argparse
import collections
import datetime
import glob
import json
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import relay_first, state_header

#: Where the sessions' logs lie, a folder a tree; the page of the words and the hooks' settings; what holds a rule, in turn.
LOGS, WORDS, SETTINGS = os.path.join('~', '.claude', 'projects'), state_header.TOLD, '.claude/settings.json'
PHASES = ('before the words', 'the words alone', 'with its hook')
#: The rules counted: what of each stands in CLAUDE.md, and the hook that holds it, None for none.
RULES = (("the state's line", '[STATE', 'state_header.py'), ('a suite on the relay', 'run_tests.py', 'relay_first.py'),
         ('found by its words', 'structure.py --find', None), ('python -X utf8', 'python -X utf8', None))
#: A command's words: a search by a pattern, the tree's own finder, an interpreter, the flag CLAUDE.md asks of one.
_SEARCH, _FIND = re.compile(r'(?:^|[\s;&|(])(?:grep|rg)\s'), re.compile(r'structure\.py\s+--find\b')
_PYTHON, _UTF8 = re.compile(r'(?:^|[\s;&|(\\/])(?:py|python[\d.]*)(?:\.exe)?\s'), re.compile(r'-X\s+utf8\b')
#: The tools that run a command, and the one that searches by a pattern.
SHELLS, GREP = ('Bash', 'PowerShell'), 'Grep'
#: How a hook's row begins in a log, and enough of each hook's own words to know it by.
SENT, REFUSED = 'Stop hook feedback', 'PreToolUse:'
_SENT, _REFUSED = state_header.REASON.split('%s')[0], relay_first.REASON.split(',')[0]


def main_tree(root=REPO):
    """The tree `root` is a worktree of, itself where it is none: the one the sessions' folders are named by."""
    common = subprocess.run(['git', '-C', root, 'rev-parse', '--path-format=absolute', '--git-common-dir'],
                            capture_output=True, text=True, encoding='utf-8', errors='replace').stdout.strip()
    return os.path.dirname(common) if common else root


def folders(root):
    """The folders that hold the logs of `root`'s sessions and of its worktrees': named by the path, each mark a dash."""
    key = re.sub(r'[^A-Za-z0-9]', '-', os.path.abspath(root)).lower()
    return sorted(path for path in glob.glob(os.path.join(os.path.expanduser(LOGS), '*'))
                  if os.path.basename(path).lower().startswith(key))


def stood(path, mark, root=REPO):
    """[(when, whether `mark` stood in `path`)] of each commit that wrote `path`, the oldest first: by git."""
    def git(*args):
        return subprocess.run(['git', '-C', root] + list(args), capture_output=True, text=True, encoding='utf-8',
                              errors='replace').stdout
    commits = [line.split() for line in git('log', '--reverse', '--format=%H %aI', '--', path).splitlines()]
    return [(datetime.datetime.fromisoformat(when), mark in git('show', '%s:%s' % (commit, path))) for commit, when in commits]


def phase(at, words, hook):
    """What held a rule at `at`: its `hook` where that stood (`stood`'s rows), else its `words`, else nothing."""
    def held(rows):
        return next((on for when, on in reversed(rows) if when <= at), False)
    return PHASES[2 if held(hook) else 1 if held(words) else 0]


def _results(content):
    """The words of each tool's result among a row's `content`."""
    for part in content if isinstance(content, list) else []:
        inner = part.get('content') if isinstance(part, dict) and part.get('type') == 'tool_result' else None
        if isinstance(inner, list):
            inner = ''.join(str(piece.get('text', '')) for piece in inner if isinstance(piece, dict))
        if isinstance(inner, str):
            yield inner


def _command(got, text):
    """A command's counts into `got`."""
    straight = bool(relay_first.SUITE_RE.search(text)) and not relay_first.RELAYED_RE.search(text)
    got['a suite on the relay', 'asked straight'] += straight
    got['a suite on the relay', 'named the relay'] += bool(relay_first.RELAYED_RE.search(text))
    got['found by its words', 'asked --find'] += bool(_FIND.search(text))
    got['found by its words', 'searched by a pattern'] += bool(_SEARCH.search(text))
    python = bool(_PYTHON.search(text))
    got['python -X utf8', 'python calls'] += python
    got['python -X utf8', 'said it'] += python and bool(_UTF8.search(text))


def _answer(got, message):
    """An answer's row counted into `got`: its words where it ends a turn, each command and search it asks."""
    content = message.get('content')
    parts = [part for part in content if isinstance(part, dict)] if isinstance(content, list) else []
    words = next((part.get('text', '') for part in parts if part.get('type') == 'text' and part.get('text', '').strip()), '')
    if words and message.get('stop_reason') == 'end_turn':
        got["the state's line", 'ended a turn'] += 1
        got["the state's line", 'opened on a state'] += bool(state_header.OPENS.match(words))
    for part in parts:
        if part.get('type') != 'tool_use':
            continue
        got['found by its words', 'searched by a pattern'] += part.get('name') == GREP
        if part.get('name') in SHELLS:
            _command(got, str((part.get('input') or {}).get('command') or ''))


def _row(got, row):
    """A log's row counted into `got`, {(rule, what): how many}: a hook's own row, or an answer's."""
    message = row.get('message') or {}
    content = message.get('content')
    if row.get('type') == 'user':
        got["the state's line", 'sent back'] += isinstance(content, str) and content.startswith(SENT) and _SENT in content
        got['a suite on the relay', 'refused'] += sum(said.startswith(REFUSED) and _REFUSED in said for said in _results(content))
    if row.get('type') == 'assistant':
        _answer(got, message)


def counted(paths, held):
    """{phase: {(rule, what): how many}} of the logs at `paths`: a row counted to each rule's phase as the row was
    written, `held` {rule: (its words' rows, its hook's rows)} (`stood`)."""
    out = {name: collections.Counter() for name in PHASES}
    for path in paths:
        with open(path, encoding='utf-8', errors='replace') as f:
            for line in f:
                try:
                    row = json.loads(line)
                    at = datetime.datetime.fromisoformat(str(row.get('timestamp')).replace('Z', '+00:00'))
                except ValueError:
                    continue
                got = collections.Counter()
                _row(got, row)
                for (rule, what), n in got.items():
                    out[phase(at, *held[rule])][rule, what] += n
    return out


def told(got):
    """The lines of a count: a rule, then a line a phase that saw any of it."""
    lines = []
    for rule, _words, _hook in RULES:
        lines.append(rule)
        whats = sorted({what for name in PHASES for r, what in got[name] if r == rule})
        lines += ['    %-18s %s' % (name, ', '.join('%d %s' % (got[name][rule, what], what) for what in whats))
                  for name in PHASES if any(got[name][rule, what] for what in whats)]
    return lines


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--logs', nargs='+', help='folders of logs read in place of this tree\'s own')
    args = p.parse_args(argv)
    paths = [path for folder in (args.logs or folders(main_tree())) for path in sorted(glob.glob(os.path.join(folder, '*.jsonl')))]
    held = {rule: (stood(WORDS, words), stood(SETTINGS, hook) if hook else []) for rule, words, hook in RULES}
    print('%d sessions read' % len(paths))
    for line in told(counted(paths, held)):
        print(line)
    return 0


if __name__ == '__main__':
    sys.exit(main())
