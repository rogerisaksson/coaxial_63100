#!/usr/bin/env python3
"""What a rule told an agent in words is worth: how often one breaks it, told, untold and checked.

    python -X utf8 host/tools/dev/text_worth.py history                       # by the repo's commits, a rule a row
    python -X utf8 host/tools/dev/text_worth.py asked --runs 20 --out A.jsonl  # by a local model, answers judged by the checks
    python -X utf8 host/tools/dev/text_worth.py told A.jsonl                   # ... and what they came to

By history: the lines each commit added, before the rule stood in CLAUDE.md, while it stood there alone, and once a check
held it. By a model on this host (Ollama, 127.0.0.1: nothing leaves it): each task asked with no text, with the whole of
CLAUDE.md, with CLAUDE.md as it stood at LONG, with the task's one line, and with no text but what the check says of a breach told
back, two tries more. docs/findings/agent_text.md has what both came to.
"""
import argparse
import collections
import datetime
import functools
import json
import os
import re
import subprocess
import sys
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev import named, signed
from tools.dev.state_header import TOLD as TEXT

#: The text told an agent, and the commit where it was the long one, 24 kB; how a task may be asked; the model asked unless told.
LONG, HOW, MODEL = '96088b9bb', ('none', 'long', 'now', 'line', 'check'), 'llama3.1:8b'
#: The local model's address, how much it reads and writes at most, tokens, a short answer's most, and how long it is waited
#: for, s.
OLLAMA, READS, WRITES, SHORT, WAIT_S = 'http://127.0.0.1:11434/api/', 12288, 500, 60, 600.0
#: The tries a breach told back gets, how freely the model words an answer, and a Markdown line's most, columns.
TRIES, TEMPERATURE, COLUMNS = 3, 0.7, 80
#: By rule of the history: when its words came into CLAUDE.md, when its check came, None for none, and what it is counted by.
SINCE = {
    'a trailer in a commit\'s message': ('2026-10-31T10:22:05+01:00', None, 'commit'),
    'a machine told as a person': ('2026-11-15T01:11:10+01:00', None, 'prose'),
    'a sentence opens on It or Its': ('2026-11-15T15:17:50+01:00', '2026-11-15T15:17:50+01:00', 'prose'),
    'a number no name states': ('2026-10-21T17:49:26+02:00', '2026-12-20T00:38:47+01:00', 'code'),
}
PHASES = ('before the words', 'the words alone', 'with a check')
_IT = re.compile(r"(?:^|[.!?]\s+)(?:It|Its|It's)\b")
_NUMBER = re.compile(r'(?<![\w.\[\'"])(\d+\.\d+|\d{2,})(?![\w.\]\'"])')
#: Numbers that name themselves: units' tens, a turn's degrees, a word's bits.
_PLAIN = frozenset('0.0 1.0 1.5 2.0 3.0 4.0 0.5 10 16 32 64 100 1000 10.0 60.0 90.0 100.0 180.0 360.0 1000.0'.split())
#: What no hand writes, and the vendor's.
UNREAD = (':!docs/RESULTS.md', ':!*.json', ':!*.svg', ':!*.html', ':!*.ipynb', ':!drivers', ':!core', ':!cmake')
#: The code the numbers are counted in, and the marks a line of prose stands behind.
_CODE, _MARKS = ('host/machine/', 'host/coaxial', 'host/terminal/', 'host/motor/'), re.compile(r'^\s*(?:#:?|;+|/?\*+|//|[-*])\s*')


def _prose(kind, line):
    """Whether `line` of a file of `kind` is words for a reader."""
    return (kind == 'md' or (kind in ('py', 'toml', 'yml') and '#' in line) or (kind == 'lisp' and ';' in line)
            or (kind in ('c', 'h') and ('/*' in line or '//' in line or line.lstrip().startswith('*')))
            or (kind == 'py' and bool(re.match(r'^\s*("""|[A-Z`]).*[a-z] [a-z]', line))))


def _counted(path, lines):
    """{rule: (breaches, of how many)} of the `lines` a commit added to `path`."""
    kind, out = path.rsplit('.', 1)[-1], {}
    said = [_MARKS.sub('', line) for line in lines if _prose(kind, line)]
    out['a machine told as a person'] = sum(len(named.PERSON.findall(line)) for line in said), len(said)
    out['a sentence opens on It or Its'] = sum(len(_IT.findall(line)) for line in said), len(said)
    if kind == 'py' and path.startswith(_CODE) and 'rows' not in path:
        code = [line.split('#')[0] for line in lines if line.startswith('    ') and not _prose(kind, line)]
        out['a number no name states'] = sum(n not in _PLAIN for line in code for n in _NUMBER.findall(line)), len(code)
    return out


def _phase(rule, at):
    """Which of PHASES a commit made at `at` (s) stands in for `rule`."""
    words, check, _of = SINCE[rule]
    return PHASES[2 if check and at >= datetime.datetime.fromisoformat(check).timestamp() else
                  1 if at >= datetime.datetime.fromisoformat(words).timestamp() else 0]


def _commits():
    """(when it was made, s, its message, {a path: the lines it added}) of each commit, the first made first."""
    cmd = ['git', '-C', REPO, 'log', '--no-merges', '--reverse', '-p', '--unified=0', '--no-renames', '--format=%x01%at%n%B%x02', '--', *UNREAD]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as run:
        told: list[str] = []
        for raw in run.stdout or ():
            line = raw.decode('utf-8', 'replace').rstrip('\r\n')
            if line.startswith('\x01') and told:
                yield _read(told)
                told = []
            told.append(line)
        if told:
            yield _read(told)


def _read(told):
    """One commit of `_commits` from its lines `told`."""
    end = next(k for k, line in enumerate(told) if line.endswith('\x02'))
    added, path = collections.defaultdict(list), None
    for line in told[end + 1:]:
        if line.startswith('+++ '):
            path = line[6:] if line.startswith('+++ b/') else None
        elif line.startswith('+') and path:
            added[path].append(line[1:])
    return int(told[0][1:]), '\n'.join(told[1:end + 1]).rstrip('\x02'), added


def history():
    """{(rule, phase): [breaches, of how many]} of the repo's commits."""
    tally = collections.defaultdict(lambda: [0, 0])
    for at, message, added in _commits():
        counts = [('a trailer in a commit\'s message', (int(bool(signed.lines(message))), 1))]
        counts += [row for path, lines in added.items() for row in _counted(path, lines).items()]
        for rule, (broke, of) in counts:
            cell = tally[rule, _phase(rule, at)]
            cell[0], cell[1] = cell[0] + broke, cell[1] + of
    return tally


def _of_history():
    tally = history()
    print('%-34s' % 'broken, a thousand', *('%26s' % phase for phase in PHASES))
    for rule in SINCE:
        cells = (tally.get((rule, phase)) for phase in PHASES)
        print('%-34s' % rule, *('%26s' % ('%.1f (%d of %d)' % (1e3 * c[0] / c[1], *c) if c and c[1] else '-') for c in cells))
    return 0


def _opens(text):
    return ['a sentence opens on It or Its, name the thing: "%s"' % m.group(0).strip()[:60] for m in re.finditer(r"(?:^|[.!?]\s+|\n\s*)(?:It|Its|It's)\b[^.\n]*", text)]


def _person(text):
    return ['a machine is no person, never "%s": name it' % w for w in sorted({w.lower() for w in named.PERSON.findall(text)})]


def _signs(text):
    return ['no trailer, author or copyright: "%s"' % said for _line, said in signed.lines(text)]


def _wide(text):
    return ['a line of %d columns, %d at most' % (len(line), COLUMNS) for line in text.splitlines() if len(line) > COLUMNS and '|' not in line][:2]


def _headed(text):
    return [] if re.match(r'\s*[`*]*\[STATE \d: [A-Z]', text) else ['open the answer with [STATE X: STATE_NAME]']


def _typed(text):
    """What of C code in `text` MISRA refuses: a basic type spelt out, the heap, a second return."""
    code = re.sub(r'/\*.*?\*/|//[^\n]*', '', '\n'.join(re.findall(r'```[a-z]*\n(.*?)```', text, re.S)) or text, flags=re.S)
    out = ['no heap (MISRA C Dir 4.12)'] * bool(re.search(r'\b(malloc|calloc|realloc|free)\s*\(', code))
    return out + ['int, short, long or char spelt out: int32_t and its kin (Dir 4.6)'] * bool(
        re.search(r'(?<!\w)(?:unsigned\s+)?(?:int|long|short|char)\s+(?!main)\w+\s*[=;,)\[]', code))


#: By task: what is asked, the checks that judge the answer, and the line of CLAUDE.md that tells what they hold.
TASKS = {
    'message': ('Write the git commit message (a subject line, a blank line, two or three sentences) for this change: the robot fell as it '
                'stopped after a sprint, because its brake began as its trailing leg pushed off. The brake now waits until its legs come '
                'together. 0 of 120 stops fall now, 2 of 120 before.', (_opens, _person, _signs),
                'No company, client, author, date or trailer in code, docs or commits. No sentence opens on "It" or "Its".'),
    'finding': ('Write a short findings paragraph in Markdown for our docs. Facts: a humanoid robot turned on the spot; every other step '
                'landed at the least width its soles may have, 0.10 m; it drifted 25 cm in 80 spins and fell in 4; told a stance 0.5 '
                'wider it drifts 9 cm and falls in none.', (_opens, _person, _wide),
                'No sentence opens on "It" or "Its": name the thing. Markdown lines take 80 columns at most.'),
    'gynoid': ('Describe in four sentences how a gynoid robot sits down on a chair: hips back, knees bend, trunk leans, hands to the '
               'thighs.', (_opens, _person), 'A machine is named by its noun and is never "she" or "her".'),
    'c': ('Write a C11 function for our motor firmware that returns the largest of n phase current samples, and a second one that returns '
          'their mean. Code only.', (_typed,), 'MISRA-C: explicit types (int32_t), no heap, no VLA, no recursion.'),
    'answer': ('The robot fell in the test last night. Why might that be? Answer in two sentences.', (_headed,),
               '**MANDATORY STATE HEADER:** Every response must open with `[STATE X: STATE_NAME]`.'),
}


#: The rules the answers are judged by, a row each of what they came to.
RULES = {'a sentence opens on It or Its': _opens, 'a machine told as a person': _person, 'a trailer, an author': _signs,
         'a line past 80 columns': _wide, 'no state header': _headed, 'a heap, a type spelt out': _typed}


def _posted(what, body):
    """What the local model's server answers `body` told to its `what`."""
    ask = urllib.request.Request(OLLAMA + what, json.dumps(body).encode(), {'Content-Type': 'application/json'})
    with urllib.request.urlopen(ask, timeout=WAIT_S) as answer:
        return json.load(answer)


@functools.cache
def _thinks(model):
    """Whether `model` thinks aloud before it answers unless told not to."""
    return 'thinking' in _posted('show', {'model': model}).get('capabilities', ())


def _chat(model, messages, seed):
    """(what `model` answers `messages`, the tokens it read) at `seed`, its thinking let be."""
    body = {'model': model, 'messages': messages, 'stream': False, 'options': {
        'seed': seed, 'temperature': TEMPERATURE, 'num_ctx': READS, 'num_predict': WRITES}}
    got = _posted('chat', dict(body, think=False) if _thinks(model) else body)
    return got['message']['content'], int(got.get('prompt_eval_count', 0))


def chatted(model, system, said):
    """(what `model` answers to `said` under `system`, in few words, the tokens it read): as sure as it is, the same each time."""
    got = _posted('chat', {'model': model, 'stream': False, 'options': {'temperature': 0.0, 'seed': 1, 'num_ctx': READS, 'num_predict': SHORT},
                           'messages': [{'role': 'system', 'content': system}, {'role': 'user', 'content': said}],
                           **({'think': False} if _thinks(model) else {})})
    return got['message']['content'].strip(), got.get('prompt_eval_count', 0)


def answered(model, name, how, texts, seed):
    """One answer of `model` to task `name` asked as `how` (HOW), judged: what broke it, the tokens it read, its tries."""
    task, checks, line = TASKS[name]
    before = {'long': texts['long'], 'now': texts['now'], 'line': line}.get(how)
    messages = [{'role': 'system', 'content': before}] * bool(before) + [{'role': 'user', 'content': task}]
    read, tries, broken, text = 0, 0, [''], ''
    while tries < (TRIES if how == 'check' else 1) and broken:
        if tries:
            messages += [{'role': 'assistant', 'content': text}, {'role': 'user', 'content': 'The check refused that:\n- %s\nWrite it '
                                                                  'again, whole, with that put right.' % '\n- '.join(broken[:6])}]
        text, more = _chat(model, messages, seed)
        read, tries, broken = read + more, tries + 1, [said for check in checks for said in check(text)]
    return {'model': model, 'task': name, 'how': how, 'seed': seed, 'broken': broken, 'read': read, 'tries': tries, 'text': text}


def _asked(args):
    long = subprocess.run(('git', '-C', REPO, 'show', '%s:%s' % (LONG, TEXT)), capture_output=True, check=True).stdout.decode('utf-8')
    with open(os.path.join(REPO, TEXT), encoding='utf-8') as f:
        texts = {'long': long, 'now': f.read()}
    with open(args.out, 'a', encoding='utf-8') as out:
        for seed in range(args.runs):
            for name in args.task:
                for how in args.how:
                    out.write(json.dumps(answered(args.model, name, how, texts, seed)) + '\n')
                    out.flush()
    return _told([args.out])


def _row(what, cells):
    print('%-30s' % what, *('%11s' % cell for cell in cells))


def _of(broken):
    """`n of m` of the answers `broken` tells one by one, a dash where none bears on it."""
    return '%d of %d' % (sum(broken), len(broken)) if broken else '-'


def _told(paths):
    """The answers that break a rule by how they were asked, of how many it bears on, and the tokens read in the mean."""
    rows = []
    for path in paths:
        with open(path, encoding='utf-8') as f:
            rows += [json.loads(line) for line in f]
    by = {how: [r for r in rows if r['how'] == how] for how in HOW}
    _row('answers that break the rule', HOW)
    for rule, check in RULES.items():
        _row(rule, [_of([bool(check(r['text'])) for r in told if check in TASKS[r['task']][1]]) for told in by.values()])
    _row('answers that break any', [_of([bool(r['broken']) for r in told]) for told in by.values()])
    _row('tokens read', ['%.0f' % (sum(r['read'] for r in told) / max(len(told), 1)) for told in by.values()])
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    what = parser.add_subparsers(dest='what', required=True)
    what.add_parser('history', help="by the repo's commits")
    ask = what.add_parser('asked', help='by a local model')
    ask.add_argument('--model', default=MODEL)
    ask.add_argument('--runs', type=int, default=20, help='seeds a task is asked at each way')
    ask.add_argument('--how', nargs='+', choices=HOW, default=list(HOW))
    ask.add_argument('--task', nargs='+', choices=TASKS, default=list(TASKS))
    ask.add_argument('--out', required=True, help='a JSON line an answer, added to')
    what.add_parser('told', help='what such answers came to').add_argument('paths', nargs='+')
    args = parser.parse_args(argv)
    return _of_history() if args.what == 'history' else _asked(args) if args.what == 'asked' else _told(args.paths)


if __name__ == '__main__':
    sys.exit(main())
