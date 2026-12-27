#!/usr/bin/env python3
"""What a page is worth to one who has to answer: 24 questions asked with it and without.

    python -X utf8 host/tools/dev/pages_worth.py asked --out A.jsonl [--part K/N] [--kind found]   # by a local model
    python -X utf8 host/tools/dev/pages_worth.py told A.jsonl                                      # what the answers came to
    python -X utf8 host/tools/dev/pages_worth.py held                                              # with no model: is it there to read

Each question is asked with nothing, with the whole page that holds its answer as the page stood at AT, and with what a tool or
the code says (`docs/structure.py --find`, a grep of the header): the answers judged by a pattern, the tokens read counted.
The model runs on this host (Ollama, 127.0.0.1): nothing leaves it. docs/findings/agent_text.md has what it came to.
"""
import argparse
import collections
import json
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.dev.text_worth import MODEL, chatted

#: The commit whose pages are asked: before the architecture's rows a module says itself were dropped.
AT = '995c1aa22'
#: The lines of a grep told; how an answer is worded, and what a model that knows none says first.
GREPPED, SYSTEM = 40, 'You answer questions about a code base. Answer in one short line. If you do not know, say: unknown.'
WAYS, NONE, FINDS = ('nothing', 'the page', 'the tool'), SYSTEM.rsplit(' ', 1)[1].rstrip('.'), 'docs/structure.py'
PROCESS, SOLVERS, WIRE = 'docs/architecture/process.md', 'docs/architecture/solvers.md', 'docs/PROTOCOL.md'
#: By kind - where a thing is, what a wire's number is, what was measured -: (the question, the answer's pattern, the page that
#: holds it, the words a tool is asked or the pattern the code is grepped by).
ASKED = {
    'where': (
        ('Which module captures a robot session and restores it bit for bit?', r'checkpoint', PROCESS, 'session captured restored bit for bit'),
        ('Which module swaps a C core or an engram into a live session after a dry run?', r'hotswap', PROCESS, 'swap core live session dry run'),
        ("Which module decodes the commands the robot's worker hears?", r'worker_heard', PROCESS, 'worker commands heard decoded'),
        ("Which module shrinks the whole-body step's answer to fit within the drives' clamps?", r'shrunk', SOLVERS,
         'step answer within drives shrunk clamps'),
        ("Which module solves the robot's step in closed chains?", r'\bchain', SOLVERS, 'step closed chains'),
        ("Which module fits the robot's base parameters by Huber's estimate?", r'sysid_fit', PROCESS, 'base parameters Huber estimate fit identification'),
        ('Which top-level folder fits a pose to weighted points with a Gauss-Newton step?', r'\bse3\b', SOLVERS, 'pose weighted points Gauss-Newton step'),
        ("Which module gives a wave-drive gearbox's compliance, shock and drag?", r'drivetrain|gearbox', SOLVERS, 'wave drive gearbox compliance shock drag'),
    ),
    'spec': (
        ('On device GATE_DRIVERS, which op number states the lease?', r'\b11U?\b', WIRE, 'GATEDRIVERS_OP_'),
        ('On device GATE_DRIVERS, which op number clears the break latch?', r'\b5U?\b', WIRE, 'GATEDRIVERS_OP_'),
        ('On device GATE_DRIVERS, which op number moves the sample trigger?', r'\b4U?\b', WIRE, 'GATEDRIVERS_OP_'),
        ('On device DRIVE, which op number sets the mode?', r'\b1U?\b', WIRE, 'DRIVE_OP_'),
        ('On device DRIVE, which op number reads the observers?', r'\b14U?\b', WIRE, 'DRIVE_OP_'),
        ('On device THERMAL, which op number grants war emergency power (WEP)?', r'\b14U?\b', WIRE, 'THERMAL_OP_'),
        ('On device CTRL, which op number turns the loop on or off?', r'\b5U?\b', WIRE, 'CTRL_OP_'),
        ('On device DAQ, which op number starts the task?', r'\b2U?\b', WIRE, 'DAQ_OP_'),
    ),
    'found': (
        ('Unaware ice, 13 laid wobbles: with the floors alone, how many held?', r'\b(6|six)\b', 'docs/findings/grip.md', 'unaware ice wobbles floors alone held'),
        ('The stride leap said after 1.8-2.3 s of walking: how many of the 24 stood?', r'\b17\b', 'docs/findings/leap.md', 'stride leap walking stand how many'),
        ('From 130 us a call, how many us did a MuJoCo call traced to C take?', r'\b32\b', 'docs/findings/compiler.md', 'MuJoCo call traced C us a call'),
        ("On 2 cores beside 6 busy loops, how often did the quad's take-off trip before the stand-ins were told the seconds?", r'6 of 6|six of six|all (6|six)',
         'docs/findings/host.md', 'quad take-off tripped busy loops stand-ins seconds'),
        ('With the emulator at 475 MIPS, how long did the 257-byte ADU take to be answered, s of wall time?', r'0\.59', 'docs/findings/emulation.md',
         'emulator MIPS 257-byte ADU answered wall'),
        ('What hip torque does the thermal envelope hold indefinitely, N m?', r'73\.7', 'docs/findings/drives.md', 'hip torque envelope holds indefinitely'),
        ("The suite's rise from the low chair: how many of 3 fell?", r'3 of 3|all (3|three)|three of three|\b3\b', 'docs/findings/hitch.md',
         'rise low chair falls lean strikes seat'),
        ('What laminate heat capacity, J/K, was fitted to both cooldowns?', r'\b21\b', 'docs/findings/thermal.md', 'laminate capacity fitted cooldowns J/K'),
    ),
}


def _ran(*cmd):
    return subprocess.run(cmd, cwd=REPO, capture_output=True, text=True, encoding='utf-8', errors='replace', check=False).stdout


def text(way, kind, page, words):
    """What one who asks reads by `way`."""
    if way == 'the page':
        return _ran('git', 'show', '%s:%s' % (AT, page))
    if way == 'nothing':
        return ''
    if kind == 'spec':
        return '\n'.join(_ran('git', 'grep', '-nE', '#define %s' % words, '--', 'comms/inc').splitlines()[:GREPPED])
    return _ran(sys.executable, '-X', 'utf8', FINDS, '--find', *words.split())


def rows(kinds=tuple(ASKED)):
    """[(kind, question, the answer's pattern, page, words)] of `kinds`."""
    return [(kind, *row) for kind in kinds for row in ASKED[kind]]


def asked(args):
    """Each question of its part asked `args.model` each way, a line of `args.out` an answer."""
    k, n = (int(v) for v in args.part.split('/'))
    with open(args.out, 'a', encoding='utf-8') as f:
        for kind, question, want, page, words in rows((args.kind,) if args.kind else tuple(ASKED))[k::n]:
            for way in WAYS:
                read = text(way, kind, page, words)
                answer, tokens = chatted(args.model, SYSTEM, ('What is known:\n\n%s\n\n' % read if read else '') + 'Question: ' + question)
                right = bool(re.search(want, answer, re.I)) and not answer.lower().startswith(NONE)
                f.write(json.dumps(dict(kind=kind, way=way, right=right, tokens=tokens, question=question, answer=answer)) + '\n')
                f.flush()
    return 0


def told(args):
    """What the answers of `args.out` came to: by kind and way the right ones and the tokens read, the mean."""
    got = collections.defaultdict(list)
    with open(args.out, encoding='utf-8') as f:
        for row in map(json.loads, f):
            got[row['kind'], row['way']].append(row)
    for (kind, way), all_of in sorted(got.items()):
        print('%-6s %-9s %2d of %2d right, %5.0f tokens read' % (kind, way, sum(r['right'] for r in all_of), len(all_of),
                                                                 sum(r['tokens'] for r in all_of) / len(all_of)))
    return 0


def held():
    """{(kind, way): (how many of its questions have their answer among what is read, of how many, the characters read)}."""
    out = {}
    for kind in ASKED:
        for way in WAYS[1:]:
            read = [(want, text(way, kind, page, words)) for _kind, _question, want, page, words in rows((kind,))]
            out[kind, way] = sum(bool(re.search(want, said, re.I)) for want, said in read), len(read), sum(len(said) for _w, said in read)
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('what', choices=('asked', 'told', 'held'))
    parser.add_argument('out_at', nargs='?', help="told: the answers' file")
    parser.add_argument('--out', help='asked: the file the answers go to')
    parser.add_argument('--model', default=MODEL)
    parser.add_argument('--part', default='0/1', metavar='K/N', help='every Nth question from the Kth')
    parser.add_argument('--kind', choices=tuple(ASKED))
    args = parser.parse_args(argv)
    args.out = args.out or args.out_at
    if args.what == 'held':
        for (kind, way), (right, of, read) in held().items():
            print('%-6s %-9s %d of %d answers there, %6.0f characters read a question' % (kind, way, right, of, read / of))
        return 0
    if not args.out:
        parser.error('%s needs a file' % args.what)
    return {'asked': asked, 'told': told}[args.what](args)


if __name__ == '__main__':
    sys.exit(main())
