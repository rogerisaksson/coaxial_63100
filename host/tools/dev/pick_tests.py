#!/usr/bin/env python3
"""Which tests a change can have broken, decided by the local model.

The model reads the diff and names three things: the suites, the subjects
inside the big one, and which live section - if any - has to run. The path
map (scope.pick) is the floor: the model adds suites and live sections to
it and takes none away, for SUITES holds a tenth of what there is.

Every way the model can fail lands on the same answer, the map's:

  * ollama not reachable, or the tag not pulled
  * a reply that is not the JSON it was asked for
  * a reply naming no suite this repository has
  * a reply naming every subject, which is the same as naming none

That is the one direction a wrong answer here may fail in: running too much
costs seconds, running too little hides a regression until the next sweep.

    python tools/dev/pick_tests.py                 # against the working tree
    python tools/dev/pick_tests.py --explain       # ...and say why
"""
import argparse
import collections
import json
import os
import subprocess
import sys
from contextlib import suppress

from coaxial_ollama import client as clientmod
from tools.dev.suites import TAGS
from tools.dev.suites_named import (CONFORMANCE, DRIVE_CORE, DRIVE_OBSERVER, LIVE_MODEL, MCP, NATIVE_HEAT,
                                    OLLAMA_BOARD, OLLAMA_BUS, OLLAMA_LANGUAGE, OLLAMA_LINK, OLLAMA_PROMPT,
                                    OLLAMA_RENDER, OLLAMA_REPLY, OLLAMA_RUNNER, OLLAMA_TOOLS, PARITY, SENSORLESS,
                                    SIMULATED, SMART)

# What the model was asked for, once it has answered.
Plan = collections.namedtuple('Plan', 'suites tags live why')

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))   # host/

# How much of the diff the model sees.
DIFF_CHARS = 6000

SUITES = {
    OLLAMA_TOOLS: 'the tool surface: schemas, arguments, which '
                  'tool answers what',
    OLLAMA_RUNNER: 'the plan runner, the sandbox, and the test '
                   'tooling itself',
    SMART: 'which suites a change reaches: the path map and the tiers',
    OLLAMA_PROMPT: 'SYSTEM and the per-turn hints',
    OLLAMA_LINK: 'the serial link: ports, probing, diagnosis',
    OLLAMA_RENDER: 'how a result reaches the screen',
    OLLAMA_BUS: 'nodes, segments, unit ids, broadcast',
    OLLAMA_BOARD: 'the board, its channels, its pins, the AFE',
    OLLAMA_REPLY: 'what an answer means: retypes, nudges',
    OLLAMA_LANGUAGE: 'the session language and its lock',
    MCP: 'the MCP tool surface and what it renders',
    SIMULATED: 'the stand-in board',
    PARITY: 'board against stand-in, every number masked out',
    CONFORMANCE: 'a byte-level Modbus master against the firmware',
    LIVE_MODEL: 'the real local model choosing real tools. Minutes.',
    DRIVE_CORE: 'the control law against a motor model, through '
                'the host gcc',
    DRIVE_OBSERVER: 'the rotor observer against a motor model, through '
                    'the host gcc',
    NATIVE_HEAT: 'the world\'s heat on native: the tour\'s rooms, the rotor demo\'s '
                 'SOA',
    SENSORLESS: 'the design arithmetic and the commissioning '
                'against the stand-in',
}

LIVE_SECTIONS = {
    'tools': 'which tool one question reaches for, asked from a clean history',
    'sequence': 'two questions in a row, history kept',
    'language': 'the session language and its lock',
    'all': 'every live section',
    'none': 'the model does not need to run',
}

ASK = """Which tests can this change have broken?

Suites:
%s

Subjects inside the ollama suites:
%s

Live sections (test_live_model.py only):
%s

Files changed (all of them):
%s

Too many wastes seconds; too few hides a regression, so include one you are
unsure about. JSON only:
{"suites": ["..."], "tags": ["..."], "live": "...", "why": "one sentence"}

Diff (clipped - the file list above is complete, this is not):
%s"""

#: No list longer than what there is to name: llama3.1:8b wrote "tools" till the answer was cut, and half a JSON is none.
SCHEMA = {
    'type': 'object',
    'properties': {
        'suites': {'type': 'array', 'maxItems': len(SUITES),
                   'items': {'type': 'string', 'enum': sorted(SUITES)}},
        'tags': {'type': 'array', 'maxItems': len(TAGS),
                 'items': {'type': 'string', 'enum': sorted(TAGS)}},
        'live': {'type': 'string', 'enum': sorted(LIVE_SECTIONS)},
        'why': {'type': 'string'},
    },
    'required': ['suites', 'tags'],
}


def diff_text(against='HEAD'):
    """The working tree and the last commit, as one patch."""
    parts = []
    for args in (['diff', against], ['diff', '--cached'],
                 ['diff', '%s~1' % against, against]):
        try:
            done = subprocess.run(['git'] + args, cwd=os.path.dirname(ROOT),
                                  capture_output=True, text=True,
                                  encoding='utf-8', errors='replace',
                                  timeout=30)
        except (OSError, subprocess.SubprocessError):
            continue
        # `or ''`: measured None here, from a git invocation that returned 0
        # with nothing captured.
        if done.returncode == 0 and (done.stdout or '').strip():
            parts.append(done.stdout)
    return '\n'.join(parts)


def changed(against='HEAD'):
    """Every path the diff touches, names only."""
    seen = []
    for args in (['diff', '--name-only', against],
                 ['diff', '--name-only', '--cached'],
                 ['diff', '--name-only', '%s~1' % against, against]):
        try:
            done = subprocess.run(['git'] + args, cwd=os.path.dirname(ROOT),
                                  capture_output=True, text=True,
                                  encoding='utf-8', errors='replace',
                                  timeout=30)
        except (OSError, subprocess.SubprocessError):
            continue
        for line in (done.stdout or '').splitlines():
            if line.strip() and line.strip() not in seen:
                seen.append(line.strip())
    return seen


def clip(text, limit=DIFF_CHARS):
    """The head of the diff, plus a line saying what was left out."""
    if len(text) <= limit:
        return text
    return (text[:limit] + '\n[... %d more characters of diff]'
            % (len(text) - limit))


def _asked(reply):
    """(the suites, the subjects, the live section, why) the JSON `reply` names; None where it is none."""
    try:
        got = json.loads(reply)
        return ([str(x).strip() for x in got.get('suites') or []], [str(t).strip().lower() for t in got.get('tags') or []],
                str(got.get('live') or 'none').strip().lower(), str(got.get('why') or '').strip())
    except (ValueError, AttributeError, TypeError):
        return None


def parse(reply, catalogue=None):
    """A Plan, or (None, reason) when the reply told us nothing usable."""
    catalogue = set(TAGS if catalogue is None else catalogue)
    asked = _asked(reply)
    if asked is None:
        return None, 'the reply was not the JSON it was asked for'
    suites, wanted, live, why = asked
    files = [name for name in SUITES if name in suites]
    if not files:
        return None, ('named no suite this repository has (%s)'
                      % (', '.join(suites) or 'nothing at all'))
    tags = sorted(catalogue & set(wanted))
    if set(tags) == catalogue:
        tags = []                 # every subject is the same as no narrowing
    if live not in LIVE_SECTIONS:
        live = 'all'
    dropped = [t for t in wanted if t not in catalogue]
    dropped += [x for x in suites if x not in SUITES]
    if dropped:
        why = ((why + ' ' if why else '')
               + '[dropped: %s]' % ', '.join(sorted(dropped)))
    return Plan(files, tags, live, why), why


def _catalogue(entries, width=18):
    return '\n'.join('  %-*s %s' % (width, name, entries[name])
                     for name in sorted(entries))


def pick(model=clientmod.MODEL, against='HEAD', keep_alive='30m'):
    """(Plan, why). Plan is None when the model told us nothing usable."""
    patch = diff_text(against)
    if not patch.strip():
        return None, 'nothing has changed'

    # The file list in full, beside a clipped diff.
    catalogue = (_catalogue(SUITES), _catalogue(TAGS, 9),
                 _catalogue(LIVE_SECTIONS, 9),
                 '\n'.join('  ' + name for name in changed(against)),
                 clip(patch))
    try:
        client = clientmod.Ollama(model, keep_alive=keep_alive, fmt=SCHEMA,
                                  think=False, num_predict=400)
        client.model = client.require_model()
        message = client.chat([{'role': 'user',
                                'content': ASK % catalogue}])
    except clientmod.FAULTS as exc:
        return None, 'could not ask %s: %s' % (model, exc)
    return parse((message.get('content') or '').strip())


def release(tag):
    """Hand the card back, unless the caller said it is about to be used."""
    with suppress(Exception):
        clientmod.Ollama(tag).unload()


def _explained(args, why):
    """The reason, on stderr, when --explain asked for it."""
    if args.explain:
        print('  %s' % why, file=sys.stderr)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--model', default=clientmod.MODEL)
    parser.add_argument('--against', default='HEAD')
    parser.add_argument('--explain', action='store_true',
                        help="print the model's reason as well as its choice")
    parser.add_argument('--keep', action='store_true',
                        help='leave the model on the card. Only when the '
                             'suites are about to run and would reload it')
    args = parser.parse_args(argv)

    try:
        plan, why = pick(args.model, args.against)
    finally:
        if not args.keep:
            release(args.model)
    if plan is None:
        print('all')
        _explained(args, '%s - running everything' % why)
        return 0
    print('suites: %s' % ' '.join(plan.suites))
    print('tags:   %s' % (','.join(plan.tags) or 'all'))
    print('live:   %s' % plan.live)
    _explained(args, plan.why or 'no reason given')
    return 0


if __name__ == '__main__':
    sys.exit(main())
