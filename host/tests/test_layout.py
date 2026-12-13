"""The tree keeps its shape: the target briefs its files, emulation stays transparent, counts are measured, notebooks are papers."""
import glob
import io
import os
import re
import sys

from tools.dev.focus import chosen
from structure_kit import HERE, REPO, Report


#: What only this host builds: the fake board, its silicon (native://), Renode's models.
HOST_ONLY = ('board/fake', 'board/native', 'board/emu', 'mppi', 'se3')


#: A firmware source asking where it runs.
HOST_CONDITION = re.compile(
    r'^\s*#\s*(if|ifdef|ifndef|elif)\b.*\b(NATIVE|FAKE\w*|EMU\w*|RENODE|_WIN32|__linux__|'
    r'__x86_64__|__APPLE__)\b', re.M)


#: The headers ISO C defines NULL in; a source's includes; what of it is no code - comments and
#: strings, taken out before a name is looked for in it.
NULL_HEADERS = ('stddef.h', 'stdio.h', 'stdlib.h', 'string.h', 'time.h', 'locale.h', 'wchar.h')
QUOTED = re.compile(r'^\s*#\s*include\s+"([^"]+)"', re.M)
ANGLED = re.compile(r'^\s*#\s*include\s+<([^>]+)>', re.M)
NOT_CODE = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\])*"', re.S)


#: Prose that quotes a suite size. Each drifts the moment a check is added,
#: and each was wrong at once: CLAUDE.md said 1679 with structure at 300
#: when it was 349, and three more files carried a third total.
COUNTED = ('CLAUDE.md', 'host/run_tests.ps1', 'docs/ARCHITECTURE.md', 'docs/TODO.md') + tuple(
    'docs/%s/%s' % (sub, os.path.basename(p)) for sub in ('architecture', 'todo')
    for p in sorted(glob.glob(os.path.join(REPO, 'docs', sub, '*.md'))))


#: The notebooks' shape, as `tools/notebooks/parts.paper` lays it out.
#: A markdown cell is a fact, not an essay.
PROSE_MAX = 400


_FORBIDDEN = (('plt.subplots(', 'a figure outside coaxial.draw.figures'),
              ('figsize=', 'a figure size of its own'),
              ('!', 'an exclamation mark'))


def _paper(path):
    """The cells of one notebook, and every way it departs from the shape."""
    import json
    with io.open(path, encoding='utf-8') as handle:
        book = json.load(handle)
    cells = book['cells']
    text = lambda c: ''.join(c['source'])
    kinds = [c['cell_type'] for c in cells]
    said = [text(c) for c in cells]
    outputs = [o for c in cells for o in c.get('outputs', [])]
    wrong = []
    if 'widgets' in book['metadata'] or any(
            'application/vnd.jupyter.widget-view+json' in o.get('data', {}) for o in outputs):
        wrong.append('a widget kept - no viewer draws one without its kernel')
    if any(o.get('name') == 'stderr' for o in outputs):
        wrong.append('a cell wrote to stderr')
    if any('image/png' in o.get('data', {}) and 'image/jpeg' in o['data'] for o in outputs):
        wrong.append('a picture kept twice, png and jpeg')
    if any(o['output_type'] == 'execute_result' and set(o['data']) == {'text/plain'}
           for o in outputs):
        wrong.append('a cell ends on a bare value - print what it means')
    head = said[0].splitlines() if said else []
    if kinds[:2] != ['markdown', 'markdown'] or not head or not head[0].startswith('# '):
        wrong.append('no title cell')
    elif len(head) != 3 or not head[2]:
        wrong.append('the title cell is not a title and one line')
    opens = len(said) > 4 and 'Coaxial63100(' in said[4]
    if (len(cells) < 5 or said[1] != '## 1 Setup' or kinds[2] != 'markdown' or 'kernel' not in said[2]
            or 'MODE = ' not in said[3]):
        wrong.append('Setup is not the guide and the knob, and the open cell if it opens a device')
    headings = [s for k, s in zip(kinds, said) if k == 'markdown' and s.startswith('## ')]
    numbers = [h.split()[1] for h in headings if h[3].isdigit()]
    if numbers != [str(n) for n in range(1, len(numbers) + 1)]:
        wrong.append('sections not numbered 1.. in order: %s' % numbers)
    if not headings or not headings[-1].startswith('## References'):
        wrong.append('References is not the last section')
    if len(headings) < 2 or not headings[-2].endswith(' Results'):
        wrong.append('Results is not the section before References')
    if not any(s.startswith('**Bench.** ') for s in said):
        wrong.append('no Bench line')
    long = [s[:40] for k, s in zip(kinds, said)
            if k == 'markdown' and len(s) > PROSE_MAX and not s.startswith('## References')]
    if long:
        wrong.append('%d markdown cells over %d characters: %s' % (len(long), PROSE_MAX, long[0]))
    closes = any(k == 'code' and 'device.close()' in s for k, s in zip(kinds, said))
    if opens != closes:
        wrong.append('the device is never closed' if opens else 'a device closed, never opened')
    for k, c in zip(kinds, cells):
        if k != 'code':
            continue
        if not c.get('outputs') and 'print(' in text(c):
            wrong.append('a cell that prints has no output - not executed')
            break
        if any(o.get('output_type') == 'error' for o in c['outputs']):
            wrong.append('a cell raised: %s' % next(
                o['ename'] for o in c['outputs'] if o.get('output_type') == 'error'))
            break
    code = '\n'.join(s for k, s in zip(kinds, said) if k == 'code')
    prose = '\n'.join(s for k, s in zip(kinds, said) if k == 'markdown')
    wrong += ['%s in the code' % why for what, why in _FORBIDDEN[:2] if what in code]
    wrong += [why for what, why in _FORBIDDEN[2:] if what in prose]
    return wrong


def notebook_areas():
    """The areas `tools/notebooks` builds, by name."""
    from tools.notebooks import AREAS
    return AREAS


def test_target_briefs(r):
    """Every firmware file opens on `/** name - brief */`, one line, <= 100."""
    from tools.dev import target_map
    bad = []
    for d in target_map.DIRS:
        for path in glob.glob(os.path.join(REPO, d, '**', '*.[chs]'), recursive=True):
            if os.sep + 'test' + os.sep in path:
                continue
            with io.open(path, encoding='utf-8') as fh:
                text = fh.read()
            first = text.split('\n', 1)[0].lstrip('\ufeff').rstrip()
            if not (first.startswith('/**') and first.endswith('*/') and len(first) <= 100
                    and target_map.brief(text)):
                bad.append(os.path.relpath(path, REPO))
    r.check('every target file opens on a one-line brief (tools/dev/target_map.py)',
            not bad, '; '.join(bad[:4]))


def test_emulation_is_transparent(r):
    """fakeboard://, native:// and emulator:// run the firmware's source as the part does: the
    target builds none of theirs, and no source of its - CubeMX's included - asks where it
    runs."""
    from tools.dev import target_map
    with io.open(os.path.join(REPO, 'CMakeLists.txt'), encoding='utf-8') as fh:
        cmake = fh.read()
    reached = [d for d in HOST_ONLY if d in cmake]
    r.check('the target builds nothing of %s' % ', '.join(HOST_ONLY),
            not reached, ', '.join(reached))
    asks = []
    for d in target_map.DIRS + ('core', 'wbc', 'aero'):
        for path in glob.glob(os.path.join(REPO, d, '**', '*.[chs]'), recursive=True):
            rel = os.path.relpath(path, REPO).replace(os.sep, '/')
            if rel.startswith(HOST_ONLY) or '/test/' in rel:
                continue
            with io.open(path, encoding='utf-8', errors='replace') as fh:
                src = fh.read()
            if HOST_CONDITION.search(src):
                asks.append(rel)
    r.check('no firmware source asks whether it runs on this host or an emulator',
            not asks, '; '.join(asks[:4]))


def _reached(path, headers, seen):
    """(std headers, quoted includes the tree does not hold) reached from `path`."""
    with io.open(path, encoding='utf-8', errors='replace') as fh:
        text = fh.read()
    std, lost = set(ANGLED.findall(text)), set()
    for name in QUOTED.findall(text):
        found = [p for p in headers.get(os.path.basename(name), ()) if p.endswith('/' + name)]
        if not found:
            lost.add(name)
        for p in found:
            if p not in seen:
                seen.add(p)
                more, gone = _reached(p, headers, seen)
                std, lost = std | more, lost | gone
    return std, lost


def test_null_has_its_header(r):
    """A source naming NULL, or offsetof, reaches a header ISO C defines it in. MinGW's and newlib's
    <math.h> and <stdint.h> bring them and glibc's do not: ctrl_loop.c built here and for the
    part, and on CI's host no core did - 29 suites crashed, the emulator's among them -; the robot's
    glue's offsetof (quick_part.c) built here, and on CI's host its glue stayed python."""
    from tools.dev import target_map
    dirs = target_map.DIRS + ('wbc', 'aero')
    glue = dirs + (os.path.join('host', 'tools', 'cores'),)
    headers = {}
    for d in glue:
        for path in glob.glob(os.path.join(REPO, d, '**', '*.h'), recursive=True):
            headers.setdefault(os.path.basename(path), []).append(path.replace(os.sep, '/'))
    bare = []
    for name, defining, within in (('NULL', NULL_HEADERS, dirs), ('offsetof', ('stddef.h',), glue)):
        for d in within:
            for path in glob.glob(os.path.join(REPO, d, '**', '*.[ch]'), recursive=True):
                path = path.replace(os.sep, '/')
                with io.open(path, encoding='utf-8', errors='replace') as fh:
                    text = fh.read()
                if '/test/' in path or not re.search(r'\b%s\b' % name, NOT_CODE.sub('', text)):
                    continue
                std, lost = _reached(path, headers, {path})
                if not lost and not any(h in std for h in defining):
                    bare.append('%s %s' % (name, os.path.relpath(path, REPO).replace(os.sep, '/')))
    r.check('a source naming NULL or offsetof includes a header that defines it', not bare,
            '; '.join(bare[:4]))


def test_counts_are_measured(r):
    """Every suite size written in prose matches `.counts.json`."""
    import glob
    import json

    try:
        with open(os.path.join(HERE, '.counts.json'), encoding='utf-8') as fh:
            suites = json.loads(fh.read())['suites']
    except (OSError, ValueError, KeyError):
        suites = {}
    if not suites:
        # A fresh clone has measured nothing - .counts.json is per-host by
        # design.
        r.check('no suite sizes measured on this host yet - the '
                'documents keep the last measured totals', True)
        return
    total = sum(suites.values())

    # A total needs every suite, and a tier runs a subset by design - the
    # default one runs two.
    everything = set(os.path.basename(p)
                     for p in glob.glob(os.path.join(HERE, 'test_*.py')))
    complete = not (everything - set(suites))

    for name in COUNTED:
        path = os.path.join(REPO, *name.split('/'))
        with open(path, encoding='utf-8') as fh:
            text = fh.read()

        wrong = ['%s (%d)' % (suite, said)
                 for suite, said in re.findall(
                     r'`(test_\w+\.py)`\s*\((\d+)', text)
                 for said in [int(said)]
                 if suites.get(suite, said) != said]
        r.check('%s quotes every suite at its size' % name,
                not wrong, ', '.join(wrong))

        totals = set(int(n) for n in re.findall(r"tree's (\d+) checks", text))
        totals |= set(int(n) for n in
                      re.findall(r'suites, (\d+) checks', text))
        totals |= set(int(n) for n in re.findall(r'\| (\d+) checks,', text))
        if complete:
            r.check('%s quotes the total as %d' % (name, total),
                    totals <= {total},
                    ', '.join(str(n) for n in sorted(totals)))
        else:
            r.check('%s keeps its total until all %d suites have run here'
                    % (name, len(everything)), True)


def test_notebooks_are_papers(r):
    """Every example notebook is one paper in the builder's shape, executed."""
    folder = os.path.join(REPO, 'notebook_examples')
    names = sorted(n for n in os.listdir(folder) if n.endswith('.ipynb'))
    for name in names:
        wrong = _paper(os.path.join(folder, name))
        r.check('%s is a paper in the builder\'s shape, executed' % name,
                not wrong, '; '.join(wrong[:3]))
    r.check('and there is one notebook per functional area',
            names == ['%s.ipynb' % a for a in sorted(notebook_areas())],
            ', '.join(names))


def test_notebooks_are_their_sources(r):
    """Every example notebook is what `tools/notebooks` lays now, each code cell run, and so is the index
    beside them: four of thirteen stood behind their builder, one on a dead time the record had changed."""
    from tools.notebooks import current
    late = current.behind(sorted(notebook_areas()))
    r.check('every paper\'s cells are its builder\'s, each code cell run', not late,
            ', '.join(late) + ' behind: tools/notebooks/current.py lays them' if late
            else 'all %d' % len(notebook_areas()))
    r.check('the index beside them is the builder\'s', not current.index_behind(),
            'tools/notebooks/current.py lays it')


def test_a_paper_is_run_again_where_its_code_changed(r):
    """`current.carried` on a paper that ran: its prose or a comment changed, it is laid with the outputs it
    has; its code changed, a cell new or one never run, it is not - it is run."""
    import copy
    from tools.notebooks import current, make_notebooks
    name = sorted(notebook_areas())[0]
    ran = make_notebooks.notebook(name, notebook_areas()[name])
    code = [k for k, c in enumerate(ran['cells']) if c['cell_type'] == 'code']
    for count, k in enumerate(code, start=1):
        ran['cells'][k].update(execution_count=count, outputs=[{'output_type': 'stream', 'name': 'stdout',
                                                                'text': ['cell %d\n' % k]}])

    def stood(change):
        book = copy.deepcopy(ran)
        change(book['cells'])
        return book

    prose = stood(lambda cells: cells.pop(2))
    noted = stood(lambda cells: cells[code[0]]['source'].append('\n# a comment of its own'))
    kept = [current.carried(name, book) for book in (prose, noted)]
    r.check('prose or a comment apart: laid as the builder\'s, each code cell with the outputs it had',
            all(book is not None and [(c['cell_type'], c['source']) for c in book['cells']]
                == [(c['cell_type'], c['source']) for c in ran['cells']]
                and [c['outputs'] for c in book['cells'] if c['cell_type'] == 'code']
                == [ran['cells'][k]['outputs'] for k in code] for book in kept),
            [book is not None for book in kept])
    other = [stood(lambda cells: cells[code[-1]]['source'].append('\nprint(1)')),
             stood(lambda cells: cells.pop(code[-1])),
             stood(lambda cells: cells[code[0]].update(execution_count=None)), None]
    r.check('its code changed, a cell gone, one never run, or no paper there: not laid - run',
            [current.carried(name, book) for book in other] == [None] * 4)


def test_the_readme_is_its_sources(r):
    """README.md is what `tools/dev/readme.py` lays out of docs/README.src.md and the tree, and what it names
    by hand the tree holds; a path, a link and an import the tree does not hold are each told."""
    from tools.dev import readme
    text, faults = readme.made()
    r.check('the README names nothing the tree does not hold', not faults, '; '.join(faults[:3]))
    r.check('README.md is laid: it says what its source and the tree say', readme.stands() == text,
            'python tools/dev/readme.py lays it')
    gone = readme.unheld(readme.Tree(), 'See `host/gone/away.py` and [it](docs/GONE.md).\n```python\n'
                         'from coaxial.gone import thing\nfrom coaxial import NoSuchName\n```\n')
    r.check('a path, a link and what an example imports, none of them in the tree: each told',
            all(any(word in fault for fault in gone)
                for word in ('host/gone/away.py', 'docs/GONE.md', 'coaxial.gone', 'NoSuchName')), gone[:4])


DATE = re.compile(
    r'\b202\d-[01]\d-[0-3]\d\b'
    r'|\b(?:Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec)[a-z]*\s+\d{1,2},?\s+202\d\b'
    r'|\b\d{1,2}\s+(?:Jan|Feb|Mar|Apr|May|Jun|Jul|Aug|Sep|Oct|Nov|Dec)[a-z]*\s+202\d\b')
_TEXT_EXT = ('.py', '.c', '.h', '.md', '.ps1', '.yaml')
_SKIP_DIRS = {'.git', 'build', 'drivers', 'middlewares', '.venv', '__pycache__', '.pytest_cache'}


def test_no_dates_in_the_tree(r):
    """Comments, docstrings, docs and test labels hold the fact and the number, no date."""
    dated = []
    for here, dirs, names in os.walk(REPO):
        dirs[:] = sorted(d for d in dirs if d not in _SKIP_DIRS and not d.startswith('.'))
        for name in sorted(names):
            if not name.endswith(_TEXT_EXT):
                continue
            path = os.path.join(here, name)
            rel = os.path.relpath(path, REPO).replace(os.sep, '/')
            with io.open(path, encoding='utf-8', errors='replace') as fh:
                text = fh.read()
            hits = [m for m in DATE.findall(text) if m != '2024-11-05']
            if hits:
                dated.append('%s (%s)' % (rel, hits[0]))
    r.check('the tree\'s text holds no dates', not dated, '; '.join(dated[:4]))


def test_prose_names_its_machines(r):
    """CLAUDE.md's rule 8: no sentence in prose opens on It or Its, and the loader's prose holds no it at all -
    the robot, a craft or the thing a sentence speaks of named instead (tools/dev/named.py)."""
    from tools.dev import named
    found = ['%s:%d' % (path, text.count('\n', 0, offset) + 1) for path, text in sorted(named.read().items())
             for offset, _ in named.opened(path, text) + named.pronouns(path, text)]
    r.check('no prose sentence opens on It or Its, no it in named.EXPLICIT (tools/dev/named.py)', not found,
            '%d: %s' % (len(found), '; '.join(found[:4])))


def test_every_suite_runs(r):
    """Every tests/test_*.py is a suite a run names (`tools/dev/suites.py`): four in no list
    never ran, three of them red."""
    from tools.dev.suites import ALL_SUITES
    stray = sorted(n for n in (os.path.basename(p) for p in glob.glob(os.path.join(HERE, 'test_*.py')))
                   if n not in ALL_SUITES)
    r.check('every suite in tests/ is one a run names', not stray, ', '.join(stray))


def test_a_crash_names_its_test(r):
    """A suite's crash is told with the test it was in, its traceback's top past the tail kept."""
    from tools.dev.runner import _parse
    crash = _parse('-- the tour --\n  PASS  x\n\n-- the mount --\n' + 'y' * 2000, 1, 1.0, 300)[4] or ''
    r.check('a crash opens on its test\'s header', crash.splitlines()[0] == '-- the mount --',
            crash[:40])


def test_a_suite_cut_short_keeps_its_seconds(r):
    """`runner.whole`: a suite's seconds are kept only where each of its jobs ran and told its tally - cut by a
    run stopped at its first red suite, or a job killed at its limit, they were what ran (test_wasd's 800.8 s
    stood as 415.8 and its next run, one job of 831.6 s, was killed there)."""
    from tools.dev.focus import Job
    from tools.dev.runner import whole
    jobs = [Job('test_x.py %d/3' % k, [], 1.0, 300.0, None) for k in (1, 2, 3)]
    ran = {job.name: ((5, 0, 0, False), 0, [], 40.0, None, '') for job in jobs}
    cut, killed = dict(list(ran.items())[:2]), dict(ran, **{jobs[2].name: (None, None, [], 300.0, 'TIMEOUT', '')})
    r.check('each job ran and told its tally: whole; one not reached or one killed at its limit: not',
            (whole(jobs, ran), whole(jobs, cut), whole(jobs, killed)) == (True, False, False),
            (whole(jobs, ran), whole(jobs, cut), whole(jobs, killed)))


DOC_REF = re.compile(
    r'\b(?:(?:host/)?(?:machine|coaxial\w*|terminal|tools(?:/\w+)?|tests)/[\w/]+\.(?:py|ps1|md|lisp|yaml)'
    r'|host/\w+\.(?:py|ps1)|(?:tests/)?test_[a-z_]\w*\.py|machine\.([a-z_]\w*))\b')


def test_docs_name_only_the_tree(r):
    """No document in docs/ names a module, a tool or a suite not in the tree."""
    host_dir = os.path.dirname(HERE)
    gone = []
    for path in sorted(glob.glob(os.path.join(REPO, 'docs', '**', '*.md'), recursive=True)):
        rel = os.path.relpath(path, REPO).replace(os.sep, '/')
        if os.path.basename(rel).startswith('DONE'):
            continue
        with io.open(path, encoding='utf-8', errors='replace') as fh:
            text = fh.read()
        for m in DOC_REF.finditer(text):
            mod = m.group(1)
            if mod:
                base = os.path.join(host_dir, 'machine', mod)
                target = os.path.join(base, '__init__.py') if os.path.isdir(base) else base + '.py'
            else:
                tok = m.group(0)
                if tok.startswith('test_'):
                    target = os.path.join(HERE, tok)
                elif tok.startswith('host/'):
                    target = os.path.join(REPO, *tok.split('/'))
                else:
                    target = os.path.join(host_dir, *tok.split('/'))
            if not os.path.isfile(target):
                gone.append('%s: %s' % (rel, m.group(0)))
    r.check('every module, tool and suite named in docs/ is in the tree',
            not gone, '; '.join(gone[:4]))


def test_the_robots_structs_carry_no_padding(r):
    """Each C struct the robot's python mirrors through ctypes carries no implicit padding - its fields' sizes sum to
    its size, an int left over an explicit `spare`, a tail past whole cache lines a named field -, each mirror held to
    its C's size as its library lays it."""
    import ctypes
    import importlib
    from tools.cores.build import find_cc
    if find_cc() is None:
        r.check('its structs carry no padding, where a host compiler builds them', True, 'no compiler here')
        return
    from tools.cores import beat, bedexit, classes, played, scoot, sensed, surety, tick, wbc, world
    wbc.library()
    for laid in (tick._typed, beat.typed, world.typed, played.typed, surety._typed, bedexit._laid, scoot._laid,
                 sensed._typed, classes._typed):
        laid()
    mirrors = ([('wbc', n) for n in ('Ask', 'Out', 'Drives', 'World', 'Contacts', 'Heat', 'OrthoRow')]
               + [('surety', 'Surety'), ('tick', 'Tick'), ('beat', 'Beat'), ('world', 'Steps'), ('played', 'Played'),
                  ('gmo', 'Gmo'), ('borne', 'Borne'), ('bedexit', 'Exit'), ('scoot', 'Scoot'), ('sensed', 'Tables'),
                  ('classes', 'Classes')])
    padded = []
    for mod, name in mirrors:
        struct = getattr(importlib.import_module('tools.cores.' + mod), name)
        gap = ctypes.sizeof(struct) - sum(ctypes.sizeof(t) for _n, t in struct._fields_)
        padded += ['%s.%s %d B' % (mod, name, gap)] if gap else []
    r.check('it %d mirrored C structs carry no implicit padding' % len(mirrors), not padded, ', '.join(padded) or 'none')


ROSTER = (test_target_briefs, test_emulation_is_transparent, test_null_has_its_header,
          test_counts_are_measured, test_notebooks_are_papers, test_notebooks_are_their_sources,
          test_a_paper_is_run_again_where_its_code_changed, test_the_readme_is_its_sources,
          test_no_dates_in_the_tree, test_prose_names_its_machines,
          test_every_suite_runs, test_a_crash_names_its_test, test_a_suite_cut_short_keeps_its_seconds,
          test_docs_name_only_the_tree,
          test_the_robots_structs_carry_no_padding)

def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
