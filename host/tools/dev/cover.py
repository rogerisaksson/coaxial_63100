#!/usr/bin/env python3
"""The offline suites' checks and the line coverage, host and target, off one run.

    python tools/dev/cover.py              # run, then the tables
    python tools/dev/cover.py --files      # and every file under 100 %
    python tools/dev/cover.py --report     # the last run's tables, no run
    python tools/dev/cover.py --readme     # and the tables into docs/RESULTS.md, the README's summary

Two totals. The host: host/'s Python under coverage.py, followed into every suite's process
(`[tool.coverage.run]`), and the emulation's own C - the world, the chip native:// runs over,
the fake board. The target: the firmware's hand-written C - the portable cores, comms/ and
board/src - under gcov, built with COAXIAL_GCOV by `tools.cores.build` as native:// and the fake
board build it for this host; the files no host build compiles counted too, their executable
lines as the ARM toolchain's gcov counts them, none covered here (the bench's conformance suite
is theirs). Not counted: ST's generated code - core/, startup_*.s, cmake/stm32cubemx/, the HAL.
"""
import argparse
import ast
import glob
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
import tempfile
import textwrap

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import REPO
from tools.cores.build import OUT
from tools.cores.compiler import find_cc
from tools.dev import within
from tools.dev.readme import MARKS, RESULTS
from tools.dev.suites import ROOT
from tools.dev.verified import RUN_TESTS

WHERE = os.path.join(REPO, 'build', 'coverage')
PY_DATA = os.path.join(WHERE, 'python.cov')
PY_JSON = os.path.join(WHERE, 'python.json')
C_JSON = os.path.join(WHERE, 'c.json')
RUN_JSON = os.path.join(WHERE, 'run.json')
#: What the Debug build's compiler was told for each source, as cmake lays it in the build's folder.
DATABASE = 'compile_commands.json'
#: The page's running text, columns at the most: the README's own.
WRAP = 80

#: The firmware's hand-written C, by directory: the portable cores, comms/, the board layer.
FIRMWARE = ('boot', 'comms', 'ctrl', 'daq', 'drive', 'filter', 'modbus', 'shtp', 'thermal',
            'board/src')
#: The emulation's own C: the world, the chip native:// runs over, the fake board.
EMULATION = ('world', 'board/native', 'board/fake')

#: tools/ by folder, and what runs each: a folder not named here is run by hand.
TOOLS = {'tools/bench': 'a board', 'tools/target': 'a board', 'tools/thermal': 'a board',
         'tools/notebooks': 'the papers, as notebooks', 'tools/cores': 'the core suites',
         'tools/dev': 'the gate and by hand', 'tools/emu': 'the emulator suite'}

#: The runner's line a suite: its name, checks passed, failed, seconds - or CRASHED.
SUITE_RE = re.compile(r'^(test_\w+\.py)\s+(\d+) passed, (\d+) failed(?:, \d+ skipped)?\s+([\d.]+)s$')
CRASH_RE = re.compile(r'^(test_\w+\.py)\s+CRASHED')
TOTAL_RE = re.compile(r'^Total: ~?(\d+)\s+Passed: (\d+), Skipped: ~?(\d+), Failed: (\d+)')

#: The page the tables are written to, whole; the README carries what stands above its tables
#: (tools/dev/readme.py lays it there): a page's first line says it is no hand's.
PAGE = os.path.join(REPO, *RESULTS.split('/'))
TITLE = '# Results (written by host/tools/dev/cover.py, not by hand)'


def run():
    """The offline suites under coverage, the C under gcov: each suite's tally kept; the exit
    code."""
    os.makedirs(WHERE, exist_ok=True)
    for stale in glob.glob(os.path.join(OUT, '*.gcda')) + glob.glob(PY_DATA + '*'):
        os.remove(stale)
    env = dict(os.environ, COVERAGE_FILE=PY_DATA, COAXIAL_GCOV='1', PYTHONPATH=str(ROOT))
    suites, total = [], None
    with subprocess.Popen([sys.executable, '-m', 'coverage', 'run',
                           os.path.join('tools', 'dev', RUN_TESTS), '--offline', '--measure'],
                          cwd=ROOT, env=env, stdout=subprocess.PIPE, text=True,
                          encoding='utf-8', errors='replace') as proc:
        for line in proc.stdout or ():
            print(line, end='', flush=True)
            line = line.rstrip()
            got, crashed, totals = SUITE_RE.match(line), CRASH_RE.match(line), TOTAL_RE.match(line)
            if got:
                suites.append([got.group(1), int(got.group(2)), int(got.group(3)),
                               float(got.group(4))])
            elif crashed:
                suites.append([crashed.group(1), None, None, None])
            elif totals:
                total = [int(v) for v in totals.groups()]
        code = proc.wait()
    subprocess.run([sys.executable, '-m', 'coverage', 'combine', '-q'], cwd=ROOT, env=env,
                   check=True)
    subprocess.run([sys.executable, '-m', 'coverage', 'json', '-q', '-o', PY_JSON],
                   cwd=ROOT, env=env, check=True)
    c = c_lines()
    c.update(target_only(c))
    with open(C_JSON, 'w', encoding='utf-8') as f:
        json.dump(c, f)
    commit = subprocess.run(['git', 'rev-parse', '--short', 'HEAD'], cwd=REPO,
                            capture_output=True, text=True).stdout.strip()
    with open(RUN_JSON, 'w', encoding='utf-8') as f:
        json.dump({'suites': suites, 'total': total, 'commit': commit}, f)
    return code


def _area(source):
    """A source's directory as FIRMWARE and EMULATION name them."""
    bits = source.split('/')
    return '/'.join(bits[:2]) if bits[0] == 'board' else bits[0]


def gcov_tool(cc=None):
    """The gcov of the compiler the cores are built with (`compiler.find_cc`, `cc` where told): beside it, named as it
    is - gcc-15's gcov-15, where macOS's own gcov is LLVM's and reads none of GNU's conditions -; 'gcov' else."""
    cc = cc or find_cc()
    if not cc:
        return 'gcov'
    folder, name = os.path.split(cc)
    own = os.path.join(folder, name.replace('gcc', 'gcov', 1)) if name.startswith('gcc') else ''
    if own and os.path.isfile(own):
        return own
    return 'gcov'


def gcov_json(gcov, notes, cwd, decided=None):
    """[(source, {line: count})] out of gcov's JSON for `notes` (a .gcda or .gcno); into `decided`, where given,
    {source: {(line, decision, condition, outcome): whether it was shown to decide}} - each condition's two
    outcomes, where the build counted them (`build.CONDITIONS`) and this gcov reads them."""
    asked = [gcov, '--json-format', '--stdout'] + ['--conditions'] * (decided is not None)
    got = subprocess.run(asked + [notes], cwd=cwd, capture_output=True, text=True, encoding='utf-8',
                         errors='replace')
    if got.returncode and decided is not None:                    # a gcov before 14 knows no --conditions
        return gcov_json(gcov, notes, cwd)
    out = []
    for line in got.stdout.splitlines():
        for record in json.loads(line)['files'] if line.startswith('{') else ():
            source = within.named(os.path.join(cwd, record['file']), REPO)
            out.append((source, {entry['line_number']: entry['count'] for entry in record['lines']}))
            if decided is not None:
                _conditions(decided.setdefault(source, {}), record['lines'])
    return out


def _conditions(seen, lines):
    """Every decision's conditions of a source's `lines`, as gcov tells them, into `seen`."""
    for entry in lines:
        for at, cond in enumerate(entry.get('conditions', ())):
            _decided(seen, entry['line_number'], at, cond)


def _decided(seen, line, at, cond):
    """One decision's conditions out of gcov's record `cond` into `seen`: an outcome shown in any library is
    shown."""
    missed = {(i, True) for i in cond.get('not_covered_true', ())} | {(i, False) for i in cond.get(
        'not_covered_false', ())}
    for i in range(cond['count'] // 2):
        for outcome in (True, False):
            key = (line, at, i, outcome)
            seen[key] = seen.get(key, False) or (i, outcome) not in missed


def c_lines():
    """{source: [lines, covered, missing lines]} for every hand-written source a suite built,
    the union over the libraries that compiled it."""
    hit, decided = {}, {}
    for gcda in glob.glob(os.path.join(OUT, '*.gcda')):
        for source, counts in gcov_json(gcov_tool(), os.path.basename(gcda), OUT, decided):
            if _area(source) not in FIRMWARE + EMULATION:
                continue
            seen = hit.setdefault(source, {})
            for at, n in counts.items():
                seen[at] = seen.get(at, 0) + n
    return {source: [len(lines), sum(1 for n in lines.values() if n),
                     sorted(at for at, n in lines.items() if not n),
                     len(decided.get(source, ())), sum(decided.get(source, {}).values())]
            for source, lines in hit.items()}


def conditions():
    """(outcomes, outcomes shown to decide) of the conditions in the firmware's C the host builds, the last run's:
    its modified condition/decision coverage. (0, 0) where the run's compiler counted none."""
    with open(C_JSON, encoding='utf-8') as f:
        rows = [row for name, row in json.load(f).items() if _area(name) in FIRMWARE and len(row) > 4]
    return sum(row[3] for row in rows), sum(row[4] for row in rows)


def arm_gcc():
    """arm-none-eabi-gcc: on PATH, or the STM32Cube bundle's; None without one."""
    found = shutil.which('arm-none-eabi-gcc')
    if found:
        return found
    bundles = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'stm32cube', 'bundles')
    built = sorted(glob.glob(os.path.join(bundles, 'gnu-tools-for-stm32', '*', 'bin',
                                          'arm-none-eabi-gcc*')))
    return built[-1] if built else None


def _firmware():
    """Every source in the firmware's folders, by its path in the tree."""
    every = []
    for area in FIRMWARE:
        where = (os.path.join(REPO, *area.split('/'), '*.c') if '/' in area
                 else os.path.join(REPO, area, 'src', '*.c'))
        every += [os.path.relpath(p, REPO).replace('\\', '/') for p in glob.glob(where)]
    return every


def _flags(entry):
    """The flags the Debug build's `entry` compiles its source with: not what it writes, nor how hard it optimises."""
    argv = entry.get('arguments') or shlex.split(entry['command'], posix=False)
    keep, skip = [], False
    for arg in argv[1:]:
        if skip or arg == '-o':
            skip = not skip
            continue
        if arg == '-c' or arg.startswith('-O'):
            continue
        keep.append(arg)
    return keep


def _uncovered(name, entry, gcc, gcov, work):
    """[lines, 0, every line] of the source `name` compiled in `work` as the Debug build's `entry` says, by its gcov's
    count; None where it does not compile."""
    obj = os.path.join(work, os.path.basename(name) + '.o')
    done = subprocess.run([gcc] + _flags(entry) + ['-c', '-O0', '-ftest-coverage',
                                                   '-fprofile-arcs', '-o', obj],
                          cwd=entry['directory'], capture_output=True, text=True)
    told = [] if done.returncode else gcov_json(gcov, obj[:-2] + '.gcno', work)
    own = [counts for source, counts in told if source.endswith(os.path.basename(name))]
    return [len(own[-1]), 0, sorted(own[-1])] if own else None


def _compiled(database, root=REPO, paths=os.path):
    """{source: its entry} of a compile `database`'s, each source named from `root`: whole where the build was laid
    through another path or drive, and so no firmware file's name. `paths`: the system's rules, this one's unless
    told."""
    return {within.named(e['file'], root, paths): e for e in database}


def target_only(c):
    """{source: [lines, 0, every line]} for the firmware's files no host build compiled: each
    compiled as the Debug build compiles it with -ftest-coverage by the ARM toolchain, its
    lines as that toolchain's gcov counts them - none executed here. {} without the toolchain
    or the build."""
    alone = sorted(name for name in _firmware() if name not in c)
    gcc = arm_gcc()
    database = os.path.join(REPO, 'build', 'Debug', DATABASE)
    if not alone or gcc is None or not os.path.exists(database):
        return {}
    gcov = re.sub(r'gcc(\.exe)?$', r'gcov\1', gcc)
    with open(database, encoding='utf-8') as f:
        entries = _compiled(json.load(f))
    with tempfile.TemporaryDirectory() as work:
        told = {name: _uncovered(name, entries[name], gcc, gcov, work) for name in alone if name in entries}
    return {name: row for name, row in told.items() if row is not None}


def python_lines():
    """{file under host/: [statements, covered, missing lines]} off the last run."""
    with open(PY_JSON, encoding='utf-8') as f:
        files = json.load(f)['files']
    return {name.replace('\\', '/'): [data['summary']['num_statements'],
                                      data['summary']['covered_lines'], data['missing_lines']]
            for name, data in files.items()}


def parts():
    """[(side, kind, part, lines, covered)]: each file under its part - a top package, a folder
    of tools, a directory of C - on the host's side or the target's."""
    with open(C_JSON, encoding='utf-8') as f:
        c = json.load(f)
    groups = {}
    for name, (lines, covered, *_missing) in python_lines().items():
        bits = name.split('/')
        part = '/'.join(bits[:2]) if bits[0] == 'tools' and len(bits) > 2 else bits[0]
        part = 'tools/dev' if part == 'tools' else part
        key = ('host', 'tools' if part.startswith('tools/') else 'python', part)
        got = groups.setdefault(key, [0, 0])
        got[0] += lines
        got[1] += covered
    for name, (lines, covered, *_missing) in c.items():
        part = _area(name)
        key = ('host', 'emulation', part) if part in EMULATION else ('target', 'c', part)
        got = groups.setdefault(key, [0, 0])
        got[0] += lines
        got[1] += covered
    return [key + tuple(value) for key, value in sorted(groups.items())]


def totals(rows):
    """{'host': (lines, covered), 'target': (lines, covered)}."""
    out = {}
    for side in ('host', 'target'):
        mine = [r for r in rows if r[0] == side]
        out[side] = (sum(r[3] for r in mine), sum(r[4] for r in mine))
    return out


def _share(lines, covered):
    return 100.0 * covered / max(1, lines)


def _ranges(lines):
    """[3, 4, 5, 9] as '3-5, 9'."""
    out, start = [], None
    for i, at in enumerate(lines):
        if start is None:
            start = at
        if i + 1 == len(lines) or lines[i + 1] != at + 1:
            out.append(str(start) if start == at else '%d-%d' % (start, at))
            start = None
    return ', '.join(out)


def _runner(part):
    return TOOLS.get(part, 'by hand')


def _brief(suite):
    """A suite's module docstring, its first sentence."""
    path = os.path.join(ROOT, 'tests', suite)
    try:
        with open(path, encoding='utf-8') as f:
            doc = ast.get_docstring(ast.parse(f.read())) or ''
    except (OSError, SyntaxError):
        return ''
    first = ' '.join(doc.split('\n\n')[0].split())
    return re.split(r'(?<=[.?])\s', first)[0].replace('|', '/')


def _run():
    with open(RUN_JSON, encoding='utf-8') as f:
        return json.load(f)


def table(files=False):
    """The report: the two totals, each suite's tally, then each part; with `files`, every file
    under 100 %, least covered first."""
    ran = _run()
    rows = parts()
    for side, (lines, covered) in totals(rows).items():
        print('%-7s %6d lines %6.1f %%' % (side, lines, _share(lines, covered)))
    print()
    for suite, passed, failed, seconds in ran['suites']:
        print('%-26s %s' % (suite, 'CRASHED' if passed is None
                            else '%5d passed %3d failed %6.1f s' % (passed, failed, seconds)))
    print('\n%-7s %-10s %-16s %7s %7s %7s' % ('', '', 'part', 'lines', 'covered', 'share'))
    for side, kind, part, lines, covered in rows:
        print('%-7s %-10s %-16s %7d %7d %6.1f%%%s'
              % (side, kind, part, lines, covered, _share(lines, covered),
                 '  (%s)' % _runner(part) if kind == 'tools' else ''))
    if files:
        with open(C_JSON, encoding='utf-8') as f:
            every = list(python_lines().items()) + list(json.load(f).items())
        print()
        for share, name, lines, covered, missing in sorted(
                (row[1] / max(1, row[0]), name, row[0], row[1], row[2] if len(row) > 2 else [])
                for name, row in every if row[1] < row[0]):
            print('%6.1f%%  %5d of %5d  %s  %s' % (100.0 * share, covered, lines, name,
                                                   _ranges(missing)))


def _checks(ran):
    """The run `ran`'s checks in a sentence, a blank line first; none where its total was not told."""
    if not ran['total']:
        return []
    _all, passed, skipped, failed = ran['total']
    suites = sum(1 for row in ran['suites'] if row[1] is None or row[1] or row[2])
    return [''] + textwrap.wrap('%d checks in %d suites: %d passed, %d failed; %d skipped, '
                                'a board\'s.' % (passed + failed, suites, passed, failed,
                                                 skipped), WRAP)


def _suite_rows(suites):
    """The table's row of each of the `suites` that checked anything."""
    out = []
    for suite, passed, failed, seconds in suites:
        if passed is None:
            out.append('| %s | %s | crashed | | |' % (suite, _brief(suite)))
        elif passed or failed:
            out.append('| %s | %s | %d | %d | %.0f |' % (suite, _brief(suite), passed, failed,
                                                         seconds))
    return out


def _part_rows(rows):
    """The two tables of the parts `rows`, the host's and the target's."""
    out = ['', '| Host | Lines | Covered | Run by |', '| --- | ---: | ---: | --- |']
    out += ['| %s | %d | %.1f %% | %s |'
            % (part, lines, _share(lines, covered),
               _runner(part) if kind == 'tools' else 'the suites' if kind == 'python'
               else 'the emulation')
            for side, kind, part, lines, covered in rows if side == 'host']
    out += ['', '| Target | Lines | Covered |', '| --- | ---: | ---: |']
    return out + ['| %s | %d | %.1f %% |' % (part, lines, _share(lines, covered))
                  for side, _kind, part, lines, covered in rows if side == 'target']


def _target_alone():
    """The firmware's sources none of whose lines ran here, in a sentence, a blank line first; none where each did."""
    with open(C_JSON, encoding='utf-8') as f:
        c = json.load(f)
    alone = sorted(name for name, (lines, covered, *_m) in c.items()
                   if _area(name) in FIRMWARE and covered == 0 and lines)
    if not alone:
        return []
    return [''] + textwrap.wrap('Built for the target only, none of their lines run here '
                                '(the bench\'s conformance suite is theirs): %s.'
                                % ', '.join('`%s`' % name for name in alone), WRAP)


def markdown():
    """The section as the README shows it: the two totals and the checks, then each suite and
    each part folded under them."""
    ran = _run()
    rows = parts()
    both = totals(rows)
    out = textwrap.wrap('Generated at `%s` by `python host/tools/dev/cover.py --readme`: one '
                        'offline run (`host/tools/dev/run_tests.py --offline`), the Python under '
                        'coverage.py, the C under gcov. ST\'s generated code - CubeMX\'s core/, '
                        'startup and cmake/stm32cubemx/, the HAL - is not counted.'
                        % ran['commit'], WRAP)
    out += ['', '| Code | Lines | Covered |', '| --- | ---: | ---: |',
            '| **Host**: host/\'s Python, the emulation\'s C | %d | **%.1f %%** |'
            % (both['host'][0], _share(*both['host'])),
            '| **Target**: the firmware\'s C, the target-only files uncovered | %d | **%.1f %%** |'
            % (both['target'][0], _share(*both['target']))]
    outcomes, shown = conditions()
    if outcomes:
        out += [''] + textwrap.wrap('Conditions in the firmware\'s C the host builds, each outcome shown to decide '
                                    'its decision alone (MC/DC, gcc\'s `-fcondition-coverage`): %d of %d, '
                                    '**%.1f %%**.' % (shown, outcomes, _share(outcomes, shown)), WRAP)
    out += _checks(ran)
    out += ['', '<details><summary>Each suite, each part</summary>', '',
            '| Suite | What it holds | Checks | Failed | s |',
            '| --- | --- | ---: | ---: | ---: |'] + _suite_rows(ran['suites'])
    return out + _part_rows(rows) + _target_alone() + ['', '</details>']


def readme():
    """docs/RESULTS.md written whole: its title, the section between its MARKS. The README's Results are
    what stands above the tables there, laid by tools/dev/readme.py - at the next commit, or asked."""
    with open(PAGE, 'w', encoding='utf-8', newline='\n') as f:
        f.write('\n'.join([TITLE, '', MARKS[0]] + markdown() + [MARKS[1], '']))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--files', action='store_true', help='every file under 100 %%')
    parser.add_argument('--report', action='store_true', help="the last run's tables only")
    parser.add_argument('--readme', action='store_true', help='the tables into docs/RESULTS.md')
    args = parser.parse_args(argv)
    code = 0 if args.report else run()
    table(args.files)
    if args.readme:
        readme()
    return code


if __name__ == '__main__':
    sys.exit(main())
