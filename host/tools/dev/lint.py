"""The editor's linters on the command line: markdownlint, and pyright as Pylance runs it.

markdownlint for .md; pyright in basic mode for .py and a notebook's code cells; own C and its headers compiled
as each build here compiles them, every warning a finding (tools/dev/c_warned.py). A linter that did not
finish its run is a finding (`unrun.said`), and so is a file named that no linter here reads.

    python host/tools/dev/lint.py FILE ...      # findings, a line each; exit 1 on any
    python host/tools/dev/lint.py --changed     # every changed or new file git sees
    python host/tools/dev/lint.py --hook post   # Claude Code hooks: the payload on stdin
    python host/tools/dev/lint.py --hook stop

The tools live in %LOCALAPPDATA%/coaxial_63100/lint, fetched on first use: pyright from PyPI,
markdownlint-cli2 through npm, run by node from PATH or the one Autodesk Fusion ships.
"""
import argparse
import base64
import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST, REPO
from tools.dev import unrun, within

CACHE = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~/.cache'),
                     'coaxial_63100', 'lint')
KINDS = ('.py', '.md', '.ipynb', '.c', '.h')
NPM = 'https://registry.npmjs.org/npm/-/npm-10.9.2.tgz'
#: The tarball's bytes as the registry gives them (its dist.integrity, sha512): one that differs is never run.
NPM_SHA512 = 'iriPEPIkoMYUy3F6f3wwSZAU93E0Eg6cHwIR6jzzOXWSy+SD/rOODEs74cVONHKSx2obXtuUoyidVEhISrisgQ=='
#: The linters at their own versions, exact: a range took whatever was published last, onto every desk.
MDLINT_AT = 'markdownlint-cli2@0.23.3'
PYRIGHT_AT = ('pyright==1.1.414', 'nodeenv==1.11.0', 'typing_extensions==4.16.0')
MDLINT = os.path.join(CACHE, 'mdlint', 'node_modules', 'markdownlint-cli2',
                      'markdownlint-cli2-bin.mjs')
PYRIGHT = os.path.join(CACHE, 'pyright')
#: Fusion's node, npm's script in its package, and how a notebook's cells are named as a module.
NODE, NPM_CLI, CELLS = 'node.exe', 'npm-cli.js', '_cells.py'
#: Pyright's entry, there once pyright is laid, and the name of its settings' file.
PYRIGHT_MAIN, PYRIGHT_CONFIG = os.path.join(PYRIGHT, 'pyright', '__main__.py'), 'pyrightconfig.json'
#: Pyright's last line on a run it finished, its counts: a run without it read nothing (`lint_py`).
PYRIGHT_DONE = re.compile(r'^\d+ errors?, \d+ warnings?, \d+ informations?\s*$', re.M)
#: markdownlint-cli2's exits on a run it finished, none found and some found: past them it did not run.
MDLINT_DONE = (0, 1)


def inside(path):
    """Whether `path` lies in the repository, where the linters read."""
    repo = os.path.normcase(os.path.abspath(REPO))
    target = os.path.normcase(os.path.abspath(path))
    try:
        return os.path.commonpath([repo, target]) == repo
    except ValueError:
        return False


def node_path():
    """Path to the local `node` executable (PATH or Fusion bundle), or None if unavailable."""
    found = shutil.which('node') or sorted(glob.glob(os.path.join(
        os.environ.get('LOCALAPPDATA', ''), 'Autodesk', 'webdeploy', 'production', '*', 'NODEJS',
        NODE)))
    if not found:
        return None
    return found if isinstance(found, str) else found[-1]


def _node():
    found = node_path()
    if not found:
        raise SystemExit('lint: no node on PATH and no Autodesk Fusion node')
    return found


def _ensure_mdlint():
    if os.path.exists(MDLINT):
        return
    base = os.path.join(CACHE, 'mdlint')
    os.makedirs(base, exist_ok=True)
    tgz = os.path.join(base, 'npm.tgz')
    urllib.request.urlretrieve(NPM, tgz)
    with open(tgz, 'rb') as f:
        got = base64.b64encode(hashlib.sha512(f.read()).digest()).decode('ascii')
    if got != NPM_SHA512:
        os.remove(tgz)
        raise SystemExit('lint: %s is not the bytes the registry gives (sha512 %s): not run' % (NPM, got))
    with tarfile.open(tgz) as t:
        t.extractall(os.path.join(base, 'npmpkg'), filter='data')
    subprocess.run([_node(), os.path.join(base, 'npmpkg', 'package', 'bin', NPM_CLI),
                    'install', '--no-audit', '--no-fund', MDLINT_AT],
                   cwd=base, capture_output=True, check=True)


def _ensure_pyright():
    if os.path.exists(PYRIGHT_MAIN):
        return
    subprocess.run([sys.executable, '-m', 'pip', 'install', '-q', '--target', PYRIGHT, *PYRIGHT_AT],
                   capture_output=True, check=True)


def lint_md(paths, root=REPO):
    if not paths:
        return []
    _ensure_mdlint()
    out, unran = '', []
    for share in _shares([os.path.relpath(p, root).replace('\\', '/') for p in paths]):     # globs: \ escapes
        done = subprocess.run([_node(), MDLINT] + share, cwd=root, capture_output=True, text=True,
                              encoding='utf-8', errors='replace')
        out += done.stdout + done.stderr
        if done.returncode not in MDLINT_DONE:
            unran.append('lint: ' + unrun.said('markdownlint-cli2', done))
    return unran + [line.strip() for line in out.splitlines()
                    if re.match(r'\S+\.md:\d+(:\d+)? error MD\d+', line.strip())]


def _cells(path):
    """A notebook's code cells as one module, each cell's first line marked."""
    with open(path, encoding='utf-8') as f:
        cells = json.load(f)['cells']
    text, starts = [], []
    for i, cell in enumerate(c for c in cells if c['cell_type'] == 'code'):
        starts.append((len(text) + 1, i + 1))
        text += ''.join(cell['source']).splitlines() + ['']
    return '\n'.join(text) + '\n', starts


#: The most characters of paths a command takes at once: Windows refuses a command line past 32 767.
COMMAND_ROOM = 24000


def _shares(files):
    """`files` in runs whose paths fit one command line (COMMAND_ROOM), in order."""
    shares, room = [[]], COMMAND_ROOM
    for path in files:
        if shares[-1] and len(path) + 1 > room:
            shares.append([])
            room = COMMAND_ROOM
        shares[-1].append(path)
        room -= len(path) + 1
    return shares


def _where(path, row, cells, root=REPO, paths=os.path):
    """Where pyright's line `row` of `path` is: the notebook's cell and line where `path` is a twin of `cells`, else
    the file's line - each named from `root`, whole where it lies outside it (a twin pyright names in another form
    than the one laid, in a TEMP on another drive). `paths`: the system's rules, this one's unless told."""
    twin = cells.get(paths.normcase(path))
    if twin:
        start, cell = max(s for s in twin[1] if s[0] <= row)
        return '%s: code cell %d, line %d' % (within.named(twin[0], root, paths), cell, row - start + 1)
    return '%s:%d' % (within.named(path, root, paths), row)


def lint_py(paths, root=REPO):
    """pyright over .py files and notebooks' code cells, with the tree's import roots."""
    if not paths:
        return []
    _ensure_pyright()
    work = tempfile.mkdtemp(prefix='coaxial_lint_')
    try:
        files, cells = [], {}
        for p in paths:
            if p.endswith('.ipynb'):
                text, starts = _cells(p)
                twin = os.path.join(work, os.path.basename(p)[:-6] + CELLS)
                with open(twin, 'w', encoding='utf-8') as f:
                    f.write(text)
                cells[os.path.normcase(twin)] = (p, starts)
                files.append(twin)
            else:
                files.append(p)
        with open(os.path.join(work, PYRIGHT_CONFIG), 'w', encoding='utf-8') as f:
            json.dump({'extraPaths': [HOST, os.path.join(HOST, 'tools'), os.path.join(HOST, 'tests')],
                       'typeCheckingMode': 'basic'}, f)
        found, lines = [], []
        for share in _shares(files):
            done = subprocess.run([sys.executable, '-m', 'pyright', '-p', work] + share, cwd=work,
                                  env=dict(os.environ, PYTHONPATH=PYRIGHT), capture_output=True,
                                  text=True, encoding='utf-8', errors='replace')
            lines += done.stdout.splitlines()
            if not PYRIGHT_DONE.search(done.stdout):
                found.append('lint: ' + unrun.said('pyright', done))
        for i, line in enumerate(lines):
            m = re.match(r'\s*(.+\.py):(\d+):(\d+) - error: (.*)', line)
            if not m:
                continue
            path, row, msg = m.group(1), int(m.group(2)), m.group(4)
            while i + 1 < len(lines) and not re.match(r'\s*\S.*\.py:\d+:\d+ - ', lines[i + 1]) \
                    and lines[i + 1][:1].isspace() and lines[i + 1].strip():
                i += 1
                msg += ' ' + lines[i].strip()
            found.append('%s pyright %s' % (_where(path, row, cells, root=root), msg))
        return found
    finally:
        shutil.rmtree(work, ignore_errors=True)


def lint(paths):
    from tools.dev import token_budget
    abs_all = [os.path.abspath(p) for p in paths if p.endswith(KINDS) and os.path.isfile(p)]
    non_en = []
    for p in abs_all:
        with open(p, encoding='utf-8', errors='replace') as f:
            non_en.extend(token_budget.english_text_faults(p, f.read()))
    paths = [p for p in abs_all if inside(p)]
    return (non_en
            + lint_md([p for p in paths if p.endswith('.md')])
            + lint_py([p for p in paths if p.endswith(('.py', '.ipynb'))])
            + lint_c([p for p in paths if p.endswith(('.c', '.h'))]))


def lint_c(paths):
    """Own C and its headers compiled as each build here compiles them, each warning a finding
    (tools/dev/c_warned.py)."""
    if not paths:
        return []
    from tools.dev import c_warned
    return c_warned.found(paths)


def changed():
    """Every changed, staged or new file git sees, under the repo."""
    done = subprocess.run(['git', 'status', '--porcelain', '-uall'], cwd=REPO,
                          capture_output=True, text=True, encoding='utf-8', errors='replace')
    names = [line[3:].split(' -> ')[-1].strip('"') for line in done.stdout.splitlines()
             if line[:2].strip() != 'D']
    return [os.path.join(REPO, n) for n in names if n.endswith(KINDS)]


def _blocked(path, found, root=REPO, paths=os.path):
    """What stops the model after an edit of `path`: its findings `found`, the file named from `root` - whole where
    the edit was outside it, on another drive too. `paths`: the system's rules, this one's unless told."""
    return {'decision': 'block', 'reason': 'lint, %s:\n%s' % (within.named(path, root, paths), '\n'.join(found[:40]))}


def _after_edit(payload):
    """What an edit left in the file it wrote, said as what stops the model."""
    given = payload.get('tool_input') or {}
    path = given.get('file_path') or given.get('notebook_path') or ''
    found = lint([path])
    if found:
        print(json.dumps(_blocked(path, found)))


def hook(event):
    """A Claude Code hook: findings go back to the model as the reason to go on."""
    payload = json.load(sys.stdin)
    if event == 'post':
        _after_edit(payload)
        return 0
    found = lint(changed())
    if not found:
        return 0
    text = '%d lint findings in the changed files:\n%s' % (len(found), '\n'.join(found[:60]))
    if payload.get('stop_hook_active'):
        print(json.dumps({'systemMessage': text}))
    else:
        print(json.dumps({'decision': 'block', 'reason': text + '\nFix them before stopping.'}))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description='The editor linters on the command line.')
    parser.add_argument('files', nargs='*')
    parser.add_argument('--changed', action='store_true', help='every changed or new file')
    parser.add_argument('--hook', choices=('post', 'stop'), help='a Claude Code hook, stdin JSON')
    args = parser.parse_args(argv)
    if args.hook:
        return hook(args.hook)
    asked = [f for f in args.files if os.path.isfile(f)]
    unread = (['%s: no such file' % f for f in args.files if not os.path.isfile(f)]
              + ['%s: outside %s - not linted' % (f, REPO) for f in asked if not inside(f)]
              + ['%s: not linted - the linters here read %s only' % (f, ', '.join(KINDS))
                 for f in asked if not f.endswith(KINDS)])
    found = unread + lint(args.files + (changed() if args.changed else []))
    print('\n'.join(found) or 'lint: clean')
    return 1 if found else 0


if __name__ == '__main__':
    sys.exit(main())
