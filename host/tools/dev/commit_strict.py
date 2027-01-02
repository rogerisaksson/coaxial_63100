"""Stricter pre-commit and commit-msg checks: syntax, markers, C builds, cycles and messages.

    commit_strict.syntax_faults(items)       # Python SyntaxError in staged texts
    commit_strict.marker_faults(items)       # merge conflict markers and debugger calls
    commit_strict.target_brief_faults(items) # target C/H/S one-line /** name - brief */ <= 100
    commit_strict.emulation_faults(items)    # firmware transparent to host/emulator macros
    commit_strict.weak_faults(items)         # no weak symbol definitions in own C
    commit_strict.notebook_faults(items)     # no error, stderr or widget outputs in staged notebooks
    commit_strict.cycle_faults(py_texts)     # no mutual top-level import cycles in host packages
    commit_strict.staged_c_faults(paths)     # zero-warning C compile + gcc -fanalyzer on staged C
    commit_strict.staged_lint_faults(paths)  # markdownlint and notebook pyright on staged files
    commit_strict.message_faults(raw)        # English-only, no provenance trailers, Rule 8 naming
"""
import ast
import json
import os
import re
import subprocess
import tempfile

from tools import REPO
from tools.dev import host_map, leak_audit, misra, misra_builds, module_names, named, signed, target_map, token_budget

#: Target brief maximum line length (characters), matching `test_layout.test_target_briefs`.
BRIEF_MAX = 100
#: Directories built only on the host; excluded from target emulation transparency checks.
HOST_ONLY = ('board/fake/', 'board/native/', 'board/emu/', 'mppi/', 'se3/')
#: Host package prefixes checked for mutual top-level import cycles (`test_structure.test_no_cycles`).
PACKAGES = ('coaxial/', 'coaxial_mcp/', 'coaxial_ollama/', 'machine/', 'motor/', 'testline/', 'terminal/')
#: Markdownlint configuration file and synthetic commit-message paths for prose checks.
MDLINT_CONFIG, MSG_FILE, MSG_DOC = '.markdownlint.json', 'COMMIT_EDITMSG', 'COMMIT_EDITMSG.md'
#: Target source directories checked for briefs and emulation transparency.
TARGET_DIRS = tuple(d + '/' for d in target_map.DIRS)
TRANSPARENT_DIRS = tuple(d + '/' for d in (*target_map.DIRS, 'core', 'wbc', 'aero'))
OWN_C_DIRS = tuple(d + '/' for d in leak_audit.C_DIRS)
#: Debugger entry-point call names prohibited in committed Python code.
DEBUGGERS = frozenset(('breakpoint', 'pdb.set_trace', 'ipdb.set_trace'))
#: Leftover Git merge conflict markers at start of line.
CONFLICT = re.compile(r'^(<{7} \S|={7}$|>{7} \S)', re.M)
#: Preprocessor directives querying host or emulator macros in target firmware.
HOST_MACRO = re.compile(
    r'^\s*#\s*(?:if|ifdef|ifndef|elif)\b.*\b(?:NATIVE|FAKE\w*|EMU\w*|RENODE|_WIN32|__linux__|'
    r'__x86_64__|__APPLE__)\b', re.M)
#: Weak C symbol definitions (unsupported cleanly on Windows arm64 GNU ld).
WEAK_SYM = re.compile(r'__attribute__\s*\(\((?:[^()]|\([^()]*\))*\b(?:__)?weak(?:__)?\b|\b__(?:weak|WEAK)\b'
                      r'|#\s*pragma\s+weak\b')
C_COMMENT = re.compile(r'/\*.*?\*/|//[^\n]*', re.S)
#: Git commit message scissors line; everything from here onward is ignored.
SCISSORS = re.compile(r'^# -+ >8 -+$', re.M)


def syntax_faults(items):
    """['path:line: message'] for staged Python files with syntax errors."""
    out = []
    for path, _tokens, text in items:
        if not path.endswith('.py'):
            continue
        try:
            ast.parse(text, filename=path)
        except SyntaxError as exc:
            out.append('%s:%d: %s' % (path, exc.lineno or 1, exc.msg))
    return out


def _call_name(node):
    """Dotted call target for simple Name or Attribute AST call nodes, else ''."""
    fn = node.func
    if isinstance(fn, ast.Name):
        return fn.id
    if isinstance(fn, ast.Attribute) and isinstance(fn.value, ast.Name):
        return '%s.%s' % (fn.value.id, fn.attr)
    return ''


def _py_debugger_hits(path, text):
    """['path:line debugger call'] for prohibited debugger invocations in Python `text`."""
    try:
        tree = ast.parse(text, filename=path)
    except SyntaxError:
        return []
    return ['%s:%d debugger call %s()' % (path, n.lineno, name)
            for n in ast.walk(tree) if isinstance(n, ast.Call) and (name := _call_name(n)) in DEBUGGERS]


def marker_faults(items):
    """Merge conflict markers across staged texts and debugger calls in staged Python."""
    out = []
    for path, _tokens, text in items:
        for match in CONFLICT.finditer(text):
            line = text.count('\n', 0, match.start()) + 1
            out.append('%s:%d merge conflict marker %r' % (path, line, match.group(1)))
        if path.endswith('.py'):
            out.extend(_py_debugger_hits(path, text))
    return out


def target_brief_faults(items):
    """Staged target C/H/S files missing a one-line `/** name - brief */` <= 100 header."""
    out = []
    for path, _tokens, text in items:
        if not path.startswith(TARGET_DIRS) or not path.endswith(('.c', '.h', '.s')) or '/test/' in path:
            continue
        first = text.split('\n', 1)[0].lstrip('\ufeff').rstrip()
        if not (first.startswith('/**') and first.endswith('*/') and len(first) <= BRIEF_MAX
                and target_map.brief(text)):
            out.append('%s:1 first line must be `/** name - brief */` (<= %d chars)' % (path, BRIEF_MAX))
    return out


def emulation_faults(items):
    """Staged target sources querying host or emulator preprocessor macros."""
    out = []
    for path, _tokens, text in items:
        if (not path.startswith(TRANSPARENT_DIRS) or path.startswith(HOST_ONLY)
                or not path.endswith(('.c', '.h', '.s')) or '/test/' in path):
            continue
        match = HOST_MACRO.search(text)
        if match is not None:
            line = text.count('\n', 0, match.start()) + 1
            out.append('%s:%d %s' % (path, line, match.group(0).strip()))
    return out


def weak_faults(items):
    """Staged own C/H files declaring weak symbols."""
    out = []
    for path, _tokens, text in items:
        if not path.startswith(OWN_C_DIRS) or not path.endswith(('.c', '.h')):
            continue
        stripped = C_COMMENT.sub(lambda m: '\n' * m.group(0).count('\n'), text)
        match = WEAK_SYM.search(stripped)
        if match is not None:
            line = stripped.count('\n', 0, match.start()) + 1
            out.append('%s:%d weak definition %r' % (path, line, match.group(0).strip()))
    return out


def _notebook_issues(path, book):
    """Error, stderr, and widget output faults in parsed notebook dict `book`."""
    cells = book.get('cells') or []
    outputs = [o for c in cells for o in c.get('outputs', [])]
    faults = []
    if 'widgets' in (book.get('metadata') or {}) or any(
            'application/vnd.jupyter.widget-view+json' in (o.get('data') or {}) for o in outputs):
        faults.append('%s: saved Jupyter widget metadata/output' % path)
    if any(o.get('name') == 'stderr' for o in outputs):
        faults.append('%s: cell wrote to stderr' % path)
    if any(o.get('output_type') == 'error' for o in outputs):
        faults.append('%s: cell contains traceback error output' % path)
    return faults


def notebook_faults(items):
    """Staged notebooks carrying traceback errors, stderr output, widgets, or invalid JSON."""
    out = []
    for path, _tokens, text in items:
        if not path.endswith('.ipynb'):
            continue
        try:
            book = json.loads(text)
        except ValueError as exc:
            out.append('%s: invalid notebook JSON (%s)' % (path, exc))
            continue
        out.extend(_notebook_issues(path, book))
    return out


def _top_imports(tree, here, known):
    """Top-level imported host modules for a parsed module AST `tree`."""
    found = set()
    for node in tree.body:
        if isinstance(node, ast.Import):
            found.update(a.name for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            base = here.rsplit('.', node.level - 1)[0] if node.level else ''
            mod = '.'.join(filter(None, (base, node.module)))
            for alias in node.names:
                sub = '%s.%s' % (mod, alias.name)
                found.add(sub if sub in known else mod)
    return found


def cycle_faults(py_texts):
    """Mutual top-level import cycles `(a, b)` across staged `host/` package modules."""
    mods = {}
    for path, text in py_texts:
        if not path.startswith(module_names.UNDER) or not path.endswith('.py'):
            continue
        rel = path[len(module_names.UNDER):]
        if not rel.startswith(PACKAGES):
            continue
        dotted = rel[:-3].replace('/', '.').removesuffix('.__init__')
        mods[dotted] = (rel, text)
    known = set(mods)
    edges = {}
    for dotted, (rel, text) in mods.items():
        try:
            tree = ast.parse(text)
        except SyntaxError:
            continue
        here = dotted if rel.endswith(host_map.INIT) else dotted.rpartition('.')[0]
        edges[dotted] = _top_imports(tree, here, known)
    pairs = sorted({tuple(sorted((a, b))) for a, seen in edges.items() for b in seen if a in edges.get(b, ())})
    return ['%s <-> %s' % pair for pair in pairs]


def _checkout_staged(top, paths):
    """Check out git-indexed `paths` into directory `top`."""
    if not paths:
        return
    subprocess.run(['git', 'checkout-index', '-z', '--stdin', '--prefix=%s/' % top.replace(os.sep, '/')],
                   cwd=REPO, input='\0'.join(paths).encode('utf-8'), capture_output=True, check=True)


def staged_c_faults(paths):
    """Zero-warning compilation (`c_warned`) and `gcc -fanalyzer` checks on staged own C/H files."""
    mine = [p for p in paths if misra_builds.own(p)]
    if not mine:
        return []
    from tools.cores import build
    from tools.dev import c_warned, cover
    here = [b for b in misra_builds.builds() if b.predefined is None]
    if not here:
        return []
    all_c = misra_builds.listed(True)
    with tempfile.TemporaryDirectory(prefix='coaxial_c_staged_') as top:
        _checkout_staged(top, all_c)
        strict_uncompiled = bool(cover.arm_gcc() and build.find_cc())
        faults = c_warned.found(mine, root=top, index=True, strict_uncompiled=strict_uncompiled)
        headers = [p for p in mine if p.endswith('.h')]
        sources = sorted({p for p in mine if p.endswith('.c')} | set(misra.includers(top, all_c, headers)))
        fan = leak_audit.fanalyze_files(sources, root=top)
        for rel, warns in sorted(fan.items()):
            faults.extend('fanalyzer %s: %s' % (rel, w) for w in warns)
    return faults


def _lint_checked(md, nb, run_md, run_nb):
    """Run markdownlint and/or notebook pyright inside a temporary staged checkout."""
    from tools.dev import lint
    checkout = (md if run_md else []) + (nb if run_nb else [])
    if run_md and os.path.isfile(os.path.join(REPO, MDLINT_CONFIG)):
        checkout.append(MDLINT_CONFIG)
    with tempfile.TemporaryDirectory(prefix='coaxial_lint_staged_') as top:
        _checkout_staged(top, checkout)
        faults = lint.lint_md([os.path.join(top, p) for p in md], root=top) if run_md else []
        return faults + (lint.lint_py([os.path.join(top, p) for p in nb], root=top) if run_nb else [])


def staged_lint_faults(paths):
    """Staged Markdown (`markdownlint-cli2`) and notebook (`pyright`) lint when linters are installed."""
    md = [p for p in paths if p.endswith('.md')]
    nb = [p for p in paths if p.endswith('.ipynb')]
    if not md and not nb:
        return []
    from tools.dev import lint
    run_md = bool(md and os.path.exists(lint.MDLINT) and lint.node_path())
    run_nb = bool(nb and os.path.exists(lint.PYRIGHT_MAIN))
    return _lint_checked(md, nb, run_md, run_nb) if (run_md or run_nb) else []


def _clean_message(raw):
    """Commit message body stripped of git scissors diffs and `#` comment lines."""
    cut = SCISSORS.split(raw, maxsplit=1)[0]
    return '\n'.join(line for line in cut.splitlines() if not line.lstrip().startswith('#')).strip()


def message_faults(raw):
    """Fault lines for a commit message: empty subject, non-English, provenance trailers, Rule 8 naming."""
    body = _clean_message(raw)
    if not body:
        return ['empty commit message']
    faults = list(token_budget.english_text_faults(MSG_FILE, body))
    faults += ['line %d: provenance/author trailer not allowed (%s)' % row for row in signed.lines(body)]
    faults += ['line %d: gendered pronoun not allowed (%r)' % (line, word)
               for _p, line, word in named.persons([(MSG_DOC, body)])]
    opens, said = named.finds([(MSG_DOC, body)])
    faults += ['line %d: sentence opens on It/Its (%s)' % (line, text) for _p, line, text in opens]
    faults += ['line %d: pronoun where thing is named (%r)' % (line, word) for _p, line, word in said]
    return faults
