"""The rules on values no definition states: each bites on a planted fault, its honest forms stand."""
import ast

#: Planted constants: a spec, a module that copies it, says no reason and holds values inline, and its honest forms.
MAGIC = {'host/machine/library/x.toml': '[arm]\nmass_kg = 1.234\n',
         'host/terminal/x.py': 'import argparse\nARM_MASS = 1.234     # kg\nBARE = 0.37\n#: Why, s.\nWAIT_S = 0.43\nTOP = 2\n'
                               'def f(p):\n    """Read log.txt."""\n    open("log.txt")\n    g("10.0.0.7:80", ".txt", "*.txt")\n'
                               '    p.add_argument("--x", default=0.71, help="log.txt")\n    return 0.39 * p[17] + 0.5\n',
         'wbc/src/x.c': '#define A_M 0.37f\n#define B_M 0.37f /* m, why */\nfloat f(float a)\n{\n    return a * 0.39f;\n}\n'}


#: Each way round the constants' rule found in its review: a text, where it stands, and the rule that tells it.
HIDDEN = (('if True:\n    def f(a):\n        return a * 0.37\n', 'host/terminal/x.py', 'NUMBER'),
          ('if True:\n    W = 0.37\n', 'host/terminal/x.py', 'UNSAID'),
          ('if __name__ == "__main__":\n    run(0.37)\n', 'host/terminal/x.py', 'NUMBER'),
          ('def f(:\n', 'host/terminal/x.py', 'UNREAD'), ('"""A thing."""\nA = 0.37\n', 'host/terminal/x.py', 'UNSAID'),
          ('def f():\n    open("run.jsonl")\n', 'host/terminal/x.py', 'NAME'),
          ('def f(env):\n    return env["COAXIAL_NEW"]\n', 'host/terminal/x.py', 'NAME'),
          ('ARM_MASS, N = 1.234, 2     # kg\n', 'host/terminal/x.py', 'COPY'),
          ('#: Where.\nHERE = "http://10.0.0.1:80"\n', 'host/terminal/x.py', 'COPY'),
          ('#define F(x) ((x) * 0.37f)\n', 'wbc/src/x.c', 'UNSAID'), ('const float k = 0.37f;\n', 'wbc/src/x.c', 'UNSAID'))


def _check_hidden(report):
    """No way found round the constants' rule stands; numbers taken out of one package are no room in another."""
    from tools.dev import magic_static
    beside = {'host/machine/library/x.toml': '[arm]\nmass_kg = 1.234\n', 'host/coaxial/a.py': '#: W.\nAT = "http://10.0.0.1:80"\n'}

    def judged(texts):
        return magic_static.judged({path: magic_static.read(path, text) for path, text in texts.items()})
    missed = [(text, rule) for text, path, rule in HIDDEN
              if [r[6:] for r, p, _line, _what in judged({**beside, path: text}) if p == path] != [rule]]
    num = 'def f(a):\n    return a * 0.39\n'
    across = magic_static.grown(judged({'host/terminal/x.py': num}), [judged({'host/tools/render/x.py': num * 9})])
    report.check("no way round the constants' rule found in its review stands, nor one package's room in another",
                 not missed and len(across) == 1, (missed, across))


#: A function's text and the numbers of it that are told to need a name: what is inferred, flagged, and what only looks it.
KNOWN = (('return 0.299 * a + 0.587 * b + 0.114 * c', []), ('x = 0.299 * a\n    return 0.587 * x', [0.299, 0.587]),
         ('return ((0.13 * a + 0.27) * a + 0.39) * a + 0.71', []), ('return (a ^ (a >> 27)) * 0x94D049BB ^ 73856093', []),
         ('return 0.1234567 * a + 0.7654321 * b + 0.2345678', []), ('return g(a, timeout=0.37)', []),
         ('return g(a, q=0.37)', [0.37]), ('return a * 0.37     # known(the Magnus effect on a cylinder)', []),
         ('# known(Euler buckling, its ends pinned)\n    return a * 0.37', []), ('return a * 0.37     # known()', [0.37]),
         ('"""One.\n\n    known(form: a plate, m)"""\n    return a * 0.37', []), ('return a * 0.37     # tuned', [0.37]))


def _check_known(report):
    """A number an equation, a polynomial, a hash, its place or a flag tells of needs no name; one like it alone does; in
    C too. Naming one changes no meaning, and changing one does."""
    from tools.dev import magic_audit, same_meaning
    got = [[v for _p, _l, _s, v in magic_audit.scan_py('host/terminal/x.py', 'def f(a, b, c):\n    %s\n' % body)]
           for body, _want in KNOWN]
    law = magic_audit.scan_py('host/machine/law/x.py', 'def f(a, timeout=0.37):\n    return a\n')
    c = [[v for _p, _l, _s, v in magic_audit.scan_c('wbc/src/x.c', text)] for text in (
        'float f(float a)\n{\n  return a * 0.37f;\n}\n', '/* known(Huber on a disc) */\nfloat f(float a)\n{\n  return a * 0.37f;\n}\n',
        'int f(int a)\n{\n  return (a ^ (a >> 27U)) * 73856093;\n}\n')]
    report.check('a number is known by its equation, its polynomial, its hash, its place or its flag - none by looking it, '
                 'and no place names one in the law', got == [want for _body, want in KNOWN] and len(law) == 1
                 and c == [[0.37], [], []], ([(b, g) for (b, w), g in zip(KNOWN, got) if g != w], law, c))
    was = 'K = 2.0\ndef f(a):\n    """One."""\n    return a * 0.37 + K\n'
    named = '#: Why.\nSHARE, K = 0.37, 2.0\ndef f(a):\n    """Two."""\n    return a * SHARE + K\n'
    report.check('a number named is the same meaning, one changed another', same_meaning.apart(was, named) == []
                 and same_meaning.apart(was, named.replace('0.37', '0.38')) == ['f'],
                 (same_meaning.apart(was, named), same_meaning.apart(was, named.replace('0.37', '0.38'))))


def _check_magic(report):
    """`tools.dev.magic_static`: a value no definition states is told by its rule, its honest forms are not; what a
    commit adds stops it, a value moved or swapped does not, but none is added under the audit's roots."""
    from tools.dev import magic_static

    def judged(texts):
        return magic_static.judged({path: magic_static.read(path, text) for path, text in texts.items()})
    was = judged(MAGIC)
    got = sorted((rule[6:], path[-4:], line) for rule, path, line, _what in was)
    report.check("a number, a file's name and an address inside a function, a spec's value copied and a constant with "
                 'no reason are told; a named one, an argument, an index and an ending are not',
                 got == [('COPY', 'x.py', 2), ('NAME', 'x.py', 9), ('NAME', 'x.py', 10), ('NUMBER', '/x.c', 5),
                         ('NUMBER', 'x.py', 12), ('UNSAID', '/x.c', 1), ('UNSAID', 'x.py', 3)], got)
    page, core = MAGIC['host/terminal/x.py'], MAGIC['wbc/src/x.c']
    law = {'host/machine/law/x.py': 'def f(a):\n    return a * 0.39\n', 'host/terminal/x.py': page.replace('0.39 * ', '')}
    grew = [[(h['rule'], h['path'][-4:], h['line']) for h in magic_static.grown(judged(dict(MAGIC, **now)), [was])]
            for now in ({'host/terminal/x.py': page.replace('0.39 *', '0.39 * 0.41 *')},
                        {'host/terminal/x.py': page.replace('0.39 *', '0.41 *')},
                        {'host/terminal/x.py': page.replace('0.39 * ', ''), 'host/terminal/y.py': 'def f(a):\n    return 0.39\n'},
                        law, {'wbc/src/x.c': core.replace('0.39f', '0.39f * 0.41f')}, {})]
    report.check("a commit that adds a value stops; one swapped and one moved pass, not into the law's own",
                 grew == [[('MAGIC_NUMBER', 'x.py', 12)], [], [], [('MAGIC_NUMBER', 'x.py', 2)],
                          [('MAGIC_NUMBER', '/x.c', 5)], []], grew)


#: What Python tells a code by, and the numbers of it that are told: a comparison's or a `case`'s, no count's, no name's.
CODES_PY = (('return a if kind == 4 else b', ['4']), ('return a if 7 != kind else b', ['7']),
            ('match kind:\n        case 3:\n            return a\n    return b', ['3']),
            ('return a if kind in (0, 1) or kind == 1 or kind == -1 else b', []),
            ('return a if len(kind) == 4 or kind.ndim == 2 or kind % 8 == 3 or kind & 6 == 6 else b', []),
            ('return a if kind == WAVE else b', []), ('return a if kind == 6 else b     # known(a box in MuJoCo)', []),
            ('"""One.\n\n    known(RFC 6455)"""\n    return a if kind == 9 else b', []))
#: ... and what C does.
CODES_C = (('return (kind == 4U) ? a : b;', ['4']), ('return (7 != kind) ? a : b;', ['7']),
           ('switch (kind) {\n  case 3:\n    a = b;\n    break;\n  default:\n    break;\n  }\n  return a;', ['3']),
           ('return ((kind == 0) || (kind == 1)) ? a : b;', []), ('return ((kind % 4) == 2) ? a : b;', []),
           ('return (n_rows == 3) ? a : b;', []), ('return (kind == WAVE) ? a : b;', []),
           ('return (kind == 5) ? a : b; /* known(Windows: ERROR_ACCESS_DENIED) */', []))


def _check_codes(report):
    """`tools.dev.bare_codes`: a code told apart by a bare number is told, in Python and in C; none, one, a count, a sum, a
    named one and a standard's own are not; and a commit that adds one stops, wherever in the tree."""
    from tools.dev import bare_codes, magic_static
    python = ['def f(a, b, kind):\n    %s\n' % body for body, _want in CODES_PY]
    core = ['int f(int a, int b, int kind)\n{\n  %s\n}\n' % body for body, _want in CODES_C]
    got = [[what.split()[0] for _line, what in bare_codes.of_python(ast.parse(text), text.splitlines())] for text in python]
    got += [[what.split()[0] for _line, what in bare_codes.of_c(text)] for text in core]
    want = [want for _body, want in CODES_PY + CODES_C]
    report.check('a code told by a bare number is told, in Python and in C; a count, a sum, a name and a standard\'s are not',
                 got == want, [(text, g) for text, g, w in zip(python + core, got, want) if g != w])
    stops = [[(h['rule'], h['line']) for h in magic_static.grown(magic_static.judged({path: magic_static.read(path, text)}), [[]])]
             for path, text in (('host/terminal/x.py', python[0]), ('wbc/src/x.c', core[0]), ('wbc/src/x.c', core[-2]))]
    report.check('a commit that adds one stops, in Python and in C; one that names it does not',
                 stops == [[('MAGIC_CODE', 2)], [('MAGIC_CODE', 3)], []], stops)


def test_magic_rules(report):
    """The values no definition states (tools.dev.magic_static) - a number, a file's name, a copy, a constant with no
    reason, a code told by a bare number: each rule bites on a planted fault and lets its honest forms be."""
    _check_known(report)
    _check_magic(report)
    _check_hidden(report)
    _check_codes(report)
