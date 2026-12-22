"""The functions' aerospace limits: counts against ones by hand, growth, a split, a waiver."""

#: A C kernel counted by hand: three levels; the inner loop's `if` and `||`, its `?:` none.
C = ('/* if (x) && */\n#if defined(A) && defined(B)\n#endif\nint f(int a, const float *b, int (*g)(int, int))\n{\n'
     '  int s = 0;\n  if ((a > 0) && (b != 0))\n  {\n    for (int i = 0; i < a; i++)\n    {\n'
     '      if ((b[i] > 0.0f) || (i == 2))\n      {\n        s += (a > i) ? 1 : 0;\n      }\n    }\n  }\n'
     '  while (s > 9)\n  {\n    s--;\n  }\n  switch (s)\n  {\n    case 1: break;\n    case 2: break;\n  }\n  return s;\n}\n')
#: A Python function counted by hand: 1 + for, if, and, elif, the comprehension, its if, except, the choice; an elif is no level.
PY = ('def outer(self, a, *, b=1):\n    """One.\n\n    Two."""\n    for x in a:\n        if x and b:\n            pass\n'
      '        elif x:\n            pass\n    y = [i for i in a if i]\n    try:\n        y = 1 if b else 2\n'
      '    except ValueError:\n        pass\n    def inner(c):\n        return c if c else 0\n    return inner(y)\n')


def _check_counts(report, measured):
    """Each measure's count is the one by hand, comments, directives and inner functions left out."""
    c = measured.of_c('wbc/src/x.c', C)
    board = measured.of_c('board/src/x.c', C)
    python = measured.of_python(PY)
    split = 'static int g(int a)\n{\n  while (a > 9)\n  {\n    a--;\n  }\n  return a;\n}\n' \
            'int f(int a)\n{\n  for (int i = 0; i < a; i++)\n  {\n    if (i > 2)\n    {\n      a = g(a);\n    }\n  }\n  return a;\n}\n'
    loops = [row[2]['FN_LOOP'] for text in (split, split.replace('a = g(a)', 'a = h(a)')) for row in measured.of_c('wbc/src/x.c', text)]
    report.check('a loop that calls one that loops is not the innermost: an inner loop given a function of its own adds none',
                 loops == [0, 0, 0, 1], loops)
    report.check('a C function reads as counted by hand: a kernel, and one of the board with its parameters',
                 c == [['f', 5, {'FN_DEPTH': 3, 'FN_LOOP': 2, 'FN_AOS': 0}]]
                 and board == [['f', 5, {'FN_DEPTH': 3, 'FN_PARAMS': 3}]], (c, board))
    aos = 'void f(const p_t *p, const float *x, int n)\n{\n  for (int i = 0; i < n; i++)\n  {\n' \
          '    s += (p[i].x * x[i]) + g->w[i] + q[k[i]]->y + ENDS[i].a;\n  }\n  s += p[0].x;\n}\n'
    walked = [row[2].get('FN_AOS') for folder in ('wbc', 'board') for row in measured.of_c(folder + '/src/x.c', aos)]
    report.check("a kernel's loop reading an indexed element's member is an array of structs: a field's own array is "
                 "none, nor a constant's table, a read outside a loop, the board", walked == [2, None], walked)
    report.check('a Python function reads as counted by hand, its docstring and its inner function apart',
                 python == [['outer', 1, {'FN_PATHS': 9, 'FN_DEPTH': 2, 'FN_LINES': 14, 'FN_PARAMS': 1}],
                            ['outer.inner', 15, {'FN_PATHS': 2, 'FN_DEPTH': 0, 'FN_LINES': 2, 'FN_PARAMS': 1}]], python)


#: A Lisp text counted by hand: 1 + if, when, and, two cond clauses, two case clauses; three levels; its comment's and
#: its string's words none, nor the package.
LISP = ('(defpackage :p (:use :cl))\n;; (if (when\n(defparameter *a* 1)\n(defmodifier lean (x)\n  "(if x)"\n'
        '  (if (and x *a*)\n      (when x (cond ((plusp x) 1) (t 2)))\n      (case x (1 :a) (t :b))))\n')


def _check_lisp(report, measured):
    """A Lisp text's defining forms read as counted by hand."""
    got = measured.of_lisp(LISP)
    report.check("a Lisp text's forms read as counted by hand: their paths and levels, comments and strings aside",
                 got == [['*a*', 3, {'FN_PATHS': 1, 'FN_DEPTH': 0}], ['lean', 4, {'FN_PATHS': 8, 'FN_DEPTH': 3}]], got)


def _check_growth(report, measured):
    """Past a limit a function may stay or be split, not go further; a new one is held; a waiver at its line is let be."""
    def forked(name, n):
        return 'def %s(a):\n' % name + '    if a:\n        a = 1\n' * n

    def told(now, was):
        hits = measured.grown({p: measured.read(p, s) for p, s in now.items()},
                              [{p: measured.read(p, s) for p, s in was.items()}])
        return [(h['rule'], h['path'], h['line']) for h in hits]
    was, a, b = {'host/a.py': forked('f', 20)}, 'host/a.py', 'host/b.py'
    got = [told({a: forked('f', 21)}, was), told({a: forked('f', 20)}, was), told({b: forked('f', 20)}, was),
           told({a: forked('f', 14) + forked('g', 17)}, was), told({a: forked('f', 20), b: forked('g', 16)}, was),
           told({a: '# measured(FN_PATHS): split, the pass ran 4 % slower\n' + forked('f', 25)}, was)]
    report.check('a function further past its limit is told, and a new one past it; one that stands, moves, is split or '
                 'says what its split cost is not',
                 got == [[('FN_PATHS', a, 1)], [], [], [], [('FN_PATHS', b, 1)], []], got)


def test_function_measures(report):
    """The functions' limits (tools.dev.measured): counted, grown, waived."""
    from tools.dev import measured
    _check_counts(report, measured)
    _check_lisp(report, measured)
    _check_growth(report, measured)
