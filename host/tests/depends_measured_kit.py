"""The functions' aerospace limits: counts against ones by hand, growth, a split, a waiver."""

#: A C kernel counted by hand: three levels; an `if` in an `if` over a loop; the inner loop's `if` and `||`, its `?:` none.
C = ('/* if (x) && */\n#if defined(A) && defined(B)\n#endif\nint f(int a, const float *b, int (*g)(int, int))\n{\n'
     '  int s = 0;\n  if ((a > 0) && (b != 0))\n  {\n    for (int i = 0; i < a; i++)\n    {\n'
     '      if ((b[i] > 0.0f) || (i == 2))\n      {\n        s += (a > i) ? 1 : 0;\n      }\n    }\n  }\n'
     '  while (s > 9)\n  {\n    s--;\n  }\n  switch (s)\n  {\n    case 1: break;\n    case 2: break;\n  }\n  return s;\n}\n')
#: A Python function counted by hand: 1 + for, if, and, elif, the comprehension, its if, except, the choice; an elif is no
#: level, and no `if` inside its `if`.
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
                 c == [['f', 5, {'FN_DEPTH': 3, 'FN_NESTED': 1, 'FN_MOVES': 0, 'FN_LOOP': 2, 'FN_AOS': 0}]]
                 and board == [['f', 5, {'FN_DEPTH': 3, 'FN_NESTED': 1, 'FN_MOVES': 0, 'FN_PARAMS': 3}]], (c, board))
    aos = 'void f(const p_t *p, const float *x, int n)\n{\n  for (int i = 0; i < n; i++)\n  {\n' \
          '    s += (p[i].x * x[i]) + g->w[i] + q[k[i]]->y + ENDS[i].a;\n  }\n  s += p[0].x;\n}\n'
    walked = [row[2].get('FN_AOS') for folder in ('wbc', 'board') for row in measured.of_c(folder + '/src/x.c', aos)]
    report.check("a kernel's loop reading an indexed element's member is an array of structs: a field's own array is "
                 "none, nor a constant's table, a read outside a loop, the board", walked == [2, None], walked)
    report.check('a Python function reads as counted by hand, its docstring and its inner function apart',
                 python == [['outer', 1, {'FN_PATHS': 9, 'FN_DEPTH': 2, 'FN_NESTED': 0, 'FN_MOVES': 0, 'FN_LINES': 14, 'FN_PARAMS': 1}],
                            ['outer.inner', 15, {'FN_PATHS': 2, 'FN_DEPTH': 0, 'FN_NESTED': 0, 'FN_MOVES': 0, 'FN_LINES': 2, 'FN_PARAMS': 1}]], python)


#: C and Python bodies, how many `if`s of each stand inside another counted by hand: none in a chain, beside one, in a
#: machine's state or an inner function; one under an `else`, over a loop, in a machine in an `if`; two one in the other.
C_NESTED = (('if (a) { x(); } else if (b) { y(); } else { z(); }', 0), ('if (a) { x(); } if (b) { y(); }', 0),
            ('switch (s) { case 1: if (a) { x(); } break; default: break; }', 0),
            ('for (;;) { if (a) { continue; } if (b) { break; } }', 0), ('if (a) { x(); } else { if (b) { y(); } }', 1),
            ('if (a) { for (;;) { if (b) { y(); } } }', 1), ('if (a) { switch (s) { case 1: if (b) { y(); } break; } }', 1),
            ('if (a) { if (b) { if (c) { y(); } } }', 2), ('if (a) { x = b ? 1 : 2; }', 0))
PY_NESTED = (('if a:\n  x\nelif b:\n  y\nelse:\n  z', 0), ('if a:\n  x\nif b:\n  y', 0),
             ('if a:\n  def g():\n    if b:\n      y', 0), ('for a in b:\n  if a:\n    continue\n  if b:\n    break', 0),
             ('match s:\n  case 1:\n    if a:\n      x', 0), ('if a:\n  x\nelse:\n  if b:\n    y', 1),
             ('if a:\n  for x in b:\n    if x:\n      y', 1), ('if a:\n  try:\n    x\n  except E:\n    if b:\n      y', 1),
             ('if a:\n  if b:\n    if c:\n      y', 2), ('if a:\n  x\nelif b:\n  if c:\n    y', 1), ('if a:\n  x = 1 if b else 2', 0))


def _check_nested(report, measured):
    """An `if` inside an `if` is told in C and Python, by hand and at the commit; one its line answers for is let be."""
    c = [measured.of_c('comms/src/x.c', 'void f(void)\n{\n  %s\n}\n' % text)[0][2]['FN_NESTED'] for text, _n in C_NESTED]
    python = [measured.of_python('def f():\n' + ''.join('  %s\n' % line for line in text.split('\n')))[0][2]['FN_NESTED']
              for text, _n in PY_NESTED]
    report.check('an `if` in a branch of another is counted as by hand, C and Python, whatever stands between',
                 c == [n for _text, n in C_NESTED] and python == [n for _text, n in PY_NESTED], (c, python))
    flat, nested = 'def f(a, b):\n  if a and b:\n    a = 1\n', 'def f(a, b):\n  if a:\n    if b:\n      a = 1\n'
    in_c = 'static int f(int a, int b)\n{\n  if (a > 0)\n  {\n    if (b > 0)\n    {\n      a = b;\n    }\n  }\n  return a;\n}\n'
    waived = '# measured(FN_NESTED): joined, the look read both of 64 things: 4.1 us for 2.9\n' + nested
    told = [[(h['rule'], h['path'], h['line'], h['detail']) for h in measured.grown(
                {path: measured.read(path, now)}, [{path: measured.read(path, was)}] if was else [{}])]
            for path, now, was in (('host/a.py', nested, flat), ('host/a.py', nested, ''), ('comms/src/a.c', in_c, ''),
                                   ('host/a.py', flat, nested), ('host/a.py', waived, flat))]
    report.check('the commit that lays an `if` inside an `if` is stopped, in C and Python; one that takes it out, or says '
                 'at its line what the flat form cost, is not',
                 told == [[('FN_NESTED', 'host/a.py', 1, 'f: 1, the most 0')], [('FN_NESTED', 'host/a.py', 1, 'f: 1, the most 0')],
                          [('FN_NESTED', 'comms/src/a.c', 2, 'f: 1, the most 0')], [], []], told)


def _check_aside(report, measured):
    """What is read for its branches alone: a test, a harness, a header, a paper's text, a page of rows."""
    nested = 'def f(a, b):\n  if a:\n    if b:\n      a = 1\n'
    in_c = 'static int f(int a, int b)\n{\n  if (a > 0)\n  {\n    if (b > 0)\n    {\n      a = b;\n    }\n  }\n  return a;\n}\n'
    read = {'host/tests/x.py': nested, 'host/tools/notebooks/x.py': nested, 'host/tools/dev/x_rows.py': nested,
            'filter/test/harness.c': in_c, 'filter/inc/x.h': in_c}
    told = {path: [past for _name, _line, past in measured.read(path, text)] for path, text in read.items()}
    report.check('an `if` inside another is told in a test, a harness, a header, a paper and a page of rows too',
                 all(measured.owned(path) for path in read) and all(got == [{'FN_NESTED': 1}] for got in told.values()), told)
    long = 'def f(a, b, c, d, e, g, h, i, j):\n' + '  a = b\n' * 200
    past = [measured.read(path, long) for path in ('host/tests/x.py', 'host/tools/dev/x.py')]
    report.check('and nothing but its branches: a test of 200 lines and nine arguments is told of no limit, a tool is',
                 past[0] == [] and set(past[1][0][2]) == {'FN_LINES', 'FN_PARAMS'}, past)


#: C and Python bodies, the moves of a kept state each hides in its branches counted by hand. Hidden: flags asked and set
#: here and there, by a word, a number or None, of an object's or a file's own; a loop's variables from turn to turn.
#: None: a machine told by a `switch`, a `match`, a table or one expression, what a condition found held let go of, a
#: count, a declaration, what no condition asks.
C_MOVES = (('if (s->on && lost) { s->on = false; } if (!s->on && heard) { s->on = true; }', 2),
           ('if (kept.stage == OFF) { kept.stage = ARMED; } else if (due) { kept.stage = OFF; } else { }', 2),
           ('int at = 0; for (;;) { if (at == 0) { at = 1; } else { at = 0; } }', 2),
           ('if (!s->on) { s->on = true; }', 1), ('s->on = (s->on || heard) && !lost;', 0),
           ('switch (s->stage) { case OFF: if (heard) { s->stage = ARMED; } break; default: s->stage = OFF; break; }', 0),
           ('if (p->file != NULL) { shut(p->file); p->file = NULL; } if (p->sock != NULL) { p->sock = NULL; }', 0),
           ('if (s->n > 3) { s->n++; } if (s->n < 1) { s->n += 2; }', 0),
           ('if (lost) { s->on = false; } if (heard) { s->on = true; }', 0),
           ('if (a) { double least = 0.0; int on = 1; use(least, on); }', 0))
PY_MOVES = (('if self.on and lost:\n  self.on = False\nif not self.on and heard:\n  self.on = True', 2),
            ("if g.get('stage') == 'off':\n  g['stage'] = 'armed'\nelif due:\n  g['stage'] = 'off'", 2),
            ('if self.on:\n  self.on, self.at = False, None\n  if self.at is None:\n    self.at = 0', 3),
            ('global ON\nif ON:\n  ON = False\nelse:\n  ON = True', 2),
            ("was = 'a'\nfor x in y:\n  if was == 'a':\n    was = 'b'\n  else:\n    was = 'a'", 2),
            ('if not self.on:\n  self.on = True', 1), ('self.on = (self.on or heard) and not lost', 0),
            ("match self.stage:\n  case 'off':\n    if heard:\n      self.stage = 'armed'\n  case _:\n    self.stage = 'off'", 0),
            ("if self.stage in NEXT:\n  self.stage = NEXT[self.stage, event]", 0),
            ('if self.f is not None:\n  self.f.close()\n  self.f = None\nif self.s:\n  self.s = None', 0),
            ('if self.n > 3:\n  self.n += 1\nif self.n < 1:\n  self.n -= 1', 0),
            ('if lost:\n  self.on = False\nif heard:\n  self.on = True', 0))


def _check_moves(report, measured):
    """A state machine hidden in branches is told in C and Python, by hand and at the commit; one written down is not."""
    c = [measured.of_c('comms/src/x.c', 'void f(state_t *s, port_t *p, bool lost, bool heard, bool due, bool a)\n{\n  %s\n}\n'
                       % text)[0][2]['FN_MOVES'] for text, _n in C_MOVES]
    python = [measured.of_python('def f(self, g):\n' + ''.join('  %s\n' % line for line in text.split('\n')))[0][2]['FN_MOVES']
              for text, _n in PY_MOVES]
    report.check('the moves of a state its function asks and sets are counted as by hand, C and Python; a machine told as one, '
                 'a thing let go of, a count and a declaration have none',
                 c == [n for _text, n in C_MOVES] and python == [n for _text, n in PY_MOVES], (c, python))
    machine = 'def f(self):\n' + ''.join('  %s\n' % line for line in PY_MOVES[0][0].split('\n'))
    in_c = 'static void f(state_t *s, bool lost, bool heard)\n{\n  %s\n}\n' % C_MOVES[0][0]
    waived = '# measured(FN_MOVES): reckoned in one place, the poll took 61 ns for 48\n' + machine
    told = [[(h['rule'], h['path'], h['line']) for h in measured.grown(
                {path: measured.read(path, now)}, [{path: measured.read(path, was)}] if was else [{}])]
            for path, now, was in (('host/a.py', machine, ''), ('comms/src/a.c', in_c, ''), ('host/a.py', machine, machine),
                                   ('host/a.py', waived, ''))]
    report.check('the commit that hides a state machine in branches is stopped, in C and Python; one that stood is not, nor '
                 'one that says at its line what the machine told cost',
                 told == [[('FN_MOVES', 'host/a.py', 1)], [('FN_MOVES', 'comms/src/a.c', 2)], [], []], told)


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
    _check_nested(report, measured)
    _check_aside(report, measured)
    _check_moves(report, measured)
    _check_lisp(report, measured)
    _check_growth(report, measured)
