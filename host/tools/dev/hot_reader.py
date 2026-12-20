"""One module's functions as the array rule reads them: what array work each does, and whom each calls.

    module, units, made = hot_reader.read(path, text)     # `Unit`s; the functions given to a compiler

tools/dev/hot_numpy.py judges what these make together.
"""
import ast
import builtins
import collections
import re

#: The libraries, and the names an array module goes by where it is handed on (`world._np`, a card's or a CPU's `xp`).
ARRAYS = frozenset({'numpy', 'scipy', 'cupy', 'torch', 'jax', 'numba', 'numexpr', 'pandas', 'cv2', 'sklearn'})
HANDED = frozenset({'np', '_np', 'xp', 'cp'})
#: An array's own methods that work its elements, named for nothing a list or a dict has; and a loop's reckoning.
WORKED = frozenset({'dot', 'sum', 'mean', 'max', 'min', 'std', 'var', 'prod', 'cumsum', 'cumprod', 'argmax', 'argmin',
                    'argsort', 'argpartition', 'ptp', 'clip', 'any', 'all', 'nonzero', 'searchsorted', 'trace'})
LOOP, COMPREHENSIONS = 'a loop over indexed numbers', (ast.ListComp, ast.GeneratorExp, ast.SetComp, ast.DictComp)
#: Where the cores' calls are.
CORES = 'tools.cores.'
#: What compiles a function it is given, by the module's name; what runs once, by a function's own.
MAKERS = {'bodied': frozenset({'on_body', 'on_args', 'on_shapes'}), 'held': frozenset({'compiled', 'batched'})}
ONCE = re.compile(r'^(__init__|main|_*(laid|lay|compiled?|compiles|glued)|_*re(laid|set|load)\w*|\w+_laid)$')
#: What lays what a function it is handed gives once a key, and keeps it, by the keeper's own name.
KEEPERS = frozenset({'kept', '_scratch'})
#: What hands an array over, its elements not worked: a view or the layout C reads, a type.
HANDS = frozenset({'asarray', 'ascontiguousarray', 'frombuffer', 'as_array', 'dtype', 'bool_', 'intp', 'float32', 'float64',
                   'int8', 'int16', 'int32', 'int64', 'uint8', 'uint16', 'uint32', 'uint64'})
#: A C file as a docstring names it - its function's twin, or its module's -, and how a function's name says it is one.
NAMED, TWINNED = re.compile(r'\b(\w+)\.c\b'), re.compile(r'_(twin|py|fallback)(\.|$)')
#: ... and how a function's docstring says it is one without the file: "`of` in numpy, its twin."
SAID_TWIN = re.compile(r'\bin numpy\b[^.]*\btwin\b|\bnumpy\W+s? ?twin\b')
DEFS = (ast.FunctionDef, ast.AsyncFunctionDef)
#: A unit - a function, a method, a closure, a module's or a class's own level - as `read` lays it: where it begins,
#: whether it runs once (KEPT: its level's or its cache's word; NAMED_SO: its name's alone), what it uses and calls.
KEPT, NAMED_SO = 1, 2
Unit = collections.namedtuple('Unit', 'name at method once twin uses calls gives asks hands')




def _indexes(node):
    """Whether `node` is `a[i]`, not `a['name']`."""
    return isinstance(node, ast.Subscript) and not (isinstance(node.slice, ast.Constant) and isinstance(node.slice.value, str))


def _reckons(node):
    """Whether a loop or a comprehension adds, takes or multiplies what it indexes by no name: array work a step."""
    sums = [n for n in ast.walk(node) if isinstance(n, (ast.BinOp, ast.AugAssign))
            and isinstance(n.op, (ast.Add, ast.Sub, ast.Mult, ast.Div))]
    return any(_indexes(side) for n in sums
               for side in ((n.left, n.right) if isinstance(n, ast.BinOp) else (n.target, n.value)))


def _chain(node):
    """The names of a dotted expression from its root, through the calls in it: `np.zeros(3).sum` is np, zeros, sum."""
    names = []
    while isinstance(node, (ast.Attribute, ast.Call)):
        if isinstance(node, ast.Attribute):
            names.append(node.attr)
            node = node.value
        else:
            node = node.func
    return ([node.id] if isinstance(node, ast.Name) else ['']) + names[::-1]


def _names(node):
    """The plain names of `a` or `a, b`, in order."""
    return [n for n in (node.elts if isinstance(node, ast.Tuple) else [node]) if isinstance(n, ast.Name)]


def _own(body):
    """(the nodes of `body` but its inner functions' bodies, those functions)."""
    nodes, inner = [], []
    left: list[ast.AST] = [ast.Module(body=list(body), type_ignores=[])]     # its own `def`s a level down, as any
    while left:
        node = left.pop()
        nodes.append(node)
        for child in ast.iter_child_nodes(node):
            if isinstance(child, DEFS + (ast.Lambda,)):
                inner.append(child)
                left += [d for d in child.args.defaults + child.args.kw_defaults if d]
                left += getattr(child, 'decorator_list', [])
            else:
                left.append(child)
    return nodes, inner


def _laid_once(nodes):
    """The ids of what `nodes` hand a keeper, by the last name of what is called: `kept` of `raster.kept(...)`."""
    calls = [(n.func, n.args) for n in nodes if isinstance(n, ast.Call)]
    return {id(a) for func, args in calls if getattr(func, 'attr', getattr(func, 'id', '')) in KEEPERS for a in args}


def _inner(name, inner):
    """{the id of each function of `inner`: its name under the unit `name`}, a lambda's its place among them."""
    ordered = sorted(inner, key=lambda f: (f.lineno, f.col_offset))
    return {id(f): '%s.<%s>' % (name, f.name if isinstance(f, DEFS) else 'lambda %d' % k) for k, f in enumerate(ordered, 1)}


def _twin(name, docs):
    """The C files the function `name` is the twin of by the docstrings over it, its own the last; '' any C's, where it
    says twin and names none."""
    told = TWINNED.search(name) or SAID_TWIN.search(' '.join(docs[-1].split()))
    return sorted({c for d in docs for c in NAMED.findall(d)}) or [''] * bool(told)


def _imports(nodes):
    """{a name a module binds by an import: what it names, dotted}."""
    bound = {}
    for node in nodes:
        if isinstance(node, ast.Import):
            bound.update({a.asname or a.name.split('.')[0]: a.name if a.asname else a.name.split('.')[0]
                          for a in node.names})
        elif isinstance(node, ast.ImportFrom) and node.module:
            bound.update({a.asname or a.name: '%s.%s' % (node.module, a.name) for a in node.names})
    return bound


def _starred(nodes):
    """Whether a module takes every name an array library has: `from numpy import *`."""
    return any(isinstance(n, ast.ImportFrom) and n.module and n.names[0].name == '*' and n.module.split('.')[0] in ARRAYS
               for n in nodes)


class Reader:

    """One module's units."""

    def __init__(self, path, tree):
        name, nodes = path[len('host/'):-len('.py')].replace('/', '.'), list(ast.walk(tree))
        self.module, self.units, self.made = name.removesuffix('.__init__'), [], set()
        self.bound, self.starred = _imports(nodes), _starred(nodes)
        self.lends = {f.name: [self.bound.get(n.id, '') for n in _names(at.value)] for f in tree.body
                      if isinstance(f, DEFS) for at in ast.walk(f) if isinstance(at, ast.Return)}
        self.arrays = HANDED | {k for k, v in self.bound.items() if v.split('.')[0] in ARRAYS}
        self._renamed([n for n in nodes if isinstance(n, ast.Assign)])
        self.methods = {'%s.%s' % (c.name, f.name) for c in tree.body if isinstance(c, ast.ClassDef)
                        for f in c.body if isinstance(f, DEFS)}
        self._level(tree)

    def _renamed(self, assigned):
        """Every other name the module gives an array library, or a function of one, taken for it."""
        for node in assigned:
            if self._arrayed(node.value):
                self.arrays |= {t.id for t in _names(node.targets[0])}
                self.bound.update({t.id: '' for t in _names(node.targets[0])})

    def _level(self, tree):
        """The units of the module's own level, its functions and its classes."""
        env = {s.name: s.name for s in tree.body if isinstance(s, DEFS + (ast.ClassDef,))}
        docs = [ast.get_docstring(tree) or '']
        self._unit('', 1, '', [s for s in tree.body if not isinstance(s, DEFS + (ast.ClassDef,))], env, docs, KEPT)
        for s in tree.body:
            if isinstance(s, DEFS):
                self._function(s.name, '', s, env, docs)
            elif isinstance(s, ast.ClassDef):
                inner = docs + [ast.get_docstring(s) or '']
                self._unit(s.name, s.lineno, s.name, [x for x in s.body if not isinstance(x, DEFS)], env, inner, KEPT)
                for f in [f for f in s.body if isinstance(f, DEFS)]:
                    self._function('%s.%s' % (s.name, f.name), s.name, f, env, inner)

    def _function(self, name, owner, node, env, docs, kept=False):
        doc = '' if isinstance(node, ast.Lambda) else ast.get_docstring(node) or ''
        cached = any('cache' in ast.unparse(d) for d in getattr(node, 'decorator_list', ()))
        self._unit(name, node.lineno, owner, node.body if isinstance(node.body, list) else [node.body], env, docs + [doc],
                   KEPT if cached or kept else NAMED_SO * bool(ONCE.match(name.rsplit('.', 1)[-1])))

    def _told(self, node, owner, env):
        """The unit or the import `node` names, dotted; '' where it names neither."""
        if isinstance(node, ast.Name):
            return '%s.%s' % (self.module, env[node.id]) if node.id in env else self.bound.get(node.id, '')
        if not isinstance(node, ast.Attribute):
            return ''
        on = node.value
        if isinstance(on, ast.Name) and on.id == 'self' and '%s.%s' % (owner, node.attr) in self.methods:
            return '%s.%s.%s' % (self.module, owner, node.attr)
        module = self.bound.get(on.id, '') if isinstance(on, ast.Name) else ''.join(self._lent(on)[:1])
        return module and '%s.%s' % (module, node.attr)

    def _arrayed(self, node):
        """Whether `node` is an array library or a function of one, or imports one by its name."""
        if isinstance(node, ast.Call):
            told = node.args[0].value if node.args and isinstance(node.args[0], ast.Constant) else ''
            return _chain(node.func)[-1] in ('import_module', '__import__') and str(told).split('.')[0] in ARRAYS
        chain = _chain(node)
        return isinstance(node, (ast.Name, ast.Attribute)) and (
            chain[0] in self.arrays and chain[-1] not in HANDS and len(chain) < 4
            and (chain[0] in self.bound or len(chain) > 1) or bool(HANDED.intersection(chain[1:-1])))

    def _lent(self, node):
        """The modules a call of this module's own function gives: one imported late, where it is first asked of."""
        return self.lends.get(node.func.id, []) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) else []

    def _called(self, node, owner, env):
        """What the call `node` does as array work, '' where it does none."""
        chain = _chain(node.func)
        held = chain[0] in self.arrays and (len(chain) > 1 or chain[0] in self.bound)
        if (held or HANDED.intersection(chain[1:-1])) and chain[-1] not in HANDS:
            return '.'.join(chain)
        if chain[-1] in WORKED and len(chain) > 1 and not self._told(node.func, owner, env):
            return '.' + chain[-1]
        unbound = len(chain) == 1 and chain[0] not in env and not hasattr(builtins, chain[0])
        return chain[0] if self.starred and unbound else ''

    def _spared(self, body):
        """The line of a function's `body` past which it runs only where a core gave it nothing: `got = way.gaps(..)`,
        `if got is not None: return got`, what follows its numpy for a host without the C."""
        cores = {n.targets[0].id for n in body if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Name)
                 and isinstance(n.value, ast.Call)
                 and self.bound.get(_chain(n.value.func)[0], '').startswith(CORES)}
        return next((n.lineno for n in body if isinstance(n, ast.If) and isinstance(n.body[-1], ast.Return)
                     and any(isinstance(t, ast.Name) and t.id in cores for t in ast.walk(n.test))), 0)

    def _uses(self, nodes, owner, env):
        """[(line, what)] of the array work among `nodes`."""
        uses = []
        for node in nodes:
            if isinstance(node, ast.Call):
                what = self._called(node, owner, env)
            elif isinstance(node, (ast.BinOp, ast.AugAssign)) and isinstance(node.op, ast.MatMult):
                what = '@'
            else:
                what = LOOP if isinstance(node, (ast.For, ast.While) + COMPREHENSIONS) and _reckons(node) else ''
            uses += [(node.lineno, what)] if what else []
        return sorted(uses)

    def _compiled(self, nodes, named, owner, env):
        """The ids of the functions among `nodes` given to a compiler (MAKERS), each told in `made`."""
        given = set()
        for node in [n for n in nodes if isinstance(n, ast.Call) and n.args]:
            chain = _chain(node.func)
            maker = self.bound.get(chain[0], chain[0]).rsplit('.', 1)[-1]
            if len(chain) == 2 and chain[1] in MAKERS.get(maker, ()):
                first = node.args[0]
                self.made.add(self._told(first, owner, env) or '%s.%s' % (self.module, named.get(id(first))))
                given.add(id(first))
        return given

    def _ties(self, nodes, given, owner, env):
        """(what `nodes` call, what they hand on as a value, the names they ask of objects, those they hand on)."""
        called = {id(n.func) for n in nodes if isinstance(n, ast.Call)}
        calls, gives, asks, hands = set(), set(), set(), set()
        for node in nodes:
            if id(node) in given or not isinstance(node, (ast.Name, ast.Attribute)) or not isinstance(node.ctx, ast.Load):
                continue
            told, call = self._told(node, owner, env), id(node) in called
            if told:
                (calls if call else gives).add(told)
            elif isinstance(node, ast.Attribute):
                (asks if call else hands).add(node.attr)
        return [sorted(s) for s in (calls, gives, asks, hands)]

    def _unit(self, name, at, owner, body, env, docs, once):
        nodes, inner = _own(body)
        named = _inner(name, inner)
        env = dict(env, **{f.name: named[id(f)] for f in inner if isinstance(f, DEFS)})
        for node in [n for n in nodes if isinstance(n, ast.Assign)]:
            self.bound.update({t.id: m for t, m in zip(_names(node.targets[0]), self._lent(node.value)) if m})
        uses, given = self._uses(nodes, owner, env), self._compiled(nodes, named, owner, env)
        spared = self._spared(body)
        uses, twin = [use for use in uses if not spared or use[0] < spared], _twin(name, docs)
        self.units.append(Unit(name, at, bool(owner) and name.count('.') == 1 and '<' not in name, once, twin, uses,
                               *self._ties(nodes, given, owner, env)))
        laid = _laid_once(nodes)
        for f in inner:
            self._function(named[id(f)], owner, f, env, docs, id(f) in laid)


def read(path, text):
    """(the module's name, its units, what it has compiled) of `path`'s `text`; a text that is no Python holds none."""
    try:
        got = Reader(path, ast.parse(text))
    except SyntaxError:
        return path, [], []
    return got.module, got.units, sorted(got.made)
