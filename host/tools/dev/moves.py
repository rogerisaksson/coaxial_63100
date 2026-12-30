"""A state machine hidden in branches: a kept state's moves, that a function's `if`s ask and set.

    moves.in_python(node)                  # how many the Python function `node` makes
    moves.in_c(head, body, blocks)         # ... a C function, its blocks as `measured` reads them

A state is kept from call to call in a place of an object: an attribute, an entry by a constant key, a global; in C a
field through a pointer, or a variable the function declares nowhere. From turn to turn of a loop the function's own
variables keep one. A move lays a constant there - a number, a word, a name in capitals, true, None - in a branch, where
a condition of the same function, or of the same loop, asks that very place; the same constant laid there again is the
same move. One is a latch. Two and more are a machine nobody has written down: its states are what the flags happen to spell together, its moves stand where the branches fell,
and no log can tell one. An object's flags are told over all its methods by machines.py; here one function is, in C too.

A machine told as one has none: the state in one place, its moves in a `switch`, a `match` or a table on it, or laid by
one expression (`state = NEXT[state, event]`, `state = a if held else b`). Nor is it a move to let go of what a condition
found held (`if self.f is not None: ...; self.f = None`), or to count (`n += 1`).
"""
import ast
import collections
import re

DEFS = (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda, ast.ClassDef)
#: Where a Python statement holds its own statements.
PARTS = ('body', 'orelse', 'finalbody', 'handlers', 'cases')
CONDITIONS, LOOPS = (ast.If, ast.IfExp, ast.While), (ast.For, ast.AsyncFor, ast.While)
#: C's words for a place, a constant and what asks; a cast before a number is none of the constant's. An assignment is a
#: statement of its own: a declaration's first value is none.
PLACE = r'[A-Za-z_]\w*(?:\s*(?:->|\.)\s*\w+|\s*\[[^\[\]]*\])*'
CONSTANT = r'-?\s*(?:\([\w \*]+\)\s*)?(?:\d[\w.]*|true|false|NULL|[A-Z][A-Z0-9_]+)'
LAID = re.compile(r'(?<=[;{}):])\s*(%s)\s*=\s*(%s)\s*;' % (PLACE, CONSTANT))
ASKED, SWITCHED, PICKED = re.compile(r'\b(?:if|while)\s*\('), re.compile(r'\bswitch\s*\('), re.compile(r'\?')
NONE, LOOPED = 'NULL', ('for', 'while', 'do')


def _place(node, shared):
    """The text of a place a state is kept in, `x.get('k')` the entry `x['k']`; None of any other. `shared` the names that
    keep one: the function's global and nonlocal ones, a loop's own."""
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == 'get' and node.args:
        node = ast.Subscript(node.func.value, node.args[0], ast.Load())
    kept = (isinstance(node, ast.Attribute) or isinstance(node, ast.Name) and node.id in shared
            or isinstance(node, ast.Subscript) and isinstance(node.slice, ast.Constant))
    return ast.unparse(node) if kept else None


def _asked(nodes, shared):
    """The places the conditions among `nodes` ask."""
    return {_place(n, shared) for one in nodes if isinstance(one, CONDITIONS) for n in ast.walk(one.test)} - {None}


def _constant(node):
    """Whether `node` is a constant: a literal, one with its sign, a name in capitals."""
    node = node.operand if isinstance(node, ast.UnaryOp) else node
    return isinstance(node, ast.Constant) or (getattr(node, 'attr', '') or getattr(node, 'id', '')).isupper()


def _own(node):
    """The nodes of a function's own body, its inner functions' left out."""
    left = list(node.body)
    while left:
        one = left.pop()
        if not isinstance(one, DEFS):
            yield one
            left += list(ast.iter_child_nodes(one))


def _laid(statement):
    """[(target, value)] of an assignment, a row of them one by one."""
    if isinstance(statement, ast.AnnAssign):
        return [(statement.target, statement.value)] if statement.value else []
    if not isinstance(statement, ast.Assign):
        return []
    value = statement.value
    return [pair for target in statement.targets
            for pair in (zip(target.elts, value.elts) if isinstance(target, ast.Tuple) and isinstance(value, ast.Tuple)
                         else [(target, value)])]


def _moves(statement, shared, told, found):
    """[(a place, the constant laid there)] an assignment in a branch moves: where no machine is `told` by the place, and
    nothing its conditions `found` held is let go of."""
    laid = [(_place(target, shared), value) for target, value in _laid(statement)]
    return [(place, ast.unparse(value)) for place, value in laid if place and place not in told and _constant(value)
            and not (place in found and isinstance(value, ast.Constant) and value.value is None)]


def _moved(body, shared, held):
    """The moves of `body`, [(a place, its constant)]: `held` what is known of where it stands - whether in a branch, the
    places its machine is told by, those its conditions found held."""
    branch, told, found = held
    out = []
    for node in body:
        if isinstance(node, DEFS):
            continue
        out += _moves(node, shared, told, found) if branch else []
        asks = {_place(n, shared) for n in ast.walk(node.test)} - {None} if isinstance(node, ast.If) else set()
        on = {_place(node.subject, shared)} if isinstance(node, ast.Match) else set()
        inner = (branch or isinstance(node, ast.If), told | on, found | asks)
        out += [move for part in PARTS for move in _moved(getattr(node, part, []), shared, inner)]
    return out


def _asked_of(moves, asked):
    """How many of `moves` lay another constant in a place that is `asked`."""
    return len({(place, laid) for place, laid in moves if place in asked})


def _looped(loop):
    """How many moves of its own variables a `loop` hides in its branches."""
    nodes = list(_own(loop))
    names = {n.id for n in nodes if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
    asked = _asked(nodes + [loop] * isinstance(loop, ast.While), names) & names
    return _asked_of(_moved(loop.body, names, (False, frozenset(), frozenset())), asked)


def in_python(node):
    """The most moves the Python function `node` hides in its branches: of the states it keeps, or of a loop's own."""
    nodes = list(_own(node))
    shared = {name for n in nodes if isinstance(n, (ast.Global, ast.Nonlocal)) for name in n.names}
    asked = _asked(nodes, shared)
    kept = _asked_of(_moved(node.body, shared, (False, frozenset(), frozenset())), asked)
    return max([kept] + [_looped(n) for n in nodes if isinstance(n, LOOPS)])


def _closed(text, at):
    """Where the parenthesis open at `at` closes."""
    level = 0
    for n in range(at, len(text)):
        level += (text[n] == '(') - (text[n] == ')')
        if level == 0:
            return n
    return len(text)


def _bare(text):
    return re.sub(r'\s+', '', text)


def _declared(name, head, body):
    """Whether `name` is a parameter or a variable of the function: a type's word, stars or none, then the name."""
    return re.search(r'\w[\s*]*[\s*](?:const\s+|restrict\s+)*%s\s*(?:[=;,)\[]|$)' % re.escape(name),
                     re.sub(r'\breturn\b', ';', head + ';' + body)) is not None


def _asks(body):
    """[(where, what)] each condition of a C `body` asks: an `if`'s, a `while`'s, a pick's."""
    conditions = [(m.start(), _bare(body[m.end() - 1:_closed(body, m.end() - 1)])) for m in ASKED.finditer(body)]
    return conditions + [(m.start(), _bare(body[max(body.rfind(c, 0, m.start()) for c in ';{}=') + 1:m.start()]))
                         for m in PICKED.finditer(body)]


def _header(body, begun):
    """What the block of a C `body` that opens at `begun` is headed by in parentheses, '' where nothing."""
    text, level = body[:begun].rstrip(), 0
    for at in range(len(text) - 1, -1, -1) if text.endswith(')') else ():
        level += (text[at] == ')') - (text[at] == '(')
        if level == 0:
            return _bare(text[at:])
    return ''


def _reads(place):
    """What finds the C `place` in a text without spaces."""
    return re.compile(r'(?<![\w>.])%s(?!\w)' % re.escape(place))


def _hidden(laid, body, inside):
    """Whether the constant `laid` in a C `body` is a move no machine tells: in a branch of the blocks it stands `inside`,
    none of them a `switch` on its place, and no pointer let go of where a condition found one."""
    reads = _reads(_bare(laid.group(1)))
    over = [_bare(body[max(body.rfind(c, 0, b[1]) for c in ';{}') + 1:b[1]]) for b in inside]
    told = any(SWITCHED.search(text) and reads.search(text) for text in over)
    let_go = laid.group(2) == NONE and any(map(reads.search, over))
    return any(b[0] in ('if', 'else') for b in inside) and not told and not let_go


def _asking(inside, body, asks, reads):
    """Where each loop of the blocks a move stands `inside` opens that asks what is moved: in its header, or in a condition
    of the `asks` between its braces."""
    return [begun for opens, begun, end in (block[:3] for block in inside) if opens in LOOPED
            and (reads.search(_header(body, begun)) or any(begun < at < end and reads.search(text) for at, text in asks))]


def in_c(head, body, blocks):
    """The most moves a C function hides in its branches: of the states it keeps, or of one loop's own variables - by the
    `head` of the function, the `body` and the `blocks` of that, [(what opens it, where, its end, its depth)]."""
    asks, kept, looped = _asks(body), set(), collections.defaultdict(set)
    for laid in LAID.finditer(body):
        inside = [block for block in blocks if block[1] < laid.start() < block[2]]
        if not _hidden(laid, body, inside):
            continue
        place = _bare(laid.group(1))
        reads, move = _reads(place), (place, _bare(laid.group(2)))
        if '->' not in place and _declared(re.split(r'\W', place, maxsplit=1)[0], head, body):
            for begun in _asking(inside, body, asks, reads):
                looped[begun].add(move)
        elif any(reads.search(text) for _at, text in asks):
            kept.add(move)
    return max(len(kept), *map(len, looped.values()), 0)
