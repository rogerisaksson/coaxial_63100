"""The CPython glue's C held to its references: none made while another's error is pending.

    from tools.dev import leak_glue
    hits = leak_glue.scan(rel, src, known)      # LEAK_PYREF hits of one glue text; `known` = glue(texts)

A call that makes a new reference (MAKES, or a glue function of `PyObject *`) returns NULL with an error set where
it fails. Where `x = <such a call>(...)` is followed by another call into the C-API before `x` is tested against
NULL, that call runs with the error pending - an object allocated over it (round 7's C1 in quick_law.c). Two such
calls in one initializer, or one beside another C-API call in a call's arguments, are the same fault: C sequences
neither. A test is `x == NULL`, `x != NULL`, `!x`, `x ?`, `x &&`, `x ||`, `return x`, or the assignment itself
parenthesised and tested (`(x = f()) == NULL`). Calls FREE of an error (counts, accessors, type checks, the error's
own) may stand between.
"""
import re

#: The glue's C: the compiled parts' and the libm's.
GLUE = re.compile(r'^host/tools/cores/(quick\w*|libm_quick)\.[ch]$')
#: A token of C: a comment or a preprocessor line skipped, a literal, a name, a number, an operator.
TOKEN = re.compile(r'(?P<skip>/\*.*?\*/|//[^\n]*|^[ \t]*#(?:[^\n]*\\\n)*[^\n]*)'
                   r'|(?P<lit>"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\')'
                   r'|(?P<name>[A-Za-z_]\w*)|(?P<num>\.?\d(?:[\w.]|[eEpP][-+])*)'
                   r'|(?P<op>->|\+\+|--|<<=|>>=|<<|>>|<=|>=|==|!=|&&|\|\||[-+*/%&|^]=|\S)', re.S | re.M)
#: The C-API's calls that make a new reference: NULL, an error set, where they fail.
MAKES = re.compile(r'^(?!PyMem_)(Py\w+_(\w*New\w*|\w*From\w*|Pack|Copy|Call\w*|Vectorcall\w*|GetAttr\w*|GetSlice|Substring|Join'
                   r'|Fast|Tuple|List|Scalar|ZEROS|EMPTY|Create\w*)|Py_BuildValue|Py(Object|Sequence|Mapping)_GetItem\w*'
                   r'|PyIter_Next|PyImport_Import\w*|PyNumber_\w+)$')
#: The C-API's calls free to make with an error pending: a count's, an accessor's or a type's macro, the error's own.
FREE = re.compile(r'^(Py_\w+|Py\w+_([A-Z][A-Z_\d]*|Check\w*)|PyErr_\w+|PyMem_\w+|PyBuffer_Release|PyObject_TypeCheck'
                  r'|PyArray_IsScalar|PyArray_DescrCheck)$')
#: Words a parenthesis follows that make it no call.
WORDS = frozenset({'if', 'while', 'for', 'switch', 'return', 'sizeof'})


def _tokens(src):
    """[(kind, text, line)] of `src`: its comments and preprocessor lines dropped."""
    out, line, at = [], 1, 0
    for m in TOKEN.finditer(src):
        line += src.count('\n', at, m.start())
        at = m.start()
        if m.lastgroup != 'skip':
            out.append((m.lastgroup, m.group(), line))
    return out


def _matched(toks):
    """{index of a bracket: index of its mate} over `toks`."""
    mate, open_ = {}, []
    for i, (_kind, t, _line) in enumerate(toks):
        if t in ('(', '[', '{'):
            open_.append(i)
        elif t in (')', ']', '}') and open_:
            j = open_.pop()
            mate[i], mate[j] = j, i
    return mate


def _functions(toks, mate):
    """[(name, whether it returns PyObject *, its body's first index, its closing brace's)] of each definition."""
    out, i, start = [], 0, 0
    while i < len(toks):
        t = toks[i][1]
        opens = t == '{' and i in mate
        if opens and i and toks[i - 1][1] == ')' and mate.get(i - 1, 0) > 0:
            o = mate[i - 1]
            typed = [x[1] for x in toks[start:o - 1]]
            out.append((toks[o - 1][1], 'PyObject' in typed and typed[-1:] == ['*'], i + 1, mate[i]))
        if opens:
            i = mate[i] + 1
            start = i
            continue
        if t in (';', '}'):
            start = i + 1
        i += 1
    return out


def _api(name):
    """Whether `name` is a call into the C-API that is not FREE."""
    return bool(MAKES.match(name)) or (name.startswith(('Py', '_Py')) and not FREE.match(name))


def _returns(toks, mate, a, b):
    """What the function body [a, b) returns: [(first, end)] of each `return` expression, and {a name: the spans
    assigned to it}."""
    returned, given = [], {}
    for k in range(a, b):
        if toks[k][1] == 'return':
            returned.append((k + 1, _end(toks, mate, k + 1, b)))
        elif toks[k][1] == '=' and toks[k - 1][0] == 'name':
            given.setdefault(toks[k - 1][1], []).append((k + 1, _end(toks, mate, k + 1, b)))
    return returned, given


def _defined(texts):
    """{name: (whether it gives an object, whether an error pending ends it at once, what it calls, its tokens, their
    mates, what it returns)} of each function of the glue `texts`."""
    defs = {}
    for src in texts:
        toks = _tokens(src)
        mate = _matched(toks)
        for name, obj, a, b in _functions(toks, mate):
            head = [x[1] for x in toks[a:a + 5]]
            guarded = head[:4] == ['return', 'PyErr_Occurred', '(', ')'] or head == ['if', '(', 'PyErr_Occurred', '(', ')']
            called = {toks[k][1] for k in range(a, b - 1) if toks[k][0] == 'name' and toks[k + 1][1] == '('}
            defs[name] = (obj, guarded, called, toks, mate, _returns(toks, mate, a, b))
    return defs


def _closed(seed, more):
    """`seed` with what `more(set)` adds to it, until it adds none."""
    while new := more(seed):
        seed = seed | new
    return seed


def glue(texts):
    """(the glue's functions that return a new reference - a made one returned, or one taken (`Py_NewRef`) -, those
    that call into the C-API) of the glue `texts`: each a maker and a call as the C-API's own are. One that answers
    NULL at once where an error is pending (`return PyErr_Occurred() ? NULL : ...`) is free to call over it."""
    defs = _defined(texts)
    makers = _closed(set(), lambda makers: {
        n for n, (obj, _g, _c, toks, mate, (returned, given)) in defs.items() if obj and n not in makers
        and any(_new(toks, mate, s, e, makers, given) for s, e in returned)})
    calls = _closed(makers | {n for n, (_o, guarded, called, *_r) in defs.items() if not guarded and any(_api(c) for c in called)},
                    lambda calls: {n for n, (_o, guarded, called, *_r) in defs.items()
                                   if n not in calls and not guarded and called & calls})
    return makers, calls


def _new(toks, mate, s, e, makers, given):
    """Whether the return expression [s, e) hands back a new reference: made there, taken (`Py_NewRef`), or a name
    such a call was assigned to."""
    s, e = _span(toks, mate, s, e)
    if _made(toks, mate, s, e, makers) or e - s > 2 and toks[s][1] in ('Py_NewRef', 'Py_XNewRef'):
        return True
    return e - s == 1 and any(_new(toks, mate, a, b, makers, {}) for a, b in given.get(toks[s][1], ()))


def _span(toks, mate, s, e):
    """[s, e) with a cast and the parentheses that wrap it whole taken off its front."""
    while s < e and toks[s][1] == '(' and mate.get(s, e) < e:
        inner = [x for x in toks[s + 1:mate[s]] if x[1] != '*']
        if mate[s] == e - 1:
            s, e = s + 1, e - 1
        elif inner and all(x[0] == 'name' for x in inner):
            s = mate[s] + 1
        else:
            break
    return s, e


def _made(toks, mate, s, e, makes):
    """Whether tokens [s, e) are one call that makes a reference - or a choice of one (`c ? f() : NULL`)."""
    s, e = _span(toks, mate, s, e)
    depth_q = [k for k in range(s, e) if toks[k][1] == '?' and _top(mate, s, k)]
    if depth_q:
        q = depth_q[0]
        c = next((k for k in range(q + 1, e) if toks[k][1] == ':' and _top(mate, q, k)), e)
        return _made(toks, mate, q + 1, c, makes) or _made(toks, mate, c + 1, e, makes)
    return (e - s > 2 and toks[s][0] == 'name' and toks[s + 1][1] == '(' and mate.get(s + 1) == e - 1
            and (toks[s][1] in makes or bool(MAKES.match(toks[s][1]))))


def _top(mate, s, k):
    """Whether token k stands outside every bracket opened from s on."""
    return not any(o < k < mate.get(o, -1) for o in range(s, k) if o in mate and mate[o] > o)


def _end(toks, mate, s, b):
    """The index of the token that ends the expression begun at s: a ';' or ',' of its own, or a bracket it is in."""
    k = s
    while k < b:
        t = toks[k][1]
        if t in ('(', '[', '{') and k in mate:
            k = mate[k] + 1
            continue
        if t in (';', ',', ')', ']', '}'):
            return k
        k += 1
    return b


def _target(toks, mate, i, a):
    """(its first index, its tokens) of what `=` at i assigns - a name, `p->f`, `s.f`, `v[k]` -, None for other."""
    j = i - 1
    while j >= a:
        if toks[j][1] == ']' and j in mate:
            j = mate[j] - 1
        elif toks[j][0] == 'name' and j - 1 >= a and toks[j - 1][1] in ('->', '.'):
            j -= 2
        else:
            break
    if j < a or toks[j][0] != 'name' or j == i - 1 and toks[j][1] in WORDS:
        return None
    return j, tuple(x[1] for x in toks[j:i])


def _tested(toks, k, n):
    """Whether the n tokens at k - the reference - are tested against NULL, or handed back, where they stand."""
    before = toks[k - 1][1] if k else ''
    after = toks[k + n][1] if k + n < len(toks) else ''
    beyond = toks[k + n + 1][1] if k + n + 1 < len(toks) else ''
    return (after in ('==', '!=') and beyond == 'NULL' or before in ('==', '!=') and toks[k - 2][1] == 'NULL'
            or before in ('!', '&&', '||', 'return') or after in ('&&', '||', '?')
            or before == '(' and after == ')' and k > 1 and toks[k - 2][1] in ('if', 'while'))


def _skip_else(toks, mate, k, b):
    """Advance past any `else` / `else if` sibling branches after `k` (a closing `}` of an enclosing `if`)."""
    k += 1
    while k < b and toks[k][1] == 'else':
        k += 1
        is_if = k < b and toks[k][1] == 'if'
        k += is_if
        if is_if and k < b and toks[k][1] == '(' and k in mate:
            k = mate[k] + 1
        if k < b and toks[k][1] == '{' and k in mate:
            k = mate[k] + 1
        elif k < b:
            k = _end(toks, mate, k, b) + 1
        if not is_if:
            break
    return k


def _beside(toks, k, s, b, mate):
    """Whether token `k`, read from `s` on in a block that ends at `b`, leaves a branch whose `else` runs instead."""
    if toks[k][1] == '}' and mate.get(k, s) < s:
        return True
    return k == s and toks[k][1] == ';' and k + 1 < b and toks[k + 1][1] == 'else'


def _copied(toks, k, n):
    """The name the `n` tokens at `k` are copied to (`y = x;`), as they are watched; () where to none."""
    copied = toks[k - 1][1] == '=' and toks[k - 2][0] == 'name' and toks[k + n][1] in (';', ',')
    return ((toks[k - 2][1],),) if copied else ()


def _calls(toks, k, b, calls):
    """Whether token `k`, inside `b`, opens a call of one of `calls`."""
    return toks[k][0] == 'name' and k + 1 < b and toks[k + 1][1] == '(' and toks[k][1] in calls


def _first_call(toks, s, b, target, calls, mate):
    """The index of the first C-API call after s, inside b, before `target` - or a name it is copied to (`y = x;`) -
    is tested; None where a test comes first, skipping mutually exclusive `else` chains of enclosing `if` blocks."""
    watched, k = [target], s
    while k < b:
        if _beside(toks, k, s, b, mate):
            k = _skip_else(toks, mate, k, b)
            continue
        seen = next((w for w in watched if tuple(x[1] for x in toks[k:k + len(w)]) == w
                     and toks[k - 1][1] not in ('->', '.')), None)
        n = len(seen or ())
        if seen is not None and (_tested(toks, k, n) or (k + n < b and toks[k + n][1] == '=')):
            return None
        if seen is not None:
            watched.extend(_copied(toks, k, n))
            k += n
            continue
        if _calls(toks, k, b, calls):
            return k
        k += 1
    return None


def _opens(toks, i):
    """Whether token `i` opens an initializer or a call's arguments."""
    t = toks[i][1]
    return (t == '{' and toks[i - 1][1] == '=') or (t == '(' and toks[i - 1][0] == 'name' and toks[i - 1][1] not in WORDS)


def _items(toks, mate, i):
    """[(from, to)] of the items between token `i` and its mate."""
    items, s, j = [], i + 1, mate[i]
    while s < j:
        e = _end(toks, mate, s, j)
        items.append((s, e))
        s = e + 1
    return items


def _crowded(toks, mate, a, b, makes, calls):
    """[(line, how many made)] of each initializer or call's arguments that make a reference beside another call."""
    out = []
    for i in (i for i in range(a, b) if _opens(toks, i) and i in mate):
        items = _items(toks, mate, i)
        made = [(s, e) for s, e in items if _made(toks, mate, s, e, makes)]
        others = sum(1 for s, e in items if (s, e) not in made for k in range(s, e - 1)
                     if toks[k][0] == 'name' and toks[k + 1][1] == '(' and toks[k][1] in calls)
        if made and len(made) + others > 1:
            out.append((toks[i][2], len(made)))
    return out


def scan(rel, src, known):
    """LEAK_PYREF hits of the glue text `src` of `rel`; `known` = `glue(...)` of the glue's texts."""
    makes, called = known
    calls = {name for _kind, name, _line in _tokens(src) if _api(name)} | called
    toks = _tokens(src)
    mate, hits = _matched(toks), []
    for fn, _made_obj, a, b in _functions(toks, mate):
        for i in range(a, b):
            if toks[i][1] != '=':
                continue
            got = _target(toks, mate, i, a)
            e = _end(toks, mate, i + 1, b)
            if got is None or not _made(toks, mate, i + 1, e, makes):
                continue
            t0, target = got
            wrapped = t0 and toks[t0 - 1][1] == '(' and mate.get(t0 - 1) == e
            if wrapped and (_tested(toks, t0 - 1, e - t0 + 2) or toks[t0 - 2][1] == '!'):
                continue
            k = _first_call(toks, e, b, target, calls, mate)
            if k is not None:
                hits.append({'rule': 'LEAK_PYREF', 'path': rel, 'line': toks[i][2],
                             'detail': '%s: %s made, %s called before it is tested against NULL'
                                       % (fn, ''.join(target), toks[k][1])})
        hits += [{'rule': 'LEAK_PYREF', 'path': rel, 'line': line,
                  'detail': '%s: %d made in one initializer or call beside another call: each over its error' % (fn, n)}
                 for line, n in _crowded(toks, mate, a, b, makes, calls)]
    return hits
