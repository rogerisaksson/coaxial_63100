"""The orthography's text read: its tokens, its numbers and units, the files a text includes."""
import math
import os
import re

from machine.body import gait, mechatronics, peripherals

FILE = os.path.join(mechatronics.HUMANOID, mechatronics.ROBOT + '.lisp')
CLEAR = float('nan')

#: A name that is a number (or `none` / `unsaid` to clear an inherited parameter back to NaN).
SYMBOLS = {'MAX_SYS_K': peripherals.bus()['max_sys_k'], 'true': 1.0, 'false': 0.0,
           'support_polygon': 1.0, 'dynamic_footprint': 2.0,
           'none': CLEAR, 'unsaid': CLEAR, 'nan': CLEAR}

_UNIT = re.compile(r'(-?\d+(?:\.\d+)?)(ms|s|Hz|deg)')
_SCALE = {'ms': ('s', 1e-3), 's': ('s', 1.0), 'Hz': ('Hz', 1.0), 'deg': ('rad', math.pi / 180.0)}

#: A text's time goes as the root of the robot's build's leg, its rate as its inverse root
#: (`machine.body.gait`).
_SIMILAR = {'s': math.sqrt(gait.SIMILAR), 'Hz': 1.0 / math.sqrt(gait.SIMILAR), 'rad': 1.0}


def read(text):
    """`text` as nested lists: a name a str, a number or a SYMBOLS name a float, `400ms`
    ('s', 0.4), `1.1Hz` ('Hz', 1.1), `90deg` ('rad', 1.57..); ';' to a line's end a remark."""
    stack = [[]]
    for token in re.findall(r'[()]|"[^"]*"|[^\s()]+', re.sub(r';[^\n]*', '', text)):
        if token == '(':
            stack.append([])
        elif token != ')':
            stack[-1].append(_atom(token))
        elif len(stack) < 2:
            raise SyntaxError('a ) with no ( before it')
        else:
            done = stack.pop()
            stack[-1].append(done)
    if len(stack) != 1:
        raise SyntaxError('a ( never closed: (%s ..' % ' '.join(said(f) for f in stack[-1][:2]))
    return stack[0]


def _atom(token):
    if len(token) >= 2 and token[0] == '"' and token[-1] == '"':
        return token[1:-1]
    unit = _UNIT.fullmatch(token)
    if unit:
        kind, scale = _SCALE[unit.group(2)]
        return (kind, float(unit.group(1)) * scale * _SIMILAR[kind])
    if token in SYMBOLS:
        return SYMBOLS[token]
    try:
        return float(token)
    except ValueError:
        return token


def said(form) -> str:
    """A form back as text."""
    if isinstance(form, list):
        return '(%s)' % ' '.join(said(f) for f in form)
    if isinstance(form, tuple):
        return '%g %s' % (form[1], form[0])
    return '%g' % form if isinstance(form, float) else str(form)


def key(path):
    """A text's key among the robot's texts: its absolute path, its case folded where the system folds it."""
    return os.path.normcase(os.path.abspath(path))


def source(path, texts=None):
    """`path`'s text: `texts`' ({key: text}) where given - none there refused -, else its file's,
    its line ends kept."""
    if texts is None:
        with open(key(path), encoding='utf-8', newline='') as f:
            return f.read()
    if key(path) not in texts:
        raise SyntaxError('no text of %s among the robot\'s texts' % os.path.basename(path))
    return texts[key(path)]


def _included(form):
    """The file names an `(include FILE ..)` or `(extends FILE ..)` form names, else none."""
    head = form[0] if isinstance(form, list) and form else None
    if head not in ('include', 'extends'):
        return ()
    if len(form) < 2 or not all(isinstance(x, str) and x for x in form[1:]):
        raise SyntaxError('%s: (%s FILE ..) wants a .lisp file name' % (said(form)[:60], head))
    return tuple(name if name.endswith('.lisp') else name + '.lisp' for name in form[1:])


def forms(text, here, seen=(), done=None, texts=None):
    """Top-level forms of `text`, expanding `(include FILE ..)` and `(extends FILE ..)` once, each
    file's text `texts`' where given (`source`)."""
    if done is None:
        done = set(seen)
    for form in read(text):
        names = _included(form)
        for rel in names:
            path = key(os.path.join(here, rel))
            if path in seen:
                raise SyntaxError('(%s %s): circular include' % (form[0], rel))
            if path in done:
                continue
            if texts is None and not os.path.isfile(path):
                raise SyntaxError('(%s %s): no file %s' % (form[0], rel, rel))
            done.add(path)
            yield from forms(source(path, texts), os.path.dirname(path), seen + (path,), done, texts)
        if not names:
            yield form


def sources(path=None):
    """{key: text} of the robot's gym's file (`FILE`) or `path`, and every file it includes, as on disk: its
    texts as its gym's compile reads them."""
    out, todo = {}, [key(path or FILE)]
    while todo:
        at = todo.pop()
        with open(at, encoding='utf-8', newline='') as f:
            out[at] = f.read()
        todo += [p for p in (key(os.path.join(os.path.dirname(at), rel)) for form in read(out[at]) for rel in _included(form))
                 if p not in out and p not in todo]
    return out
