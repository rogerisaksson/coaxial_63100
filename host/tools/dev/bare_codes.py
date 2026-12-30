"""A code told apart by a bare number: `if (kind == 4)`, `case 7:`, and no name says what 4 or 7 is.

    bare_codes.of_python(tree, lines)      # [[line, what]] of a Python text's `tree`, its `lines`
    bare_codes.of_c(text)                  # ... of a C text's

A whole number past one that `==` or `!=` compares, or that a `case` stands for, is a code: a field of a record, a mode, a
message, a material. Named where the codes are laid (an enum, constants together, their owner's import) a reader need not
seek what the number means, nor a second place hold it.

What a count is compared with is none, for the count says what it is: a length, a size, how many dimensions or arguments,
a remainder, a bit, a sum (COUNTED, COUNTS). Nor is a standard's or a solver's own number, said to be by
`known(<which>)` on its line, the line over it or over the whole function (tools/dev/known_numbers.py).
"""
import ast
import re

from tools.dev import known_numbers, power10

#: The numbers every reader knows: none, one, and none found.
PLAIN = (-1, 0, 1)
#: A name that says it is a count: its whole, how it begins, how it ends.
COUNTS = re.compile(r'n[a-z]?|cols?|rows?|width|height|samples|across|deep|sum|passed|failed|n_\w+'
                    r'|\w*(?:len|lens|size|count|counts|cnt|num|ndim|dims?|shape|bits|args|ROTORS|_n)', re.I)
#: What makes a C operand a count: a size, a remainder, a bit, a sum of two.
COUNTED = re.compile(r'sizeof|offsetof|SIZE|NDIM|DIM\b|LEN|[%&+*/|^~]|\w\s*-')
NUMBER = r'-?(?:0[xX][0-9a-fA-F]+|\d+)[uUlL]*'
#: A `case`'s number; one after a comparison, no part of a sum; one before it, at the operand's beginning.
CASE = re.compile(r'\bcase\s+\(?\s*(%s)\s*\)?\s*:' % NUMBER)
AFTER = re.compile(r'[=!]=\s*(?:\(\s*(%s)\s*\)|(%s)(?![\w.]|\s*(?:[-+*/%%^]|&(?!&)|\|(?!\|)|<<|>>)))' % (NUMBER, NUMBER))
BEFORE = re.compile(r'(?:\(\s*(%s)\s*\)|(?:^|[(,?:;{=&|]|\breturn)\s*(%s))\s*[=!]=(?!=)' % (NUMBER, NUMBER))
#: What a C operand ends at, and the lines over a body its head and comment may take.
ENDS, HEAD = re.compile(r'&&|\|\||[?:,;{}]|\breturn\b|(?<![=!<>])=(?!=)'), 24
#: Python's sums and remainders: what they make is a count's.
SUMS = (ast.Mod, ast.BitAnd, ast.BitOr, ast.Add, ast.Sub, ast.Mult, ast.FloorDiv)


def _code(node):
    """Whether `node` is a whole number a reader does not know by itself."""
    node = node.operand if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.USub) else node
    return isinstance(node, ast.Constant) and type(node.value) is int and node.value not in PLAIN


def _counted(node):
    """Whether the Python operand `node` is a count: by its name or its call's, or as a sum."""
    if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'getattr' and isinstance(node.args[1], ast.Constant):
        return bool(COUNTS.fullmatch(str(node.args[1].value)))
    if isinstance(node, ast.Call):
        return _counted(node.func)
    if isinstance(node, ast.Subscript):
        return _counted(node.value)
    name = node.attr if isinstance(node, ast.Attribute) else node.id if isinstance(node, ast.Name) else ''
    return bool(COUNTS.fullmatch(name)) or isinstance(node, ast.BinOp) and isinstance(node.op, SUMS)


def _compared(node):
    """The codes the Python `node` tells apart: a comparison's with what is no count, a `case`'s."""
    if isinstance(node, ast.MatchValue):
        return [node.value] if _code(node.value) else []
    if not (isinstance(node, ast.Compare) and len(node.ops) == 1 and isinstance(node.ops[0], (ast.Eq, ast.NotEq))):
        return []
    left, right = node.left, node.comparators[0]
    return [code for code, other in ((left, right), (right, left)) if _code(code) and not _counted(other)]


def _said(lines, line):
    """Whether a comment on `line` of `lines` (from 1), or on the one over it, says its number is known."""
    return bool(known_numbers.marked('\n'.join(lines[max(0, line - 2):line])))


def of_python(tree, lines):
    """[[line, what]] of the bare codes in the functions of a Python `tree`, its text's `lines`."""
    hits, known = {}, set()
    for fn in [n for n in ast.walk(tree) if isinstance(n, (ast.FunctionDef, ast.AsyncFunctionDef))]:
        codes = {(code.lineno, ast.unparse(code)): fn.name for node in ast.walk(fn) for code in _compared(node)}
        known |= set(codes) if known_numbers.marked(ast.get_docstring(fn) or '') else set()
        hits.update(codes)
    return [[line, '%s in %s' % (what, name)] for (line, what), name in sorted(hits.items())
            if (line, what) not in known and not _said(lines, line)]


def _operand(text):
    """The last operand of the C `text` before a comparison, back to what it ends at; what stands in its parentheses is its
    own."""
    level, at = 0, len(text)
    while at > 0:
        level += (text[at - 1] in ')]') - (text[at - 1] in '([')
        if level < 0 or level == 0 and ENDS.search(text[max(0, at - 1):at + 1] if at < len(text) else text[at - 1:]):
            break
        at -= 1
    return text[at:].strip()


def _is_count(operand):
    """Whether a C `operand` is a count: by its last name or what it reckons."""
    names = re.findall(r'[A-Za-z_]\w*', re.sub(r'\[[^\[\]]*\]', '', operand))
    return bool(COUNTED.search(operand)) or bool(names and COUNTS.fullmatch(names[-1]))


def _in_line(line, before):
    """The bare codes of a C `line`, `before` the text of its function up to it."""
    text, at = before + line, len(before)
    found = [m.group(1) for m in CASE.finditer(line)]
    found += [m.group(1) or m.group(2) for m in AFTER.finditer(line) if not _is_count(_operand(text[:at + m.start()]))]
    found += [m.group(1) or m.group(2) for m in BEFORE.finditer(line) if not _is_count(ENDS.split(line[m.end():] + ';')[0])]
    return [number for number in (word.rstrip('uUlL') for word in found) if int(number, 0) not in PLAIN]


def _known_over(lines, first):
    """Whether the comment over the C function whose body opens on line `first` of `lines` says its numbers are known."""
    over = []
    for line in reversed(lines[max(0, first - 1 - HEAD):first - 1]):
        if line.startswith('}'):
            break
        over.append(line)
    return bool(known_numbers.marked('\n'.join(reversed(over))))


def of_c(text):
    """[[line, what]] of the bare codes in the functions of a C `text`."""
    lines, clean, hits = text.splitlines(), power10.blanked(text).splitlines(), []
    for name, first, last, _head, _body in power10.functions(text):
        if _known_over(lines, first):
            continue
        for at in range(first, last + 1):
            before = '\n'.join(clean[max(first, at - 3) - 1:at - 1]) + '\n'
            hits += [[at, '%s in %s' % (number, name)] for number in _in_line(clean[at - 1], before) if not _said(lines, at)]
    return hits
