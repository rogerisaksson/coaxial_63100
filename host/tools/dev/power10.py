"""The tree's own C under NASA's Power of 10 where MISRA C does not hold it: each function on one page.

    from tools.dev import power10
    power10.pages(text)        # {(name, first line): lines past PAGE} of each function a C text defines
    power10.knots(text)        # {(name, first line): paths past KNOTS}, its cyclomatic complexity's
    power10.functions(text)    # every function: its name, lines, head and body (tools/dev/measured.py's measures)

Rule 4: a function fits on a page, PAGE lines from its opening brace to its closing one. tools/dev/misra.py lays
each own file's functions' lines past it as rule 'p10.4' in misra_rows.py: a file's row only falls, so no function
grows past the page and none is added past it. A function's paths past KNOTS are rule 'p10.cc', held the same way:
Power of 10's rule 1 asks simple control flow, JSF AV rule 3 no more than 20 paths, a switch one of them. The other rules are MISRA C's
or the hooks' (docs/MISRA.md).
"""
import re

#: A page: the lines a function's body may take, its braces among them.
PAGE = 60
#: A comment, a string or a character literal: blanked, its newlines kept, before braces are counted.
BLANKED = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
#: The most paths through a function: its cyclomatic complexity (JSF AV rule 3, NASA's guideline).
KNOTS = 20
#: A decision: a branch, a loop, a switch, a short-circuit operand or a conditional. A switch is one whatever its
#: cases: JSF AV rule 3's exception, a dispatch on one value read as a table is.
DECIDED = re.compile(r'\b(?:if|for|while|switch)\b|&&|\|\||\?')
#: A preprocessor directive's line: its `if` decides what is compiled, not a path.
DIRECTIVE = re.compile(r'^[ \t]*#[^\n]*', re.M)
#: A function's name before its parameter list's opening parenthesis.
NAMED = re.compile(r'(\w+)\s*\($')


def blanked(text):
    """`text` with its comments, strings and character literals blanked, its lines and columns kept."""
    return BLANKED.sub(lambda m: re.sub(r'[^\n]', ' ', m.group(0)), text)


def functions(text):
    """[(name, the line its body opens on, the line it closes on, its head, its body)] of each function `text` defines -
    a brace block at file scope whose head closes a parameter list -, comments and strings blanked."""
    code, out = blanked(text), []
    depth, opened, line, start, head = 0, 0, 1, 0, ''
    for at, ch in enumerate(code):
        if ch == '\n':
            line += 1
        elif ch == '{':
            if depth == 0:
                head = code[max(0, code.rfind(';', 0, at), code.rfind('}', 0, at)) + 1:at].rstrip()
                opened, start = (line if head.endswith(')') else 0), at
            depth += 1
        elif ch == '}' and depth > 0:
            depth -= 1
            if depth == 0 and opened:
                out.append((_name(head), opened, line, head, code[start:at + 1]))
    return out


def bodies(text):
    """(name, the line its body opens on, the line it closes on, its body's code) of each of `functions`."""
    return [(name, opened, closed, body) for name, opened, closed, _head, body in functions(text)]


def pages(text):
    """{(name, the line its body opens on): its lines past PAGE} of each function `text` defines that runs past the
    page."""
    return {(name, opened): closed - opened + 1 - PAGE
            for name, opened, closed, _body in bodies(text) if closed - opened + 1 > PAGE}


def knots(text):
    """{(name, the line its body opens on): its paths past KNOTS} of each function `text` defines whose cyclomatic
    complexity - one, and one a decision (DECIDED), a directive's none - runs past KNOTS."""
    out = {}
    for name, opened, _closed, body in bodies(text):
        paths = 1 + len(DECIDED.findall(DIRECTIVE.sub('', body)))
        if paths > KNOTS:
            out[(name, opened)] = paths - KNOTS
    return out


def _name(head):
    """The name of the function whose head - all before its body's brace - is `head`."""
    level = 0
    for at in range(len(head) - 1, -1, -1):
        level += {')': 1, '(': -1}.get(head[at], 0)
        if level == 0:
            m = NAMED.search(head[:at + 1])
            return m.group(1) if m else '?'
    return '?'
