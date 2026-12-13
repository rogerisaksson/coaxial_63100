"""The tree's own C under NASA's Power of 10 where MISRA C does not hold it: each function on one page.

    from tools.dev import power10
    power10.pages(text)        # {(name, first line): lines past PAGE} of each function a C text defines

Rule 4: a function fits on a page, PAGE lines from its opening brace to its closing one. tools/dev/misra.py lays
each own file's functions' lines past it as rule 'p10.4' in misra_rows.py: a file's row only falls, so no function
grows past the page and none is added past it. The other rules are MISRA C's or the hooks' (docs/MISRA.md).
"""
import re

#: A page: the lines a function's body may take, its braces among them.
PAGE = 60
#: A comment, a string or a character literal: blanked, its newlines kept, before braces are counted.
BLANKED = re.compile(r'/\*.*?\*/|//[^\n]*|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)
#: A function's name before its parameter list's opening parenthesis.
NAMED = re.compile(r'(\w+)\s*\($')


def _blank(text):
    return BLANKED.sub(lambda m: re.sub(r'[^\n]', ' ', m.group(0)), text)


def pages(text):
    """{(name, the line its body opens on): its lines past PAGE} of each function `text` defines - a brace block at
    file scope whose head closes a parameter list - that runs past the page."""
    code, out = _blank(text), {}
    depth, opened, line, name = 0, 0, 1, ''
    for at, ch in enumerate(code):
        if ch == '\n':
            line += 1
        elif ch == '{':
            if depth == 0:
                head = code[max(0, code.rfind(';', 0, at), code.rfind('}', 0, at)) + 1:at].rstrip()
                opened, name = (line, _name(head)) if head.endswith(')') else (0, '')
            depth += 1
        elif ch == '}' and depth > 0:
            depth -= 1
            if depth == 0 and opened and line - opened + 1 > PAGE:
                out[(name, opened)] = line - opened + 1 - PAGE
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
