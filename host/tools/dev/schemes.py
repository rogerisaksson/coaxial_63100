"""A board URL's scheme spelt once: a literal emulator:// or native:// URL outside its home is a hit.

    schemes.finds(items)      # (path, line, literal) each scheme URL the (path, text) given spell: the pre-commit's

coaxial.comm.session names the schemes a board is opened on, EMULATOR_URL and NATIVE_URL; a module opening one, or
asking whether a port is one, reads them there, a URL of its own their scheme and its query (`NATIVE_URL +
'?world=dyno'`). A string literal that is such a URL whole - no space in it, prose and help text passed by -
outside APART, host/tests/ and generated files, is the pre-commit's hit.
"""
import ast
import re

from tools.dev.module_names import UNDER
from tools.dev.named import generated

#: A board URL of an emulated scheme, whole: what a literal spelling one is.
URL = re.compile(r'(emulator|native)://\S*')
#: The modules that spell a scheme apart, each with the reason: its home, and the handlers pyserial loads by the
#: scheme (`coaxial.comm.transport.URL_PACKAGES`), below the session that imports them.
APART = {
    'host/coaxial/comm/session.py': 'the schemes\' home: EMULATOR_URL, NATIVE_URL',
    'host/tools/cores/native.py': "native://'s handler, imported by coaxial.comm: its bodies' URLs",
    'host/tools/cores/protocol_native.py': "native://'s handler as pyserial finds it, imported by coaxial.comm",
    'host/tools/emu/protocol_emulator.py': "emulator://'s handler as pyserial finds it, imported by coaxial.comm",
}
#: The texts the rule reads: host's Python but its tests.
TESTS = 'host/tests/'


def _docs(tree):
    """The ids of `tree`'s docstrings' nodes: prose, passed by."""
    return {id(node.body[0].value) for node in ast.walk(tree)
            if isinstance(node, (ast.Module, ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)) and node.body
            and isinstance(node.body[0], ast.Expr) and isinstance(node.body[0].value, ast.Constant)}


def _spelt(text):
    """[(line, literal)] of each string in `text`, its docstrings aside, that is a scheme's URL whole."""
    try:
        tree = ast.parse(text)
    except (SyntaxError, ValueError):
        return []
    docs = _docs(tree)
    return [(node.lineno, node.value) for node in ast.walk(tree)
            if isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docs
            and URL.fullmatch(node.value)]


def finds(items):
    """[(path, line, literal)] of each scheme URL the (path, text) given - a commit's staged texts - spell: host's
    Python outside its tests and APART, generated files passed by."""
    return [(path, line, literal) for path, text in sorted(items)
            if path.startswith(UNDER) and path.endswith('.py') and not path.startswith(TESTS) and path not in APART
            and not generated(text) for line, literal in _spelt(text)]
