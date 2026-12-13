"""MISRA C's register for the tree's own C: the rules deviated, those held elsewhere, a line's own."""
import fnmatch
import os
import re

#: The rules the tree deviates from: (the rules, the paths they are deviated on, why) - docs/MISRA.md tells each.
#: A line may deviate too, its comment or the line above naming the rule (MARKED): counted as 'dev:<rule>'.
DEVIATED = (
    (('8.14',), ('*',), "restrict: the cores' loops vectorise on it, test_vectorized holds them so"),
    (('21.3',), ('*/test/*',), "a test harness's heap: built for the host, laid once a test, never in a pass"),
    (('11.1', '11.3', '11.4', '11.5', '11.6'), ('host/tools/cores/quick*', 'host/tools/cores/libm_quick.c',
                                               'host/tools/cores/gmo_probe.c'),
     "a cast at CPython's, numpy's or ctypes' interface: the object model's structs, numpy's untyped data, an "
     'address handed in as an int, an instrumented function'),
)
MARKED = re.compile(r'misra-deviation\(([\d.]+)\)')
#: Findings held by other than the addon, not counted: (the rules, the lines they reach - all where None, by what)
#: - docs/MISRA.md tells each.
HELD = (
    (('17.3',), None, 'every build refuses an implicit declaration (-Werror=implicit-function-declaration: '
                      "build.FLAGS, CMakeLists.txt); cppcheck reads no system header and no compiler's builtins"),
    (('1.4',), re.compile(r'\b_Alignas\b'), 'MISRA C:2023 admits _Alignas under Rules 8.15-8.17: the addon reads '
                                            "Amendment 2's list of emergent features"),
    (('7.3',), re.compile(r'^(?!.*(?<![\w.])(?:0[xX][0-9a-fA-F]+|(?:\d+\.?\d*|\.\d+)(?:[eEpP][+-]?\d+)?)[uU]*l+[uU]*\b)'),
     "the addon's pattern takes a name of hex letters ending in l (accel, fall) for a literal: a line holding no "
     'literal of a lowercase l holds no finding'),
    (('10.1', '10.4', '10.8', '11.3', '11.5', '14.4', '15.5'),
     re.compile(r'\b(Py_X?DECREF|Py_X?INCREF|Py_CLEAR|Py_X?SETREF|Py_X?NewRef|Py(List|Tuple)_[GS]ET_ITEM|Py_True|'
                r'Py_False|Py_None|Py_RETURN_\w+|PyArray_Check|PyArray_DescrCheck|PyArray_SIZE|PyModuleDef_HEAD_INIT|'
                r'PyVarObject_HEAD_INIT|Py_TPFLAGS_\w+|Py_VISIT|import_array)\b'),
     "a CPython or numpy macro's own expansion - a cast, a flag of mixed sign, a return in its body: the vendor's "
     'code, read at our line'),
    (('10.4',), re.compile(r'[&|]\s*\([^()]*(?:<=|>=|<|>|==|!=)[^()]*\)'),
     "the addon weighs a comparison's left operand for the comparison: a Boolean & or | of comparisons, the "
     'branch-free form the vectoriser takes (its deviation from 10.1 in docs/MISRA.md)'),
)


def deviated(path, rule):
    """Whether rule `rule` is deviated from on `path` (DEVIATED), or on its line ('dev:<rule>', MARKED)."""
    return rule.startswith('dev:') or any(rule in rules and any(fnmatch.fnmatch(path, g) for g in globs)
                                          for rules, globs, _why in DEVIATED)


def text_at(texts, top, path, line):
    """Line `line` of `path` laid at `top`, '' past its end; `texts` {path: its lines} read once."""
    if path not in texts:
        full = os.path.join(top, path)
        with open(full, encoding='utf-8', errors='replace') if os.path.isfile(full) else open(os.devnull) as f:
            texts[path] = [''] + f.read().split('\n')
    return texts[path][line] if 0 < line < len(texts[path]) else ''


def held(key, texts, top):
    """Whether finding `key` (path, line, rule) is of a rule HELD by other than the addon, on its line."""
    return any(key[2] in rules and (lines is None or lines.search(text_at(texts, top, key[0], key[1])))
               for rules, lines, _why in HELD)


def marked(key, texts, top):
    """Finding `key`, its rule 'dev:<rule>' where its line or the one above names the rule's deviation."""
    told = MARKED.findall(text_at(texts, top, key[0], key[1]) + text_at(texts, top, key[0], key[1] - 1))
    return (key[0], key[1], 'dev:' + key[2]) if key[2] in told else key
