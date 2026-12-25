"""The simulator's probes that set one tree beside another, held to judge the tree they are told."""
import ast
import glob
import io
import os

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
#: What a probe judges and what it judges with: opened from the wrong tree, every figure is that tree's.
JUDGED = ('machine', 'tools', 'terminal', 'coaxial')


def _opened(tree):
    """The packages of JUDGED a module opens as it loads: its imports outside its functions."""
    todo, found = list(tree.body), set()
    while todo:
        node = todo.pop()
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            continue
        names = ([a.name for a in node.names] if isinstance(node, ast.Import) else
                 [node.module or ''] if isinstance(node, ast.ImportFrom) else [])
        found |= {n.split('.')[0] for n in names} & set(JUDGED)
        todo += list(ast.iter_child_nodes(node))
    return sorted(found)


def test_a_probe_told_another_tree_judges_that_tree(report):
    """A probe that runs a case on the tree at a root it is told (`--one ROOT`, `--against`) opens nothing of its own tree as
    it loads: `offered.py` did, so main set beside a branch was the branch set beside itself, the same figures twice."""
    probes, early = [], {}
    for path in sorted(glob.glob(os.path.join(HOST, 'tools', 'sim', '*.py'))):
        with io.open(path, encoding='utf-8') as f:
            text = f.read()
        if "'--one'" in text and "'--against'" in text and 'sys.path[:0] = [os.path.join(root' in text:
            probes.append(os.path.basename(path))
            opened = _opened(ast.parse(text))
            early.update({probes[-1]: opened} if opened else {})
    report.check('%d probes set another tree beside this one, each by that tree\'s own code' % len(probes),
                 len(probes) >= 5 and not early, '%s' % (early or probes))
