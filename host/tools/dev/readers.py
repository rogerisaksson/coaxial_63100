"""Which suites read a file themselves: by their own imports and their kits', off the atlas.

    readers.of('host/machine/eyes/classes.py')      # {'test_classes.py'}
    readers.of('host/tests/soled_kit.py')           # {'test_leap.py'}

A table said so by hand, and no one kept it: 123 of the 226 files beside the suites went to no suite, one to a suite that does not
read it, and a module's change missed 55 % of the suites that import it, its own among them. The path map (`touches.TOUCHES`) says
what no import shows: the suites that run a file by way of another, a C source, a text.
"""
import collections
import functools

from tools.dev import atlas_tree
from tools.dev.schemes import TESTS
from tools.dev.suites_named import LIVE_MODEL

#: What the suites run on, not what they test: 61 to 154 of them read each, and its row in the path map says which hold it.
HARNESS = frozenset(('host/tools/dev/focus.py', 'host/tools/dev/job_limit.py', 'host/tools/dev/runner.py'))


@functools.cache
def _into():
    """(the atlas, {a file's node: the tests' files that import it}) as the tree stands at the first ask."""
    atlas, into, imports = atlas_tree.build(), collections.defaultdict(list), atlas_tree.TIES.index('imports')
    for reader, read, tie in zip(atlas.src, atlas.dst, atlas.tie):
        if tie == imports and atlas.id[reader].startswith(TESTS):
            into[read].append(reader)
    return atlas, into


def of(path):
    """The suites that read the file `path` themselves; the live model's goes by its sections and is not told here."""
    if path in HARNESS:
        return set()
    atlas, into = _into()
    seen, todo = set(), [atlas.at.get(path, -1)]
    while todo:
        fresh = set(into.get(todo.pop(), ())) - seen
        seen |= fresh
        todo += fresh
    return {atlas.label[k] for k in seen if atlas.label[k].startswith('test_')} - {LIVE_MODEL}
