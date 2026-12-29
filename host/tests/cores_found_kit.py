"""A core that is built is loaded where no compiler is found; one that cannot be is said (test_libm)."""
import importlib
import os
import subprocess
import sys
import tempfile

from tools import HOST
from tools.dev.job_limit import bounded

#: The cores loaded through `found.library`, by their modules; how long a process that loads them is given by hand, s; what
#: one answers of a core it holds.
CORES, LOADED_S, IN_C = ('raster', 'identify', 'vision', 'way', 'prefetch'), 60.0, 'loaded in C'
#: A process on a machine whose compiler is found nowhere: each core asked for, then one of a source nobody built.
BARE = '''import importlib, os, sys
os.environ.update(PATH='', LOCALAPPDATA='')
os.environ.pop('COAXIAL_CROSS_CC', None)
from tools.cores import compiler, found
print('compiler', compiler.find_cc())
for name in %r:
    print(name, %r if importlib.import_module('tools.cores.' + name).ensure() is not None else 'its twin')
print('unbuilt', found.library([sys.argv[1]], [], 'unbuilt'))
''' % (CORES, IN_C)


def test_a_built_core_is_loaded_with_no_compiler(report):
    """The cores built here, then asked for by a process that finds no compiler: each is loaded, none left to its numpy
    twin with the library beside it - a page drawn so took 2.8 s for its first frame, 0.55 in C, and said nothing. A core
    nobody built is None, and said on stderr."""
    here = [name for name in CORES if importlib.import_module('tools.cores.' + name).ensure() is not None]
    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'unbuilt.c')
        with open(source, 'w', encoding='ascii', newline='\n') as f:
            f.write('int unbuilt(void);\nint unbuilt(void) { return 1; }\n')
        ran = subprocess.run([sys.executable, '-X', 'utf8', '-c', BARE, source], cwd=HOST, env=dict(os.environ, PYTHONPATH=HOST),
                             capture_output=True, text=True, encoding='utf-8', errors='replace', timeout=bounded(LOADED_S))
    told = dict(line.split(' ', 1) for line in ran.stdout.splitlines() if ' ' in line)
    report.check('no compiler found, each core built here is loaded all the same', told.get('compiler') == 'None'
                 and [name for name in CORES if told.get(name) == IN_C] == here, (told, here, ran.stderr[-300:]))
    report.check('a core nobody built is none, and said', told.get('unbuilt') == 'None' and 'unbuilt stays on its numpy twin' in ran.stderr,
                 (told.get('unbuilt'), ran.stderr[-300:]))
