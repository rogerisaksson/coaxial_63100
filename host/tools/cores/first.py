"""This interpreter's own cores laid side by side, before a module that loads one as it is imported is.

    first.laid()            # each built where it is behind its C, and loaded; none here, its twin in Python (`found`)
    first.laid(told)        # told('blas_quick, quick') once their building has taken GLANCE_S

`machine.libm`, `machine.blas` and the terminal's writer load theirs at their import: met there, one after another on the
main thread, a terminal opened after a change of their C stood 8 s with nothing on the screen.
"""
import importlib
from concurrent.futures import ThreadPoolExecutor, wait

#: The cores that are extensions of this interpreter, by their modules here: none of them imports the robot's.
NAMES = ('libm_quick', 'blas_quick', 'quick')
#: How long they are laid with nothing said, s: built, the three load in a tenth.
GLANCE_S = 0.4


def laid(told=None):
    """The three laid, whoever imports them next finding them loaded; `told(names)` names those a compiler is still at
    after GLANCE_S."""
    from tools.cores import build_claimed
    cores = {name: importlib.import_module('tools.cores.' + name) for name in NAMES}
    with ThreadPoolExecutor(len(cores)) as pool:
        lanes = {pool.submit(core.ensure): name for name, core in cores.items()}
        late = sorted(lanes[lane] for lane in wait(lanes, GLANCE_S).not_done)
        if told is not None and late and build_claimed.ACTIVE_MARKERS:
            told(', '.join(late))
    for lane in lanes:
        lane.result()
