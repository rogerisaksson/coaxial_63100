"""The board's firmware as this host's library: built once, a copy of it for each board."""
import ctypes
import glob
import itertools
import os
import re
import shutil
import threading

from tools import REPO
from tools.cores import fakeboard
from tools.cores.build import FAST, OUT, cached, find_cc, is_built
from tools.cores.model import built
from tools.emu import world as worlds

SOURCES = fakeboard.SHARED + [
    os.path.join(REPO, 'board', 'src', name)
    for name in ('board_pwm.c', 'board_pwm_dt.c', 'board_sync.c', 'board_adc.c',
                 'board_adc_burst.c', 'board_io.c', 'board_power.c',
                 'board_sto.c', 'board_angle.c', 'board_imu.c', 'board_imu_record.c', 'board_drive.c', 'board_ctrl.c',
                 'board_log.c')] + [
    os.path.join(REPO, 'board', 'native', name)
    for name in ('native.c', 'native_host.c', 'native_adc.c', 'native_io.c', 'native_a1335.c',
                 'native_bno085.c', 'native_body.c')] + [
    os.path.join(REPO, 'world', 'src', name)
    for name in ('world_heat.c', 'world_sto.c', 'world_sto_circuit.c', 'world_parts.c', 'world_bno085.c')]

#: board/native first - its stm32h7xx.h, main.h and board_irq.h stand in for the part's - then
#: board/inc, whose board_hw.h the board layer takes over board/fake's.
INCLUDES = ([os.path.join(REPO, 'board', 'native'), os.path.join(REPO, 'board', 'inc')]
            + fakeboard.INCLUDES + [os.path.join(REPO, 'world', 'inc')])

#: A DMA stream holds a buffer's low 32 bits (board_angle.c): native_io.c restores the rest.
EXTRA = ('-Wno-pointer-to-int-cast',)

_BUILT = {}
_COPIES = itertools.count()
LOCK = threading.RLock()


def current():
    """Whether the native board and world shared libraries are already compiled for this tree."""
    if 'board' in _BUILT and 'world' in _BUILT:
        return True
    from machine.body import mechatronics
    b_name = ('native_board' if mechatronics.ROBOT == mechatronics.STOCK
              else 'native_board_' + mechatronics.cache_id())
    return (is_built(built(SOURCES), INCLUDES, b_name, EXTRA + tuple(FAST))
            and is_built(worlds.SOURCES, worlds.INCLUDES, 'native_world', FAST))


def ensure():
    """Ensure the native board and world shared libraries are built."""
    return libraries()


def libraries():
    """(the board's library, the world's), built at the first call for these sources."""
    with LOCK:
        if _BUILT:
            return _BUILT['board'], _BUILT['world']
        if find_cc() is None:
            raise RuntimeError('no C compiler for the native board')
        from tools.dev.census import alive
        for stale in glob.glob(os.path.join(OUT, 'native_copy_*')):
            owner = re.match(r'native_copy_(\d+)_', os.path.basename(stale))
            if owner and alive(int(owner.group(1))):
                continue             # a live process's own: loaded, or copied and about to be
            try:
                os.remove(stale)
            except OSError:
                pass                 # a live process holds it
        from machine.body import mechatronics
        b_name = ('native_board' if mechatronics.ROBOT == mechatronics.STOCK
                  else 'native_board_' + mechatronics.cache_id())
        board = cached(built(SOURCES), INCLUDES, b_name, EXTRA + tuple(FAST))[0]
        world = cached(worlds.SOURCES, worlds.INCLUDES, 'native_world', FAST)[0]
        _BUILT['board'], _BUILT['world'] = board, world
        return _BUILT['board'], _BUILT['world']


def copied(path):
    """A library loaded under a name of its own: its statics its own."""
    ext = os.path.splitext(path)[1]
    copy = os.path.join(OUT, 'native_copy_%d_%d%s' % (os.getpid(), next(_COPIES), ext))
    shutil.copyfile(path, copy)
    return ctypes.CDLL(copy)


def _sanitized():
    """Whether this process runs under a sanitizer."""
    preload = os.environ.get('LD_PRELOAD', '')
    return 'ASAN_OPTIONS' in os.environ or 'TSAN_OPTIONS' in os.environ or 'libasan' in preload or 'libtsan' in preload


def _library_freed(_ctypes, handle):
    """The library let go, but under a sanitizer, which reads its symbols at the process's end."""
    try:
        if os.name == 'nt':
            _ctypes.FreeLibrary(handle)
        elif not _sanitized():
            _ctypes.dlclose(handle)
    except OSError:
        pass


def unload(lib):
    """Unload a copied `ctypes.CDLL` from `copied` and remove its temporary shared library file."""
    import _ctypes
    path = getattr(lib, '_name', None)
    handle = getattr(lib, '_handle', None)
    if handle:
        _library_freed(_ctypes, handle)
    if path and os.path.basename(path).startswith('native_copy_'):
        try:
            os.remove(path)
        except OSError:
            pass
