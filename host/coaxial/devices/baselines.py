"""The baselines: released images a board may hold that this host still speaks to, and the cut.

    baselines.known(size, crc)        # the baseline that image is, or None
    baselines.newest()                # the one a 'baseline' answer loads where the board holds none
    baselines.cached(row)             # (path, image) of its build on this machine, or None where none is built

A baseline is a commit, never a binary checked in: its image is built from the commit on demand and kept under
.cache/baselines/<commit>/ (docs/BOOT.md).
"""
import zlib
from pathlib import Path
from typing import NamedTuple

#: The oldest protocol this host speaks down to, and why the cut is there.
OLDEST: tuple[int, int] = (2, 19)
WHY_OLDEST = 'an application names the image it runs from MINOR 19, and one that cannot is neither compared nor verified'
#: The preset a board's image is built with: the one rule for which build an open means (docs/BOOT.md). Debug is
#: the emulator's own (tools/emu/emulator.py).
PRESET = 'Release'
ROOT = Path(__file__).resolve().parents[3]
#: Where a baseline's build is kept on this machine, a folder a commit; the application's ELF in it.
CACHE = ROOT / '.cache' / 'baselines'
APP_ELF = 'coaxial_63100.elf'


class Baseline(NamedTuple):

    """One released image: its name, versions, the commit that builds it - None for one known by its identity
    alone - and its size and CRC."""

    name: str
    firmware: str
    proto: tuple
    commit: 'str | None'
    size: int
    crc: int


#: Oldest first. A row with a commit is built from it on demand (tools/target/baselines.py), the compiler's
#: clock at the commit's time: its size and CRC are what gnu-tools-for-stm32 14.3.rel1 builds, twice alike.
#: 2.24 is the last commit of the MINOR at which the bootloader went onto the bench board (f741fc6b9): the
#: oldest protocol an application spoke from D2 SRAM behind that bootloader. 2.36 is the firmware as committed
#: when the bench board's image was built. `as-found` is that image itself, the one the board held before
#: this checkout's loads: 16 B longer than 2.36 builds, off a tree no commit holds - an identity only.
#: No row older than 2.24: no application before f741fc6b9 ran behind the bench board's bootloader. A
#: baseline is an image proven to run behind this tree's (tests/test_baselines.py).
BASELINES = (
    Baseline('2.24', '1.6.0', (2, 24), '32b6288ea', 142408, 0xe5ca6822),
    Baseline('2.36', '1.6.0', (2, 36), 'a92bf689c', 219176, 0xd0156459),
    Baseline('as-found', '1.6.0', (2, 36), None, 219192, 0x23d34967),
)
#: What an identity-only baseline is said to be, wherever one is named.
IDENTITY_ONLY = 'identity only, not buildable: once replaced, that image cannot be put back'


def known(size, crc):
    """The baseline whose image is `size` bytes of CRC `crc` - as pinned, or as its commit builds here -
    or None."""
    for row in BASELINES:
        if (row.size, row.crc) == (size, crc):
            return row
    for row in BASELINES:
        found = cached(row)
        if found is not None and (len(found[1]), zlib.crc32(found[1])) == (size, crc):
            return row
    return None


def buildable():
    """The baselines a commit builds, oldest first."""
    return tuple(row for row in BASELINES if row.commit is not None)


def named(name):
    """The baseline called `name`, or None."""
    return next((row for row in BASELINES if row.name == name), None)


def newest():
    """The newest baseline a commit builds: what a 'baseline' answer loads onto a board holding none."""
    return buildable()[-1]


def cached(row):
    """(path, image) of `row`'s build kept on this machine, or None where it was never built here."""
    from coaxial.devices.boot import image_of
    if row.commit is None:
        return None
    path = CACHE / row.commit / APP_ELF
    return (path, image_of(path)) if path.exists() else None
