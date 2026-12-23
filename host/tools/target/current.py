"""The images their sources' or built: a pull leaves them behind, and the terminal opens on none.

    python tools/target/current.py          # said, and built where behind

After a pull on the other machine a terminal opened runs no old binary. Each
tree's own ninja dry run says what it would build (0.04 s); Debug is the emulator's
(tools/emu/emulator.py ELF), Release the bench's (`Coaxial63100.open()` loads it: `baselines.PRESET`).
"""
import re
import shutil
import subprocess
import sys
from pathlib import Path

from tools.target.build_and_flash import APP, ROOT, build, clock, stamped, toolchain_path

#: Built in this order where either is behind.
PRESETS = ('Debug', 'Release')


def pending(said):
    """What ninja's dry run `said` it would build: '' for nothing, else its steps and the first."""
    steps = re.findall(r'^\[\d+/(\d+)\] (.*)$', said, re.M)
    return '%s steps, the first %s' % (steps[0][0], steps[0][1]) if steps else ''


def behind(preset, path):
    """What `preset`'s tree would build on `path`'s ninja - 'not configured' without its tree, its stamp where
    compiled at another clock than the firmware's newest commit's -, '' where nothing, None where no ninja is
    found."""
    tree = ROOT / 'build' / preset
    if not (tree / 'build.ninja').exists():
        return 'not configured'
    ninja = shutil.which('ninja', path=path)
    if ninja is None:
        return None
    said = subprocess.run([ninja, '-C', str(tree), '-n'], capture_output=True, text=True,
                          encoding='utf-8', errors='replace').stdout
    left, stamp = pending(said), clock()
    if not left and stamp and stamped(preset) != stamp:
        return 'the build stamp: the firmware\'s newest commit is at %s' % stamp
    return left


def late(elf):
    """What the tree that built `elf` would still build, '' for nothing: as for an image no preset's tree of
    this checkout built, and where no ninja is found to ask."""
    elf = Path(elf).resolve()
    for preset in PRESETS:
        if elf == (ROOT / 'build' / preset / APP).resolve():
            return behind(preset, toolchain_path()) or ''
    return ''


def is_current() -> bool:
    """Whether every target image preset is already up to date with its sources."""
    path = toolchain_path()
    return not any(behind(preset, path) for preset in PRESETS)


def ensure(quiet: bool = False):
    """Every tree built where behind its sources, said unless `quiet`; True where all are current."""
    path = toolchain_path()
    late = {preset: behind(preset, path) for preset in PRESETS}
    if not any(late.values()):
        return True
    if not quiet:
        for preset, why in late.items():
            if why:
                print('IMAGES  %s behind the sources (%s): building' % (preset, why))
    built = all([build(preset, path) for preset in PRESETS])
    if not built and not quiet:
        print('IMAGES  the old ones stand: the emulator and the bench would run them')
    return built


if __name__ == '__main__':
    sys.exit(0 if ensure() else 1)
