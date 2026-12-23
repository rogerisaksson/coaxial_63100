#!/usr/bin/env python3
"""Build the firmware and flash it over SWD: the local model's one path from source to silicon.

This exists so `run_command` never needs `cube-cmake` or
`STM32_Programmer_CLI` on its own allowlist. Either of those, called
directly, lets the model choose its own arguments - a different preset, a
different `-d`, a mode that asserts reset. This script takes none of that
from the caller: the preset names and the flash incantation are fixed here -
`cflash` in env.ps1 flashes through this file's `flash` -, the preset the
board's (`coaxial.devices.baselines.PRESET`) unless said, and the only knobs
exposed are which of the two steps to run. `run_command`'s own allowlist already
gates on `python`, and every write still passes through the toolbox's
`--confirm` gate before this file is ever reached - see
`coaxial_ollama/sandbox.py` and `tools.py`.

The toolchain logic is env.ps1's bundle search (`Get-NewestBundleBin`) and
its `cbuild`/`cflash` functions in Python, so a program that did not source
that script can find arm-none-eabi-gcc, cmake, ninja and the programmer
under %LOCALAPPDATA%\\stm32cube\\bundles and the VS Code extension folder.

Exit code is 0 only if every requested step succeeded.
"""
import argparse
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from contextlib import suppress
from pathlib import Path
from shutil import which

from coaxial.devices.baselines import PRESET
from tools.dev.shell import CONFIGURED
from tools.setup import ran

ROOT = Path(__file__).resolve().parents[3]
BUNDLE_ROOT = Path(os.environ.get('LOCALAPPDATA', '')) / 'stm32cube' / 'bundles'
VSCODE_EXT = Path(os.environ.get('USERPROFILE', '')) / '.vscode' / 'extensions'

WARNING_RE = re.compile(r'\bwarning\b', re.IGNORECASE)
#: The firmware's sources from the repository's root: the build stamp's clock is the newest commit of these, so
#: one commit stamps one image and a commit that changes none of them stamps no other (comms/inc/version.h).
FIRMWARE = ('CMakeLists.txt', 'CMakePresets.json', 'cmake', 'STM32H753xx_FLASH.ld', 'startup_stm32h753xx.s',
            'aero', 'board', 'boot', 'comms', 'core', 'ctrl', 'daq', 'drive', 'drivers', 'filter', 'modbus', 'shtp',
            'thermal', 'wbc')
#: A preset's file that holds the clock its stamp was compiled at (CMakeLists.txt's COAXIAL_STAMPED).
STAMPED = 'stamped'
#: The variable gcc reads __DATE__ and __TIME__ of.
EPOCH = 'SOURCE_DATE_EPOCH'
#: Git asked for the clock, s at most.
GIT_S = 10.0


def _newest(dir_path):
    """Newest version subdirectory of a bundle, '+st.N' suffix ignored."""
    if not dir_path.is_dir():
        return None
    def key(p):
        stem = p.name.split('+')[0]
        try:
            return tuple(int(x) for x in stem.split('.'))
        except ValueError:
            return (0,)
    candidates = [p for p in dir_path.iterdir() if p.is_dir()]
    return max(candidates, key=key, default=None)


def _bundle_bin(name):
    """One bundle's bin dir, or its version dir if it has no 'bin'."""
    newest = _newest(BUNDLE_ROOT / name)
    if newest is None:
        return None
    bin_dir = newest / 'bin'
    return bin_dir if bin_dir.is_dir() else newest


def _newest_ext(pattern):
    if not VSCODE_EXT.is_dir():
        return None
    matches = sorted(VSCODE_EXT.glob(pattern), reverse=True)
    return matches[0] if matches else None


#: The STM32 VS Code extensions that carry binaries of their own, and
#: where under each: `cube` in the core, `cube-cmake` in the build one.
EXTENSION_BINS = (
    ('stmicroelectronics.stm32cube-ide-core-*',
     ('resources', 'binaries', 'win32', 'x86_64')),
    ('stmicroelectronics.stm32cube-ide-build-cmake-*',
     ('resources', 'cube-cmake', 'win32', 'x86_64')),
)


def _extension_bins():
    """The extensions' bin directories, those that are there."""
    for pattern, parts in EXTENSION_BINS:
        ext = _newest_ext(pattern)
        folder = ext.joinpath(*parts) if ext is not None else None
        if folder is not None and folder.is_dir():
            yield str(folder)


def toolchain_path():
    """PATH entries env.ps1 adds before calling cube-cmake or the
    programmer.
    """
    dirs = []
    for bundle in ('gnu-tools-for-stm32', 'cmake', 'ninja', 'programmer', 'gnu-gdb-for-stm32'):
        bin_dir = _bundle_bin(bundle)
        if bin_dir is not None:
            dirs.append(str(bin_dir))

    dirs.extend(_extension_bins())
    return os.pathsep.join(dirs + [os.environ.get('PATH', '')])


def find_programmer(path):
    """STM32_Programmer_CLI.exe, searched on the augmented PATH."""
    return which('STM32_Programmer_CLI', path=path)


def find_cube_cmake(path):
    """cube-cmake.exe (or cmake.exe from a winget toolchain), searched on PATH."""
    return which('cube-cmake', path=path) or which('cmake', path=path)


#: What the loads' record says of the image a load over SWD replaced: the programmer never read it.
UNREAD = 'not read over SWD'
#: The longest a build, a configure or a flash takes, s.
STEP_S = 600
#: Helpers cube-cmake starts and never stops: four measured, 121 MB, still up
#: from builds hours apart; the VS Code extension keeps its own besides.
CUBE_HELPERS = ('cube.exe', 'cube-cmsis-scanner.exe')


def cube_helpers():
    """PIDs of the helpers running now. Empty when tasklist is not there."""
    try:
        listed = subprocess.run(
            ['tasklist', '/fo', 'csv', '/nh'], capture_output=True, text=True,
            encoding='utf-8', errors='replace', timeout=20).stdout or ''
    except (OSError, subprocess.SubprocessError):
        return set()

    found = set()
    for line in listed.splitlines():
        parts = [f.strip('"') for f in line.split('","')]
        if len(parts) > 1 and parts[0].lower() in CUBE_HELPERS:
            with suppress(ValueError):
                found.add(int(parts[1]))
    return found


def reap(before):
    """Stop the helpers this run started, and only those."""
    for pid in cube_helpers() - before:
        with suppress(OSError, subprocess.SubprocessError):
            subprocess.run(['taskkill', '/F', '/PID', str(pid)],
                           capture_output=True, timeout=20)


def run(argv, cwd, path, said=False, extra=None):
    """(exit code, its words, its time, s) of a program with `path` its PATH and `extra` beside it, its words passed
    on as they come where `said`; one past STEP_S is ended, with what it began."""
    started, before = time.monotonic(), cube_helpers()
    code, words = ran.heard(argv, said, STEP_S, cwd=cwd, env=dict(os.environ, PATH=path, **(extra or {})))
    reap(before)
    return code, words, time.monotonic() - started


#: The two images and their linker regions (base, size), for the build line's
#: percentages. The bootloader is sector 0; the application runs from D2 SRAM
#: and flash keeps its sealed copy behind the bootloader (docs/BOOT.md). The
#: first region counts an image's bytes, ITCM code and .data's initialiser
#: included.
IMAGES = {
    'coaxial_63100.elf': {'IMAGE': (0x30000000, 288 * 1024),
                          'DTCMRAM': (0x20000000, 128 * 1024),
                          'ITCMRAM': (0x00000000, 64 * 1024)},
    'coaxial_63100_boot.elf': {'FLASH': (0x08000000, 128 * 1024),
                               'DTCMRAM': (0x20000000, 128 * 1024),
                               'ITCMRAM': (0x00000000, 64 * 1024)},
}
APP, BOOT = tuple(IMAGES)
LABELS = {APP: 'app', BOOT: 'boot'}
#: The ending of an image sealed for the store.
STORE_END = '.store.bin'
#: The file sector 0's bootloader is read back into, in a folder of its own that goes with the read.
READ_BACK = 'sector0.bin'


def _region_of(regions, addr):
    """The linker region an address falls in, or None."""
    return next((name for name, (base, size) in regions.items()
                 if base <= addr < base + size), None)


def footprint(elf, path):
    """(image, dtcmram) bytes from the ELF's own section table."""
    size = shutil.which('arm-none-eabi-size', path=path)
    if size is None or not Path(elf).exists():
        return None

    regions = IMAGES[Path(elf).name]
    code = next(iter(regions))
    done = subprocess.run([size, '-A', str(elf)], capture_output=True,
                          text=True, errors='replace')
    flash = ram = 0
    for line in done.stdout.splitlines():
        part = line.split()
        if len(part) != 3 or not part[1].isdigit():
            continue
        name, count, addr = part[0], int(part[1]), int(part[2])
        region = _region_of(regions, addr)
        if region == code:
            flash += count
        elif region == 'DTCMRAM':
            ram += count
            flash += count if name == '.data' else 0   # its initialiser is in flash
        elif region == 'ITCMRAM' and name in ('.itcm', '.text'):
            flash += count      # code copied out of flash by the startup
    return flash, ram


def room(elf, path):
    """One image's footprint against its regions, or nothing to say."""
    used = footprint(elf, path)
    if used is None:
        return ''
    regions = IMAGES[Path(elf).name]
    code = next(iter(regions))
    return ('  %s %s %d B (%.0f%%)  dtcmram %d B (%.0f%%)'
            % (LABELS[Path(elf).name], code.lower(),
               used[0], 100.0 * used[0] / regions[code][1],
               used[1], 100.0 * used[1] / regions['DTCMRAM'][1]))


def clock(rev='HEAD'):
    """The build stamp's clock at `rev`, s since 1970 as text: the committer time of the newest commit of the
    firmware's sources (FIRMWARE); None without git, the stamp then the wall's."""
    try:
        done = subprocess.run(['git', '-C', str(ROOT), 'log', '-1', '--format=%ct', rev, '--', *FIRMWARE],
                              capture_output=True, text=True, timeout=GIT_S)
    except (OSError, subprocess.SubprocessError):
        return None
    return (done.stdout.strip() or None) if done.returncode == 0 else None


def stamped(preset):
    """The clock `preset`'s tree compiled its stamp at, '' where none was written."""
    try:
        return (ROOT / 'build' / preset / STAMPED).read_text(encoding='ascii').strip()
    except OSError:
        return ''


def _cache_valid(cache):
    """True when CMakeCache.txt exists and its source dir and tools still match this tree."""
    if not cache.is_file():
        return False
    text = cache.read_text(encoding='utf-8', errors='replace')
    home = re.search(r'^CMAKE_HOME_DIRECTORY:INTERNAL=(.+)$', text, re.M)
    if home and Path(home.group(1).strip()).resolve() != ROOT.resolve():
        return False
    for key in ('CMAKE_C_COMPILER', 'CMAKE_MAKE_PROGRAM'):
        m = re.search(r'^%s:FILEPATH=(.+)$' % key, text, re.M)
        if m and not Path(m.group(1).strip()).is_file():
            return False
    return True


def build(preset, path, said=False):
    """`preset` built, configured first where it is not, the build's own words passed on where `said`: whether it was."""
    cube_cmake = find_cube_cmake(path)
    if cube_cmake is None:
        print('BUILD  FAIL  cube-cmake not found (VS Code extension '
              'stmicroelectronics.stm32cube-ide-build-cmake not installed - see setup.ps1)')
        return False
    # A preset never configured on this machine (or cached from another path/bundle) needs configuring.
    code, output, elapsed = 0, '', 0.0
    stamp = clock()
    extra = {EPOCH: stamp} if stamp else {}
    cache = ROOT / 'build' / preset / CONFIGURED
    if not _cache_valid(cache):
        cache.unlink(missing_ok=True)
        code, output, elapsed = run([cube_cmake, '--preset', preset], str(ROOT), path, said, extra)
    if code == 0:
        # The clock where the stamp's unit reads it, only where it moved: the unit compiles again only then.
        if stamp and stamped(preset) != stamp:
            (ROOT / 'build' / preset / STAMPED).write_text(stamp, encoding='ascii', newline='\n')
        code, built, spent = run([cube_cmake, '--build', '--preset', preset], str(ROOT), path, said, extra)
        output, elapsed = output + built, elapsed + spent
    warnings = len(WARNING_RE.findall(output))
    if code != 0:
        print('BUILD  FAIL  exit=%d  %.1fs' % (code, elapsed))
        print('\n'.join(output.splitlines()[-60:]))
        return False
    print('BUILD  ok  %.1fs  %d warning%s%s'
          % (elapsed, warnings, '' if warnings == 1 else 's',
             ''.join(room(ROOT / 'build' / preset / name, path) for name in IMAGES)))
    for line in filter(WARNING_RE.search, output.splitlines()):
        print('  ' + line.strip())
    return True


def flash_of(elf):
    """The bytes an ELF loads into sector 0, its gaps 0xFF: the bootloader as the sector holds it."""
    base, room = IMAGES[BOOT]['FLASH']
    data = Path(elf).read_bytes()
    phoff = struct.unpack_from('<I', data, 0x1C)[0]
    size, count = struct.unpack_from('<HH', data, 0x2A)
    image = bytearray()
    for i in range(count):
        kind, offset, _vaddr, paddr, filesz = struct.unpack_from('<5I', data, phoff + i * size)
        if kind == 1 and filesz and base <= paddr < base + room:
            at = paddr - base
            image.extend(b'\xff' * max(0, at + filesz - len(image)))
            image[at:at + filesz] = data[offset:offset + filesz]
    return bytes(image)


def _sector0(programmer, path, size):
    """The board's first `size` bytes of flash, read over SWD with no reset, or None."""
    with tempfile.TemporaryDirectory() as folder:
        out = Path(folder) / READ_BACK
        code, _output, _elapsed = run([programmer, '-c', 'port=SWD', 'mode=HOTPLUG', '-u',
                                       '0x%08X' % IMAGES[BOOT]['FLASH'][0], '0x%X' % size, str(out)],
                                      cwd=str(ROOT), path=path)
        return out.read_bytes() if code == 0 and out.exists() else None


def _sealed(programmer, path):
    """(size, crc) of the image the board's store is sealed with, read over SWD with no reset - None where the
    store holds no seal, or the programmer read nothing."""
    from coaxial.devices.boot import SEAL_MAGIC, STORE_BASE
    code, output, _elapsed = run([programmer, '-c', 'port=SWD', 'mode=HOTPLUG', '-r32',
                                  '0x%08X' % STORE_BASE, '0x10'], cwd=str(ROOT), path=path)
    found = re.search(r'0x%08X : ([0-9A-F]{8}) ([0-9A-F]{8}) ([0-9A-F]{8})' % STORE_BASE, output)
    if code != 0 or not found or int(found.group(1), 16) != SEAL_MAGIC:
        return None
    return int(found.group(2), 16), int(found.group(3), 16)


def flash(elf, path):
    elf = Path(elf)
    if not elf.exists():
        print('FLASH  FAIL  %s does not exist - build first' % elf)
        return False
    programmer = find_programmer(path)
    if programmer is None:
        print('FLASH  FAIL  STM32_Programmer_CLI not found (see setup.ps1)')
        return False
    # The application is linked for RAM: what flash takes is its sealed
    # copy at the store, which the bootloader verifies and copies at reset.
    target, sealed, slot, before = [str(elf)], None, [], None
    # The store only behind this build's bootloader: written behind an earlier application,
    # which ran from flash over sectors 0 and 1, it broke it - the board restarted in a loop, its
    # 5 V and 15 V rails switching in turn.
    if elf.name == APP:
        want = flash_of(elf.with_name(BOOT))
        if not want or _sector0(programmer, path, len(want)) != want:
            print('FLASH  FAIL  sector 0 holds not this build\'s bootloader (%d B, compared whole): the store would '
                  'land on what runs from flash there - --boot flashes it first' % len(want))
            return False
    if elf.name == APP:
        from coaxial.devices.boot import HAND_AT, STORE_BASE, image_of, store_of
        image = image_of(elf)
        sealed, before = (len(image), zlib.crc32(image)), _sealed(programmer, path)
        store = elf.with_suffix(STORE_END)
        store.write_bytes(store_of(image))
        target = [str(store), '0x%08X' % STORE_BASE]
        # A warm slot names the image RAM still holds, and the bootloader runs that one:
        # flashed over a running Debug image, the board went on running it.
        # Cleared, the start is a power-up's and the store runs.
        slot = ['-w32', '0x%08X' % HAND_AT, '0x00000000']
    # SWD, not JTAG: any connect on this probe that asserts NRST fails with
    # "Unable to get core ID". --start runs from flash start: the bootloader.
    argv = [programmer, '-c', 'port=SWD', 'mode=UR', '-d'] + target + ['-v'] + slot + ['--start']
    code, output, elapsed = run(argv, cwd=str(ROOT), path=path)
    if code != 0:
        print('FLASH  FAIL  exit=%d  %.1fs' % (code, elapsed))
        print('\n'.join(output.splitlines()[-40:]))
        return False
    print('FLASH  ok  %.1fs  %s' % (elapsed, elf.name))
    if sealed is not None:
        print('       stored sealed at 0x%08X: %d B, crc %08x - the bootloader '
              '(--boot flashes it) copies it into RAM at reset' % ((STORE_BASE,) + sealed))
        _recorded(elf, image, before)
    return True


def _recorded(elf, image, before=None):
    """A load over SWD told in the loads' record - a baseline's image as that baseline, the image the store's
    seal named before (`before`, its size and CRC; unread where None) as what was replaced - and what this
    route leaves to the next open said: the programmer read the store back against the file (-v), nothing
    here read the versions the application reports."""
    from coaxial.devices import baselines, images, loads
    row = baselines.known(len(image), zlib.crc32(image))
    now = images.of_baseline(row, image) if row else images.of_build(elf, image)
    was = images.of_store(*before) if before else images.BLANK._replace(name=UNREAD)
    loads.told(loads.SWD, 0, loads.SWD, loads.SWD, was, now)
    print('       recorded: %s, firmware %s, %s; read back by the programmer; the store held %s before; the '
          'versions the board reports are held at the next open'
          % (now.name, now.firmware, now.build, '%s (%d B, crc %08x)' % (was.name, was.size, was.crc) if before
             else 'an image ' + UNREAD))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--preset', default=PRESET, choices=['Debug', 'Release'],
                        help='the board\'s, %s, unless said (coaxial.devices.baselines.PRESET)' % PRESET)
    parser.add_argument('--elf', default=None,
                        help='defaults to build/<preset>/coaxial_63100.elf')
    parser.add_argument('--build-only', action='store_true')
    parser.add_argument('--said', action='store_true', help="the build's own words as they come")
    parser.add_argument('--flash-only', action='store_true',
                        help='skip the build, flash whatever is already there')
    parser.add_argument('--boot', action='store_true',
                        help='flash the bootloader first - sector 0, the image '
                             'a reset goes through (docs/BOOT.md)')
    args = parser.parse_args(argv)

    elf = Path(args.elf) if args.elf else ROOT / 'build' / args.preset / APP
    path = toolchain_path()

    ok = True
    if not args.flash_only:
        ok = build(args.preset, path, args.said)
    if ok and not args.build_only and args.boot:
        ok = flash(ROOT / 'build' / args.preset / BOOT, path)
    if ok and not args.build_only:
        ok = flash(elf, path)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
