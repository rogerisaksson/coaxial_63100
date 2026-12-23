#!/usr/bin/env python3
"""A baseline's image built from its commit in a scratch worktree and kept by commit, never checked in.

    python -X utf8 host/tools/target/baselines.py                   # the table, and which are built here
    python -X utf8 host/tools/target/baselines.py --build NAME      # build one (--build all: every one)
    python -X utf8 host/tools/target/baselines.py --build NAME --epoch N    # with the compiler's clock at N
    python -X utf8 host/tools/target/baselines.py --loads           # the record of every load onto a board

The commit is checked out detached in a worktree under the system's temporary folder, configured and built with
the board's preset (`coaxial.devices.baselines.PRESET`), its ELF copied to .cache/baselines/<commit>/, and the
worktree removed. The compiler's __DATE__ and __TIME__ are the newest commit of the firmware's sources at it, as
every build's ($SOURCE_DATE_EPOCH, `build_and_flash.clock`), so one toolchain builds one commit to one size and CRC.
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path

from coaxial.devices import baselines, loads
from tools.setup import ran
from tools.target.build_and_flash import EPOCH, STEP_S, clock, find_cube_cmake, toolchain_path

ROOT = baselines.ROOT
#: Git's own steps, s at most.
GIT_S = 120


def _git(*asked, cwd=ROOT):
    return subprocess.run(['git', *asked], cwd=str(cwd), capture_output=True, text=True, encoding='utf-8',
                          errors='replace', timeout=GIT_S)


def _stepped(argv, cwd, env):
    """Whether `argv` ran to 0 in `cwd`, what it began and left ended with it in its own job - cube-cmake's helpers
    -, another build's never; its last lines said where it did not."""
    code, words = ran.heard(argv, False, STEP_S, own=True, cwd=str(cwd), env=env)
    if code:
        print('\n'.join(words.splitlines()[-30:]))
    return code == 0


def _keep(elf, folder):
    """`elf` kept in `folder` under the application's name, laid whole: copied beside it, then renamed. Two
    builds of one commit at once - a suite's groups on a cold cache - build the same bytes, and the one that
    finds the name held open by a reader leaves the other's there."""
    folder.mkdir(parents=True, exist_ok=True)
    part = folder / ('%s.%d.part' % (baselines.APP_ELF, os.getpid()))
    shutil.copyfile(elf, part)
    try:
        os.replace(part, folder / baselines.APP_ELF)
    except OSError:
        part.unlink(missing_ok=True)


def built_in(tree, commit, epoch=None):
    """The board's preset built in `tree`, a worktree of `commit`, the compiler's clock at the commit's firmware's
    newest commit (`epoch` where given): (the ELF's path, None), or (None, why in words)."""
    path = toolchain_path()
    cmake = find_cube_cmake(path)
    when = clock(commit)
    if cmake is None or when is None:
        return None, ('no cmake on the toolchain\'s path (setup.ps1)' if cmake is None
                      else 'commit %s is not in this repository' % commit)
    env = dict(os.environ, PATH=path, **{EPOCH: str(epoch if epoch is not None else when)})
    if not (_stepped([cmake, '--preset', baselines.PRESET], tree, env)
            and _stepped([cmake, '--build', '--preset', baselines.PRESET], tree, env)):
        return None, 'it did not build at %s' % commit
    return Path(tree) / 'build' / baselines.PRESET / baselines.APP_ELF, None


def build(row, epoch=None):
    """Baseline `row` built and kept: (path, image), or None with the failing step's words said."""
    if find_cube_cmake(toolchain_path()) is None or clock(row.commit) is None:
        print('BASELINE  FAIL  %s' % built_in(None, row.commit)[1])
        return None
    with tempfile.TemporaryDirectory(prefix='coaxial-baseline-') as scratch:
        tree = Path(scratch) / row.commit
        try:
            if _git('worktree', 'add', '--detach', str(tree), row.commit).returncode:
                print('BASELINE  FAIL  no worktree of %s' % row.commit)
                return None
            elf, why = built_in(tree, row.commit, epoch)
            if elf is None:
                print('BASELINE  FAIL  %s: %s' % (row.name, why))
                return None
            _keep(elf, baselines.CACHE / row.commit)
        finally:
            _git('worktree', 'remove', '--force', str(tree))
            _git('worktree', 'prune')
    return baselines.cached(row)


def told(row):
    """One line of the table: the baseline, and its build here against what the table pins."""
    found = baselines.cached(row)
    if row.commit is None:
        here = baselines.IDENTITY_ONLY
    elif found is None:
        here = 'not built here'
    elif (len(found[1]), zlib.crc32(found[1])) == (row.size, row.crc):
        here = 'built here, as pinned'
    else:
        here = ('built here to %d B, crc %08x - another toolchain than the pin\'s'
                % (len(found[1]), zlib.crc32(found[1])))
    return ('%-9s firmware %s  protocol %d.%d  commit %s  %d B, crc %08x  %s'
            % ((row.name, row.firmware) + tuple(row.proto) + (row.commit or '-', row.size, row.crc, here)))


def loaded(row):
    """One line of the loads' record: when, where, by which answer and route, what was replaced by what."""
    was, now = row.get('was', {}), row.get('now', {})
    return ('%s  %s unit %s  %s over %s: %s (%s B, crc %08x) -> %s (%s B, crc %08x)'
            % (row.get('at'), row.get('port'), row.get('unit'), row.get('answer'), row.get('route'),
               loads.named(was).get('name'), was.get('size'), was.get('crc') or 0, loads.named(now).get('name'),
               now.get('size'),
               now.get('crc') or 0))


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--loads', action='store_true', help='the record of every load onto a board, oldest first')
    parser.add_argument('--build', metavar='NAME', help='build this baseline, or all')
    parser.add_argument('--epoch', type=int, default=None, help='the compiler\'s clock, s; the commit\'s time else')
    args = parser.parse_args(argv)
    if args.loads:
        for row in loads.history():
            print(loaded(row))
        return 0
    rows = [row for row in baselines.buildable() if args.build in (row.name, 'all')]
    if args.build and not rows:
        print('BASELINE  FAIL  %r is no baseline a commit builds: %s'
              % (args.build, ', '.join(row.name for row in baselines.buildable())))
        return 1
    built = [build(row, args.epoch) for row in rows]
    for row in baselines.BASELINES:
        print(told(row))
    return 0 if all(built) else 1


if __name__ == '__main__':
    sys.exit(main())
