#!/usr/bin/env python3
"""A host of another commit laid from git beside this machine's loads, and run: --lay, --run, --drop.

    python -X utf8 host/tools/target/hosts.py                        # the hosts laid here, each its size on disk
    python -X utf8 host/tools/target/hosts.py --lay COMMIT           # its tree, its python, its image proven
    python -X utf8 host/tools/target/hosts.py --run COMMIT -- imu    # laid where it is not, then its terminal run
    python -X utf8 host/tools/target/hosts.py --drop COMMIT|all      # its tree gone, the room it took said

The terminal's LATER runs one so (coaxial.devices.owning, the terminal's --host COMMIT): the boards as they are,
run by the newest commit that builds their image (coaxial.devices.lineage). Laid once a commit, in one folder a
machine beside the loads' record ($COAXIAL_HOSTS names another): a worktree of the commit, detached; the python it
runs on - this one where the commit's lock is the one setup laid here (tools/setup/current.py's digest), or the
commit's own look (its tools/dev/depends.py) finds nothing off here, or it pins no lock; else a python of its own,
laid by the commit's environment.py and kept by its lock's digest -; its image built as a baseline's is, the
compiler's clock at its firmware's newest commit, its size and CRC kept: the proof a board runs it, and the reason
its own image step asks nothing. Run, the host is told it came from git (versions.FROM_GIT); one from before that
word is named in the window's title, and in a line before it runs and after it ends.
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import zlib
from pathlib import Path
from typing import Any

from coaxial.devices import baselines, boot, images, lineage, loads, versions
from tools import HOST
from tools.dev import environment
from tools.setup import current

ENV = 'COAXIAL_HOSTS'
ROOT = baselines.ROOT
#: Git's and a look's own steps, s at most.
GIT_S = 300
#: The record of the hosts laid here, in their folder.
RECORD = 'laid.json'
#: A venv's interpreter, by system.
VENV_PYTHON = ('Scripts', 'python.exe') if os.name == 'nt' else ('bin', 'python')
#: The unit the room on disk is said in, bytes.
MEGABYTE = 2 ** 20
#: The commit's own look at a python, run by that python: what its lock pins that is off there, as JSON - its
#: requirements and its lock named as this checkout's environment.py names them.
LOOK = ('import json, os, sys; sys.path.insert(0, sys.argv[1]); from tools.dev import depends; '
        'print(json.dumps(depends.unpinned(os.path.join(sys.argv[1], %r), os.path.join(sys.argv[1], %r))))'
        % (environment.REQUIREMENTS, environment.LOCK))
#: The recipe a commit's own python is laid by, from its tree's host/: the file this checkout's environment.py is.
RECIPE = os.path.relpath(os.path.abspath(environment.__file__), HOST)
#: What a host from git is not handed of this terminal's environment: an answer or image it may not know.
UNHANDED = ('COAXIAL_IMAGE_ANSWER', boot.IMAGE_ENV, 'PYTHONPATH')


def where():
    """The hosts' folder now."""
    return Path(os.environ.get(ENV) or os.path.join(os.path.dirname(loads.KEPT), 'hosts'))


def kept():
    """{commit: what was laid of it}: the record, {} where none is."""
    try:
        with open(where() / RECORD, encoding='utf-8') as handle:
            told = json.load(handle)
    except (OSError, ValueError):
        return {}
    return told if isinstance(told, dict) else {}


def _keep(record):
    folder = where()
    folder.mkdir(parents=True, exist_ok=True)
    part = folder / ('%s.%d.part' % (RECORD, os.getpid()))
    part.write_text(json.dumps(record, indent=1, sort_keys=True) + '\n', encoding='utf-8')
    os.replace(part, folder / RECORD)


def size_of(path):
    """Bytes on disk under `path`, 0 where nothing is."""
    total = 0
    for top, _dirs, files in os.walk(path):
        for name in files:
            try:
                total += os.lstat(os.path.join(top, name)).st_size
            except OSError:
                continue
    return total


def megabytes(count):
    return '%.0f MB' % (count / MEGABYTE)


def room():
    """Bytes the hosts laid here take on disk, trees and pythons, as their folder holds them."""
    return size_of(where())


def tree_of(commit):
    """Bytes the files of `commit` take, its tree as git holds it: what laying it costs."""
    said = subprocess.run(['git', '-C', str(ROOT), 'ls-tree', '-r', '-l', '--full-tree', commit], capture_output=True,
                          text=True, encoding='utf-8', errors='replace', timeout=GIT_S).stdout
    return sum(int(parts[3]) for parts in (line.split(None, 4) for line in said.splitlines())
               if len(parts) > 3 and parts[3].isdigit())


def proven(commit):
    """(size, crc) of `commit`'s image as built here, None where it was never built here."""
    row = kept().get(lineage.short(commit))
    return tuple(row['image']) if row and row.get('image') else None


def said(commit):
    """What laying `commit` is and costs, in words: proven, or what comes first - and the room the hosts take."""
    image = proven(commit)
    held = ('laid here, its build %d B, crc %08x' % image if image else
            'its tree (%s), its python and its build laid first' % megabytes(tree_of(commit)))
    return '%s; the hosts laid here take %s' % (held, megabytes(room()))


def _git(*asked):
    return subprocess.run(['git', '-C', str(ROOT), *asked], capture_output=True, text=True, encoding='utf-8',
                          errors='replace', timeout=GIT_S)


def _look(python, tree):
    """What the commit's own look finds off in `python`, a line each; None where it cannot say."""
    try:
        done = subprocess.run([python, '-X', 'utf8', '-c', LOOK, str(tree / 'host')], capture_output=True, text=True,
                              encoding='utf-8', errors='replace', timeout=GIT_S, cwd=str(tree / 'host'))
        return json.loads(done.stdout.strip().splitlines()[-1]) if done.returncode == 0 else None
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return None


def _python(tree, told):
    """(the python the host at `tree` runs on, how in words), (None, why) where none is laid."""
    digest = current.summed(current.INPUTS['packages'], str(tree))
    if digest == current.kept().get('packages'):
        return sys.executable, 'this python: its lock is the one setup laid here (%s)' % digest
    if not (tree / 'host' / environment.LOCK).exists():
        return sys.executable, 'this python: the commit pins no lock to lay one by'
    off = _look(sys.executable, tree)
    if off == []:
        return sys.executable, 'this python: nothing its lock pins is off here'
    venv = where() / 'envs' / digest.replace(' ', '-')
    python = venv.joinpath(*VENV_PYTHON)
    if python.exists() and _look(str(python), tree) == []:
        return str(python), 'its own python at %s' % venv
    told('coaxial: its lock asks what this python has not (%s): laying a python of its own at %s'
         % ('; '.join(off or ['its look said nothing'])[:200], venv))
    recipe = tree / 'host' / RECIPE
    if subprocess.call([sys.executable, '-m', 'venv', str(venv)]) or subprocess.call(
            [str(python), '-X', 'utf8', str(recipe), 'install'], cwd=str(tree / 'host')):
        return None, 'its python could not be laid at %s: the lines above say why' % venv
    return str(python), 'its own python at %s, laid by its environment.py' % venv


def _image_built(tree, full, told, name, image):
    """The host's own image built, its size and its checksum told."""
    from tools.target.baselines import built_in
    elf, why = built_in(tree, full)
    if elf is not None:
        built = boot.image_of(elf)
        image = [len(built), zlib.crc32(built)]
        told('coaxial: host from git %s builds %d B, crc %08x' % (name, image[0], image[1]))
    else:
        told('coaxial: host from git %s: its image did not build - %s' % (name, why))
    return image


def _tree_laid(tree, full, name, told):
    """Whether a worktree of commit `full` could be laid at `tree`."""
    tree.parent.mkdir(parents=True, exist_ok=True)
    done = _git('worktree', 'add', '--detach', str(tree), full)
    if done.returncode:
        why = (done.stderr.strip().splitlines() or ['git said nothing'])[-1]
        told('coaxial: no worktree of %s: %s' % (name, why))
        return False
    told('coaxial: host from git %s laid at %s' % (name, tree))
    return True


def lay(commit, told=print, build=True):
    """`commit`'s host laid (the module's words): its record's row, None with why told."""
    full = lineage.resolved(commit)
    if full is None:
        told('coaxial: %s is no commit of this repository' % commit)
        return None
    name, record = lineage.short(full), kept()
    tree, row = where() / name, record.get(lineage.short(full), {})
    if not (tree / '.git').exists() and not _tree_laid(tree, full, name, told):
        return None
    python, how = _python(tree, told)
    if python is None:
        told('coaxial: host from git %s: %s' % (name, how))
        return None
    told('coaxial: host from git %s runs on %s' % (name, how))
    image = row.get('image')
    if build and not image:
        image = _image_built(tree, full, told, name, image)
    own = lineage.versions(full)
    row: dict[str, Any] = {'commit': full, 'host': own.host if own else images.UNKNOWN, 'python': python,
                           'image': image, 'bytes': size_of(tree)}
    record[name] = row
    _keep(record)
    return row


def run(commit, argv, told=print):
    """`commit`'s host laid where it is not and its terminal run on `argv`: its exit code, said before and after."""
    row = lay(commit, told)
    if row is None:
        return 1
    name = lineage.short(row['commit'])
    tree, title = where() / name, 'host %s from git %s' % (row['host'], name)
    env = {key: value for key, value in os.environ.items() if key not in UNHANDED}
    env.update({'PYTHONPATH': str(tree / 'host'), versions.FROM_GIT: name})
    tty = sys.stdout.isatty()
    if tty:
        from terminal.ui.stage import vt_on
        vt_on()                                         # a console that draws no sequence prints none
        sys.stdout.write('\x1b]0;%s\x07' % title)
        sys.stdout.flush()
    told('coaxial: %s runs the boards as they are: %s - the hosts laid here take %s'
         % (title, ' '.join(['terminal'] + list(argv)), megabytes(room())))
    with subprocess.Popen([row['python'], '-X', 'utf8', '-m', 'terminal', *argv], cwd=str(tree / 'host'),
                          env=env) as ran:
        while True:
            try:
                code = ran.wait()
                break
            except KeyboardInterrupt:                   # the host's own to answer, as it holds the keyboard
                continue
    if tty:
        sys.stdout.write('\x1b]0;\x07')
    own = versions.host()
    told('coaxial: %s ended, code %d; this checkout\'s host is %s %s' % (title, code, own.version,
                                                                         versions.api(own.proto)))
    return code


def drop(which, told=print):
    """The hosts `which` names - a commit, or all - taken away, each the room it freed said; then the room left."""
    record = kept()
    names = list(record) if which == 'all' else [lineage.short(lineage.resolved(which) or which)]
    for name in names:
        tree = where() / name
        freed = size_of(tree)
        _git('worktree', 'remove', '--force', str(tree))
        shutil.rmtree(tree, ignore_errors=True)
        record.pop(name, None)
        told('coaxial: host from git %s dropped, %s freed' % (name, megabytes(freed)))
    _git('worktree', 'prune')
    taken = {str(Path(row.get('python', '')).parents[1]) for row in record.values() if row.get('python')}
    for venv in sorted((where() / 'envs').glob('*')) if (where() / 'envs').exists() else ():
        if str(venv) not in taken:
            freed = size_of(venv)
            shutil.rmtree(venv, ignore_errors=True)
            told('coaxial: its python %s dropped, %s freed' % (venv.name, megabytes(freed)))
    _keep(record)
    told('coaxial: the hosts laid here take %s' % megabytes(room()))
    return 0


def listed(told=print):
    """Each host laid here in a line, its size on disk; then their room."""
    for name, row in sorted(kept().items()):
        image = row.get('image')
        told('%s  host %s  %s  %s  python %s' % (name, row.get('host'), megabytes(size_of(where() / name)),
                                                 '%d B, crc %08x' % tuple(image) if image else 'image not built',
                                                 row.get('python')))
    told('the hosts laid here take %s, at %s' % (megabytes(room()), where()))
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[1])
    parser.add_argument('--lay', metavar='COMMIT', help='lay this commit\'s host: its tree, python and image')
    parser.add_argument('--run', metavar='COMMIT', help='lay where it is not, then run its terminal on what follows --')
    parser.add_argument('--drop', metavar='COMMIT', help='take this commit\'s host away, or all')
    parser.add_argument('rest', nargs=argparse.REMAINDER, help='after --: the terminal\'s arguments')
    args = parser.parse_args(argv)
    rest = args.rest[1:] if args.rest[:1] == ['--'] else args.rest
    if args.drop:
        return drop(args.drop)
    if args.run:
        return run(args.run, rest)
    if args.lay:
        return 0 if lay(args.lay) else 1
    return listed()


if __name__ == '__main__':
    sys.exit(main())
