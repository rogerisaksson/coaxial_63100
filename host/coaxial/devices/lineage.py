"""Which commit built a board's image, read off git, and the host that matches it.

    lineage.host_for(image)          # Match(commit, built_by, how, on_line) or Unknown(why)
    lineage.versions(commit)         # Versions(host, firmware, proto, oldest) the commit's own files state
    lineage.speaks(commit, proto)    # whether the commit's host speaks to a board of `proto`

Every build is stamped at its firmware's newest commit (SOURCE_DATE_EPOCH, `build_and_flash.clock`): the stamp a
board tells in its version record names that commit, and every commit after it that changes none of the
firmware's sources builds the same image. The commit is found, the first that holds, in the loads' record (a
commit with no changes beside it), the baselines' table, or the stamp over every ref - each held to the
firmware and protocol the commit's own version.h and cmd.h state. The host that matches is the newest commit on
HEAD's first-parent line that builds the same image; where that line holds none (an image newer than HEAD, or
another branch's), the commit that built it. Whether its build is the board's image is for the laying to prove
(tools/target/hosts.py). Git alone; each answer kept for the process, HEAD's by HEAD.
"""
import calendar
import functools
import posixpath
import re
import subprocess
import time
from pathlib import Path
from typing import NamedTuple

from coaxial.devices import baselines, loads, versions as told

ROOT = baselines.ROOT
#: Git asked, s at most: an open never waits on a tool.
GIT_S = 10.0
#: A commit as the lines name it.
SHORT = 9
#: Where a commit's files state its versions, each the path this checkout's own copy stands at: the oldest protocol
#: its host speaks down to (this module's baselines.py, where it states one) and its host's version (pyproject).
OLDEST_AT = Path(baselines.__file__).resolve().relative_to(ROOT).as_posix()
HOST_AT = told.PYPROJECT.relative_to(ROOT).as_posix()
OLDEST = re.compile(r'^OLDEST(?:\s*:[^=\n]+)?\s*=\s*\((\d+),\s*(\d+)\)', re.M)
HOST_VERSION = re.compile(r'^version\s*=\s*"([^"]+)"', re.M)
#: How a commit was found, in the order asked.
LEDGER, TABLE, STAMP = 'the loads\' record', 'the baselines\' table', 'the stamp'


class Versions(NamedTuple):

    """What a commit's own files state: its host's version, its firmware's, its protocol, the oldest it speaks."""

    host: str
    firmware: str
    proto: tuple
    oldest: 'tuple | None'


class Match(NamedTuple):

    """The host that matches an image: `commit` to run, `built_by` the commit found to build the image, `how` it was
    found, `on_line` whether `commit` is on HEAD's first-parent line."""

    commit: str
    built_by: str
    how: str
    on_line: bool


class Unknown(NamedTuple):

    """No commit known to build an image, and why in words."""

    why: str


def _git(*asked):
    """Git's words on `asked` in the checkout, None where git fails or is not here."""
    try:
        done = subprocess.run(['git', '-C', str(ROOT), *asked], capture_output=True, text=True, encoding='utf-8',
                              errors='replace', timeout=GIT_S)
    except (OSError, subprocess.SubprocessError):
        return None
    return done.stdout if done.returncode == 0 else None


def _sources():
    """The firmware's sources, the build stamp's (`build_and_flash.FIRMWARE`)."""
    from tools.target.build_and_flash import FIRMWARE
    return FIRMWARE


def short(commit):
    """`commit` as the lines name it."""
    return str(commit)[:SHORT]


@functools.lru_cache(maxsize=None)
def resolved(commit):
    """The full name of `commit`, None where this repository holds no such commit."""
    said = _git('rev-parse', '--verify', '--quiet', '%s^{commit}' % commit)
    return said.strip() if said else None


@functools.lru_cache(maxsize=None)
def _shown(commit, path):
    return _git('show', '%s:%s' % (commit, path))


@functools.lru_cache(maxsize=None)
def versions(commit):
    """`Versions` the commit's own files state, read as the wire's map reads them (tools/dev/wire_map.py): its
    firmware's and its protocol's defines in cmd.h's folder; None where it states neither."""
    from tools.dev.wire_map import FIRMWARE, NUMBERED_IN, PROTO
    said = _git('grep', '-h', '-E', 'CMD_PROTO_|FW_VERSION_STRING', commit, '--', posixpath.dirname(NUMBERED_IN))
    firmware, proto = FIRMWARE.findall(said or ''), dict(PROTO.findall(said or ''))
    if not firmware or len(proto) != 2:
        return None
    oldest = OLDEST.search(_shown(commit, OLDEST_AT) or '')
    host = HOST_VERSION.search(_shown(commit, HOST_AT) or '')
    return Versions(host.group(1) if host else firmware[0], firmware[0], (int(proto['MAJOR']), int(proto['MINOR'])),
                    (int(oldest.group(1)), int(oldest.group(2))) if oldest else None)


def window(commit):
    """(MAJOR, the oldest protocol) the commit's host speaks: its OLDEST where its files state one, else its own
    protocol - a MINOR appends, so a host speaks its own and every newer one of its MAJOR. None where unknown."""
    told = versions(commit)
    if told is None:
        return None
    return told.proto[0], told.oldest or told.proto


def speaks(commit, proto):
    """Whether the host at `commit` speaks to a board of protocol `proto`, by the commit's own window."""
    held = window(commit)
    return held is not None and proto is not None and proto[0] == held[0] and tuple(proto) >= held[1]


def epoch_of(stamp):
    """The clock, s since 1970, the compiler stamped `stamp` at (`images.stamp_at`'s inverse); None for none."""
    try:
        return calendar.timegm(time.strptime(' '.join(str(stamp).split()), '%b %d %Y %H:%M:%S'))
    except ValueError:
        return None


@functools.lru_cache(maxsize=None)
def stamped(epoch):
    """The commits of every ref whose firmware's newest commit is at `epoch` - each a commit that changed the
    firmware's sources, newest first: those that stamp an image at that clock."""
    said = _git('log', '--all', '--format=%H %ct', '--', *_sources()) or ''
    return tuple(name for name, at in (line.split() for line in said.splitlines() if line.strip())
                 if int(at) == epoch)


@functools.lru_cache(maxsize=None)
def _firmware_of(commit):
    """The newest commit of the firmware's sources `commit` holds: the one its build is stamped at."""
    said = _git('log', '-1', '--format=%H', commit, '--', *_sources())
    return said.strip() if said and said.strip() else None


@functools.lru_cache(maxsize=None)
def _line(head):
    """HEAD's first-parent line's firmware commits, newest first: each where the line's image moves."""
    said = _git('log', '--first-parent', '--format=%H', head, '--', *_sources()) or ''
    return tuple(line.strip() for line in said.splitlines() if line.strip())


def newest_alike(commit):
    """The newest commit on HEAD's first-parent line that builds the image `commit` builds - its firmware's newest
    commit one of the line's own, and none of the firmware's sources changed after it there -, else None."""
    head, firmware = resolved('HEAD'), _firmware_of(commit)
    line = _line(head) if head else ()
    if firmware not in line:
        return None
    at = line.index(firmware)
    if at == 0:
        return head
    after = _git('rev-parse', '%s^1' % line[at - 1])
    return after.strip() if after else None


def _candidates(image):
    """(commit, how) the image's record, table and stamp name, in that order, each once."""
    named = []
    was = (loads.of(image.size, image.crc) or {}) if image.size else {}
    if was.get('commit') and '+' not in str(was['commit']):
        named.append((was['commit'], LEDGER))
    row = baselines.known(image.size, image.crc) if image.size else None
    if row is not None and row.commit:
        named.append((row.commit, TABLE))
    epoch = epoch_of(image.build)
    named += [(commit, STAMP) for commit in (stamped(epoch) if epoch is not None else ())]
    seen, found = set(), []
    for commit, how in named:
        full = resolved(commit)
        if full is not None and full not in seen:
            seen.add(full)
            found.append((full, how))
    return found


def host_for(image):
    """The host that matches `image` (`images.Image`, as a board tells it): `Match`, or `Unknown` saying why."""
    if image.proto is None:
        return Unknown('it tells no protocol')
    found = _candidates(image)
    held = [(commit, how) for commit, how in found
            if (versions(commit) or Versions('', '', (), None))[1:3] == (image.firmware, tuple(image.proto))]
    if not held:
        if found:
            return Unknown('the commit%s %s found by %s state%s another firmware or protocol than the board tells'
                           % ('' if len(found) == 1 else 's', ', '.join(short(c) for c, _how in found),
                              ' and '.join(sorted({how for _c, how in found})), 's' if len(found) == 1 else ''))
        return Unknown('no commit here is known to build it: not in this machine\'s loads, not a baseline, and its '
                       'stamp (%s) names no commit of the firmware' % image.build)
    built_by, how = held[0]
    alike = newest_alike(built_by)
    return Match(alike or built_by, built_by, how, alike is not None)


class Plan(NamedTuple):

    """What LATER does: `commit` run from git - None: this host, as it is -, the units `first` loaded with this
    checkout's build before; `offered` False where nothing matches, `why` the words either way."""

    commit: 'str | None'
    version: str
    first: tuple
    offered: bool
    why: str


def _newest(found):
    """`found` [(commit or None, Versions)] newest first: by protocol, then firmware; this host first of equals."""
    return sorted(found, key=lambda held: (tuple(held[1].proto), tuple(int(p) for p in held[1].firmware.split('.')
                                                                      if p.isdigit()), held[0] is None), reverse=True)


def _matched(nodes, here):
    """([(commit, its Versions)] of the hosts that match `nodes` - None for this host where a node runs its build -,
    [why a node's commit is not known, a line each])."""
    found: list = [(None, here)] if any(node.colour == 'green' for node in nodes) else []
    matched, unknown = set(), []
    for node in [node for node in nodes if node.colour != 'green']:
        held = host_for(node.image)
        states = None if isinstance(held, Unknown) else versions(held.commit)
        if isinstance(held, Unknown) or states is None:
            unknown.append('unit %d: %s' % (node.unit, getattr(held, 'why', 'its commit states no versions')))
        elif held.commit not in matched:
            matched.add(held.commit)
            found.append((held.commit, states))
    return found, unknown


def _blocks(nodes, commit):
    """The units the host at `commit` - this one where None - does not speak to."""
    return tuple(node.unit for node in nodes
                 if not (speaks(commit, node.image.proto) if commit else node.colour != 'red'))


def _eased(nodes, ranked, here):
    """LATER where no host speaks to every node: the one fewest block, newest of equals, that speaks to this
    checkout's build loaded onto those first; nothing where none does."""
    eased = [(len(_blocks(nodes, commit)), commit, states) for commit, states in ranked
             if commit is not None and speaks(commit, here.proto)]
    if not eased:
        return Plan(None, '', (), False, 'no host here speaks to every node - only the update')
    _count, commit, states = min(eased, key=lambda held: held[0])
    units = _blocks(nodes, commit)
    return Plan(commit, states.host, units, True, 'unit%s %s first - %s every older host - then host %s from git %s'
                % ('' if len(units) == 1 else 's', ', '.join(map(str, units)), 'it blocks' if len(units) == 1
                   else 'they block', states.host, short(commit)))


def plan(nodes, here):
    """What LATER does for the chain `nodes` (`versions.Seen`), `here` this host's `Versions`: the newest host that
    matches a node and speaks to every one - this one where a node runs its build -, else the one fewest nodes
    block, those loaded with this build first; nothing where a node's commit is not known."""
    found, unknown = _matched(nodes, here)
    ranked = _newest(found)
    free = [(commit, states) for commit, states in ranked
            if not _blocks(nodes, commit) and (commit is None or not unknown)]
    if free:
        commit, states = free[0]
        return Plan(commit, states.host, (), True, 'the boards as they are, run by %s'
                    % ('this host: it speaks to every node' if commit is None
                       else 'host %s from git %s' % (states.host, short(commit))))
    if unknown:
        return Plan(None, '', (), False, '%s - only the update' % '; '.join(unknown))
    return _eased(nodes, ranked, here)
