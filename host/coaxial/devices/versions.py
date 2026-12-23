"""What runs where: this host, and each node an open met, each green, yellow or red.

    versions.host()                    # Host(version, proto, commit, from_git): this checkout's, or one laid from git
    versions.seen(port, unit, image, against, boot, armed)    # Seen: a node, its colour the verdict's
    versions.told(seen)                # kept by its port and unit, for every band to show
    versions.nodes(port=None)          # those kept, in the order met
    versions.chips(port=None)          # [(words, colour)]: the host's, then each node's - a count a colour past MOST
    versions.line(seen)                # one node in one line, its colour's word in it

A colour is the image step's verdict (`images.verdict`), worded, with no threshold of its own: green, the latest -
the node runs what this checkout builds -; yellow, older (or newer, or another build of its versions) inside the
window this host speaks, from `baselines.OLDEST` to any newer MINOR of its MAJOR; red, ancient - outside that
window, or another MAJOR (docs/PROTOCOL_VERSIONS.md). A node whose image no bootloader named - a debugger's start,
an emulated board - and a host with no build at hand are judged by their versions alone.
"""
import functools
import os
import tomllib
from typing import NamedTuple

from coaxial.comm import protocol
from coaxial.devices import baselines, images

GREEN, YELLOW, RED = 'green', 'yellow', 'red'
COLOUR = {images.SAME: GREEN, images.SPEAKS: YELLOW, images.UNSPEAKABLE: RED}
#: What each colour says of a node in a word.
WORD = {GREEN: 'latest', YELLOW: 'spoken', RED: 'ancient'}
#: Said by a host laid from git (tools/target/hosts.py): the commit it was laid from.
FROM_GIT = 'COAXIAL_HOST_FROM'
#: The nodes a band shows one by one; past them, a count a colour and version.
MOST = 3
#: The host's own version: the firmware's it speaks to (docs/PROTOCOL_VERSIONS.md).
PYPROJECT = baselines.ROOT / 'host' / 'pyproject.toml'


class Host(NamedTuple):

    """The host that runs: its version and protocol, its commit, and whether it was laid from git."""

    version: str
    proto: tuple
    commit: str
    from_git: bool


class Seen(NamedTuple):

    """A node as an open met it: where, its image (`images.Image`), its bootloader's version (None from one
    that tells none), whether its stage is armed (None where its gates cannot be read), its colour and why."""

    port: str
    unit: int
    image: images.Image
    boot: 'int | None'
    armed: 'bool | None'
    colour: str
    why: str


_NODES: dict = {}


@functools.lru_cache(maxsize=None)
def _own_version():
    try:
        with open(PYPROJECT, 'rb') as handle:
            return str(tomllib.load(handle)['project']['version'])
    except (OSError, KeyError, ValueError):
        return images.UNKNOWN


@functools.lru_cache(maxsize=None)
def _host(laid):
    return Host(_own_version(), protocol.PROTO, laid, bool(laid))


def host():
    """This host: its pyproject's version, its protocol, and the commit it was laid from where FROM_GIT says one
    ('' for this checkout's own) - off its own files, no git asked: every band draws it, a frame at a time."""
    return _host(os.environ.get(FROM_GIT, '').strip())


@functools.lru_cache(maxsize=None)
def checkout():
    """The commit this host stands on - the one it was laid from, else git's word on this checkout, asked once a
    process -: where a commit is shown, never on a band."""
    return host().commit or images.checkout(baselines.ROOT)


def against():
    """This checkout's build as `images.Image` - judged by its versions alone, its size 0, where none is at hand."""
    from coaxial.devices import boot, loads
    found = boot.host_image()
    if found is not None:
        return images.of_build(*found)
    own = host()
    return images.Image(own.version, own.proto, images.UNKNOWN, baselines.PRESET, checkout(), 0, 0, loads.HERE)


def _numbers(version):
    try:
        return tuple(int(part) for part in str(version).split('.'))
    except ValueError:
        return ()


def _drift(image, against):
    """'older', 'newer' or 'another build' of `image` against `against`: by protocol, then firmware."""
    theirs = (tuple(image.proto), _numbers(image.firmware))
    ours = (tuple(against.proto), _numbers(against.firmware))
    return 'older' if theirs < ours else 'newer' if theirs > ours else 'another build'


def colour(image, against):
    """(colour, why in words) of a node's `image` against this host's build `against` - its size 0 where no build
    is at hand -: the verdict where both images are named, the versions' else."""
    if image.proto is None:
        return RED, 'ancient - it tells no protocol'
    named = bool(image.size and against.size)
    if named and (image.size, image.crc) == (against.size, against.crc):
        return GREEN, 'the latest - this checkout\'s build'
    if not named and (image.firmware, tuple(image.proto)) == (against.firmware, tuple(against.proto)):
        return GREEN, 'the latest by its versions - no image named to compare'
    verdict, words = images.by_protocol(image.proto)
    if verdict == images.UNSPEAKABLE:
        return RED, 'ancient - ' + words
    return YELLOW, '%s - %s' % (_drift(image, against), words)


def seen(port, unit, image, against, boot=None, armed=False):
    """A node `image` at `port` and `unit`, coloured against this host's build `against`."""
    tint, why = colour(image, against)
    return Seen(str(port), unit, image, boot, armed, tint, why)


def told(node):
    """`node` kept - in place of what was met at its port and unit before -: the node."""
    _NODES[node.port, node.unit] = node
    return node


def forget(port=None):
    """The nodes met at `port` - every one where none is named - forgotten: a link closed, a desk laid anew."""
    for key in [key for key in _NODES if port is None or key[0] == str(port)]:
        del _NODES[key]


def nodes(port=None):
    """The nodes met, in the order met: those at `port` where one is named."""
    return [node for node in _NODES.values() if port is None or node.port == str(port)]


def api(proto):
    """A protocol as the lines show it."""
    return '%d.%d' % tuple(proto) if proto else images.UNKNOWN


def chips(port=None):
    """[(words, colour)] a band shows: this host, then each node at `port` - every node met where none is named -,
    one a node to MOST, past them a count of each colour and version."""
    own = host()
    shown = [('HOST %s %s%s' % (own.version, api(own.proto), ' FROM GIT %s' % own.commit[:9] if own.from_git else ''),
              YELLOW if own.from_git else GREEN)]
    met = nodes(port)
    if len(met) <= MOST:
        return shown + [('U%d %s %s%s' % (node.unit, node.image.firmware, api(node.image.proto),
                                          ' B%d' % node.boot if node.boot else ''), node.colour) for node in met]
    counted = {}
    for node in met:
        key = (node.colour, node.image.firmware, api(node.image.proto))
        counted[key] = counted.get(key, 0) + 1
    return shown + [('%dx %s %s' % (count, firmware, proto), tint)
                    for (tint, firmware, proto), count in counted.items()]


def line(node):
    """`node` in one line: where, its firmware, protocol and bootloader, its colour and why."""
    return ('unit %d on %s: firmware %s, API %s, bootloader %s - %s, %s'
            % (node.unit, node.port, node.image.firmware, api(node.image.proto),
               images.UNKNOWN if node.boot is None else node.boot, node.colour, node.why))
