"""An image on a board and in a build: its versions, stamp, size, CRC, and the verdict between two.

    host = images.of_build(path, image)          # this checkout's build
    board = images.of_board(board)               # what the board answers, and what the loads' record knows of it
    words = images.verdict(board, host)          # (SAME | SPEAKS | UNSPEAKABLE, why)
    rows = images.beside(board, host)            # the two side by side, a line a field

The rule the verdict states (docs/PROTOCOL_VERSIONS.md): the same protocol MAJOR and a MINOR no older than
`baselines.OLDEST` is spoken - a MINOR only appends, so the older of the two is the common tongue.
"""
import re
import struct
import subprocess
import time
import zlib
from pathlib import Path
from typing import NamedTuple

from coaxial import errors
from coaxial.comm import protocol
from coaxial.devices import baselines, loads
from coaxial.devices.boot import HEADER

#: What a field nobody can tell reads as.
UNKNOWN = 'unknown'
#: The verdicts: the very image; another image this host speaks to; one this host cannot speak to.
SAME, SPEAKS, UNSPEAKABLE = 'same', 'speaks', 'unspeakable'
#: __DATE__'s months.
MONTHS = ('Jan', 'Feb', 'Mar', 'Apr', 'May', 'Jun', 'Jul', 'Aug', 'Sep', 'Oct', 'Nov', 'Dec')
#: The compiler's __DATE__ " " __TIME__ in an image (version.h's FW_BUILD_STRING).
STAMP = re.compile(rb'[A-Z][a-z]{2} [ \d]\d \d{4} \d\d:\d\d:\d\d')
#: Where the header's version word stands past the header's start, and the bits of its three fields.
VERSION_AT = HEADER + 8
#: Git asked what the checkout is, s at most: a library's open never waits on a tool.
GIT_S = 5.0


class Image(NamedTuple):

    """One image's identity: what a question shows of it."""

    firmware: str
    proto: 'tuple | None'
    build: str
    preset: str
    commit: str
    size: int
    crc: int
    name: str


#: A node blank in its bootloader, as the loads' record tells what a load found.
BLANK = Image(UNKNOWN, None, UNKNOWN, UNKNOWN, UNKNOWN, 0, 0, 'blank')


def firmware_of(image):
    """The firmware version an image's header states, 'major.minor.patch'."""
    word = struct.unpack_from('<I', image, VERSION_AT)[0]
    return '%d.%d.%d' % (word >> 16 & 0xFF, word >> 8 & 0xFF, word & 0xFF)


def stamp_at(clock):
    """The stamp gcc compiles at $SOURCE_DATE_EPOCH `clock`, s: __DATE__ and __TIME__ in UTC."""
    at = time.gmtime(clock)
    return '%s %2d %d %02d:%02d:%02d' % (MONTHS[at.tm_mon - 1], at.tm_mday, at.tm_year, at.tm_hour, at.tm_min,
                                        at.tm_sec)


def stamp_of(image):
    """The build stamp compiled into an image, UNKNOWN where none is found."""
    found = STAMP.search(image)
    return found.group().decode('ascii') if found else UNKNOWN


def checkout(root):
    """The commit `root`'s checkout stands on, a '+' behind one whose tree has changes: UNKNOWN without git."""
    try:
        said = [subprocess.run(['git', '-C', str(root)] + asked, capture_output=True, text=True, timeout=GIT_S)
                for asked in (['rev-parse', '--short=9', 'HEAD'], ['status', '--porcelain', '-uno'])]
    except (OSError, subprocess.SubprocessError):
        return UNKNOWN
    if said[0].returncode:
        return UNKNOWN
    return said[0].stdout.strip() + ('+' if said[1].stdout.strip() else '')


def of_image(image, proto=None, preset=UNKNOWN, commit=UNKNOWN, name=UNKNOWN):
    """`image`'s identity off its own bytes; what the bytes do not say as given."""
    return Image(firmware_of(image), proto, stamp_of(image), preset, commit, len(image), zlib.crc32(image), name)


def of_build(path, image):
    """This checkout's build at `path`: its preset the tree's name, its protocol the host's own."""
    path = Path(path)
    return of_image(image, protocol.PROTO, path.parent.name, checkout(path.parent), loads.HERE)


def of_baseline(row, image):
    """Baseline `row`'s image as built here."""
    return of_image(image, row.proto, baselines.PRESET, row.commit or UNKNOWN, row.name)


def of_board(board, state=None):
    """What `board` runs: its version record, the image its bootloader verified - `state`'s, device 11's as read
    already, where given -, and - by that size and CRC - the preset and commit the loads' record holds and the
    baseline's name."""
    info = board.version_info or board.probe()
    try:
        size, crc = (state or board.boot.state())['image']
    except errors.RigError:
        size = crc = None                    # before MINOR 18: no device 11 in the application
    row = baselines.known(size, crc)
    was = loads.of(size, crc) or {}
    return Image(info.get('firmware', UNKNOWN), (info['proto_major'], info['proto_minor']),
                 info.get('build', UNKNOWN), was.get('preset', baselines.PRESET if row else UNKNOWN),
                 was.get('commit', (row.commit if row else None) or UNKNOWN), size or 0, crc or 0,
                 row.name if row else was.get('name', UNKNOWN))


def of_store(size, crc):
    """The image of `size` and `crc` as a store's seal names it, nothing answering for it: what the baselines'
    table and the loads' record know of it, the rest UNKNOWN."""
    row = baselines.known(size, crc)
    was = loads.of(size, crc) or {}
    proto = was.get('proto') or (row.proto if row else None)
    return Image(was.get('firmware', row.firmware if row else UNKNOWN), tuple(proto) if proto else None,
                 was.get('build', UNKNOWN), was.get('preset', baselines.PRESET if row else UNKNOWN),
                 was.get('commit', (row.commit if row else None) or UNKNOWN), size, crc,
                 row.name if row else was.get('name', UNKNOWN))


def spoken(proto):
    """Whether this host speaks to a board of protocol `proto`: its MAJOR, from `baselines.OLDEST` on."""
    return proto is not None and proto[0] == protocol.PROTO[0] and tuple(proto) >= baselines.OLDEST


def verdict(board, host):
    """(SAME | SPEAKS | UNSPEAKABLE, why in words) for the image on a board against the one a host holds."""
    if (board.size, board.crc) == (host.size, host.crc):
        return SAME, 'the very image'
    return by_protocol(board.proto)


def by_protocol(proto):
    """(SPEAKS | UNSPEAKABLE, why in words) for a board of protocol `proto`, whatever image it runs."""
    ours, oldest, theirs = '%d.%d' % protocol.PROTO, '%d.%d' % baselines.OLDEST, '%d.%d' % tuple(proto)
    if not spoken(proto):
        return UNSPEAKABLE, ('the board speaks protocol %s, this host %s down to %s: %s'
                             % (theirs, ours, oldest, baselines.WHY_OLDEST))
    if tuple(proto) > protocol.PROTO:
        return SPEAKS, ('compatible - the board speaks %s, newer than this host\'s %s: the host uses what %s has'
                        % (theirs, ours, ours))
    if tuple(proto) < protocol.PROTO:
        return SPEAKS, ('compatible - the board speaks %s, this host %s down to %s: what came after %s is absent'
                        % (theirs, ours, oldest, theirs))
    return SPEAKS, 'compatible - both speak protocol %s' % ours


def _fields(image):
    return (image.firmware, '%d.%d' % tuple(image.proto) if image.proto else UNKNOWN, image.build, image.preset,
            image.commit, '%d B' % image.size if image.size else UNKNOWN,
            '%08x' % image.crc if image.size else UNKNOWN, image.name)


#: The fields a question shows, in its order.
FIELDS = ('firmware', 'protocol', 'built', 'preset', 'commit', 'size', 'crc', 'known as')


def beside(board, host, right=loads.HERE):
    """The two images side by side: a header row, then (field, the board's, the host's) for each of FIELDS."""
    return [('', 'on the board', right)] + list(zip(FIELDS, _fields(board), _fields(host)))


def line(image):
    """One image in one line, for a refusal that cannot draw two columns."""
    return ('firmware %s, protocol %s, built %s, preset %s, commit %s, %s, crc %s'
            % _fields(image)[:7])
