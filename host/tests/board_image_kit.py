"""The image question's desk: the C bootloader's node, its version record and its gates; a scene."""
import contextlib
import io
import os
import struct
import tempfile
import types
import zlib

from test_boot_client import Bench
from boot_node_kit import CHUNK, image

from coaxial import Coaxial63100
from coaxial.comm import protocol
from coaxial.comm.broker_client import who
from coaxial.comm.protocol import BootOp
from coaxial.comm.session import Origin
from coaxial.devices import baselines, boot, loads, owning, versions
from coaxial.devices.board import Board
from coaxial.errors import RigError
from tools.target import hosts

#: The unit the desk's node answers as, and where an image's stamp is laid: past its header.
UNIT, STAMP_AT = 3, 0x440
#: The sessions a broker tells beside this one, as each named itself.
OTHERS = ['pid 4242 terminal imu', 'pid 5151 test_bench.py']
#: The host's build as the suite names it: no tree of this checkout, so no ninja is asked of it.
BUILD = 'build/Release/coaxial_63100.elf'


def built(firmware, stamp, size=14 * CHUNK + 5):
    """An image stating `firmware` (major, minor, patch) in its header and `stamp` in its body."""
    word = firmware[0] << 16 | firmware[1] << 8 | firmware[2]
    body = bytearray(image(size, version=word))
    body[STAMP_AT:STAMP_AT + len(stamp)] = stamp.encode('ascii')
    return bytes(body)


def named(img):
    return len(img), zlib.crc32(img)


def _string(text):
    return bytes([len(text)]) + text.encode('ascii')


class Desk(Bench):
    """The bench's node answering its version record too: what the image running states (`says`)."""

    def __init__(self, lib, running, says, sessions=None, unit=UNIT):
        super().__init__(lib, unit, running)
        self.says = says
        if sessions is not None:
            self.sessions = lambda: [who()] + OTHERS[:sessions - 1]

    def _app(self, unit, payload):
        """The application's device 11 as at MINOR 37: `state` appends the bootloader's version, handed over."""
        said = super()._app(unit, payload)
        return said + bytes([boot.BOOTLOADER]) if payload[1:2] == bytes([BootOp.STATE]) else said

    def request(self, unit, function, payload=b'', exact_payload=None, timeout=None, reply_shape=None):
        if self.in_app and unit == self.unit and function == protocol.VERSION:
            proto, firmware, stamp = self.says[tuple(self.running)]
            return (bytes(proto) + bytes(firmware) + _string('coaxial_63100') + _string('STM32H753VIT6')
                    + _string(stamp) + struct.pack('>H', 0))
        return super().request(unit, function, payload, exact_payload, timeout, reply_shape)


class Scene:
    """A host build, a board image and what each states: a rig on the desk's node, its step run with one answer."""

    def __init__(self, node, proto=protocol.PROTO, firmware=(1, 6, 0), stamp='Dec 13 2031 23:10:49'):
        self.node = node
        self.host = built((1, 7, 0), 'Dec 22 2031 21:00:00')
        self.old = built(firmware, stamp)
        self.says = {named(self.host): (protocol.PROTO, (1, 7, 0), 'Dec 22 2031 21:00:00'),
                     named(self.old): (proto, firmware, stamp)}
        self.row = baselines.Baseline('desk', '%d.%d.%d' % firmware, tuple(proto), 'c0ffee123', *named(self.old))

    def asked(self, own_image, shared=None, known=True, cached=None, armed=False):
        """(rig, desk, refusal or None, stderr) of the step under `own_image` on a board running the old image:
        `known` a baseline of the table, `cached` its image as built here, `shared` a broker's session count,
        `armed` its stage."""
        desk = Desk(self.node.lib, named(self.old), self.says, shared)
        desk.armed = armed
        rig = Coaxial63100(port='COM9', unit=UNIT, own_image=own_image)
        rig.session = types.SimpleNamespace(attached=Board(desk, unit=UNIT), close=lambda: None)
        rig._origin = Origin(True, 'COM9', 115200, None, 'COM9 - shared' if shared else 'COM9', 'debug probe', UNIT)
        kept = (boot.host_image, baselines.BASELINES, baselines.cached)
        boot.host_image = lambda: (BUILD, self.host)
        baselines.BASELINES = (self.row,) if known else (self.row._replace(size=1, crc=1),)
        baselines.cached = lambda row: cached
        said, refused = io.StringIO(), None
        try:
            with contextlib.redirect_stderr(said):
                rig._own_image()
        except RigError as exc:
            refused = exc
        finally:
            boot.host_image, baselines.BASELINES, baselines.cached = kept
        return rig, desk, refused, said.getvalue()


@contextlib.contextmanager
def record():
    """The loads' record in a file of the suite's own, and no answer stated in the environment."""
    kept = {name: os.environ.pop(name, None) for name in (loads.ENV, owning.ANSWER_ENV, hosts.ENV)}
    versions.forget()
    with tempfile.TemporaryDirectory() as folder:
        os.environ[loads.ENV] = os.path.join(folder, 'loads.jsonl')
        os.environ[hosts.ENV] = os.path.join(folder, 'hosts')
        try:
            yield
        finally:
            for name, value in kept.items():
                os.environ.pop(name, None)
                if value is not None:
                    os.environ[name] = value
