"""The baselines suite's desk: an emulated node opened under an answer, a baseline's image, a record."""
import contextlib
import os
import tempfile
import zlib

from coaxial import EMULATED, Coaxial63100
from coaxial.devices import baselines, boot, loads, owning
from coaxial.errors import RigError
from tools.emu.emulator import FAITHFUL_MIPS
from tools.target import baselines as built

#: A limb of blank nodes at the part's own speed, the bootloader's rate on its bus.
URL = 'emulator://?nodes=%d&boot=1&mpu=1&mips=' + str(FAITHFUL_MIPS)
#: A bus of two at the part's speed, the image's MPU off: the group's subject is the line, and two machines
#: under the MPU ran past a group's limit.
BUS = 'emulator://?nodes=2&boot=1&mips=' + str(FAITHFUL_MIPS)


@contextlib.contextmanager
def desk():
    """The loads' record in a file of the suite's own, no answer stated in the environment."""
    kept = {name: os.environ.pop(name, None) for name in (loads.ENV, owning.ANSWER_ENV, boot.IMAGE_ENV)}
    with tempfile.TemporaryDirectory() as folder:
        os.environ[loads.ENV] = os.path.join(folder, 'loads.jsonl')
        try:
            yield
        finally:
            for name, value in kept.items():
                os.environ.pop(name, None)
                if value is not None:
                    os.environ[name] = value


def image_of(row):
    """Baseline `row`'s image, built first where it is not built here."""
    found = baselines.cached(row) or built.build(row)
    if found is None:
        raise RigError('baseline %s did not build' % row.name)
    return found[1]


def named(image):
    return len(image), zlib.crc32(image)


def opened(url, own_image, unit=1):
    return Coaxial63100(port=url, unit=unit, execution_mode=EMULATED, fallback=False, own_image=own_image).open()


def refused(url, own_image, unit=1):
    """The words an open of `url` under `own_image` was refused in, None where it opened; nothing left open."""
    rig = Coaxial63100(port=url, unit=unit, execution_mode=EMULATED, fallback=False, own_image=own_image)
    try:
        rig.open()
        return None
    except RigError as exc:
        return str(exc)
    finally:
        rig.close()
