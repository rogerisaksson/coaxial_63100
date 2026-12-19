"""What the acquisition suite shares: a stand-in session with the front end up."""
import contextlib

from coaxial import Coaxial63100
from machine.rig.modes import SIMULATED


@contextlib.contextmanager
def opened(**kw):
    """A stand-in session with the front end up, closed on the way out."""
    device = Coaxial63100(execution_mode=SIMULATED, **kw).open()
    try:
        device.set_time_from_pc()
        device.daq.enable()
        yield device
    finally:
        device.close()
