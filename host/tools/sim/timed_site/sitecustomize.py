"""On a timed process's path alone (`tools/sim/timed.py`): its chosen calls timed (`timed.arm`)."""
import os

if os.environ.get('COAXIAL_TIMED'):
    from tools.sim import timed
    timed.arm()
