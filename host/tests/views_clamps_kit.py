"""What a check of the robot's clamps is run by: a process of its own on the coax build."""
import os
import sys

from machine.body.mechatronics import COAX


def told_by(code):
    """What `code` prints last, as JSON, run in a process of its own on the coax build; {'failed': its fault} else."""
    import json
    import subprocess
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host, COAXIAL_ROBOT=COAX, COAXIAL_FE_GPU='0')
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json; import numpy as np; import cadquery as cq\n' + code], cwd=host,
                         capture_output=True, text=True, env=env)
    return json.loads(run.stdout.strip().splitlines()[-1]) if run.returncode == 0 else {'failed': run.stderr[-600:]}
