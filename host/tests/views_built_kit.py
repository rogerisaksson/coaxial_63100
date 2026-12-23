"""The robot's build as sketched, its suites' own: a check run in a process of its own on the build."""
import os
import sys
from machine.body.mechatronics import COAX


#: The build the sketches draw, each check in a process apart.
BUILD = COAX


def _told(code):
    """What `code` prints last, as JSON, run in a process of its own on the build; {'failed': its fault} else."""
    import json
    import subprocess
    host = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    env = dict(os.environ, PYTHONPATH=host, COAXIAL_ROBOT=BUILD)
    env.setdefault('OPENBLAS_NUM_THREADS', '1')
    run = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import json; ' + code], cwd=host, capture_output=True,
                         text=True, env=env)
    return json.loads(run.stdout.strip().splitlines()[-1]) if run.returncode == 0 else {'failed': run.stderr[-400:]}
