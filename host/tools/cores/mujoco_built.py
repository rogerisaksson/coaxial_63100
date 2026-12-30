"""What of MuJoCo's package the host's cores are built and linked with, found without importing it."""
import glob
import importlib.util
import os
import re

#: The header and the library MuJoCo's package holds.
MUJOCO_H, MUJOCO_DLL = 'mujoco.h', 'mujoco.dll'


def headers():
    """('-isystem', the directory MuJoCo's headers are included from, their version a define), beside its package -
    wbc_world.c reads its data through them -, found without importing it; () where it is not installed. The
    version is the library's digest's (`cached`): the path is the same through a pull that moves MuJoCo's pin
    (host/requirements.txt), and a library built on the old headers would read the new one's data."""
    spec = importlib.util.find_spec('mujoco')
    roots = list(spec.submodule_search_locations or ()) if spec is not None else []
    found = sorted(h for r in roots for h in glob.glob(os.path.join(r, 'include', '**', MUJOCO_H), recursive=True))
    if not found:
        return ()
    with open(found[0], encoding='utf-8', errors='replace') as f:
        version = re.search(r'^#define\s+mjVERSION_HEADER\s+(\d+)', f.read(), re.M)
    return ('-isystem', os.path.dirname(os.path.dirname(found[0])),
            '-DMUJOCO_HEADER=%s' % (version.group(1) if version else ''))
