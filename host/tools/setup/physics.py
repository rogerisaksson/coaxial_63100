"""MuJoCo on an Intel Mac: its Python built here of the same release, which has no wheel for one.

Every machine runs one MuJoCo (host/requirements.txt): a newer one that has the wheel would be another simulator. The
project's own library for macOS holds both processors, so its source distribution - what pip takes where there is no
wheel - is built against that library, which MUJOCO_PATH and MUJOCO_PLUGIN_PATH name to it.
"""
import os
import platform
import sys
import tempfile

from tools.setup.fetched import fetched, unpacked

#: The release host/requirements.txt pins (tests/test_setup.py holds the two together), its library's file and sha256.
RELEASE = '3.14.0'
LIBRARY = 'https://github.com/google-deepmind/mujoco/releases/download/%s/mujoco-%s-macos-universal2.dmg' % (RELEASE, RELEASE)
DIGEST = '00cb0126d4d5770d010048628e8ce973ea2d95f2e0bf3345054d4adcb63a90d3'
#: Where it is kept, a folder a release; the library in it, and its plugins.
KEPT = os.path.expanduser(os.path.join('~', '.local', 'share', 'mujoco', RELEASE))
FRAMEWORK, PLUGINS = 'mujoco.framework', os.path.join('MuJoCo.app', 'Contents', 'MacOS', 'mujoco_plugin')
#: The machine it is for, as Python names its system and processor.
INTEL_MAC = ('darwin', 'x86_64')


def here():
    """Whether this machine is one MuJoCo is built on."""
    return (sys.platform, platform.machine()) == INTEL_MAC


def environment():
    """What pip's environment takes for the build, the library fetched where it is not here; {} on any other machine."""
    if not here():
        return {}
    if not os.path.isdir(os.path.join(KEPT, FRAMEWORK)):
        os.makedirs(KEPT, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=KEPT) as scratch:
            unpacked(fetched(LIBRARY, DIGEST, scratch), KEPT)
    return {'MUJOCO_PATH': KEPT, 'MUJOCO_PLUGIN_PATH': os.path.join(KEPT, PLUGINS)}
