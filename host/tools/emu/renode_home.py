"""Where Renode is: named, on PATH, else the newest portable build under the user's own folder."""
import glob
import os
import shutil
import sys

#: The user's folder the portable builds are unpacked into, a folder a release.
HOME = os.path.join(os.environ['LOCALAPPDATA'] if os.environ.get('LOCALAPPDATA')
                    else os.path.expanduser(os.path.join('~', '.local', 'share')), 'renode')
#: Renode's program in an unpacked build: Windows', Linux', the application's on macOS.
PROGRAMS = {'win32': (os.path.join('renode_*', 'renode.exe'),),
            'darwin': (os.path.join('*.app', 'Contents', 'MacOS', 'renode'), os.path.join('renode_*', 'renode'))}


def found():
    """Renode's executable: RENODE's, PATH's, else the newest build under HOME; None where there is none."""
    named = os.environ.get('RENODE') or shutil.which('renode')
    if named and os.path.exists(named):
        return named
    under = PROGRAMS.get(sys.platform, (os.path.join('renode_*', 'renode'),))
    return next((path for tail in under for path in sorted(glob.glob(os.path.join(HOME, tail)), reverse=True)), None)
