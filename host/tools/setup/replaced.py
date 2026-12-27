"""A wheel's library replaced by one built here: under its name, signed, told in the wheel's record."""
import base64
import glob
import hashlib
import os
import re
import shutil
import subprocess
import sys

#: The programs that read a library's name on macOS, write it and sign the file again.
NAMED, RENAMED, SIGNED = ('otool', '-D'), ('install_name_tool', '-id'), ('codesign', '--force', '--sign', '-')
#: The name a build is copied under beside the wheel's file, before it takes that file's place.
LAYING = 'replaced.laying'


def _named(library):
    """The name a Mach-O library is loaded by, as the system's own tool reads it of the file - a wheel's plugins ask
    for MuJoCo's by it, a framework's path, whatever folder holds the file; None on another system."""
    if sys.platform != 'darwin':
        return None
    said = subprocess.run([*NAMED, library], capture_output=True, text=True, check=True).stdout.splitlines()
    return next((line.strip() for line in said if line.strip() and not line.rstrip().endswith(':')), None)


def _recorded(library):
    """The digest and the size of `library`, a file of a package's own folder, told in the record that names it, its
    distribution's of the files it laid (pip's RECORD), each other line as it stood. Setup holds every file to that
    record (tools/setup/packages.py `broken`): a build under the wheel's words read as a broken file there, so pip laid
    the wheel's again and the rule the build, in turn at every setup, and a look never found it whole."""
    package, name = os.path.split(library)
    with open(library, 'rb') as f:
        data = f.read()
    said = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode('ascii').rstrip('='), len(data)
    own = re.compile(r'(?m)^(%s),.*?(?=\r?$)' % re.escape('%s/%s' % (os.path.basename(package), name)))
    for record in glob.glob(os.path.join(glob.escape(os.path.dirname(package)), '*.dist-info', 'RECORD')):
        with open(record, encoding='utf-8', newline='') as f:
            text = f.read()
        if own.search(text):
            with open(record + '.part', 'w', encoding='utf-8', newline='') as f:
                f.write(own.sub(r'\1,sha256=%s,%d' % said, text))
            os.replace(record + '.part', record)


def laid(built, library):
    """`built` laid in `library`'s place: a copy beside it - on macOS given the name the wheel's file is loaded by
    and signed again, its bytes changed by the naming - then that copy under the wheel's file's name, so a program
    that runs the old file keeps it whole; and told in the wheel's own record of its files (`_recorded`)."""
    laying, name = shutil.copy2(built, os.path.join(os.path.dirname(library), LAYING)), _named(library)
    if name is not None:
        for run in ([*RENAMED, name, laying], [*SIGNED, laying]):
            subprocess.run(run, check=True, capture_output=True)
    os.replace(laying, library)
    _recorded(library)
