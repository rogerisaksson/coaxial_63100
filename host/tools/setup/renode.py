"""Renode, the emulator the image runs on: this system's build fetched, checked and unpacked.

One release on every machine and on CI (.github/inputs.txt), a build a system and a processor, its bytes held to the
digest its project gives. Laid per user with no administrator's yes, where tools/emu/probes.py looks for it.
"""
import hashlib
import os
import platform
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
import zipfile

from tools.emu.renode_home import HOME, found
from tools.setup import said

#: The release, and where its project keeps its builds.
RELEASE, FROM = '1.17.0', 'https://github.com/renode/renode/releases/download/v%s/'
#: Renode's builds: the system and the processor, the file, its sha256. Windows' one build runs emulated on an ARM64 machine.
BUILDS = {
    ('Windows', 'AMD64'): ('renode-1.17.0.windows-portable.zip',
                           '18bcf145422039e8702c3e5f9864c7787561bfd5deb7a3ee6e168ecf19e2b9db'),
    ('Linux', 'x86_64'): ('renode-1.17.0.linux-portable.tar.gz',
                          '4ba7c68b59e2447f188ef4b4b112fcccd2802582c460beedceb63b84e5605a5f'),
    ('Linux', 'aarch64'): ('renode-1.17.0.linux-arm64-portable.tar.gz',
                           'e9051578411441bfb47b77de0381cfba3badce03663367fab561472fd7807f1f'),
    ('Darwin', 'arm64'): ('renode-1.17.0.osx-arm64-portable.dmg',
                          '63b1fb691207f503cea937e4ec8fad3e068a517d0abac3c24c0206c62f6c4d12'),
}
#: The processor whose build a system's others run emulated; a download's chunk, bytes, and its patience, s.
EMULATED = {'Windows': 'AMD64'}
CHUNK, PATIENCE_S = 1 << 20, 60
#: The application in a macOS disk image, by its end.
APP = '.app'


def build():
    """(file, sha256) of Renode's build for this machine; None where its project makes none."""
    system = platform.system()
    return BUILDS.get((system, platform.machine())) or BUILDS.get((system, EMULATED.get(system, '')))


def fetched(name, digest, into):
    """The file `name` of the release fetched into the folder `into`, its bytes held to `digest`: its path."""
    path, read = os.path.join(into, name), hashlib.sha256()
    with urllib.request.urlopen(FROM % RELEASE + name, timeout=PATIENCE_S) as source, open(path, 'wb') as kept:
        for chunk in iter(lambda: source.read(CHUNK), b''):
            read.update(chunk)
            kept.write(chunk)
    if read.hexdigest() != digest:
        raise OSError('%s: its bytes are not the ones the release holds (sha256 %s)' % (name, read.hexdigest()))
    return path


def _mounted(image, into):
    """The application in the disk image `image` copied into the folder `into`."""
    with tempfile.TemporaryDirectory() as at:
        subprocess.check_call(['hdiutil', 'attach', '-nobrowse', '-readonly', '-quiet', '-mountpoint', at, image])
        try:
            for name in os.listdir(at):
                if name.endswith(APP):
                    shutil.copytree(os.path.join(at, name), os.path.join(into, name), symlinks=True)
        finally:
            subprocess.call(['hdiutil', 'detach', '-quiet', at])


def unpacked(archive, into):
    """`archive` - a zip, a tar or a disk image - unpacked into the folder `into`."""
    if zipfile.is_zipfile(archive):
        with zipfile.ZipFile(archive) as packed:
            packed.extractall(into)
    elif tarfile.is_tarfile(archive):
        with tarfile.open(archive) as packed:
            packed.extractall(into, filter='tar')
    else:
        _mounted(archive, into)


def laid(report):
    """Renode where the emulator looks for it, fetched where it is not: whether it is there."""
    report.head('emulator')
    at = found()
    if at is not None:
        report.row(said.OK, 'Renode', at)
        return True
    own = build()
    if own is None:
        report.row(said.NOTE, 'Renode', 'no build of %s for %s %s: the pages run on the SIM tier'
                   % (RELEASE, platform.system(), platform.machine()))
        return False
    name, digest = own
    report.row(said.MISSING, 'Renode', name)
    if report.check:
        report.left('%s under %s' % (FROM % RELEASE + name, HOME))
        return False
    try:
        os.makedirs(HOME, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=HOME) as scratch:
            unpacked(fetched(name, digest, scratch), HOME)
    except (OSError, subprocess.CalledProcessError, tarfile.TarError, zipfile.BadZipFile) as e:
        print(e, file=sys.stderr)
    at = found()
    report.row(said.DONE if at else said.FAILED, 'Renode', at or 'not under %s once unpacked - read the output above' % HOME)
    if at is None:
        report.left('%s under %s' % (FROM % RELEASE + name, HOME))
    return at is not None
