"""A release's file fetched, held to the digest its project gives, and unpacked: zip, tar, disk image."""
import hashlib
import os
import shutil
import subprocess
import tarfile
import tempfile
import urllib.request
import zipfile

#: A download's chunk, bytes, and its patience, s.
CHUNK, PATIENCE_S = 1 << 20, 60
#: What a macOS disk image holds that is taken out of it, by its end.
HELD = ('.app', '.framework')
#: What either goes wrong by.
FAULTS = (OSError, subprocess.CalledProcessError, tarfile.TarError, zipfile.BadZipFile)


def fetched(url, digest, into):
    """The file at `url` fetched into the folder `into`, its bytes held to `digest` (sha256): its path."""
    path, read = os.path.join(into, url.rsplit('/', 1)[1]), hashlib.sha256()
    with urllib.request.urlopen(url, timeout=PATIENCE_S) as source, open(path, 'wb') as kept:
        for chunk in iter(lambda: source.read(CHUNK), b''):
            read.update(chunk)
            kept.write(chunk)
    if read.hexdigest() != digest:
        raise OSError('%s: not the bytes its project gives (sha256 %s)' % (url, read.hexdigest()))
    return path


def _mounted(image, into):
    """The applications and frameworks in the disk image `image` copied into the folder `into`."""
    with tempfile.TemporaryDirectory() as at:
        subprocess.run(['hdiutil', 'attach', '-nobrowse', '-readonly', '-quiet', '-mountpoint', at, image], check=True,
                       input=b'Y\n')                    # a license it shows first is answered
        try:
            for name in os.listdir(at):
                if name.endswith(HELD):
                    shutil.copytree(os.path.join(at, name), os.path.join(into, name), symlinks=True, dirs_exist_ok=True)
        finally:
            subprocess.call(['hdiutil', 'detach', '-quiet', at])


def unpacked(archive, into):
    """`archive` unpacked into the folder `into`."""
    if zipfile.is_zipfile(archive):
        with zipfile.ZipFile(archive) as packed:
            packed.extractall(into)
    elif tarfile.is_tarfile(archive):
        with tarfile.open(archive) as packed:
            packed.extractall(into, filter='tar')
    else:
        _mounted(archive, into)
