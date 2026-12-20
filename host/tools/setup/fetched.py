"""A release's file fetched, held to the digest its project gives, and unpacked: zip, tar, disk image."""
import hashlib
import os
import shutil
import ssl
import subprocess
import tarfile
import tempfile
import urllib.request
import zipfile

#: A download's chunk, bytes, and its patience, s.
CHUNK, PATIENCE_S = 1 << 20, 60
#: Where a system keeps its certificate authorities in one file: Debian and Arch, Fedora, openSUSE, macOS.
AUTHORITIES = ('/etc/ssl/certs/ca-certificates.crt', '/etc/pki/tls/certs/ca-bundle.crt', '/etc/ssl/ca-bundle.pem',
               '/etc/ssl/cert.pem')
#: What a macOS disk image holds that is taken out of it, by its end.
HELD = ('.app', '.framework')
#: What a download says of itself: how much of how much, MB, each time a share of it more is here.
SAYS, SAID_SHARE, MB = '%.1f MB / %.1f MB', 0.02, 1e6
#: What either goes wrong by.
FAULTS = (OSError, subprocess.CalledProcessError, tarfile.TarError, zipfile.BadZipFile)


def _trusting():
    """The authorities a server's certificate is held to: this python's own, or the system's where a python built
    elsewhere looks for them in a folder this system has not."""
    context = ssl.create_default_context()
    if not context.cert_store_stats()['x509_ca']:
        named = next((path for path in AUTHORITIES if os.path.isfile(path)), None)
        if named is not None:
            context.load_verify_locations(named)
    return context


def fetched(url, digest, into):
    """The file at `url` fetched into the folder `into`, how far it is said as it comes, its bytes held to `digest`
    (sha256): its path."""
    path, read, here, told = os.path.join(into, url.rsplit('/', 1)[1]), hashlib.sha256(), 0, 0
    with urllib.request.urlopen(url, timeout=PATIENCE_S, context=_trusting()) as source, open(path, 'wb') as kept:
        whole = int(source.headers.get('Content-Length') or 0)
        for chunk in iter(lambda: source.read(CHUNK), b''):
            read.update(chunk)
            kept.write(chunk)
            here += len(chunk)
            if whole and (here - told >= SAID_SHARE * whole or here == whole):
                told = here
                print(SAYS % (here / MB, whole / MB), flush=True)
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
