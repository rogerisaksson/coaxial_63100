"""What a guest is kept by: its files held to their sums, its disk, its key, its laid machine.

    path = guest_kept.held(url, sha256, folder)             # fetched once, taken as it is while its sum holds
    disk = guest_kept.disk(row, kept, images)               # an image its project made ready, unpacked and grown
    key, public = guest_kept.keyed(kept)                    # a key of a run's own
    base = guest_kept.base(folder, guest, digest)           # where an installer's machine is kept, by what defines it
    guest_kept.laid(half, folder, guest, digest, names)     # such a machine renamed whole, an older one of it removed
    guest_kept.kept(folder, image, key, leaf)               # a machine that ran whole, kept for the runs that need it ready

tools/dev/guest.py keeps under --kept what the next run need not fetch or lay again: every file fetched (IMAGES),
its bytes read and summed each time it is taken, and an installer's machine under its guest's name and the head of
the digest of all that lays it - so a changed answer, image or seed lays another, and the one before goes. That
machine is laid under its name and HALF till whole, so that a run stopped while the machine lays leaves it to be
booted again. Standard library alone.
"""
import glob
import hashlib
import lzma
import os
import shutil
import subprocess

from tools.setup.fetched import fetched

#: A download's chunk, bytes; the ending of an image its project packed.
CHUNK, PACKED = 1 << 20, '.xz'
#: A kept machine's files in its folder: its disk and its key, the public half by its ending; and what a UEFI
#: firmware holds beside a disk, its settings.
DISK, KEY, PUBLIC, BESIDE = 'disk.qcow2', 'key', '.pub', '*.fd'
#: Under a kept folder: what is fetched, and an installer's machine by its guest's name and the head of what defines
#: it, so many digits - under another name till all of it is there.
IMAGES, BASE, DIGITS, HALF = 'images', 'base-%s-%s', 12, '.half'


def held(url, digest, folder):
    """The path of the file at `url` in the folder `folder`, its bytes held to `digest` (sha256): taken where the
    file is there and its sum holds, fetched else."""
    os.makedirs(folder, exist_ok=True)
    path, read = os.path.join(folder, url.rsplit('/', 1)[1]), hashlib.sha256()
    if os.path.exists(path):
        with open(path, 'rb') as f:
            for chunk in iter(lambda: f.read(CHUNK), b''):
                read.update(chunk)
    return path if read.hexdigest() == digest else fetched(url, digest, folder)


def disk(row, kept, images):
    """The image of the guest `row` unpacked in the folder `kept` and grown, fetched into `images`: its path."""
    packed = held(row.image, row.sha256, images)
    path = os.path.join(kept, os.path.basename(packed)[:-len(PACKED)])
    with lzma.open(packed) as read, open(path, 'wb') as written:
        shutil.copyfileobj(read, written, CHUNK)
    subprocess.run(['qemu-img', 'resize', path, '%dG' % row.room_gb], check=True, stdout=subprocess.DEVNULL)
    return path


def keyed(kept):
    """A key of this run's own in the folder `kept`: (its path, its public line)."""
    path = os.path.join(kept, KEY)
    subprocess.run(['ssh-keygen', '-q', '-t', 'ed25519', '-N', '', '-f', path], check=True)
    with open(path + PUBLIC, encoding='ascii') as f:
        return path, f.read().strip()


def kept(folder, image, key, leaf):
    """A machine that ran whole kept in the folder `folder`, shut down: its disk `image` moved there - a `leaf` first
    made whole of the machine it stood on, so that one may go -, the key `key` that signs in and whatever its
    firmware holds beside the disk copied."""
    os.makedirs(folder, exist_ok=True)
    whole = shutil.move(image, os.path.join(folder, DISK))
    if leaf:
        subprocess.run(['qemu-img', 'rebase', '-b', '', whole], check=True)
    for path in (key, key + PUBLIC, *glob.glob(os.path.join(os.path.dirname(image), BESIDE))):
        shutil.copy2(path, folder)


def base(folder, guest, digest):
    """Where the machine an installer laid for the guest named `guest` is kept under `folder`, `digest` what
    defines it."""
    return os.path.join(folder, BASE % (guest, digest[:DIGITS]))


def _half_moved(half, names, kept):
    """What is kept moved to where it is laid from, what lay there gone."""
    shutil.rmtree(half, ignore_errors=True)
    os.makedirs(half)
    for name in names:
        if os.path.exists(os.path.join(kept, name)):
            shutil.move(os.path.join(kept, name), os.path.join(half, name))


def laid(kept, folder, guest, digest, names):
    """The machine an installer laid in the folder `kept` - its files `names`, those there are - kept under
    `folder` for the guest named `guest` by `digest`, whole or not at all: gathered under its name and HALF, where
    it was laid already, and what laid it beside them gone - its seed, its answer - before it is renamed whole; a
    machine of that guest kept or half laid under another digest is removed, what defined it being no more: the
    kept machine's path."""
    whole = base(folder, guest, digest)
    half = whole + HALF
    if os.path.abspath(kept) != os.path.abspath(half):
        _half_moved(half, names, kept)
    for left in set(os.listdir(half)) - set(names):
        os.remove(os.path.join(half, left))
    os.replace(half, whole)
    kind = os.path.join(folder, BASE % (guest, '?' * DIGITS))
    for other in glob.glob(kind) + glob.glob(kind + HALF):
        if other != whole:
            shutil.rmtree(other, ignore_errors=True)
    return whole
