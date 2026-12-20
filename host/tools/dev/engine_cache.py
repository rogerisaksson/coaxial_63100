"""A container engine's file cache, given back once the gate's last container is gone.

Docker Desktop's machine - WSL's on Windows, its own on macOS - keeps every file a container read in its memory, and the
host counts that as taken: after 14 images read and nothing running 25.5 GB of commit for the 1.2 GB in use, as much
five minutes on, WSL's autoMemoryReclaim at either setting. Dropped by hand it was 5.9 GB within a minute. An engine on the
host's own kernel shares the host's cache, which the host takes back by itself.
"""
import os

#: What an engine in a machine of its own names as its system.
DESKTOP = 'Docker Desktop'
#: The label each of the gate's containers carries.
GATE = 'coaxial.relay'
#: The kernel asked to let its clean pages, dentries and inodes go, what is not yet written written first.
DROP = ['sh', '-c', 'sync; echo 3 > /proc/sys/vm/drop_caches']


def apart(client):
    """Whether the engine of `client` runs in a machine of its own, not on this host's kernel."""
    return os.name == 'nt' or DESKTOP in ((client.info() or {}).get('OperatingSystem') or '')


def dropped(client, image):
    """The cache of the engine's machine let go, by a container of `image` not waited for: True where asked; not while
    another of the gate's containers runs, which reads by it."""
    try:
        if not apart(client) or client.containers.list(filters={'label': GATE}):
            return False
        client.containers.run(image, DROP, user='root', privileged=True, network_mode='none', detach=True, remove=True)
    except Exception as exc:    # the gate's verdict stands whatever the engine answers
        print('linux: the engine keeps its file cache: %s' % str(exc)[-200:], flush=True)
        return False
    return True
