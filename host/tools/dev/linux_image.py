"""Runner container image builder, checkout tar archiver, and container execution for linux.py."""
from contextlib import suppress
import io
import os
import shutil
import subprocess
import tarfile
import tempfile
import time

from tools.dev.environment import LOCK, PYPROJECT, REQUIREMENTS

#: The modes the archive gives what git keeps none of: a folder and a file run, rwxr-xr-x; any other, rw-r--r--.
FOLDER, FILE = 0o755, 0o644
#: What lays MuJoCo's library in an image as a runner's inputs lay it, the four files of the editable package the
#: image is built of beside its requirements (.github/runner.Dockerfile).
PHYSICS = tuple(os.path.join('tools', 'setup', name) for name in ('physics.py', 'replaced.py', 'studio.py', 'fetched.py'))


def built(info, minor, fresh=False, arch='amd64'):
    """The runner's image for Python `minor` on `arch`, built by the engine's command line (BuildKit, each step kept;
    from scratch where `fresh`) of the Dockerfile, the requirements, their lock, the package's build and what lays
    MuJoCo's library (PHYSICS): its tag."""
    from tools.dev import linux
    program = shutil.which('docker')
    if program is None:
        raise SystemExit("linux: the engine's command line (docker) is not on PATH - a shell opened after its install")
    tag = linux.tagged(info, minor, arch)
    context = io.BytesIO()
    # ustar: the command line tells a context from a Dockerfile by its first 512 bytes, and a pax header's
    # record (a file's mtime to the nanosecond) ends past them - the archive was read as a Dockerfile
    with tarfile.open(fileobj=context, mode='w', format=tarfile.USTAR_FORMAT) as tar:
        for name, path in (('Dockerfile', linux.DOCKERFILE), (REQUIREMENTS, linux.REPO / info['requirements']),
                           (PYPROJECT, linux.REPO / info['editable'] / PYPROJECT),
                           *((os.path.basename(part), linux.REPO / info['editable'] / part) for part in PHYSICS)):
            tar.add(str(path), arcname=name)
        lock = linux.REPO / info['constraints'] if info['constraints'] else None
        if lock is not None and lock.is_file():
            tar.add(str(lock), arcname=LOCK)
        else:       # no lock yet (before its first laying): every version as the requirements allow
            tar.addfile(tarfile.TarInfo(LOCK))
    told = {'RELEASE': info['release'], 'PYTHON': minor, 'APT': ' '.join(info['apt']),
            'USER': linux.USER, 'UID': linux.UID, 'ARCH': linux.ARCHS[arch]}
    argv = [program, 'build', '--progress', 'plain', '--tag', tag, '--platform', 'linux/' + arch] + (
        ['--pull', '--no-cache'] if fresh else [])
    for key, value in told.items():
        argv += ['--build-arg', '%s=%s' % (key, value)]
    print('linux: image %s - built where its inputs changed, minutes the first time' % tag, flush=True)
    done = subprocess.run(argv + ['-'], input=context.getvalue(), capture_output=True, check=False)
    if done.returncode:
        said = (done.stdout + done.stderr).decode('utf-8', 'replace').splitlines()
        raise SystemExit('\n'.join(said[-40:]) + '\nlinux: the image of Python %s was not built (exit %d)'
                         % (minor, done.returncode))
    return tag


def kept(client, info, pythons, arch='amd64'):
    """{Python: whether its image on `arch` stands on the engine}."""
    from docker.errors import ImageNotFound
    from tools.dev import linux
    stands = {}
    for minor in pythons:
        try:
            client.images.get(linux.tagged(info, minor, arch))
            stands[minor] = True
        except ImageNotFound:
            stands[minor] = False
    return stands


def cores(client, tag):
    """The engine's physical cores, each its logical processors as a mask, as its sysfs pairs their threads -
    asked of a container of `tag`."""
    from machine.process.placed import listed
    # its log read here: run() hands back a container's output only where the engine logs in json-file or
    # journald, and none on another driver (the engine here logs `local`)
    probe = client.containers.run(tag, ['sh', '-c', 'cat /sys/devices/system/cpu/cpu[0-9]*/topology/thread_siblings_list'],
                                  detach=True)
    try:
        probe.wait()
        said = probe.logs(stdout=True, stderr=False)
    finally:
        probe.remove(force=True)
    return sorted({listed(line) for line in said.decode('ascii').split()})


def tree(top, root=None):
    """(the tree as it stands here - committed or not, nothing ignored, each file's mode as git keeps it - as a
    tar under `top`, its folders and files the runner's, all of one time as a checkout's are; its submodules,
    'commit path' a line)."""
    from tools.dev import linux
    root = linux.REPO if root is None else root

    def ls(*flags):
        out = subprocess.run(['git', 'ls-files', '-z', *flags], cwd=root, capture_output=True, check=True).stdout
        return [entry.decode('utf-8') for entry in out.split(b'\0') if entry]

    modes, links = {}, []
    for entry in ls('--stage'):
        meta, path = entry.split('\t', 1)
        if meta.startswith('160000'):
            links.append('%s %s' % (meta.split()[1], path))
            continue
        modes[path] = FOLDER if meta.startswith('100755') else FILE
    for path in ls('--others', '--exclude-standard'):
        modes.setdefault(path, FILE)

    checkout = int(time.time())

    def header(name, kind, mode, size=0):
        info = tarfile.TarInfo(name)
        info.type, info.mode, info.size, info.mtime = kind, mode, size, checkout
        info.uid, info.gid, info.uname, info.gname = linux.UID, linux.UID, linux.USER, linux.USER
        return info

    buf, folders = io.BytesIO(), set()
    with tarfile.open(fileobj=buf, mode='w') as tar:
        for path in sorted(modes):
            full = os.path.join(root, path)
            if not os.path.isfile(full):
                continue          # deleted here, still in the index
            parts = ('%s/%s' % (top, path)).split('/')
            for depth in range(1, len(parts)):
                folder = '/'.join(parts[:depth])
                if folder not in folders:
                    folders.add(folder)
                    tar.addfile(header(folder, tarfile.DIRTYPE, FOLDER))
            with open(full, 'rb') as f:
                tar.addfile(header('/'.join(parts), tarfile.REGTYPE, modes[path], os.path.getsize(full)), f)
    return buf.getvalue(), '\n'.join(links)


def ran(client, tag, info, cpus, argv, say, checkout, *, name):
    """The gate in a container of `tag` held to processors `cpus` (a mask), the tree `checkout` (`tree`) in its
    workspace of the repository `name`, its lines to `say`: its exit code."""
    tar, links = checkout
    from docker.errors import APIError
    from docker.types import Mount
    from tools.dev import linux
    listed = ','.join(str(cpu) for cpu in range(cpus.bit_length()) if cpus >> cpu & 1)
    # an LF alone, as Linux writes it: text mode wrote a CR on Windows, glibc's parse stopped at it and counted the
    # engine's processors instead (os.cpu_count 64 or 5, not 4)
    with tempfile.NamedTemporaryFile('w', suffix='.online', delete=False, encoding='ascii', newline='\n') as online:
        online.write(listed + '\n')
    env = dict(info['env'], EDITABLE=info['editable'], DIRECTORY=info['directory'], GITLINKS=links)
    container = None
    try:
        container = client.containers.create(
            tag, ['bash', '-c', linux.GATE, 'gate', *argv], user=linux.USER, environment=env,
            working_dir='%s/%s/%s' % (linux.WORK, name, name), cpuset_cpus=listed,
            mem_limit=linux.MEMORY, memswap_limit=linux.MEMORY, shm_size=linux.SHM,
            mounts=[Mount(linux.ONLINE, online.name, type='bind', read_only=True)],
            labels={'coaxial.relay': str(os.getpid()), 'coaxial.tree': str(linux.REPO)})
        linux.LIVE.append(container)
        container.put_archive(linux.WORK, tar)
        container.start()
        rest = b''
        for chunk in container.logs(stream=True, follow=True):
            *lines, rest = (rest + chunk).split(b'\n')
            for line in lines:
                say(line.decode('utf-8', 'replace').rstrip('\r'))
        if rest:
            say(rest.decode('utf-8', 'replace'))
        return container.wait()['StatusCode']
    finally:
        if container is not None and container in linux.LIVE:
            linux.LIVE.remove(container)
        if container is not None:
            with suppress(APIError):
                container.remove(force=True)
        os.unlink(online.name)


def repository():
    """The repository's name, as its checkout's folder there is named: its common git folder's parent's."""
    from tools.dev import linux
    common = subprocess.run(['git', 'rev-parse', '--path-format=absolute', '--git-common-dir'], cwd=linux.REPO,
                            capture_output=True, text=True, check=False).stdout.strip()
    return os.path.basename(os.path.dirname(common)) or linux.REPO.name
