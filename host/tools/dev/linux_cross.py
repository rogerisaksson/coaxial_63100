"""An emulated relay's C cores built at this host's speed by the arm64 image's own gcc, crossed.

A pool of arm64 containers on a target of fixed flags (sve2, sme2: no `-mcpu=native`, so a library's name in the
build cache is its sources', headers' and flags' alone, `build.library_path`) has the libraries its batons share
built here, in a container of the runner's amd64 image with Ubuntu's cross gcc of the version the arm64 image's
gcc says (`version`), and laid into each baton's `build/` before its first job (`linux_pool._warm_c`): wbc's 60
sources built in 31.9 s for the 335.6 s they take under QEMU, the library byte for byte the arm64 gcc's (gcc
15.2.0-16ubuntu1 and 15.2.0-16ubuntu1cross1, one sha256). None where no image of that version can be had or a
build faults, the reason said: the pool then builds them in its first baton as before.
"""
import io
import time

from tools.cores.build import CROSS
from tools.dev import linux


def version(run, compiler):
    """`compiler --version`'s first line past the program's own name - the gcc release and Ubuntu's revision of its
    build, '(Ubuntu 15.2.0-16ubuntu1) 15.2.0' -, as `run(argv)` -> (exit code, bytes) answers; None where it does not."""
    code, out = run([compiler, '--version'])
    first = (out or b'').decode('utf-8', 'replace').strip().splitlines()[:1]
    return first[0].split(' ', 1)[1].strip() if code == 0 and first and ' ' in first[0] else None


def script(mods):
    """The cross container's program: the build cache's probe library, then each statement of `mods` (each a
    library's import and its builds and loads, `linux_pool._warm_c`'s) on its own, a load - a library of a processor
    this one is not - let go: built is all that is asked, a build's fault raised."""
    lines = ['from tools.cores import build', "build.cached([build.ISA_C], [], 'isa')"]
    for mod in mods:
        first, *calls = mod.split('; ')
        lines.append(first)
        lines += ['try:\n    %s\nexcept OSError:\n    pass' % call for call in calls]
    return '\n'.join(lines) + '\n'


def image(client, base, major, fresh=False):
    """The tag of the runner's amd64 image `base` with Ubuntu's cross gcc `major` for arm64 and its C library, built
    by the engine where its inputs changed (`fresh`: anew, the archive read again)."""
    tag = base + '-cross'
    told = ('FROM %s\nUSER root\nRUN apt-get update -qq && apt-get install -y -qq --no-install-recommends '
            'gcc-%s-aarch64-linux-gnu libc6-dev-arm64-cross && rm -rf /var/lib/apt/lists/*\nUSER %s\n'
            % (base, major, linux.USER))
    client.images.build(fileobj=io.BytesIO(told.encode('ascii')), tag=tag, rm=True, nocache=fresh, pull=False)
    return tag


def built(client, base, native, tar, workdir, env, cpus, *, mods, say):
    """`build/`'s archive of `mods`' libraries (`script`) built for the arm64 image's processor by the cross gcc of
    the version its own gcc says (`native`, `version`'s), in a container of the amd64 image `base` on the processors
    `cpus` with the tree `tar` at `workdir` and the pool's environment `env` - its emulated processor none of this
    one's -, the container asked its gcc as the image's is (`exec_run`: the engine's `containers.run` answered None,
    not its output); None where no image of that version is had or a build faults, `say` told why."""
    if not native:
        say('arm64 cores built where they run: its gcc said no version')
        return None
    major, started = native.rsplit(' ', 1)[-1].split('.')[0], time.monotonic()
    compiler = 'aarch64-linux-gnu-gcc-%s' % major
    told = dict({k: v for k, v in env.items() if k != 'QEMU_CPU'}, PYTHONPATH=workdir + '/host')
    told[CROSS] = compiler
    for fresh in (False, True):
        container = client.containers.create(image(client, base, major, fresh), ['sleep', 'infinity'], user=linux.USER,
                                             environment=told, working_dir=workdir, cpuset_cpus=cpus,
                                             mem_limit=linux.MEMORY)
        try:
            container.put_archive(linux.WORK, tar)    # before its start, as a baton's: its folders
            container.start()                                              # the runner's, not the engine's root's
            crossed = version(container.exec_run, compiler)
        except BaseException:
            container.remove(force=True)
            raise
        if crossed == native:
            break
        container.remove(force=True)
    else:
        say('arm64 cores built where they run: the cross gcc is %s, the image\'s %s' % (crossed, native))
        return None
    try:
        code, out = container.exec_run(['python', '-X', 'utf8', '-c', script(mods)], workdir=workdir + '/host',
                                       environment=told)
        if code != 0:
            say('arm64 cores built where they run: crossed, a build faulted: %s'
                % (out or b'').decode('utf-8', 'replace')[-400:])
            return None
        bits, _stat = container.get_archive(workdir + '/build')
        blob = b''.join(bits)
    finally:
        container.remove(force=True)
    say('arm64 cores built crossed in %.1f s (gcc %s)' % (time.monotonic() - started, native))
    return blob
