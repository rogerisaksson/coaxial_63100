"""A container's target: the architecture, the instruction sets and environment it runs with."""
import os

from tools.dev import arithmetic, linux, spread

#: Default QEMU processor flags for arm64 vector and streaming targets when `--cpu` is omitted.
ARM_CPUS = {'sve2': 'max,sve-default-vector-length=64',
            'sme2': 'max,sve-default-vector-length=64,sme-default-vector-length=64'}

#: Target presets `(arch, isa)` for `--container TARGET` and `linux.py --target TARGET`.
PRESETS = {'linux': ('amd64', None), 'amd64': ('amd64', None), 'x64': ('amd64', None),
           'avx': ('amd64', 'avx'), 'avx2': ('amd64', 'avx2'), 'avx512': ('amd64', 'avx512'),
           'arm64': ('arm64', None), 'sve2': ('arm64', 'sve2'), 'sme2': ('arm64', 'sme2')}


def resolved(target=None, arch=None, isa=None, cpu=None):
    """`(arch, isa, cpu)` resolved from preset `target` (`PRESETS`) and explicit overrides."""
    if target is not None and target not in PRESETS:
        raise SystemExit('linux: unknown target %s (choose from %s)' % (target, ', '.join(PRESETS)))
    if target is not None:
        preset_arch, preset_isa = PRESETS[target]
        arch = arch or preset_arch
        isa = isa or preset_isa
    elif arch is None and isa in ARM_CPUS:
        arch = 'arm64'
    arch = arch or next(iter(linux.ARCHS))
    if arch not in linux.ARCHS:
        raise SystemExit('linux: unknown arch %s (choose from %s)' % (arch, ', '.join(linux.ARCHS)))
    if cpu and arch == next(iter(linux.ARCHS)):
        raise SystemExit('linux: --cpu is the emulated processor of an --arch arm64 image')
    if arch == 'arm64' and cpu is None and isa in ARM_CPUS:
        cpu = ARM_CPUS[isa]
    return arch, isa, cpu


def environment(info, arch, isa, cpu, links='', float_cpus=False):
    """Warm container job environment: relay defaults, x86-64 OpenBLAS Nehalem pinning, and the relay's word that the
    eyes draw few frames where it holds one (`spread.FRAMES`)."""
    env = dict(linux.environment(info, arch, isa, cpu), CI='true',
               EDITABLE=info['editable'], DIRECTORY=info['directory'], GITLINKS=links,
               PYTHONIOENCODING='utf-8', PYTHONUNBUFFERED='1', PYTHONFAULTHANDLER='1',
               OPENBLAS_NUM_THREADS='1', COAXIAL_FALLBACK='simulated',
               **{name: os.environ[name] for name in (spread.FRAMES,) if name in os.environ})
    if arch == next(iter(linux.ARCHS)):
        env.setdefault('OPENBLAS_CORETYPE', arithmetic.CORE)
    if float_cpus:
        from machine.process.placed import FLOAT
        env[FLOAT] = '1'
    return env
