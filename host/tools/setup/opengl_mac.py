"""Mesa's off-screen OpenGL laid for a Mac's eyes: conda-forge's builds fetched, checked and unpacked.

    python -m tools.setup.opengl_mac FOLDER      # laid under FOLDER where it is not yet; its release's folder said

A Mac with no accelerated renderer - a virtual machine, a CI runner - draws on Apple's software one, which leaves out
a quad that reaches well past its picture: the floor's slabs and the walls went from the eyes' pictures
(machine/eyes/opengl.py). Mesa's llvmpipe draws them as on Linux and Windows. Mesa's project builds none for a Mac;
conda-forge does, a library a build: Mesa's own (the last release with its off-screen library, libOSMesa) and what
it is linked to. Each is a zip that holds a tar; the Mac's own tar reads it.
"""
import os
import subprocess
import sys
import tempfile
import zipfile

from tools.setup.fetched import fetched

#: Mesa's release, where conda-forge keeps an Apple Silicon Mac's builds, and the builds: the file, its sha256.
RELEASE, FROM = '25.0.5', 'https://conda.anaconda.org/conda-forge/osx-arm64/'
BUILDS = (
    ('mesalib-25.0.5-h7902562_2.conda', '6b0b910ccc286fa3bf5835944e0050d726b1a0e105750c1fef9b3b7addbdf054'),
    ('libllvm20-20.1.8-h846d351_0.conda', '116c793a85a766253b31217e7091aef59446c91901dd7bb6b3bb1135ab71d7cc'),
    ('spirv-tools-2025.1-ha393de7_0.conda', '3407916e9a2f973c36390940a720f844e8ef02456dae5851bb637e460ba3274a'),
    ('libzlib-1.3.1-h8359307_2.conda', 'ce34669eadaba351cd54910743e6a2261b67009624dbc7daeeafdef93616711b'),
    ('zstd-1.5.7-h6491c7d_2.conda', '0d02046f57f7a1a3feae3e9d1aa2113788311f3cf37a3244c71e61a93177ba67'),
    ('libxml2-2.13.8-h226d0e7_1.conda', '82f7062a3f8fee35ded9789a304eb5cca2db4bdd469c6ec000fd34db82eafec1'),
    ('liblzma-5.8.1-h39f12f2_2.conda', '0cb92a9e026e7bd4842f410a5c5c665c89b2eb97794ffddba519a626b8ce7285'),
    ('libiconv-1.18-h23cfdf5_2.conda', 'de0336e800b2af9a40bdd694b03870ac4a848161b35c8a2325704f123f185f03'),
    ('libcxx-20.1.8-hf598326_1.conda', '119b3ac75cb1ea29981e5053c2cb10d5f0b06fcc81b486cb7281f160daf673a1'),
)
#: A build's tar within its zip, by its ends; what is taken out of it: its libraries, each beside the others (every
#: one is linked to the folder it lies in).
PACKED, TAKEN = ('pkg-', '.tar.zst'), 'lib/*.dylib'


def unpacked(build, into):
    """The libraries of conda-forge's `build` (a zip of a tar) under the folder `into`, by the Mac's own tar."""
    with zipfile.ZipFile(build) as packed:
        inner = next(name for name in packed.namelist() if name.startswith(PACKED[0]) and name.endswith(PACKED[1]))
        held = packed.extract(inner, os.path.dirname(build))
    os.makedirs(into, exist_ok=True)
    subprocess.run(['tar', '-xf', held, '-C', into, TAKEN], check=True)
    os.remove(held)


def laid(home):
    """Mesa's release under the folder `home` (the eyes' own, `machine.eyes.opengl.HOME`, where they look for it),
    fetched where it is not there: its folder. Laid beside and moved into place whole, a fetch cut short leaves no
    half a release to be found."""
    into = os.path.join(home, RELEASE)
    if not os.path.isdir(into):
        os.makedirs(home, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=home) as scratch:
            for name, digest in BUILDS:
                unpacked(fetched(FROM + name, digest, scratch), os.path.join(scratch, RELEASE))
            os.rename(os.path.join(scratch, RELEASE), into)
    return into


def main(argv=None):
    """Mesa laid under the folder told; its release's folder said."""
    print(laid((sys.argv[1:] if argv is None else argv)[0]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
