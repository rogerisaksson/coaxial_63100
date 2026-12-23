"""The guests, a row each: system, processor, image and its sha256, how seeded, how reached, how run.

    from tools.dev.guest_rows import GUESTS      # tools/dev/guest.py's rows, by the name a run asks one by

A guest is a system the machine is not, a virtual machine on it. A row says what bringing one up turns on (`Guest`):
the system, by whose ways a guest is driven once its ssh answers (tools/dev/guest_ways.py); the processor, and whether
the machine's own virtualisation runs the guest at about the machine's pace or QEMU emulates it, many times slower -
smoke, a compile, one suite, a trace under a debugger, never a whole gate nor anything timed -; the image its project
gives, held to its sha256, with what is fetched beside it; and the seed that tells it who signs in: a cloud-init disc
for an image its project made ready, an answer file for an installer that lays the machine first
(tools/dev/guest_windows.py). Nothing of an image is in the tree. Standard library alone.
"""
from typing import NamedTuple

#: How a guest is told who signs in: its project's image reads a cloud-init disc at its first boot; an installer
#: reads an answer file once and lays the machine, which is kept then and booted in leaves.
CLOUD, ANSWER = 'cloud-init', 'answer'
#: What is fetched beside a guest's image, by what it is for: a disc its installer's machine reads drivers from; a
#: file put on its seed; a file sent in before its run, what a person's machine has before the clone.
DISC, SEEDED, LAID = 'disc', 'seeded', 'laid'
#: The processors of the rows, as QEMU names its program for each and a Linux kernel the machine.
X86, ARM = 'x86_64', 'aarch64'


class Beside(NamedTuple):
    """One file fetched beside a guest's image: what for (DISC, SEEDED, LAID), where it is, its sha256."""
    kind: str
    url: str
    sha256: str


class Guest(NamedTuple):
    """One guest. `system`: whose ways drive it. `machine`: its processor (X86, ARM), `cpu` the model QEMU shows
    it. `emulated`: False on the machine's own virtualisation, refused where there is none; True emulated on any
    machine. `image`, `sha256`: its project's image and the bytes held to. `seeded`: CLOUD or ANSWER. `who`: who
    signs in. `disk`, `disc`: the buses of its disk and its discs, each one its first boot has a driver for, and
    `uefi`: whether it boots by UEFI firmware or by the BIOS QEMU carries (tools/dev/guest_qemu.py). `beside`: what
    else is fetched. `room_gb`, `memory_mb`: its disk and its memory. `days`: an evaluation's days from the day its
    machine is laid, 0 where its licence has no end."""
    system: str
    machine: str
    cpu: str
    emulated: bool
    image: str
    sha256: str
    seeded: str
    who: str
    disk: str
    disc: str
    uefi: bool
    beside: tuple[Beside, ...] = ()
    room_gb: int = 40
    memory_mb: int = 8192
    days: int = 0


#: Where Microsoft keeps its evaluation images, and the Fedora project its builds of the virtio drivers.
_EVALUATION = 'https://software-static.download.prss.microsoft.com/dbazure/998969d5-f34g-4e03-ac9d-1f9786c66749/'
_VIRTIO = 'https://fedorapeople.org/groups/virt/virtio-win/direct-downloads/archive-virtio/'
#: The network card's driver of a Windows guest, on the drivers' disc: signed by Red Hat, held to that by Windows
#: itself. The drivers' project publishes no sum beside them: the sum is of the bytes its server gave.
_DRIVERS = Beside(DISC, _VIRTIO + 'virtio-win-0.1.302-1/virtio-win-0.1.302.iso',
                  '303f7ae40dad495d6ae474fdc571df58958a4dbc5c37a522d80f9a203867949d')
#: What a person's Windows has before the clone, git, as its project's release gives its sum.
_GIT = Beside(LAID, 'https://github.com/git-for-windows/git/releases/download/v2.56.1.windows.2/Git-2.56.1.2-64-bit.exe',
              '4666c08263a3d9e2b2631cc27a4b4b4fac67ce9815470b8fe10219dc09bd8b1f')
#: An arm64 Windows 11 has no ssh server of its own: OpenSSH's, on its seed. The arm64 Python CI runs there, as
#: python.org gives its sum; the compiler is the gate's own pin (.github/inputs_windows_arm64.txt, read where it is).
_SSHD = Beside(SEEDED, 'https://github.com/PowerShell/Win32-OpenSSH/releases/download/10.4.0.0p1-Preview/OpenSSH-ARM64.zip',
               'd2b1928225479fec9e0c938f527fdb5ed676446cca1bbcc5af84aca1f272842e')
_PYTHON_ARM = Beside(LAID, 'https://www.python.org/ftp/python/3.14.11/python-3.14.11-arm64.exe',
                     '8cdefcf24ce2315a4c36d39a635fa89662d361abcf8a4f9409b45643d5e2742e')

#: The guests. FreeBSD: a release's image and its sha256, as its project's CHECKSUM.SHA256 says. FreeBSD fills what
#: memory it is given with files read, so QEMU holds all of it: 12.6 GB resident of 12 given, where the builds' own
#: stood under 3 (692 MB active, 1.7 GB wired, 8 compilers at once). Eight is given: four compilers' need twice over.
#: Windows: Microsoft's evaluation images, for test alone - Windows Server 2025, the twin of GitHub's windows-latest,
#: runs 180 days from the day its machine is laid, Windows 11 IoT Enterprise LTSC on Arm 90 -, and a kept machine past
#: its days is laid anew. Microsoft publishes no sum for the Server's image: the sum is of the bytes its server gave,
#: the one others measured too. The arm64 image's sum is likewise of the bytes served: the sum in the document its
#: page links is an older build's (ccec358a...). In both, the boot manager and setup verify under Microsoft's roots.
#: The Server has a runner's sixteen GB: on eight the relay's own guard ended a suite of the gate's part twice, the
#: machine short of commit. The Server is shown Hyper-V's clocks and interrupt controller, which Windows runs slowly
#: without under another hypervisor; the arm64 guest the core of the runner's Cobalt 100, a Neoverse N2, its pointers
#: signed by QEMU's own quick sum, the architecture's taking much of an emulated processor's time, and less memory,
#: as it runs no suite beside another. Both boot by UEFI: Windows' installer lays no NVMe disk a BIOS would start
#: ("can't be installed on disk 0 partition 1", as measured).
GUESTS = {
    'freebsd': Guest('freebsd', X86, 'host', False,
                     'https://download.freebsd.org/releases/VM-IMAGES/15.2-RELEASE/amd64/Latest/'
                     'FreeBSD-15.2-RELEASE-amd64-BASIC-CLOUDINIT-ufs.qcow2.xz',
                     'e07479cac65f61f44623b3251aeae53223887e0fc2347d84ed190f01e9d1425b', CLOUD, 'freebsd', 'virtio', 'scsi', False),
    'windows': Guest('windows', X86, 'host,hv_relaxed,hv_vapic,hv_spinlocks=0x1fff,hv_time', False,
                     _EVALUATION + '26100.32230.260111-0550.lt_release_svc_refresh_SERVER_EVAL_x64FRE_en-us.iso',
                     '7b052573ba7894c9924e3e87ba732ccd354d18cb75a883efa9b900ea125bfd51', ANSWER, 'Administrator', 'nvme', 'sata', True,
                     (_DRIVERS, _GIT), room_gb=64, memory_mb=16384, days=180),
    'windows-arm64': Guest('windows', ARM, 'neoverse-n2,pauth-impdef=on', True,
                           _EVALUATION + '26100.1742.240906-0331.ge_release_svc_refresh_CLIENT_IOT_LTSC_EVAL_A64FRE_en-us.iso',
                           '3dcdba9c9c0aa0430d4332b60c9afcb3cd613d648a49cbba2d4ef7b5978f32e8', ANSWER, 'Administrator', 'nvme', 'usb', True,
                           (_DRIVERS, _SSHD, _PYTHON_ARM), room_gb=64, memory_mb=6144, days=90),
}
