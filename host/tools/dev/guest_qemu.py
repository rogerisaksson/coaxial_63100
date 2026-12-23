"""QEMU's words for a guest: its processor on KVM or emulated, its firmware, its disk and discs.

    words = guest_qemu.words(row, image, at, console, cores, discs)   # tools/dev/guest.py boots a row by them
    guest_qemu.pressed(image, seconds)       # a key at the console, the first time an installer asks for one
    guest_qemu.shot(image, 'screen.png')     # the guest's screen, where its console says nothing
    guest_qemu.trapped(row, kept)            # whether the machine's virtualisation returns from INT1 as a processor does

An x86-64 guest runs on the machine's virtualisation (KVM), an arm64 one is emulated, a thread a processor. A guest
boots by the BIOS QEMU carries or, where its row says so, by UEFI firmware with settings of the machine's own; under
UEFI an installer's disc boots at a key alone, given at the console when the console asks. A guest's disk and discs
are on the buses its row names: the ones its first boot has a driver for. What is a guest's
own beside its disk stands in the disk's folder: its monitor, its console's socket, its firmware's settings.
A virtualisation is asked one thing before an installer is trusted to it (`trapped`): a boot sector of PROBE's
bytes executes INT1 and says at the serial port where it came back to. Nested in Hyper-V on AMD the answer is the
instruction itself, for ever, and Windows' kernel executes INT1 in the watch it keeps on itself (tools/dev/
guest_windows.py). Standard library alone.
"""
import ipaddress
import json
import os
import platform
import shutil
import socket
import subprocess
import sys
import threading
import time

from tools.dev.guest_rows import ANSWER, ARM, X86

#: The machine's virtualisation, as a Linux shows it; this machine, as a guest's forwarded port and a run's ssh name it.
KVM, LOOPBACK = '/dev/kvm', str(ipaddress.IPv4Address(socket.INADDR_LOOPBACK))
#: QEMU's program and its machine for each processor: arm64's with the interrupt controller a Cobalt 100 has.
MACHINES = {X86: ('qemu-system-x86_64', '-machine', 'q35', '-accel', 'kvm'),
            ARM: ('qemu-system-aarch64', '-machine', 'virt,gic-version=3', '-accel', 'tcg,thread=multi')}
#: The UEFI firmware of each processor, as Ubuntu's ovmf and qemu-efi-aarch64 lay it: its code, and what a machine's
#: own settings are a copy of.
FIRMWARE = {X86: ('/usr/share/OVMF/OVMF_CODE_4M.fd', '/usr/share/OVMF/OVMF_VARS_4M.fd'),
            ARM: ('/usr/share/AAVMF/AAVMF_CODE.fd', '/usr/share/AAVMF/AAVMF_VARS.fd')}
#: A guest's own beside its disk, by their names in the disk's folder: its firmware's settings, its monitor, its
#: console's socket; and the disc that seeds it, as it is made there.
SETTINGS, MONITOR, TYPED, SEED = 'settings.fd', 'monitor', 'console', 'seed.iso'
#: A disk by its bus: virtio's, which FreeBSD has a driver for, and NVMe, which Windows' installer has. The disk is
#: tried first and a blank one fallen through.
DISKS = {'virtio': ('-drive', 'if=virtio,format=qcow2,file=%s'),
         'nvme': ('-drive', 'if=none,id=disk,format=qcow2,file=%s', '-device', 'nvme,drive=disk,serial=disk,bootindex=0')}
#: A disc by its bus: what the bus itself is, and the device a disc is on it - its drive, its place.
DISCS = {'scsi': (('-device', 'virtio-scsi-pci'), 'scsi-cd,drive={0}'),
         'sata': ((), 'ide-cd,drive={0},bus=ide.{1}'),
         'usb': (('-device', 'qemu-xhci'), 'usb-storage,drive={0}')}
#: What makes an installer's disc the one a blank disk falls through to.
FALLS = ',bootindex=1'
#: A boot sector that asks a virtualisation how it returns from INT1 (0xF1), and says so at the serial port - T after
#: the instruction, as a processor does, its handler entered once; F at the instruction itself, the handler entered
#: again and again:
#:         cli; xor ax, ax; mov ds, ax; mov ss, ax; mov sp, 0x7c00
#:         mov word [4], handler; mov word [6], ax; xor cx, cx
#:         db 0xf1
#:         mov al, 'T'
#: tell:   mov dx, 0x3f8; out dx, al
#: still:  hlt; jmp still
#: handler: inc cx; cmp cx, 3; jb back; mov al, 'F'; jmp tell
#: back:   iret
PROBE = bytes.fromhex('fa31c08ed88ed0bc007cc70604001f7ca3060031c9f1b054baf803eef4ebfd4183f9037204b046ebefcf')
#: A boot sector's bytes and the two a BIOS boots one by; the bytes of the disk the probe is on, the least SeaBIOS
#: boots; the probe's disk and what it said, in a run's folder; the longest its answer is waited for, s.
SECTOR, BOOTED, PROBE_B, PROBED, TOLD, PROBE_S = 512, b'\x55\xaa', 1 << 20, 'probe.img', 'probe.said', 20.0
#: The processors a guest leaves the machine where none are told.
LEFT = 0
#: What UEFI firmware says at its console as it starts what it boots: where the disk is blank, an installer's disc,
#: which then asks for a key - on the screen alone, for five seconds - before it goes on; where the installer has
#: made the disk the machine's own, a partition of it (OWN, the start's path), which asks for none. The key that
#: answers, how many times it is given and how far apart, s: the question's whole time, as the disc's own start is
#: not told. The bytes of the console kept to find the firmware's words in; how often the console and the monitor
#: are asked, s, and the longest waited for either's answer, s.
ASKS, OWN, PRESSED, TIMES, APART_S = b'BdsDxe: starting Boot', b'HD(', b'\r', 12, 0.5
HEARD, POLL_S, ANSWER_S = 1 << 12, 0.2, 30.0


def virtualised(row):
    """Whether this machine runs the guest `row` on its own virtualisation."""
    return platform.machine() == row.machine and os.access(KVM, os.R_OK | os.W_OK)


def _own(row, image, console):
    """QEMU's words for what the guest `row` on the disk `image` has beside its disk: its console, written to
    `console` - a socket too under UEFI, where a key is given at it, with the firmware and its settings -, a screen
    where the machine has none of its own, and a monitor where an installer lays the machine: its screen says what
    its console does not."""
    beside = os.path.dirname(image)
    told = ['-display', 'none'] + ['-device', 'ramfb'] * (row.machine == ARM)
    if row.uefi:
        told += ['-chardev', 'socket,id=console,path=%s,server=on,wait=off,logfile=%s' % (os.path.join(beside, TYPED), console),
                 '-serial', 'chardev:console',
                 '-drive', 'if=pflash,format=raw,readonly=on,file=' + FIRMWARE[row.machine][0],
                 '-drive', 'if=pflash,format=raw,file=' + os.path.join(beside, SETTINGS)]
    else:
        told += ['-serial', 'file:' + console]
    if row.seeded == ANSWER:
        told += ['-qmp', 'unix:%s,server=on,wait=off' % os.path.join(beside, MONITOR)]
    return told


def words(row, image, at, console, cores=0, discs=()):
    """QEMU's words for the guest `row` on the disk `image` and the discs `discs` - the first an installer's, where
    one lays the machine -, its ssh at this machine's port `at`, its console written to `console`; `cores` its
    processors, the machine's where 0."""
    bus, device = DISCS[row.disc]
    told = []
    for place, path in enumerate(discs):
        told += ['-drive', 'if=none,id=disc%d,format=raw,readonly=on,media=cdrom,file=%s' % (place, path)]
    told += bus if discs else ()
    for place in range(len(discs)):
        told += ['-device', device.format('disc%d' % place, place) + FALLS * (place == 0 and row.seeded == ANSWER)]
    disk = [word % image if '%s' in word else word for word in DISKS[row.disk]]
    return [*MACHINES[row.machine], '-cpu', row.cpu, '-smp', str(cores or max(1, (os.cpu_count() or 1) - LEFT)),
            '-m', str(row.memory_mb), *_own(row, image, console), *disk, *told,
            '-netdev', 'user,id=net,hostfwd=tcp:%s:%d-:22' % (LOOPBACK, at), '-device', 'virtio-net-pci,netdev=net']


def disc(kept, label, said, files=()):
    """A disc made in the folder `kept` and labelled `label`, of the texts `said` - a name each - and the `files`
    beside them: what seeds a guest, read at its boot. The disc's path."""
    for name, text in said.items():
        with open(os.path.join(kept, name), 'w', encoding='utf-8', newline='\n') as f:
            f.write(text)
    path = os.path.join(kept, SEED)
    subprocess.run(['genisoimage', '-quiet', '-output', path, '-volid', label, '-joliet', '-rock',
                    *(os.path.join(kept, name) for name in said), *files], check=True)
    return path


def trapped(row, kept):
    """How this machine returns a guest of `row`'s kind from INT1, asked by PROBE on a disk in the folder `kept`:
    True after the instruction, as a processor does and QEMU's own emulation; False at the instruction itself, for
    ever; None where the probe said nothing in PROBE_S."""
    if row.emulated or row.machine != X86:
        return True
    disk, said = os.path.join(kept, PROBED), os.path.join(kept, TOLD)
    with open(disk, 'wb') as f:
        f.write(PROBE.ljust(SECTOR - len(BOOTED), b'\0') + BOOTED + bytes(PROBE_B - SECTOR))
    asks = [*MACHINES[row.machine], '-cpu', 'host', '-display', 'none', '-serial', 'file:' + said, '-nic', 'none',
            '-drive', 'if=none,id=disk,format=raw,file=' + disk, '-device', 'ide-hd,drive=disk,bootindex=0']
    with subprocess.Popen(asks, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL) as probe:
        end = time.monotonic() + PROBE_S
        while time.monotonic() < end and probe.poll() is None and not (os.path.exists(said) and os.path.getsize(said)):
            time.sleep(POLL_S)
        probe.kill()
    with open(said, 'rb') as f:
        answer = f.read(1)
    return {b'T': True, b'F': False}.get(answer)


def settled(row, image, of=None):
    """The firmware's settings of the guest `row` laid beside its disk `image`, a copy of the file `of` - a blank
    machine's, unless told a kept one's -, where its firmware keeps any: the settings' path, None where it keeps none."""
    if not row.uefi:
        return None
    return shutil.copyfile(of or FIRMWARE[row.machine][1], os.path.join(os.path.dirname(image), SETTINGS))


def _joined(path, end) -> socket.socket | None:
    """A socket joined to the one QEMU listens on at `path`, tried till the moment `end`: None where none came, and
    on Windows, which has no socket of the kind: a guest is run on a Linux machine."""
    while sys.platform != 'win32' and time.monotonic() < end:
        joined = socket.socket(socket.AF_UNIX)
        try:
            joined.settimeout(ANSWER_S)
            joined.connect(path)
            return joined
        except OSError:
            joined.close()
            time.sleep(POLL_S)
    return None


def started(console, end):
    """Whether the console says the firmware starts a disc (ASKS) before the moment `end`, read as it speaks to the
    start's line end: not where what it starts is a partition of the machine's own disk (OWN), a system laid there."""
    heard = b''
    console.settimeout(POLL_S)
    while time.monotonic() < end and b'\n' not in heard.partition(ASKS)[2]:
        try:
            said = console.recv(HEARD)
        except TimeoutError:
            continue
        if not said:
            break
        heard = (heard + said)[-HEARD:]
    return ASKS in heard and OWN not in heard.partition(ASKS)[2].split(b'\n')[0]


def pressed(row, image, seconds):
    """A key given at the console of the guest `row` on the disk `image` when its firmware first starts what it
    boots within `seconds`, by a thread that then lets the console go: an installer's disc under UEFI boots at a key
    alone, and a key given at a later start would begin the installer again over the machine it laid - none where the
    firmware first starts that machine, a half laid one booted again. The thread, None where the firmware asks none."""
    if not row.uefi:
        return None

    def watch():
        end = time.monotonic() + seconds
        console = _joined(os.path.join(os.path.dirname(image), TYPED), end)
        if console is not None:
            with console:
                for _time in range(TIMES * started(console, end)):
                    console.sendall(PRESSED)
                    time.sleep(APART_S)

    thread = threading.Thread(target=watch, name='guest-console', daemon=True)
    thread.start()
    return thread


def _took(spoken, ask):
    """Whether the monitor took `ask`: its answer, read past what it tells unasked."""
    spoken.write(json.dumps(ask) + '\n')
    spoken.flush()
    for line in spoken:
        answer = json.loads(line)
        if 'return' in answer or 'error' in answer:
            return 'return' in answer
    return False


def shot(image, into):
    """The screen of the guest on the disk `image` written to the file `into`, a PNG, by its monitor: whether it was."""
    monitor = _joined(os.path.join(os.path.dirname(image), MONITOR), time.monotonic() + ANSWER_S)
    if monitor is None:
        return False
    with monitor, monitor.makefile('rw', encoding='utf-8') as spoken:
        try:
            spoken.readline()                           # its greeting, before it takes a word
            return (_took(spoken, {'execute': 'qmp_capabilities'}) and _took(spoken, {
                'execute': 'screendump', 'arguments': {'filename': into, 'format': 'png'}}) and os.path.exists(into))
        except (OSError, ValueError):
            return False
