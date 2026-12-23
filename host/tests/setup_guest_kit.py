"""A guest's rows, QEMU's words, its installer's answer and its ways, held where no guest is booted."""
import argparse
import calendar
import hashlib
import os
import pathlib
import re
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from tools import REPO
from tools.dev import fresh_machines, guest, guest_desk, guest_kept, guest_qemu, guest_rows, guest_ways, guest_windows, linux
from tools.dev.guest_rows import ANSWER, ARM, CLOUD, GUESTS, X86
from tools.dev.job_limit import bounded
from tools.setup import system

#: An answer file's own namespace, and a moment a console is given to speak in, s - by hand, in a relay's job what is
#: left of its limit (`job_limit.bounded`); a console that has said all it says ends its words.
UNATTEND, SPOKEN_S = '{urn:schemas-microsoft-com:unattend}', 2.0
#: A run's arguments as its steps read them: the gate's part, the tree's one submodule.
ASKED = argparse.Namespace(suites=None, seed=7, links='0123abc electronic_simulations\n')


def test_a_guest_is_a_row_whole(report):
    """`guest_rows.GUESTS`: each row's system has its ways and its run, its processor its QEMU, its image and all
    beside it an address and a sum; an evaluation tells its days where the table stands; no image is in the tree."""
    whole = {name: bool(row.system in guest_ways.WAYS and name in guest_ways.RUNS and row.machine in guest_qemu.MACHINES
                        and row.disk in guest_qemu.DISKS and row.disc in guest_qemu.DISCS and row.seeded in (CLOUD, ANSWER))
             for name, row in GUESTS.items()}
    report.check('every row names ways, a run, a machine and buses there are', all(whole.values()), whole)
    fetched = [(row.image, row.sha256) for row in GUESTS.values()] + [
        (one.url, one.sha256) for row in GUESTS.values() for one in row.beside]
    report.check('every image and every file beside one: a secure address, a sha256',
                 all(url.startswith('https://') and re.fullmatch('[0-9a-f]{64}', digest) for url, digest in fetched), fetched)
    report.check("a guest of the machine's own processor is never emulated, another's always",
                 {(row.machine, row.emulated) for row in GUESTS.values()} == {(X86, False), (ARM, True)})
    asked = {name for name, row in GUESTS.items() if row.seeded == ANSWER}
    report.check("each installer's row has its edition and is UEFI's; a ready image's row neither",
                 asked == set(guest_windows.EDITIONS) and all(row.uefi == (name in asked) for name, row in GUESTS.items()), asked)
    with open(guest_rows.__file__, encoding='utf-8') as f:
        text = f.read()
    report.check('an evaluation tells its days, and the table says what it is',
                 all((row.days > 0) == ('microsoft' in row.image) for row in GUESTS.values())
                 and re.search(r"evaluation images, for test alone.*\n.*180 days.*\n?.*90", text) is not None)
    report.check("the Server, a runner's twin, has a runner's processors and memory on the desk",
                 GUESTS['windows'].memory_mb == int(linux.MEMORY.rstrip('g')) << 10 and guest_desk.CORES == linux.PROCESSORS,
                 (GUESTS['windows'].memory_mb, linux.MEMORY, guest_desk.CORES))
    kept = subprocess.run(['git', 'ls-files', '*.iso', '*.qcow2', '*.vhdx', '*.wim'], cwd=REPO, capture_output=True,
                          text=True, check=False).stdout.split()
    report.check('nothing of an image is in the tree', not kept, kept)


def test_a_guest_s_words_follow_its_row(report):
    """`guest_qemu.words`: FreeBSD's as its measured runs had them; Windows' under UEFI, its disk tried first and its
    installer's disc fallen through to; arm64's emulated, shown no virtualisation."""
    at = os.path.join('kept', 'disk.qcow2')
    told = guest_qemu.words(GUESTS['freebsd'], at, 2222, 'console.log', 4, ('seed.iso',))
    report.check("FreeBSD: the machine's virtualisation, virtio's disk, its seed a SCSI disc, the BIOS QEMU carries", told == [
        'qemu-system-x86_64', '-machine', 'q35', '-accel', 'kvm', '-cpu', 'host', '-smp', '4', '-m', '8192',
        '-display', 'none', '-serial', 'file:console.log', '-drive', 'if=virtio,format=qcow2,file=' + at,
        '-drive', 'if=none,id=disc0,format=raw,readonly=on,media=cdrom,file=seed.iso', '-device', 'virtio-scsi-pci',
        '-device', 'scsi-cd,drive=disc0', '-netdev', 'user,id=net,hostfwd=tcp:%s:2222-:22' % guest_qemu.LOOPBACK,
        '-device', 'virtio-net-pci,netdev=net'], told)
    server = ' '.join(guest_qemu.words(GUESTS['windows'], at, 2222, 'console.log', 4, ('installer.iso', 'drivers.iso', 'seed.iso')))
    report.check('Windows Server: on the virtualisation, by UEFI with settings of its own, a monitor for its screen',
                 '-accel kvm' in server and guest_qemu.FIRMWARE[X86][0] in server and guest_qemu.SETTINGS in server
                 and '-qmp unix:' in server and 'logfile=console.log' in server, server)
    report.check("its disk is tried first, its installer's disc fallen through to, no other disc booted",
                 'nvme,drive=disk,serial=disk,bootindex=0' in server and 'ide-cd,drive=disc0,bus=ide.0,bootindex=1' in server
                 and server.count('bootindex') == 2 and 'ide-cd,drive=disc2,bus=ide.2 ' in server, server)
    arm = ' '.join(guest_qemu.words(GUESTS['windows-arm64'], at, 2222, 'console.log', 4, ('installer.iso',)))
    report.check('Windows on Arm: emulated, a thread a processor, a Neoverse N2, its discs on USB, a screen of its own',
                 'qemu-system-aarch64' in arm and 'tcg,thread=multi' in arm and 'kvm' not in arm and '-cpu neoverse-n2' in arm
                 and 'usb-storage,drive=disc0,bootindex=1' in arm and 'ramfb' in arm and guest_qemu.FIRMWARE[ARM][0] in arm, arm)
    leaf = guest_qemu.words(GUESTS['windows'], at, 2222, 'console.log', 4)
    report.check('a leaf of a laid machine is booted with no disc', not [word for word in leaf if 'cdrom' in word], leaf)
    report.check("what a manager lays: UEFI's firmware for the Server, the arm64 QEMU and its firmware where emulated",
                 guest.needs(GUESTS['freebsd']) == system.GUEST and guest.needs(GUESTS['windows']) == system.GUEST + system.UEFI
                 and guest.needs(GUESTS['windows-arm64']) == system.EMULATED and 'qemu-system-arm' in system.EMULATED)


def test_a_key_is_given_as_the_firmware_starts_a_disc(report):
    """`guest_qemu.started`: the firmware's own word of a start is what a key answers; its other words, and its
    offer of a menu at any key, are not."""
    def heard(said):
        ours, theirs = socket.socketpair()
        with ours, theirs:
            theirs.sendall(said)
            theirs.shutdown(socket.SHUT_WR)
            return guest_qemu.started(ours, time.monotonic() + bounded(SPOKEN_S))
    report.check('a disc started is answered', heard(
        b'BdsDxe: failed to load Boot0003 "UEFI QEMU NVMe Ctrl" : Not Found\r\nBdsDxe: loading Boot0002 "UEFI QEMU DVD-ROM"\r\n'
        b'BdsDxe: starting Boot0002 "UEFI QEMU DVD-ROM QM00001 "\r\n'))
    report.check('a disk that failed, and the menu offered at any key, are not', not heard(
        b'BdsDxe: failed to load Boot0003: Not Found\r\nBdsDxe: Press any key to enter the Boot Manager Menu.\r\n'))
    report.check("Windows on Arm's installer, a disc on the USB bus, is answered", heard(
        b'BdsDxe: starting Boot0002 "UEFI QEMU QEMU USB HARDDRIVE 1-0000:00:02.0-1" from PciRoot(0x0)/Pci(0x2,0x0)/USB(0x0,0x0)\r\n'))
    report.check("the system laid on the machine's own disk, a half laid one booted again, is given no key", not heard(
        b'BdsDxe: starting Boot0005 "Windows Boot Manager" from HD(1,GPT,4F50EDCC-63DE-437B-85BB-D59DFEDF19A3,0x800,'
        b'0x82000)/\\EFI\\Microsoft\\Boot\\bootmgfw.efi\r\n'))
    report.check('a guest of the BIOS is given no key', guest_qemu.pressed(GUESTS['freebsd'], 'disk.qcow2', SPOKEN_S) is None)
    probe = guest_qemu.PROBE
    report.check("the probe of a virtualisation: one INT1, its handler's place in vector 1, T told after it and F from "
                 "the handler, a sector's room", probe.count(b'\xf1') == 1 and probe.endswith(b'\xcf')
                 and probe[probe.index(b'\xc7\x06\x04\x00') + 4:][:2] == (0x7c00 + probe.index(b'\x41\x83\xf9')).to_bytes(2, 'little')
                 and probe.index(b'\xb0T') < probe.index(b'\xb0F') and len(probe) < guest_qemu.SECTOR, probe.hex())
    report.check("an emulated guest's processor is QEMU's own: not asked", guest_qemu.trapped(GUESTS['windows-arm64'], '.') is True)


def test_an_installer_is_answered_whole(report):
    """`guest_windows.answer`, `script`, `defined`: the three passes, the row's processor and edition, the disk as
    UEFI boots it; the first sign-in's script takes the row's driver and starts ssh last; a machine is kept under
    all that lays it but its password."""
    for name in guest_windows.EDITIONS:
        row = GUESTS[name]
        root = ET.fromstring(guest_windows.answer(name, row, 'Aa1-word').encode('utf-8'))
        passes = [settings.get('pass') for settings in root]
        held = {part.get('processorArchitecture') for part in root.iter(UNATTEND + 'component')}
        report.check("%s: the installer's pass, the machine's, the first sign-in's, each part the row's processor's" % name,
                     passes == ['windowsPE', 'specialize', 'oobeSystem'] and held == {guest_windows.ARCHITECTURES[row.machine]},
                     (passes, held))
        text = {leaf.tag.replace(UNATTEND, ''): (leaf.text or '') for leaf in root.iter() if not len(leaf)}
        kinds = [made.findtext(UNATTEND + 'Type') for made in root.iter(UNATTEND + 'CreatePartition')]
        report.check('%s: its edition by its index, on the third of the partitions UEFI asks for' % name,
                     root.findtext('.//%sMetaData/%sValue' % (UNATTEND, UNATTEND)) == str(guest_windows.EDITIONS[name][0])
                     and kinds == ['EFI', 'MSR', 'Primary']
                     and root.findtext('.//%sInstallTo/%sPartitionID' % (UNATTEND, UNATTEND)) == '3', kinds)
        report.check('%s: who signs in is signed in at each boot, and runs the seed\'s script once' % name,
                     text['Username'] == row.who and guest_windows.FIRST in text['CommandLine'] and text['PlainText'] == 'true')
        said = guest_windows.script(name, row)
        report.check("%s: the script takes the row's driver and this run's key, and starts ssh last" % name,
                     guest_windows.EDITIONS[name][1] in said and guest_windows.PUBLIC in said
                     and said.rstrip().splitlines()[-2:] == ['Start-Service sshd', "Say 'ssh on'"], said[-80:])
        report.check("%s: the kernel's debugging is switched on where the machine's virtualisation runs the guest" % name,
                     ('bcdedit /debug on' in said) == (not row.emulated), row.emulated)
        other = row._replace(room_gb=row.room_gb + 1)
        report.check('%s: kept under all that lays it, the password none of it' % name,
                     guest_windows.defined(name, row) == guest_windows.defined(name, row) != guest_windows.defined(name, other)
                     and 'Aa1-word' not in guest_windows.answer(name, row, ''))


def test_a_licence_is_read_from_the_guest(report):
    """`guest_windows.lasts`, `licensed`: a Windows guest's licence read in its own words, and a run it does not
    outlast refused; a system that tells of none is not asked."""
    now = calendar.timegm((2026, 12, 23, 12, 0, 0, 0, 0, 0))
    told = 'Windows(R), IoTEnterpriseSEval edition:\r\n    Timebased activation will expire 3/23/2027 9:59:47 AM\r\n'
    left = guest_windows.lasts(told, now)
    report.check("an evaluation's end, as the guest's slmgr said it, UTC", left is not None and 89 * 86400 < left < 90 * 86400, left)
    report.check('a licence with no end has none; one ended, or its words not read, is ended',
                 guest_windows.lasts('The machine is permanently activated.', now) is None
                 and guest_windows.lasts('Windows is in Notification mode', now) == 0 and guest_windows.lasts('', now) == 0)

    def says(words):
        return lambda _reach, command, **_how: subprocess.CompletedProcess(command, 0, words.encode())
    windows = guest.Reach(guest_ways.WAYS['windows'], 'Administrator', 'key', 22, 1)
    unix = guest.Reach(guest_ways.WAYS['freebsd'], 'root', 'key', 22, 1)
    report.check('a run its licence does not outlast is refused, one it does is run, a Unix not asked',
                 not guest_windows.licensed('windows', windows, says(told), 30, 91 * 86400)
                 and guest_windows.licensed('windows', windows, says(told), 30, 3600)
                 and guest_windows.licensed('freebsd', unix, None, 30, 3600))


def test_each_system_is_driven_its_own_way(report):
    """`guest_ways`: a Unix asked as its root, a Windows as its Administrator; each row's run, a command a sign-in."""
    unix, windows = guest_ways.WAYS['freebsd'], guest_ways.WAYS['windows']
    report.check("a Unix command is its root's, a quote in it kept", unix.run("echo 'a b'") == "su -l root -c 'echo '\\''a b'\\'''"
                 and windows.run('ver') == 'ver')
    report.check('each makes a folder and reads a tar into it, in its own shell', unix.unpacks.format(to='/work') ==
                 'mkdir -p /work && tar -xof - -C /work' and windows.unpacks.format(to='C:\\work') ==
                 '(if not exist C:\\work mkdir C:\\work) && tar -xf - -C C:\\work')
    free = guest_ways.steps('freebsd', GUESTS['freebsd'], ASKED)
    report.check("FreeBSD's run: what a person's has by pkg, then the new machine's, told by setup's own words", len(free) == 1
                 and free[0][0].startswith(guest_ways.PACKAGES + ' && env COAXIAL_ISA=avx2 python3.14 -X utf8 host/tools/dev/fresh.py')
                 and free[0][1] == '/work/.cache/setup/install.log', free)
    server = guest_ways.steps('windows', GUESTS['windows'], ASKED)
    laid = [os.path.basename(url) for url, _digest in guest_ways.laid('windows', GUESTS['windows'])]
    report.check("Windows Server's: git and setup's own python sent in, laid in turn", len(laid) == 2 and laid[0] in server[0][0]
                 and '/VERYSILENT' in server[0][0] and laid[1] in server[1][0] and laid[1].endswith('embed-amd64.zip'), (laid, server[:2]))
    report.check('the tree made a repository, its submodule a link in the index',
                 'git update-index --add --cacheinfo 160000,0123abc,electronic_simulations' in server[2][0]
                 and server[2][0].index('add -A') < server[2][0].index('update-index') < server[2][0].index('commit'), server[2][0])
    report.check("then the new machine's run, told by setup's words, and one part of the gate's Windows rows",
                 'host\\tools\\dev\\fresh.py' in server[3][0] and server[3][1] == 'C:\\work\\.cache\\setup\\install.log'
                 and 'run_tests.py --offline --on windows --seed 7 --part 1/2; exit $LASTEXITCODE' in server[4][0], server[3:])
    other = guest_ways.steps('windows', GUESTS['windows'], argparse.Namespace(suites='--offline --file x', seed=7, links=''))
    report.check("the relay's words told whole replace that part", 'run_tests.py --offline --file x; exit' in other[4][0], other[4])
    arm = guest_ways.steps('windows-arm64', GUESTS['windows-arm64'], ASKED)
    report.check("Windows on Arm's: the arm64 Python laid and asked who it is, no suite", 'arm64.exe /quiet' in arm[0][0]
                 and arm[-1][0].startswith('python --version') and not [step for step, _says in arm if 'run_tests' in step], arm)


def test_what_is_fetched_is_held_to_its_sum(report):
    """`guest_kept.held`, `laid`: a file is fetched where it is not there, taken where its sum holds, refused where it
    does not; an installer's machine is kept whole by what defines it, and the one a change left behind goes."""
    with tempfile.TemporaryDirectory() as top:
        source, folder = os.path.join(top, 'image.iso'), os.path.join(top, 'kept')
        with open(source, 'wb') as f:
            f.write(b'an image' * 4096)
        with open(source, 'rb') as f:
            digest = hashlib.sha256(f.read()).hexdigest()
        url = pathlib.Path(source).as_uri()
        path = guest_kept.held(url, digest, folder)
        report.check('fetched into the folder kept for images', os.path.dirname(path) == folder and os.path.getsize(path) == 8 * 4096)
        os.remove(source)
        report.check('taken where it is there and its sum holds, its source gone', guest_kept.held(url, digest, folder) == path)
        try:
            guest_kept.held(url, '0' * 64, folder)
            refused = False
        except OSError:
            refused = True
        report.check('one whose sum does not hold is not taken as it is', refused)
        for digest in ('a' * 64, 'b' * 64):
            with open(os.path.join(top, guest_kept.DISK), 'wb'):
                pass
            whole = guest_kept.laid(top, folder, 'windows', digest, (guest_kept.DISK, guest_kept.KEY))
        other = guest_kept.laid(top, folder, 'windows-arm64', 'c' * 64, ())
        ready = os.path.join(top, 'ready')
        with open(os.path.join(top, 'settings.fd'), 'wb'), open(os.path.join(top, guest_kept.KEY), 'wb'), open(
                os.path.join(top, guest_kept.KEY + guest_kept.PUBLIC), 'wb'), open(os.path.join(top, 'run.qcow2'), 'wb'):
            pass
        guest_kept.kept(ready, os.path.join(top, 'run.qcow2'), os.path.join(top, guest_kept.KEY), False)
        report.check("a machine that ran whole is kept with its key's copy and its firmware's settings, the key left where it was",
                     sorted(os.listdir(ready)) == sorted([guest_kept.DISK, guest_kept.KEY, guest_kept.KEY + guest_kept.PUBLIC, 'settings.fd'])
                     and os.path.exists(os.path.join(top, guest_kept.KEY)), os.listdir(ready))
        report.check("a machine is kept under its guest's name and what defines it, the one before of that guest gone",
                     sorted(name for name in os.listdir(folder) if name.startswith('base-')) == sorted([
                         os.path.basename(whole), os.path.basename(other)]) and whole == guest_kept.base(folder, 'windows', 'b' * 64)
                     and os.path.exists(os.path.join(whole, guest_kept.DISK)), os.listdir(folder))
        half = guest_kept.base(folder, 'windows-arm64', 'd' * 64) + guest_kept.HALF
        os.makedirs(half)
        for name in (guest_kept.DISK, guest_kept.KEY, guest_kept.KEY + guest_kept.PUBLIC, 'autounattend.xml'):
            with open(os.path.join(half, name), 'wb'):
                pass
        report.check('a half laid machine with no seed made is laid anew', not guest.halved(half))
        with open(os.path.join(half, guest_qemu.SEED), 'wb'):
            pass
        report.check('one with its disk, its key and its seed is booted again', guest.halved(half))
        again = guest_kept.laid(half, folder, 'windows-arm64', 'd' * 64, (guest_kept.DISK, guest_kept.KEY, guest_kept.KEY + guest_kept.PUBLIC))
        report.check("a machine laid in its half is renamed whole, its seed and its answer gone, that guest's other "
                     "machine gone and another guest's kept", sorted(os.listdir(again)) == sorted([
                         guest_kept.DISK, guest_kept.KEY, guest_kept.KEY + guest_kept.PUBLIC]) and not os.path.exists(half)
                     and not os.path.exists(other) and os.path.isdir(whole), os.listdir(folder))


def test_the_desk_books_a_guest_and_runs_it_as_a_runner_does(report):
    """`guest_desk.words`: the runner's entry in a container named for its guest, the engine's virtualisation
    shown where the guest runs on it; no Windows guest is a machine of CI's, and none emulated."""
    server, arm = (guest_desk.words(name, [name], 4242) for name in ('windows', 'windows-arm64'))
    report.check("the Server is shown the engine's virtualisation, the emulated guest none",
                 server[server.index('--device') + 1] == guest_qemu.KVM and '--device' not in arm)
    report.check("each in a container of its guest's name, labelled as the ledger removes a relay's",
                 server[server.index('--name') + 1] == 'coaxial-guest-windows' and 'coaxial.relay=4242' in server
                 and arm[arm.index('--name') + 1] == 'coaxial-guest-windows-arm64')
    report.check("guest.py's own words handed on, its logs and what it built under the guest's name",
                 server[-2:] == ['guest', 'windows'] and '--logs /kept/logs/"$1" --built /kept/built/"$1"' in server[-3]
                 and '$(python3 /source/host/tools/dev/guest.py "$1" --needs)' in server[-3], server[-3])
    report.check("the tree's submodules as git's index holds them", re.fullmatch(r'[0-9a-f]{40} \S+(\n[0-9a-f]{40} \S+)*', guest_desk.links() or '0' * 40 + ' none'))
    guests = {told['guest'] for kind, told in fresh_machines.MACHINES.values() if kind == 'guests'}
    report.check('a guest of CI is a system GitHub has no runner of, never emulated: Windows is the desk\'s alone',
                 guests == {'freebsd'} and not any(GUESTS[name].emulated for name in guests), guests)
