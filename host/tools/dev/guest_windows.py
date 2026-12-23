"""A Windows guest's seed: the answer file its installer lays the machine by, its first sign-in.

    seeded = guest_windows.seed(kept, name, row, public, files)    # the disc tools/dev/guest.py lays the machine by
    key = guest_windows.defined(name, row)                         # what a laid machine is kept under

Microsoft makes no image that reads a cloud-init disc, so Windows is laid by its own installer, unattended: the
installer finds ANSWERED at the root of a disc and by it wipes the disk, lays the edition EDITIONS names, signs the
Administrator in and runs FIRST there once - the network card's driver from the drivers' disc, an ssh server (its own
on a Server; OpenSSH's from the seed where the system has none), this run's key as an administrator's, the port open,
the updates and the scanner that would take the machine's hours left off as on a runner, the evaluation activated -
asked again while Windows' own activation is under way, its end told -, the kernel's own debugging switched on with
no port to it where the guest runs on the machine's virtualisation, and the ssh server last, so a guest that answers
is whole. The debugging is for what it leaves out:
Windows' kernel watches itself by a routine that probes AMD's erratum 361 with INT1, at a random minute of a boot in
about one of three, and a virtualisation nested in Hyper-V on AMD - a desk's container engine, measured by the same
instruction in a FreeBSD guest - returns from INT1 to the instruction itself, for ever: every processor of the guest
then stands still. A kernel booted for debugging does not start that watch. The installer's own boot has it. What it does is told at the guest's console. The
Administrator's password is made anew for each machine laid and kept nowhere: the key signs in. Standard library alone.
"""
import calendar
import hashlib
import re
import secrets
import subprocess
import sys
import time

from tools.dev import guest_qemu
from tools.dev.guest_rows import ARM, X86

#: The answer file as an installer looks for it at a disc's root, the first sign-in's script and the public key
#: beside it; the seed's label.
ANSWERED, FIRST, PUBLIC, LABEL = 'autounattend.xml', 'first.ps1', 'key.pub', 'seed'
#: A guest by its name: which image of its installer's is laid, by its index there - the Server's Datacenter with the
#: desktop, as a runner has; IoT Enterprise's one - and its network card's driver on the drivers' disc.
EDITIONS = {'windows': (4, 'NetKVM\\2k25\\amd64'), 'windows-arm64': (1, 'NetKVM\\w11\\ARM64')}
#: A processor as an answer file names it.
ARCHITECTURES = {X86: 'amd64', ARM: 'arm64'}
#: What Windows 11's installer is told not to ask of a machine: a virtual one has no TPM and no secure boot.
SPARED = ('BypassTPMCheck', 'BypassSecureBootCheck', 'BypassRAMCheck')
#: A sign-in each boot, for as long as a machine is kept; the characters a password must mix, before its random ones.
SIGNS, MIXED = 9999, 'Aa1-'
#: What is said before an installer is booted on a virtualisation that returns from INT1 to the instruction itself.
STILLS = ("guest: this machine's virtualisation returns a guest from INT1 to the instruction itself (guest_qemu.trapped): "
          "Windows' installer stands still where its kernel's watch probes by it, at a random minute of about one boot "
          "in three - laid again then. The machine laid boots for debugging, which leaves that watch out.")


def _made(order, kind, megabytes=0):
    """One partition made, the `order`-th: of `megabytes`, or the rest of the disk where 0."""
    size = '<Size>%d</Size>' % megabytes if megabytes else '<Extend>true</Extend>'
    return '<CreatePartition wcm:action="add"><Order>%d</Order><Type>%s</Type>%s</CreatePartition>' % (order, kind, size)


def _formatted(order, partition, form, label, more=''):
    """One partition formatted, the `order`-th change: `partition` as `form`, named `label`."""
    return ('<ModifyPartition wcm:action="add"><Order>%d</Order><PartitionID>%d</PartitionID><Format>%s</Format>'
            '<Label>%s</Label>%s</ModifyPartition>' % (order, partition, form, label, more))


#: The disk as UEFI boots it, which both rows boot by (tools/dev/guest_qemu.py): the three partitions it asks for -
#: its own, Microsoft's reserved one, Windows' -, how each is formatted, and the one Windows is laid on.
MADE = _made(1, 'EFI', 260) + _made(2, 'MSR', 16) + _made(3, 'Primary')
FORMATTED, WINDOWS = _formatted(1, 1, 'FAT32', 'System') + _formatted(2, 3, 'NTFS', 'Windows', '<Letter>C</Letter>'), 3
#: One command the installer runs before it looks at the machine.
RAN = '<RunSynchronousCommand wcm:action="add"><Order>%d</Order><Path>%s</Path></RunSynchronousCommand>'
SPARES = 'reg add HKLM\\SYSTEM\\Setup\\LabConfig /v %s /t REG_DWORD /d 1 /f'
#: The first sign-in's one command: the script, on whichever letter the seed's disc has.
SIGNED = ('cmd /c "for %d in (C D E F G H I J) do if exist %d:\\{0} '
          'powershell -NoProfile -ExecutionPolicy Bypass -File %d:\\{0}"').format(FIRST)
#: The answer file: the installer's pass, the machine's, the first sign-in's.
ANSWER = '''<?xml version="1.0" encoding="utf-8"?>
<unattend xmlns="urn:schemas-microsoft-com:unattend" xmlns:wcm="http://schemas.microsoft.com/WMIConfig/2002/State">
<settings pass="windowsPE">
<component name="Microsoft-Windows-International-Core-WinPE" {held}>
<SetupUILanguage><UILanguage>en-US</UILanguage></SetupUILanguage>
<InputLocale>en-US</InputLocale><SystemLocale>en-US</SystemLocale><UILanguage>en-US</UILanguage><UserLocale>en-US</UserLocale>
</component>
<component name="Microsoft-Windows-Setup" {held}>
<DynamicUpdate><Enable>false</Enable><WillShowUI>Never</WillShowUI></DynamicUpdate>
<RunSynchronous>{spared}</RunSynchronous>
<DiskConfiguration><WillShowUI>OnError</WillShowUI><Disk wcm:action="add"><DiskID>0</DiskID><WillWipeDisk>true</WillWipeDisk>
<CreatePartitions>{made}</CreatePartitions><ModifyPartitions>{formatted}</ModifyPartitions></Disk></DiskConfiguration>
<ImageInstall><OSImage><InstallFrom><MetaData wcm:action="add"><Key>/IMAGE/INDEX</Key><Value>{index}</Value></MetaData></InstallFrom>
<InstallTo><DiskID>0</DiskID><PartitionID>{partition}</PartitionID></InstallTo></OSImage></ImageInstall>
<UserData><AcceptEula>true</AcceptEula></UserData>
</component>
</settings>
<settings pass="specialize">
<component name="Microsoft-Windows-Shell-Setup" {held}><ComputerName>guest</ComputerName><TimeZone>UTC</TimeZone></component>
</settings>
<settings pass="oobeSystem">
<component name="Microsoft-Windows-International-Core" {held}>
<InputLocale>en-US</InputLocale><SystemLocale>en-US</SystemLocale><UILanguage>en-US</UILanguage><UserLocale>en-US</UserLocale>
</component>
<component name="Microsoft-Windows-Shell-Setup" {held}>
<OOBE><HideEULAPage>true</HideEULAPage><HideLocalAccountScreen>true</HideLocalAccountScreen>
<HideOEMRegistrationScreen>true</HideOEMRegistrationScreen><HideOnlineAccountScreens>true</HideOnlineAccountScreens>
<HideWirelessSetupInOOBE>true</HideWirelessSetupInOOBE><ProtectYourPC>3</ProtectYourPC></OOBE>
<UserAccounts><AdministratorPassword><Value>{password}</Value><PlainText>true</PlainText></AdministratorPassword></UserAccounts>
<AutoLogon><Enabled>true</Enabled><Username>{who}</Username><LogonCount>{signs}</LogonCount>
<Password><Value>{password}</Value><PlainText>true</PlainText></Password></AutoLogon>
<FirstLogonCommands><SynchronousCommand wcm:action="add"><Order>1</Order><CommandLine>{signed}</CommandLine>
</SynchronousCommand></FirstLogonCommands>
</component>
</settings>
</unattend>
'''
HELD = 'processorArchitecture="%s" publicKeyToken="31bf3856ad364e35" language="neutral" versionScope="nonSxS"'
#: What switches the kernel's own debugging on, no port to it: a guest on the machine's virtualisation alone - an
#: emulated one's processor is QEMU's own, and returns from INT1 as a processor does.
UNWATCHED = 'bcdedit /debug on | Out-Null\nbcdedit /dbgsettings local | Out-Null\n'
#: The first sign-in: each step told at the console, the ssh server started last.
SCRIPT = r'''$ErrorActionPreference = 'Continue'
$ProgressPreference = 'SilentlyContinue'
function Say($words) {
    try { $port = New-Object System.IO.Ports.SerialPort 'COM1'; $port.Open(); $port.WriteLine("guest: $words"); $port.Close() }
    catch { $null = $_ }
}
Say 'first sign-in'
foreach ($drive in (Get-PSDrive -PSProvider FileSystem)) {
    $driver = Join-Path $drive.Root '%(driver)s\netkvm.inf'
    if (Test-Path $driver) { pnputil /add-driver $driver /install | Out-Null; Say "network card's driver from $driver" }
}
if (-not (Get-Service sshd -ErrorAction SilentlyContinue)) {
    $packed = Get-ChildItem $PSScriptRoot -Filter 'OpenSSH-*.zip' | Select-Object -First 1
    Expand-Archive $packed.FullName $env:ProgramFiles -Force
    $laid = Get-ChildItem $env:ProgramFiles -Directory -Filter 'OpenSSH-*' | Select-Object -First 1
    & (Join-Path $laid.FullName 'install-sshd.ps1') | Out-Null
    Say "ssh server laid from $($packed.Name)"
}
New-Item -ItemType Directory -Force (Join-Path $env:ProgramData 'ssh') | Out-Null
$keys = Join-Path $env:ProgramData 'ssh\administrators_authorized_keys'
Copy-Item (Join-Path $PSScriptRoot '%(public)s') $keys -Force
icacls $keys /inheritance:r /grant '*S-1-5-32-544:F' /grant '*S-1-5-18:F' | Out-Null
netsh advfirewall firewall add rule name=sshd dir=in action=allow protocol=TCP localport=22 | Out-Null
reg add 'HKLM\SOFTWARE\Policies\Microsoft\Windows\WindowsUpdate\AU' /v NoAutoUpdate /t REG_DWORD /d 1 /f | Out-Null
reg add 'HKLM\SOFTWARE\Microsoft\ServerManager' /v DoNotOpenServerManagerAtLogon /t REG_DWORD /d 1 /f | Out-Null
Set-MpPreference -DisableRealtimeMonitoring $true -ErrorAction SilentlyContinue
Add-MpPreference -ExclusionPath "$env:SystemDrive\" -ErrorAction SilentlyContinue
powercfg /hibernate off
powercfg /change standby-timeout-ac 0
powercfg /change monitor-timeout-ac 0
for ($asked = 0; $asked -lt 30 -and -not (Get-NetRoute -DestinationPrefix '0.0.0.0/0' -ErrorAction SilentlyContinue); $asked++) {
    Start-Sleep -Seconds 2
}
$licence = ''
for ($asked = 0; $asked -lt 6; $asked++) {
    $licence = (cscript //nologo "$env:SystemRoot\System32\slmgr.vbs" /ato) -join ' '
    if ($licence -notmatch 'Error') { break }
    Start-Sleep -Seconds 15
}
Say "licence: $licence"
Say ('licence: ' + ((cscript //nologo "$env:SystemRoot\System32\slmgr.vbs" /xpr) -join ' '))
%(unwatched)sSet-Service sshd -StartupType Automatic
Start-Service sshd
Say 'ssh on'
'''


def answer(name, row, password):
    """The answer file of the guest `name`, the row `row`: its Administrator signed in by `password`."""
    index, _driver = EDITIONS[name]
    spared = ''.join(RAN % (order, SPARES % what) for order, what in enumerate(SPARED, 1))
    return ANSWER.format(held=HELD % ARCHITECTURES[row.machine], spared=spared, made=MADE, formatted=FORMATTED,
                         index=index, partition=WINDOWS, who=row.who, password=password, signs=SIGNS, signed=SIGNED)


def script(name, row):
    """The first sign-in's script of the guest `name`, the row `row`."""
    return SCRIPT % {'driver': EDITIONS[name][1], 'public': PUBLIC, 'unwatched': UNWATCHED * (not row.emulated)}


def defined(name, row):
    """What a laid machine of the guest `name` is kept under: a digest of all that lays it - its image and what is
    fetched beside, its answer file but for the password, its first sign-in, its disk's size."""
    said = (row.sha256, *(one.sha256 for one in row.beside), answer(name, row, ''), script(name, row), str(row.room_gb))
    return hashlib.sha256('\n'.join(said).encode('utf-8')).hexdigest()


def seed(kept, name, row, public, files=()):
    """The seed disc in the folder `kept` by which the installer of the guest `name` lays its machine and the first
    sign-in takes the key `public`, with the `files` its row puts there beside: its path."""
    password = MIXED + secrets.token_urlsafe()
    said = {ANSWERED: answer(name, row, password), FIRST: script(name, row), PUBLIC: public + '\n'}
    return guest_qemu.disc(kept, LABEL, said, files)


#: What slmgr /xpr says of a licence, in the answer file's English and its clock's UTC: the moment one with an end
#: ends - an evaluation's, a grace period's -, and the words of one with none.
ENDS, ENDLESS = re.compile(r'(?:will expire|ends)\s+(\d{1,2}/\d{1,2}/\d{4} \d{1,2}:\d{2}:\d{2} [AP]M)'), 'permanently activated'


def lasts(said, now):
    """The seconds the licence a Windows guest told of in `said` (slmgr /xpr's words) lasts past the moment `now`, s
    since the epoch: None where it has no end; 0 where it has ended, or its words are not read."""
    if ENDLESS in said:
        return None
    found = ENDS.search(said)
    return 0 if found is None else max(0, calendar.timegm(time.strptime(found.group(1), '%m/%d/%Y %I:%M:%S %p')) - now)


def licensed(name, reach, asked, seconds, needed):
    """Whether the licence of the guest `name` (`reach`, asked by `asked` within `seconds`) lasts the `needed` s a run
    and its hold may take, by the guest's own words (Ways.licence) - said where it does not: a machine past its
    evaluation shuts down hourly and would hand back half run suites. A system that tells of none has no end."""
    if not reach.ways.licence:
        return True
    try:
        said = asked(reach, reach.ways.run(reach.ways.licence), stdin=subprocess.DEVNULL, capture_output=True,
                     timeout=seconds).stdout.decode('utf-8', 'replace')
    except subprocess.TimeoutExpired:
        said = ''
    left = lasts(said, time.time())
    if left is None or left > needed:
        return True
    print('guest: %s not run - its licence lasts %d s, the run and its hold may take %d: %s' % (
        name, left, needed, ' '.join(said.split()) or 'its words not read'), file=sys.stderr)
    return False
