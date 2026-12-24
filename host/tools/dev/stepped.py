"""A clock that steps on one system: time.monotonic or time.time on a supervisor's timed paths.

    python tools/dev/stepped.py          # every one in the folders and files held (FOLDERS, FILES, WALLED), a line each

time.monotonic and time.time step 15.6 ms on Windows before Python 3.13. The stand-in (`coaxial.simulated`) moves
its parts on by the wall's time between two looks, and a suite waits 10 ms between them, or 1 ms: both looks fell
within one step, the part moved by no time, and its check went red on a Windows runner some runs and not others -
a keepalive's edges (`simulated.power`), then the STO chain's charge pump (`simulated.sto`, two runs in sixteen on
arm64 Windows). The rig (`machine.rig`) timed its passes, waits, paced parts, cycles and battery by the same
clock: a 40 ms pass read 31 or 47 ms there. FuSa's watchdog held the robot's limb a round past its time on arm64
Windows by it (a7f30cd4b), and the same steps stood in the link's waits - the RTU gap, a reply's budget, the
broker's keepalive, the board's clock carried between its reads, the emulator's scale -, the native boards' pace,
the arming's wait and a bootloader's hand-over. time.perf_counter steps under a microsecond on every system and
measures the same interval; none of these reads another clock, and those that hand the wall on - a stamp, a file's
age - read time.time for it alone.
"""
import ast
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools import HOST  # noqa: E402

#: The folders held, from the repository's root: the stand-in's, the rig's, the link's, the acquisition's and the MCP
#: server's; the module whose clocks step, and those that do.
FOLDERS = ('host/coaxial/simulated/', 'host/machine/rig/', 'host/coaxial/comm/', 'host/coaxial/acquire/',
           'host/coaxial_mcp/')
MODULE, CLOCKS = 'time', ('monotonic', 'time')
#: The files beside them a supervisor, a lease, a deadman, a link's silence, a reply's budget or a board's pace rests on
#: time in, by name: FuSa's watchdog and the FuSta link, the robot's and the quad's boards on Renode and their first
#: state's wait, the STO's chip, the native boards, Renode's start, scale and console, the gates' arming, a drive's
#: moments, a sensor's settling, a bootloader's hand-over and a loop's identification.
FILES = ('host/machine/process/fusa_bridge.py', 'host/machine/process/fusta_net.py',
         'host/machine/process/fusta_client.py', 'host/machine/process/fusta_wire.py', 'host/machine/process/apart.py',
         'host/terminal/boards.py', 'host/terminal/views/quad/emulated.py', 'host/terminal/views/quad/flying.py',
         'host/terminal/views/quad/page.py', 'host/terminal/ui/sto.py', 'host/tools/cores/native.py',
         'host/tools/cores/protocol_native.py', 'host/tools/cores/native_trace.py', 'host/tools/emu/emu_monitor.py',
         'host/tools/emu/protocol_frames.py', 'host/tools/emu/protocol_emulator.py', 'host/tools/emu/probes.py',
         'host/coaxial/devices/gates.py', 'host/coaxial/devices/gate_drivers.py', 'host/coaxial/devices/drive.py',
         'host/coaxial/devices/sensor.py', 'host/coaxial/devices/boot.py', 'host/coaxial/control/identify.py')
#: Held files that hand the wall on - the board's clock's stamp (`HostClock.now`), NTP's offset, a Renode run's file's
#: age -: held from time.monotonic alone.
WALLED = ('host/coaxial/comm/hostclock.py', 'host/coaxial/acquire/clock.py', 'host/tools/emu/warm.py')


def held(path):
    """The clocks `path` (from the repository's root) is held from: none outside FOLDERS, FILES and WALLED."""
    path = path.replace(os.sep, '/')
    if path in WALLED:
        return ('monotonic',)
    return CLOCKS if path.startswith(FOLDERS) or path in FILES else ()


def found(path, text):
    """[(path, line, clock)] of each clock `path` is held from (`held`) read or bound as `time.<clock>` in Python
    `text`, and each imported from time there; none for a path held from none, a file that is not Python or a text
    that does not parse."""
    clocks = held(path)
    if not (clocks and path.endswith('.py')):
        return []
    try:
        tree = ast.parse(text)
    except SyntaxError:
        return []
    read = [(node.lineno, node.attr) for node in ast.walk(tree) if isinstance(node, ast.Attribute)
            and node.attr in clocks and isinstance(node.value, ast.Name) and node.value.id == MODULE]
    brought = [(node.lineno, alias.name) for node in ast.walk(tree)
               if isinstance(node, ast.ImportFrom) and node.module == MODULE
               for alias in node.names if alias.name in clocks]
    return sorted({(path, line, clock) for line, clock in read + brought})


def paths(root):
    """Every held Python file under `root` (the repository's), from it: FOLDERS' walked, FILES' and WALLED's."""
    walks = (os.walk(os.path.join(root, *folder.strip('/').split('/'))) for folder in FOLDERS)
    walked = [os.path.relpath(os.path.join(folder, name), root).replace(os.sep, '/')
              for folder, _folders, files in (step for walk in walks for step in walk)
              for name in sorted(files) if name.endswith('.py')]
    return sorted(set(walked) | set(FILES) | set(WALLED))


def main():
    root, hits = os.path.dirname(HOST), []
    for path in paths(root):
        with open(os.path.join(root, *path.split('/')), encoding='utf-8') as f:
            hits += found(path, f.read())
    for hit in hits:
        print('%s:%d time.%s' % hit)
    return 1 if hits else 0


if __name__ == '__main__':
    sys.exit(main())
