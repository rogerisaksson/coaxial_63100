#!/usr/bin/env python3
"""A fresh Ubuntu: setup.sh from nothing, its C built warning-free, the terminal read by xterm.js.

    python -X utf8 tools/dev/linux_fresh.py              # the tree as it stands, in IMAGE
    python -X utf8 tools/dev/linux_fresh.py --keep       # the container left standing, its name said

What a Linux machine with nothing on it but its distribution makes of the tree: the tree as it stands (committed
or not, `linux_image.tree`) in a container of IMAGE, then STEPS, each judged. setup.sh --yes --firmware --warm
builds every host core (none warned, none missing) and the firmware's images (BUILD ok, 0 warnings); setup.sh
--check finds nothing outstanding; the cores' own suites (SUITES) pass on the distribution's compiler; and the
terminal, run on a pseudo-terminal of SIZE resized to RESIZED midway, is read by xterm.js (XTERM, headless): the
kitty keyboard protocol pushed and popped, focus reports asked, every frame a synchronized update, the alternate
screen left, its last frame drawn to the new size's last row and column with no replacement character. The
container's processors are booked in the machine's ledger as linux.py's are; each step's words go to a folder
of logs, its path said.
"""
import argparse
import glob
import io
import json
import os
import re
import sys
import tarfile
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev.suites_named import COMPILED, LIBM, QUICK, VIEWS_PLANE

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
#: The distribution, as a new machine has it; the xterm.js a terminal of VS Code's draws with, headless.
IMAGE, XTERM = 'ubuntu:26.04', '@xterm/headless@6.0.0'
#: The container's tree and its logical processors at least, whole cores booked as linux.py's are.
WORK, CORES = '/work', 8
#: The terminal's window as opened, then as dragged smaller midway; its frames, a run; how long it may take and
#: how often its side is looked at, s.
SIZE, RESIZED, FRAMES, PTY_S, POLL_S = (150, 44), (120, 36), 60, 600, 0.1
#: A frame's synchronized update (DEC 2026), as the terminal begins each.
SYNC = b'\x1b[?2026h'
#: The terminal's own script, from the tree's top; xterm.js' reader in the container; the screen as left, in the logs.
TERMINAL, READ_AT, SCREEN = './system_terminal.sh', '/opt/xterm/read.js', 'screen.txt'
#: The cores' own suites, then the host's C extensions' - the terminal's planes among them.
SUITES = tuple(sorted(os.path.basename(p) for p in glob.glob(os.path.join(ROOT, 'tests', 'test_*_core.py')))) + (
    QUICK, LIBM, VIEWS_PLANE, COMPILED)
#: Each step: its name and what bash runs in the tree.
STEPS = (
    ('setup', './setup.sh --yes --firmware --warm'),
    ('check', './setup.sh --check'),
    ('suites', '. ./env.sh && cd host && python -X utf8 tools/dev/run_tests.py --offline --bare '
               + ' '.join('--file ' + name for name in SUITES)),
    ('terminal', '. ./env.sh && cd host && python -X utf8 tools/dev/linux_fresh.py --pty /tmp/stream'),
    ('xterm.js', 'apt-get install -y -q nodejs npm && npm install -q --prefix /opt/xterm ' + XTERM),
    ('read', 'NODE_PATH=/opt/xterm/node_modules node /opt/xterm/read.js /tmp/stream.bin /tmp/stream.json'),
)
#: xterm.js reading the terminal's bytes: the window resized where the terminal's was, the screen as left.
READER = r"""
const { Terminal } = require('@xterm/headless');
const fs = require('fs');
const [path, told] = process.argv.slice(2);
const data = fs.readFileSync(path), meta = JSON.parse(fs.readFileSync(told, 'utf8'));
const s = data.toString('latin1'), left = s.lastIndexOf('\x1b[?1049l');
const shown = data.subarray(0, left > 0 ? left : data.length);
const at = meta.at === null ? shown.length : Math.min(meta.at, shown.length);
const term = new Terminal({ cols: meta.size[0], rows: meta.size[1], allowProposedApi: true });
term.write(shown.subarray(0, at), () => {
  term.resize(meta.resized[0], meta.resized[1]);
  term.write(shown.subarray(at), () => {
    const buf = term.buffer.active, lines = [], edge = [];
    for (let y = 0; y < term.rows; y++) {
      const line = buf.getLine(buf.viewportY + y);
      lines.push(line.translateToString(true));
      edge.push(line.getCell(term.cols - 1).getChars().trim() !== '');
    }
    console.log(JSON.stringify({
      kitty: s.includes('\x1b[>15u') && s.includes('\x1b[<u'), focus: s.includes('\x1b[?1004h'),
      frames: (s.match(/\x1b\[\?2026h/g) || []).length, left: left > 0, resized: meta.at !== null,
      rows: lines.filter(l => l.trim()).length, edge: edge.filter(Boolean).length,
      whole: !lines.some(l => l.includes('\ufffd')), exit: meta.exit, screen: lines }));
  });
});
"""


def ran(cmd):
    """Inside the container: the terminal on a pseudo-terminal of SIZE, made RESIZED once half its frames are
    out; its bytes to `cmd`.bin and the size, the resize's offset and its exit to `cmd`.json."""
    if sys.platform == 'win32':
        raise SystemExit('linux_fresh: --pty is the container\'s own step')
    import fcntl
    import pty
    import select
    import signal
    import struct
    import termios
    def size(fd, cols, rows):
        fcntl.ioctl(fd, termios.TIOCSWINSZ, struct.pack('HHHH', rows, cols, 0, 0))

    pid, fd = pty.fork()
    if pid == 0:                            # sized before the terminal can ask
        size(0, *SIZE)
        os.environ['TERM'] = 'xterm-256color'
        os.chdir(os.path.dirname(ROOT))
        os.execvp(TERMINAL, [TERMINAL, '--simulated', '--frames', str(FRAMES)])
    got, at, end = bytearray(), None, time.monotonic() + PTY_S
    while time.monotonic() < end:
        if at is None and got.count(SYNC) >= FRAMES // 2:
            at = len(got)
            size(fd, *RESIZED)              # the kernel tells the terminal: SIGWINCH
        if select.select([fd], [], [], POLL_S)[0]:
            try:
                chunk = os.read(fd, 1 << 16)
            except OSError:                 # its side closed
                break
            if not chunk:
                break
            got += chunk
    done, status = os.waitpid(pid, os.WNOHANG)
    while not done and time.monotonic() < end:
        time.sleep(POLL_S)
        done, status = os.waitpid(pid, os.WNOHANG)
    if not done:
        os.kill(pid, signal.SIGKILL)
        status = os.waitpid(pid, 0)[1]
    with open(cmd + '.bin', 'wb') as f:
        f.write(got)
    with open(cmd + '.json', 'w', encoding='utf-8') as f:
        json.dump({'size': SIZE, 'resized': RESIZED, 'at': at, 'exit': os.waitstatus_to_exitcode(status)}, f)
    return 0


def _judged_setup(text):
    """What setup's words `text` hold against it: a warning, a core or an image not built."""
    faults = [line for line in text.splitlines() if ', warned ' in line or 'not built' in line]
    builds = re.findall(r'^BUILD\s+(\S+)\s.*?(\d+) warnings', text, re.M)
    faults += ['firmware BUILD %s, %s warnings' % b for b in builds if b != ('ok', '0')]
    return faults + ([] if builds else ['no firmware BUILD said'])


def _judged_read(text):
    """What xterm.js saw of the terminal, its words `text`, against what stands on a whole screen."""
    try:
        seen = json.loads(text.strip().splitlines()[-1])
    except (ValueError, IndexError):
        return ['xterm.js said nothing readable']
    want = {'kitty': True, 'focus': True, 'frames': FRAMES, 'left': True, 'resized': True,
            'rows': RESIZED[1], 'whole': True, 'exit': 0}
    faults = ['%s %s, not %s' % (k, seen.get(k), v) for k, v in want.items() if seen.get(k) != v]
    return faults + ([] if seen.get('edge') else ['no row reaches the last column'])


def judged(step, code, text):
    """What `step`'s exit `code` and words `text` hold against it: [] where nothing."""
    faults = [] if code == 0 else ['exit %d' % code]
    if step == 'setup':
        faults += _judged_setup(text)
    elif step == 'check' and 'nothing outstanding' not in text:
        faults.append('a plan outstanding')
    elif step == 'suites' and code:
        faults += [line.strip() for line in text.splitlines() if line.startswith(('Total:', '  test_'))]
    elif step == 'read':
        faults += _judged_read(text)
    return faults


def put(container, path, data):
    """`data` laid at `path` in `container`."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w') as tar:
        info = tarfile.TarInfo(path.lstrip('/'))
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
    container.put_archive('/', buf.getvalue())


def stepped(client, container, step, cmd, logs):
    """(exit, words, s) of `cmd` run in the tree, its words to `logs`/`step`.log as they come."""
    began = time.monotonic()
    run = client.api.exec_create(container.id, ['bash', '-c', 'set -o pipefail; ' + cmd], workdir=WORK,
                                 environment={'DEBIAN_FRONTEND': 'noninteractive', 'PYTHONUTF8': '1'})
    words = bytearray()
    with open(os.path.join(logs, step + '.log'), 'wb') as log:
        for chunk in client.api.exec_start(run, stream=True):
            words += chunk
            log.write(chunk)
    code = client.api.exec_inspect(run)['ExitCode']
    return code, words.decode('utf-8', 'replace'), time.monotonic() - began


def _walked(client, container, logs):
    """{step: its faults}: STEPS run in the `container` one after the other, each told; the screen as left in `logs`."""
    faults = {}
    for step, cmd in STEPS:
        code, words, seconds = stepped(client, container, step, cmd, logs)
        faults[step] = judged(step, code, words)
        print('%-9s %6.0f s  %s' % (step, seconds, '; '.join(faults[step][:4]) or 'ok'), flush=True)
        if step == 'read' and not faults[step]:
            with open(os.path.join(logs, SCREEN), 'w', encoding='utf-8') as f:
                f.write('\n'.join(json.loads(words.strip().splitlines()[-1])['screen']))
    return faults


def _logs(listed):
    """A folder for the run's logs, left after it, with the file that tells glibc the processors `listed`."""
    logs = tempfile.mkdtemp(prefix='linux_fresh_')
    with open(os.path.join(logs, 'online'), 'w', encoding='ascii', newline='\n') as f:
        f.write(listed + '\n')
    return logs


def _left(container, keep):
    """The `container` removed, or left standing and told where `keep`."""
    if container is not None and keep:
        print('linux_fresh: kept %s' % container.name)
    elif container is not None:
        container.remove(force=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').split('\n', 1)[0])
    parser.add_argument('--keep', action='store_true', help='leave the container standing')
    parser.add_argument('--pty', metavar='PATH', help=argparse.SUPPRESS)    # the container's own step
    args = parser.parse_args(argv)
    if args.pty:
        return ran(args.pty)
    from docker.types import Mount
    from tools.dev import ledger, linux, linux_image
    client = linux.engine()
    for line in ledger.clean(client=client):
        print('linux_fresh: ' + line)
    tar, _links = linux_image.tree(WORK.strip('/'))
    # Whole cores of the engine's, apart from the gate's containers, and glibc told them as linux_image.ran tells
    # them: a quota of processors alone leaves the relay counting all, its batons throttled tens of ms at a time.
    found = linux_image.cores(client, IMAGE)
    cpus = (linux.shaped(found, 1, processors=CORES, held=linux.busy(client)) or [sum(found)])[0]
    listed = ','.join(str(cpu) for cpu in range(cpus.bit_length()) if cpus >> cpu & 1)
    logs = _logs(listed)
    faults, container = {}, None
    with ledger.reserved(sum(1 for core in found if core & cpus), linux.BOOKED_GB, 'linux-fresh',
                         say=lambda what: print('linux_fresh: ' + what)):
        try:
            container = client.containers.run(
                IMAGE, ['sleep', 'infinity'], detach=True, cpuset_cpus=listed, mem_limit=linux.MEMORY,
                memswap_limit=linux.MEMORY, shm_size=linux.SHM,
                mounts=[Mount(linux.ONLINE, os.path.join(logs, 'online'), type='bind', read_only=True)],
                labels={'coaxial.relay': str(os.getpid()), 'coaxial.tree': str(linux.REPO)})
            container.put_archive('/', tar)
            put(container, READ_AT, READER.encode('utf-8'))
            print('linux_fresh: %s, processors %s, the tree at %s; logs in %s' % (IMAGE, listed, WORK, logs))
            faults = _walked(client, container, logs)
        finally:
            _left(container, args.keep)
    bad = [step for step, said in faults.items() if said]
    print('linux_fresh: %s' % ('red: ' + ', '.join(bad) if bad else 'all %d steps hold' % len(STEPS)))
    return 1 if bad or len(faults) < len(STEPS) else 0


if __name__ == '__main__':
    sys.exit(main())
