#!/usr/bin/env python3
"""A Linux with nothing on it, here: INSTALL to the front page, its C warning-free, read by xterm.js.

    python -X utf8 tools/dev/linux_fresh.py                    # the tree as it stands, in IMAGE
    python -X utf8 tools/dev/linux_fresh.py --image fedora:43  # another distribution: dnf, pacman, zypper, an older python
    python -X utf8 tools/dev/linux_fresh.py --arch arm64       # its other processor, emulated
    python -X utf8 tools/dev/linux_fresh.py --keep             # the container left standing, its name said

What a Linux machine with nothing on it but its distribution makes of the tree: the tree as it stands (committed
or not, `linux_image.tree`) in a container, then STEPS, each judged. The launcher from nothing to the front page
open, as a person does it (tools/dev/fresh.py: INSTALL chosen, setup's report held against it, setup looking again
finding nothing to do), driven by a python of its own put in beside (DRIVER), as the distribution has none; the
cores' own suites (SUITES) on the distribution's compiler; and the terminal, on a pseudo-terminal of SIZE resized to
RESIZED midway, read by xterm.js (XTERM, headless): the kitty keyboard protocol pushed and popped, focus reports
asked, every frame a synchronized update, the alternate screen left, its last frame drawn to the new size's last row
and column with no replacement character; then the terminal judged as setup.yml judges each machine's
(tools/dev/xterm_read.py, on the xterm.js VS Code ships: every cell its frame's, the shell's screen given back). The
container's processors are booked in the machine's ledger as linux.py's are; each step's words go to a folder of
logs, its path said.
"""
import argparse
import glob
import gzip
import hashlib
import io
import json
import os
import re
import sys
import tarfile
import tempfile
import time
import urllib.request

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from tools.dev import fresh
from tools.dev.suites_named import COMPILED, LIBM, QUICK, VIEWS_PLANE
from tools.dev.typed_at import POLL_S, Typed
from tools.setup.ran import KEPT

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
#: The distribution, as a new machine has it; the xterm.js a terminal of VS Code's draws with, headless.
IMAGE, XTERM = 'ubuntu:26.04', '@xterm/headless@6.0.0'
#: The container's tree and its logical processors at least, whole cores booked as linux.py's are.
WORK, CORES = '/work', 8
#: The terminal's window as opened, then as dragged smaller midway; its frames, a run; how long it may take, s.
SIZE, RESIZED, FRAMES, PTY_S = (150, 44), (120, 36), 60, 600
#: A frame's synchronized update (DEC 2026), as the terminal begins each.
SYNC = b'\x1b[?2026h'
#: The terminal's own script, from the tree's top; xterm.js' reader in the container; the screen as left, in the logs.
TERMINAL, READ_AT, SCREEN = './system_terminal.sh', '/opt/xterm/read.js', 'screen.txt'
#: The python that drives the launcher where there is none: the one setup fetches there (setup/python.txt), by the
#: processor's name in a container's platform and in the kernel.
PYTHONS, PROCESSORS = os.path.join(os.path.dirname(ROOT), 'setup', 'python.txt'), {'amd64': 'x86_64', 'arm64': 'aarch64'}
DRIVEN, DRIVES = '/opt', '/opt/python/bin/python3 -X utf8 '
#: xterm.js' own programs by the distribution's manager, the first of them found.
NODE = ('if command -v apt-get; then apt-get install -y -q nodejs npm; elif command -v dnf; then dnf install -y -q nodejs npm; '
        'elif command -v pacman; then pacman -Sy --noconfirm --needed nodejs npm; '
        'else zypper --non-interactive install nodejs npm; fi')
#: The cores' own suites, then the host's C extensions' - the terminal's planes among them.
SUITES = tuple(sorted(os.path.basename(p) for p in glob.glob(os.path.join(ROOT, 'tests', 'test_*_core.py')))) + (
    QUICK, LIBM, VIEWS_PLANE, COMPILED)
#: Each step: its name and what bash runs in the tree.
STEPS = (
    ('fresh', DRIVES + 'host/tools/dev/fresh.py --home /root/new --logs /tmp/fresh; code=$?; '
              'tail -n 60 .cache/setup/install.log; exit $code'),
    ('suites', '. ./env.sh && cd host && python -X utf8 tools/dev/run_tests.py --offline --bare '
               + ' '.join('--file ' + name for name in SUITES)),
    ('terminal', '. ./env.sh && cd host && python -X utf8 tools/dev/linux_fresh.py --pty /tmp/stream'),
    ('xterm.js', '{ ' + NODE + '; } && npm install -q --prefix /opt/xterm ' + XTERM),
    ('read', 'NODE_PATH=/opt/xterm/node_modules node /opt/xterm/read.js /tmp/stream.bin /tmp/stream.json'),
    ('judged', '. ./env.sh && cd host && python -X utf8 tools/dev/xterm_js.py && python -X utf8 tools/dev/xterm_read.py'),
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
    run, at = Typed([TERMINAL, '--simulated', '--frames', str(FRAMES)], os.path.dirname(ROOT), SIZE), None
    try:
        end = time.monotonic() + PTY_S
        while at is None and run.ended(0) is None and time.monotonic() < end:
            time.sleep(POLL_S)
            if run.wrote.count(SYNC) >= FRAMES // 2:
                at = len(run.wrote)
                run.drag(RESIZED)                   # the kernel tells the terminal: SIGWINCH
        code = run.ended(PTY_S)
    finally:
        run.close()
    with open(cmd + '.bin', 'wb') as f:
        f.write(run.wrote)
    with open(cmd + '.json', 'w', encoding='utf-8') as f:
        json.dump({'size': SIZE, 'resized': RESIZED, 'at': at, 'exit': code}, f)
    return 0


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
    if step == 'fresh' and code:
        faults += [line for line in text.splitlines() if re.match(r'(?:%s) +(?!ok$)' % '|'.join(fresh.STEPS), line)]
    elif step == 'suites' and code:
        faults += [line.strip() for line in text.splitlines() if line.startswith(('Total:', '  test_'))]
    elif step == 'read':
        faults += _judged_read(text)
    elif step == 'judged' and code:
        faults += [line.strip() for line in text.splitlines() if line.startswith('  ')]
    return faults


def put(container, path, data):
    """`data` laid at `path` in `container`."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w') as tar:
        info = tarfile.TarInfo(path.lstrip('/'))
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
    container.put_archive('/', buf.getvalue())


def driver(arch):
    """PYTHONS' archive for `arch`, fetched once and kept, its bytes held to its digest."""
    with open(PYTHONS, encoding='utf-8') as f:
        digest, url = next(row.split()[3:] for row in f if row.startswith('Linux %s ' % PROCESSORS[arch]))
    name = url.rsplit('/', 1)[1]
    path = os.path.join(KEPT, name)
    if not os.path.isfile(path):
        os.makedirs(KEPT, exist_ok=True)
        with urllib.request.urlopen(url, timeout=PTY_S) as source:
            data = source.read()
        with open(path, 'wb') as f:
            f.write(data)
    with open(path, 'rb') as f:
        data = f.read()
    if hashlib.sha256(data).hexdigest() != digest:
        os.remove(path)
        raise SystemExit('linux_fresh: %s: not the bytes its project gives' % name)
    return gzip.decompress(data)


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
    parser.add_argument('--image', default=IMAGE, help='the distribution, as a new machine has it: %s' % IMAGE)
    parser.add_argument('--arch', default='amd64', choices=sorted(PROCESSORS), help="the machine's processor")
    parser.add_argument('--keep', action='store_true', help='leave the container standing')
    parser.add_argument('--pty', metavar='PATH', help=argparse.SUPPRESS)    # the container's own step
    args = parser.parse_args(argv)
    if args.pty:
        return ran(args.pty)
    from docker.types import Mount
    from tools.dev import engine_cache, ledger, linux, linux_image
    client = linux.engine()
    for line in ledger.clean(client=client):
        print('linux_fresh: ' + line)
    tar, _links = linux_image.tree(WORK.strip('/'))
    # Whole cores of the engine's, apart from the gate's containers, and glibc told them as linux_image.ran tells
    # them: a quota of processors alone leaves the relay counting all, its batons throttled tens of ms at a time.
    found = linux_image.cores(client, args.image)
    cpus = (linux.shaped(found, 1, processors=CORES, held=linux.busy(client)) or [sum(found)])[0]
    listed = ','.join(str(cpu) for cpu in range(cpus.bit_length()) if cpus >> cpu & 1)
    logs = _logs(listed)
    faults, container = {}, None
    with ledger.reserved(sum(1 for core in found if core & cpus), linux.BOOKED_GB, 'linux-fresh',
                         say=lambda what: print('linux_fresh: ' + what)):
        try:
            container = client.containers.run(
                args.image, ['sleep', 'infinity'], platform='linux/' + args.arch, detach=True, cpuset_cpus=listed, mem_limit=linux.MEMORY,
                memswap_limit=linux.MEMORY, shm_size=linux.SHM,
                mounts=[Mount(linux.ONLINE, os.path.join(logs, 'online'), type='bind', read_only=True)],
                labels={'coaxial.relay': str(os.getpid()), 'coaxial.tree': str(linux.REPO)})
            container.put_archive('/', tar)
            container.put_archive(DRIVEN, driver(args.arch))
            put(container, READ_AT, READER.encode('utf-8'))
            print('linux_fresh: %s, processors %s, the tree at %s; logs in %s' % (args.image, listed, WORK, logs))
            faults = _walked(client, container, logs)
        finally:
            _left(container, args.keep)
            engine_cache.dropped(client, args.image)
    bad = [step for step, said in faults.items() if said]
    print('linux_fresh: %s' % ('red: ' + ', '.join(bad) if bad else 'all %d steps hold' % len(STEPS)))
    return 1 if bad or len(faults) < len(STEPS) else 0


if __name__ == '__main__':
    sys.exit(main())
