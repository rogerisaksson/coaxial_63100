"""TCP client and CLI reader for snapshots, analyzer events, and gates served by `introspect.attach`."""
import json
import os
import socket
import sys
import time

from machine.rig import links

#: Where a served port's key is kept, a file its port names (`introspect.attach`): the user's own folder - another
#: account, or a container that reaches this machine's loopback, reaches the port and not the folder.
KEYS = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.join(os.path.expanduser('~'), '.cache'),
                    'coaxial_63100', 'attach')
#: A key file's mode where modes hold (POSIX): its user's alone to read and write.
KEPT_MODE = 0o600


def keyed(port):
    """The file the key of the served port `port` is kept in."""
    return os.path.join(KEYS, '%d.key' % int(port))


def hello(port):
    """The line a client opens with: the key `introspect.attach` keeps for `port`. Without it the port serves
    snapshots and takes no command - a watch, a gate, a hot swap, a checkpoint."""
    try:
        with open(keyed(port), encoding='ascii') as f:
            key = f.read().strip()
    except OSError as exc:
        raise OSError('no key for port %d in %s: is the robot attached there, as this user?' % (port, KEYS)) from exc
    return json.dumps({'key': key}).encode('utf-8') + b'\n'


def read(port, n=1, host=links.LOOPBACK, timeout=10.0):
    """The next `n` snapshots served on `host:port` (`attach`), parsed."""
    out = []
    with socket.create_connection((host, port), timeout=timeout) as sock:
        with sock.makefile('rb') as f:
            while len(out) < n:
                line = f.readline()
                if not line:
                    break
                out.append(json.loads(line))
    return out


def _session(port, ask, seconds, host=links.LOOPBACK, until=None):
    """The notices and events served on `host:port` once `ask` is heard, over `seconds` of the wall
    or till `until(event)`; the snapshots before it is heard left out."""
    out, end = [], time.monotonic() + seconds
    with socket.create_connection((host, port), timeout=seconds + 10.0) as sock:
        sock.sendall(hello(port) + json.dumps(ask).encode('utf-8') + b'\n')
        with sock.makefile('rb') as f:
            while time.monotonic() < end and not (out and until is not None and until(out[-1])):
                sock.settimeout(max(end - time.monotonic(), 0.0))
                try:
                    line = f.readline()
                except OSError:
                    break
                if not line:
                    break
                rec = json.loads(line)
                out.extend([rec] if 'event' in rec else [])
    return out


def events(port, seconds, folder=None, host=links.LOOPBACK):
    """The events the robot's analyzers fire (a `watch.Watch` beside its loop, of `folder` else
    machine/analyzers) over `seconds` of the wall: what a reader with little room takes in place of
    the stream."""
    return _session(port, {'watch': {'folder': folder}}, seconds, host)


def gated(port, spec, seconds, host=links.LOOPBACK):
    """A gate armed on the analyzers' events (`gate.Scope.arm`: triggers, tag, pre_s, post_s, count, streams;
    folder, the analyzers') over `seconds` of the wall, or till its count is written: its notices - armed,
    each gate written, or lost with its writer - and the events."""
    return _session(port, {'gate': spec}, seconds, host,
                    until=lambda e: e.get('event') in ('gated', 'lost') and not e.get('armed'))


def main(argv=None):
    """Stream telemetry snapshots, analyzer events, or gate notices from `--attach PORT`."""
    import argparse
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--attach', type=int, required=True, help='the port the robot\'s page serves on (--telemetry)')
    parser.add_argument('-n', type=int, default=0, help='lines to write, 0 till interrupted')
    parser.add_argument('--events', action='store_true',
                        help='the analyzers\' events alone (machine/analyzers, reloaded as they change)')
    parser.add_argument('--analyzers', help='the analyzers\' folder, else machine/analyzers')
    parser.add_argument('--gate', nargs='*', metavar='TRIGGER',
                        help='a gate armed on the robot\'s analyzers\' events (`machine.rig.gate`): its triggers '
                             '(\'analyzer.event\'), none those marked capture')
    parser.add_argument('--tag', help='the gate\'s tag')
    parser.add_argument('--pre', type=float, help='s before its trigger, else half the robot\'s leg\'s swing')
    parser.add_argument('--post', type=float, help='s after it, else half the robot\'s leg\'s swing')
    parser.add_argument('--count', type=int, help='gates written at most, else unbounded')
    parser.add_argument('--streams', help='the streams, comma-separated (`streams.NAMES`), else all')
    args = parser.parse_args(argv)
    spec = None if args.gate is None else {
        'triggers': args.gate or None, 'tag': args.tag, 'pre_s': args.pre, 'post_s': args.post, 'count': args.count,
        'streams': args.streams.split(',') if args.streams else None, 'folder': args.analyzers}
    ask = {'gate': spec} if spec is not None else {'watch': {'folder': args.analyzers}} if args.events else None
    with socket.create_connection((links.LOOPBACK, args.attach)) as sock:
        sock.sendall(b'' if ask is None else hello(args.attach) + json.dumps(ask).encode('utf-8') + b'\n')
        with sock.makefile('rb') as f:
            k = 0
            for line in iter(f.readline, b''):
                if ask is not None and 'event' not in json.loads(line):
                    continue
                sys.stdout.write(line.decode('utf-8'))
                sys.stdout.flush()
                k += 1
                if args.n and k >= args.n:
                    break
    return 0
