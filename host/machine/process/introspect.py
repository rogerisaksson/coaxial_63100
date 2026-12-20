"""The robot's loop's latent, impedance and wrench layers live for a debugger or local model to attach.

    snap = introspect.snapshot(s)                 # a law pass's layers and the robot's body, named, JSON-able
    server = introspect.attach(s, port)            # serve them on 127.0.0.1:port, a JSON line a pass
    rows = introspect.read(port, n=10)             # a client: the next n snapshots
    told = introspect.events(port, seconds=8)       # its analyzers' events over 8 s (`watch`)
    notices = introspect.gated(port, {'tag': 'lie', 'count': 2}, 30)   # a gate armed on them (`gate`)
    python -m machine.process.introspect --attach 8765     # the same from a shell, a JSON line each
    python -m machine.process.introspect --attach 8765 --events   # its analyzers' events alone, a line each
    python -m machine.process.introspect --attach 8765 --gate support.fall --tag fall   # a gate's notices

The layers each law pass (`motion.control`) leaves: latent (`latent.step`), impedance (`impedance.ask`),
wrench (`wrench.step`), observer (`observer.named`), contacts (`borne.named`), and traced `calls.Calls`.
Fields are generated from each module's slice and int constants (`layout`), none listed by hand. Attached
(`s['each']`), the hook publishes JSON snapshots without blocking the loop, or serves analyzer events,
gates (`Tap`, `machine.rig.gate`), and live `hotswap` / `checkpoint` commands (`show_humanoid --telemetry PORT`).
"""
import ast
import contextlib
import functools
import importlib
import inspect
import io
import json
import os
import queue
import socket
import socketserver
import sys
import threading
import typing

from machine.process.introspect_client import events, gated, main, read
from machine.rig import links

#: A client's queue of snapshots; past it the oldest is dropped - the loop never waits on a reader.
QUEUED = 64
#: Poll and reader-join slice for a client socket, s.
CLIENT_POLL_S = 0.1
#: The commands the clients' readers hold for the loop, and the most one pass takes: a command is a line a person
#: or a tool sends - a watch begun, a gate armed, a core swapped -, a client's one or two, so sixteen take eight
#: clients' in the pass they come, as before the bound; a flood past it waits in its own socket.
ASKED = 16
#: Where every recording goes - a page's R, a gate's windows: the repo's own folder.
RECORDINGS = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))),
                          'recordings')


@functools.lru_cache(maxsize=None)
def layout(name, size, end=None):
    """{field: slice} of module `name`'s vector of `size` (the name of its size constant): the run of
    module-level assignments before the one binding `end` (else `size`), each binding slices or ints
    within the size, in rising offsets - an int a slice of one."""
    module = importlib.import_module(name)
    tree = ast.parse(inspect.getsource(module))
    stmts = [n for n in tree.body if isinstance(n, ast.Assign)]
    bound = lambda n: [t.id for target in n.targets for t in ([target] if isinstance(target, ast.Name) else
                                                                getattr(target, 'elts', [])) if isinstance(t, ast.Name)]
    k = next(i for i, n in enumerate(stmts) if (end or size) in bound(n))
    limit, out, floor = int(getattr(module, size)), {}, None
    for n in reversed(stmts[:k]):
        names = bound(n)
        spans = [sp for sp in (_span(getattr(module, a, None)) for a in names) if sp is not None]
        if not names or len(spans) < len(names) or any(sp.start < 0 or sp.stop > limit for sp in spans):
            break
        if floor is not None and max(sp.stop for sp in spans) > floor:
            break
        floor = min(sp.start for sp in spans)
        out.update(zip(names, spans))
    return dict(sorted(out.items(), key=lambda kv: kv[1].start))


@functools.lru_cache(maxsize=None)
def counted(name, size, end=None):
    """{field: {'of': the tuple of names its entries are ('module.NAME'), 'each': their components}} of
    `layout(name, size, end)`'s fields whose definition counts one tuple of names - `len(X)` in it, or a
    constant counting one, through modules - its width a whole multiple of: by the code's own definitions,
    none guessed from a width. Names-major: an entry's components together."""
    module, out = importlib.import_module(name), {}
    for field, sp in layout(name, size, end).items():
        width = sp.stop - sp.start
        of = ['%s.%s' % k for k in _counts(module, field) if width % len(names_of('%s.%s' % k)) == 0]
        out.update({field: {'of': of[0], 'each': width // len(names_of(of[0]))}} if len(of) == 1 else {})
    return out


def names_of(qualified):
    """The tuple of names 'module.NAME' is."""
    module, _, attr = qualified.rpartition('.')
    return getattr(importlib.import_module(module), attr)


@functools.lru_cache(maxsize=None)
def _bound(name):
    """{name: the expression bound to it} of module `name`'s module-level assignments: a tuple of
    names each its element where the value is a tuple as long, else the whole value."""
    out = {}
    for n in [n for n in ast.parse(inspect.getsource(importlib.import_module(name))).body if isinstance(n, ast.Assign)]:
        for target in n.targets:
            elts = target.elts if isinstance(target, ast.Tuple) else [target]
            values = (n.value.elts if isinstance(n.value, ast.Tuple) and len(n.value.elts) == len(elts)
                      else [n.value] * len(elts))
            out.update({t.id: v for t, v in zip(elts, values) if isinstance(t, ast.Name)})
    return out


def _referred(module, node):
    """(the module, the name) a Name, or a module's Attribute, reads in `module`; else None."""
    inner = (getattr(module, node.value.id, None)
             if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name) else None)
    return (module, node.id) if isinstance(node, ast.Name) else (inner, node.attr) if inspect.ismodule(inner) else None


def _len_of(node):
    """What `node` counts where it is `len(X)`: X; else None."""
    if not (isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == 'len'):
        return None
    return node.args[0] if len(node.args) == 1 else None


def _counts(module, attr, seen=frozenset()):
    """{(module name, name)} of the tuples of names the definition of `attr` in `module` counts:
    `len(X)` in it, or an int it reads whose own definition counts one."""
    seen, out = seen | {(module.__name__, attr)}, set()
    expr = _bound(module.__name__).get(attr)
    alias = None if expr is None else _referred(module, expr)
    if alias is not None and (alias[0].__name__, alias[1]) not in seen:
        return _counts(alias[0], alias[1], seen)
    for node in ast.walk(expr or ast.Pass()):
        counted_arg = _len_of(node)
        counting = counted_arg is not None
        ref = _referred(module, node if counted_arg is None else counted_arg)
        if ref is None:
            continue
        value, key = getattr(ref[0], ref[1], None), (ref[0].__name__, ref[1])
        names = isinstance(value, tuple) and value and all(isinstance(x, str) for x in value)
        out |= {key} if counting and names else set()
        deeper = not counting and isinstance(value, int) and not isinstance(value, bool) and key not in seen
        out |= _counts(ref[0], ref[1], seen) if deeper else set()
    return out


def _span(v):
    """A constant as the slice it names: a slice itself, an int one wide; else None."""
    import numpy as np
    if isinstance(v, slice) and isinstance(v.start, int) and isinstance(v.stop, int):
        return v
    if isinstance(v, (int, np.integer)) and not isinstance(v, bool):
        return slice(int(v), int(v) + 1)
    return None


def named(vec, fields, of=None):
    """{field: its value, or its values - by name where `of` (`counted`) says what its entries are,
    an entry's components a list} of the array `vec` by `fields`."""
    import numpy as np
    vec, of = np.asarray(vec, float).ravel(), of or {}
    width = lambda sp: sp.stop - sp.start
    by = lambda name, sp: dict(zip(names_of(of[name]['of']), vec[sp].reshape(-1, of[name]['each']).tolist()
                                   if of[name]['each'] > 1 else vec[sp].tolist()))
    return {name: (float(vec[sp.start]) if width(sp) == 1 else by(name, sp) if name in of else vec[sp].tolist())
            for name, sp in fields.items()}


def plain(v):
    """A value JSON can carry: arrays and numbers as lists and floats, the rest by its string."""
    import numpy as np
    if isinstance(v, np.ndarray):
        return v.tolist()
    if isinstance(v, (np.floating, np.integer, np.bool_)):
        return v.item()
    if isinstance(v, (list, tuple)):
        return [plain(x) for x in v]
    if isinstance(v, dict):
        return {str(k): plain(x) for k, x in v.items()}
    return v if isinstance(v, (int, float, str, bool)) or v is None else str(v)


def body(s, peaks=None):
    """The robot's body as its page shows it, a pass of its session `s`: its joints' angles (deg) and speeds
    (deg/s) by name (`figure.JOINTS`, the world's addresses), their fastest since the last snapshot where
    `peaks` (deg/s) says, else their speeds; its soles' loads (N), its pelvis's place (m), what it does, its
    surety (`motion.surety`), fallen, a say refused, its epoch, its errand's phase."""
    import numpy as np
    from machine.process import sprung
    from machine.body.figure import JOINTS
    g = s['g']
    world, d = g['world'], g['world'].data
    er = g.get('_errand') or {}
    speeds = np.degrees(d.qvel[world.vadr])
    return {'angles': dict(zip(JOINTS, np.degrees(d.qpos[world.qadr]).tolist())),
            'speeds': dict(zip(JOINTS, speeds.tolist())),
            'peaks': dict(zip(JOINTS, (np.abs(speeds) if peaks is None else peaks).tolist())),
            'loads': [float(v) for v in g['loads']], 'where': d.qpos[0:3].tolist(), 'doing': sprung.doing(g),
            'surety': float(g['surety']), 'fallen': s.get('fallen_at') is not None, 'refused': s.get('refused'), 'epoch': int(s.get('epoch', 0)),
            'errand': {'kind': er.get('kind'), 'phase': er.get('phase')} if er else None}


def snapshot(s, peaks=None, lazy=False) -> typing.Any:
    """A law pass of session `s`, named: {'t', 'doing', 'body': `body`, 'latent': {'state': {row: {field:
    ..}}, 'out': {..}}, 'impedance': {'ask': {..}, 'step_ask': {..}}, 'wrench': {..}}; `lazy`, its layers
    named as they are first read (`Snap`)."""
    from machine.process import sprung
    g = s['g']
    snap = Snap(t=float(g['t']), doing=sprung.doing(g), body=body(s, peaks))
    snap.s = s
    return snap if lazy else snap.whole()


def _layers(s):
    """The law's layers this pass, named: latent, impedance, wrench, observer, contacts, modes, kinematics,
    drives."""
    import numpy as np
    from machine.process import kinematics
    from machine.senses import borne, observer
    g = s['g']
    row, state, out, ask = (layout('machine.law.latent', 'P', 'NOW'), layout('machine.law.latent', 'STATE'),
                            layout('machine.law.latent', 'OUT'), layout('machine.law.modal', 'ASK'))
    st = np.asarray(g['st'], float).ravel()
    rows = {name: named(st[sp], row, counted('machine.law.latent', 'P', 'NOW'))
            for name, sp in state.items() if sp.stop - sp.start == row_len(row)}
    rest = {name: v for name, v in named(st, state, counted('machine.law.latent', 'STATE')).items() if name not in rows}
    return {'latent': {'state': {**rows, **rest}, 'out': named(g['out'], out, counted('machine.law.latent', 'OUT'))},
            'impedance': {'ask': named(g['a'], ask, counted('machine.law.modal', 'ASK')), 'step_ask': plain(g.get('ask', {}))},
            'wrench': plain(g.get('got', {})), 'observer': observer.named(g), 'contacts': borne.named(g),
            **kinematics.named(s)}


class Snap(dict):

    """A snapshot whose layers are named as they are first read (`snap['latent']`), in the pass it was taken:
    an analyzer reading the body alone pays its 11 us, not all layers' 134."""

    s: typing.Any = None

    def __missing__(self, key):
        if key not in LAYERS:
            raise KeyError(key)
        if key in ('ground', 'rubbing'):
            from machine.world import struck
            self[key] = (struck.touching if key == 'ground' else struck.rubbing)(self.s['g']['world'])
            return self[key]
        self.update(_layers(self.s))
        return dict.__getitem__(self, key)

    def whole(self):
        """Every layer named: a plain dict."""
        return dict(self, **{k: self[k] for k in LAYERS})


#: The robot's law's layers a snapshot names, and what of it touches what is not its own, the world's truth
#: (`struck`).
LAYERS = ('latent', 'impedance', 'wrench', 'observer', 'contacts', 'modes', 'kinematics', 'drives', 'ground', 'rubbing')


def row_len(fields):
    """The length a row of `fields` spans."""
    return max(sp.stop for sp in fields.values())


class _Clients(socketserver.ThreadingTCPServer):
    daemon_threads, allow_reuse_address = True, True

    def __init__(self, address):
        super().__init__(address, _Client)
        self.clients, self.commands, self.lock = [], queue.Queue(ASKED), threading.Lock()
        self._scope: typing.Any = None
        self.over = False

    def server_close(self):
        self.over = True
        scope, self._scope = self._scope, None
        if scope is not None:
            scope.close()
        super().server_close()


class _Client(socketserver.StreamRequestHandler):

    """A client: a snapshot a JSON line each law pass, till a line it sends asks for its analyzers'
    events ({'watch': {'folder'}}) or arms a gate on them ({'gate': spec}, `gate.Scope.arm`). While it takes
    none of its frames it is `stalled` (`_sent`) and the loop lays it none (`_served`): served on, a stalled
    client cost the loop a whole snapshot each law pass."""

    #: The socket's wait, s: a send or a read that long without a byte returns, for a look at its client.
    timeout = CLIENT_POLL_S

    def handle(self):
        srv = typing.cast(_Clients, self.server)
        c = {'q': queue.Queue(QUEUED), 'watch': None, 'gate': None, 'end': False, 'stalled': False}
        with srv.lock:
            srv.clients.append(c)
        reader = threading.Thread(target=self._asked, args=(srv, c), daemon=True)
        reader.start()
        try:
            while True:
                try:
                    line = c['q'].get(timeout=CLIENT_POLL_S)
                except queue.Empty:
                    if c['end']:
                        break
                    continue
                if line is None or not self._sent(c, line + b'\n'):
                    break
        except OSError:
            pass
        finally:
            with srv.lock:
                c['end'] = True
                srv.clients.remove(c)
            with contextlib.suppress(OSError):
                self.connection.shutdown(socket.SHUT_RD)
            reader.join(timeout=CLIENT_POLL_S)
            for each in (self.rfile, self.wfile, self.connection):     # let go before its end waits on the loop
                with contextlib.suppress(OSError):
                    each.close()
            _queued(srv, c, None)

    def _sent(self, c, line):
        """`line` to the client as its socket takes it: whether whole - not, where the client ended meanwhile. Each
        CLIENT_POLL_S it takes none of it, a look at its end, and it is `stalled` till it takes a byte again: it is
        waited on, not dropped - a client may let the robot run and read after (a deadline would cut it off mid-line)."""
        left = memoryview(line)
        while left:
            try:
                left = left[self.connection.send(left):]
                c['stalled'] = False
            except TimeoutError:
                if c['end']:
                    return False
                c['stalled'] = True
        return True

    def _asked(self, srv, c):
        """The client's lines, each a command to the loop's hook; their end, its writer's. Read off its socket,
        a wait without a byte no end (`timeout`): a file on a socket that timed out reads no more."""
        held = b''
        with contextlib.suppress(OSError, ValueError):
            while not c['end']:
                try:
                    got = self.connection.recv(io.DEFAULT_BUFFER_SIZE)
                except TimeoutError:
                    continue
                *lines, held = (held + got).split(b'\n')
                for line in lines if got else filter(None, [held]):
                    msg = json.loads(line)
                    if isinstance(msg, dict):
                        _queued(srv, c, msg, self.connection)
                if not got:
                    break
        c['end'] = True
        _put(c['q'], None)


def _put(q, item):
    """`item` onto a client's queue `q`, its oldest dropped where full (QUEUED)."""
    while True:
        try:
            return q.put_nowait(item)
        except queue.Full:
            with contextlib.suppress(queue.Empty):
                q.get_nowait()


def _gone(sock):
    """Whether `sock`'s client has ended: its end of file there, or an error looking - a look as long as the socket's
    wait (`timeout`), that takes none of what the client sent."""
    try:
        return not sock.recv(1, socket.MSG_PEEK)
    except TimeoutError:
        return False
    except (OSError, ValueError):
        return True


def _queued(srv, c, command, sock=None):
    """Client `c`'s `command` - None its end - onto the loop's queue: full (ASKED), waited for, a look each
    CLIENT_POLL_S, till the loop takes one, the server closes or - a command - its client ends, seen on its socket
    `sock` meanwhile (`_gone`): one that asked past ASKED and died while the loop took none held its reader here for
    good. The end is not dropped while the server serves: the loop disarms the client's gate by it."""
    while not (srv.over or (command is not None and c['end'])):
        with contextlib.suppress(queue.Full):
            return srv.commands.put((c, command), timeout=CLIENT_POLL_S)
        c['end'] = c['end'] or (sock is not None and _gone(sock))


def _commanded(s, scope, c, command):
    """A client's `command` at a pass of session `s`: events, a gate, or live `hotswap` / `checkpoint`."""
    from machine.process import watch
    from machine.errors import MachineError
    if command is not None and not isinstance(command, dict):
        return
    if command is not None and c.get('end'):
        return
    if command is not None and ('hotswap' in command or 'checkpoint' in command):
        from machine.process import hotswap
        return hotswap.tcp_command(s, command, lambda n: _put(c['q'], json.dumps(plain(n)).encode('utf-8')))
    scope.disarm(s, c['gate'])
    c['gate'] = None
    if command is None:
        return
    told = lambda notice: _put(c['q'], json.dumps(plain(notice)).encode('utf-8'))
    try:
        spec = command.get('gate')
        watch_spec = command.get('watch')
        if (spec is not None and not isinstance(spec, dict)) or (watch_spec is not None and not isinstance(watch_spec, dict)):
            raise MachineError('watch and gate specs must be mappings')
        folder = (watch_spec or spec or {}).get('folder')
        c['watch'] = c['watch'] or watch.Watch(folder or watch.FOLDER)
        told({'t': float(s['g']['t']), 'analyzer': 'watch', 'event': 'watching', 'folder': c['watch'].folder})
        c['gate'] = None if spec is None else scope.arm(s, {k: v for k, v in spec.items() if k != 'folder'}, told)
    except (MachineError, TypeError, ValueError) as error:
        told({'t': float(s['g']['t']), 'analyzer': 'gate', 'event': 'refused', 'why': str(error)})


class Tap:

    """The robot's passes into snapshots, a peak detector between: every pass its joints' fastest held, a
    snapshot each law period of its world's time carrying them since the last - fallen, its law
    stands still and a snapshot a law pass told no fall; one a law pass alone read the tip's fastest
    joint 249.7 deg/s where every pass's 270.7."""

    def __init__(self):
        self.t, self.peaks = -float('inf'), None

    def passed(self, s):
        """A pass of session `s`: its snapshot (`snapshot`, lazy; the peaks since the last) where a law period
        of its world's time has gone since the last - a new epoch's time from its start -, else None."""
        import numpy as np
        from machine.process import worker
        g = s['g']
        world = g['world']
        v = np.abs(world.data.qvel[world.vadr])
        self.peaks = v if self.peaks is None else np.maximum(self.peaks, v)
        t = float(g['t'])
        if self.t <= t < self.t + worker.DT * g['every']:
            return None
        snap, self.peaks, self.t = snapshot(s, np.degrees(self.peaks), lazy=True), None, t
        if 'calls' in s:
            snap['calls'] = s['calls'].take()
        return snap


def attach(s, port, host=links.LOOPBACK):
    """Serve session `s`'s layers on `host:port` (0 a free one; the server's `server_address` says which), a
    hook on its passes (`s['each']`) returning at once with none connected: each client a snapshot a JSON line
    each law pass (`Tap`), or, asked, its analyzers' events (a `watch.Watch` beside the robot's loop) and its
    gate's notices (`gate.Scope`). The server."""
    from machine.rig import gate
    server, tap, scope = _Clients((host, port)), Tap(), gate.Scope()
    server._scope = scope
    threading.Thread(target=server.serve_forever, daemon=True).start()

    def hook(s):
        if not server.clients and server.commands.empty():
            return
        try:
            left = ASKED
            while left and not server.commands.empty():
                _commanded(s, scope, *server.commands.get_nowait())
                left -= 1
            scope.passed(s)
            snap = tap.passed(s) if server.clients else None
            if snap is not None:
                _served(server, scope, snap)
            scope.closed(s)
        except Exception as exc:
            _faulted(s, server, scope, exc)
    s['each'].append(hook)
    return server


def _faulted(s, server, scope, exc):
    """A telemetry fault told to every client watching, its gates dropped unwritten: it never stops the
    robot's loop - a gate's writer started in its page's daemon worker once raised in its pass and ended the
    page."""
    import traceback
    where = traceback.extract_tb(exc.__traceback__)[-1]
    notice = json.dumps({'t': float(s['g']['t']), 'analyzer': 'telemetry', 'event': 'error',
                         'error': '%s: %s' % (type(exc).__name__, exc),
                         'at': '%s:%d' % (where.filename, where.lineno)}).encode('utf-8')
    scope.dropped(s)
    with server.lock:
        for c in server.clients:
            c['gate'] = None
            _put(c['q'], notice)


def _served(server, scope, snap):
    """A snapshot to each client: whole, a JSON line, to one reading the stream - none to one `stalled`, that
    takes no byte of those it has -; to one watching, its analyzers' events on it, its gate's triggers among them."""
    with server.lock:
        clients = list(server.clients)
    line = None
    for c in clients:
        if c['watch'] is None:
            if c['stalled']:
                continue
            line = line or json.dumps(snap.whole()).encode('utf-8')
            _put(c['q'], line)
            continue
        told = c['watch'].step(snap)
        scope.fired(c['gate'], told)
        for e in told:
            _put(c['q'], json.dumps(plain(e)).encode('utf-8'))


_CLIENT = (events, gated, read)


if __name__ == '__main__':
    sys.exit(main())
