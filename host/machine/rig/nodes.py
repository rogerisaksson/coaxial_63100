"""The application's IO: boards as nodes, what each offers, loops over their channels.

    nodes = Nodes.discover(port='COM4')                       # every family's boards on COM4's bus alone
    nodes = Nodes.discover(execution_mode=SIMULATED)          # the stand-in robot
    nodes = Nodes([board, bms, camera])                       # nodes in hand
    nodes.capabilities('drive', 'angle')                      # [Channel], '<node>.<module>.<key>'
    print(nodes.card('angle', 'drive'))                       # the same, one line a node
    loop = nodes.loop(inputs=['LL_2.angle'], outputs=['LL_2.drive'])

A node is one board: a type, its bus and unit, modules of float channels, the actuators it
offers (`ACTUATORS`, by kind). Nothing names what it drives: a machine finds that by
measuring (`identify`). A family is the module that finds its boards: `FAMILIES`.
"""
import importlib
import importlib.util
import time
from collections import namedtuple
from contextlib import suppress

from machine.rig.controller import Loop, Polled, flat
from machine.errors import MachineError
from machine.rig.modes import HARDWARE
from machine.rig.roles import Endpoint

#: One channel a node offers: its name ('<node>.<module>.<key>'), 'in' or 'out', its unit,
#: its range (None where the node sets none).
Channel = namedtuple('Channel', 'name direction unit low high')

#: Board families by the module that finds them: `discover(port, execution_mode, units, **kw)` ->
#: [Node]. Imported only when discovering, skipped where its package is not installed.
FAMILIES = ('coaxial.node',)


class Told:

    """Seconds a machine tells its stand-ins (`Node.told`): a sleep runs each of them that long
    and nothing else moves them; a read moves on STEP, so a loop polling it never stands."""

    STEP = 0.0002
    virtual = True

    def __init__(self):
        self.at, self.paces = 0.0, []

    def sleep(self, seconds):
        for pace in self.paces:
            pace(seconds)
        self.at += seconds

    def perf(self):
        self.sleep(self.STEP)
        return self.at

    now = perf


class Module:

    """One of a node's IO modules: a read, and the writer and keys it takes, if any;
    `ranges` bound what it takes, `limits` ({key: {'LL': ..}}) trip a run on what it reads."""

    def __init__(self, read=None, writer=None, writes=(), ranges=None, limits=None):
        self.read, self.writer, self.writes = read, writer, tuple(writes)
        self.ranges, self.limits = dict(ranges or {}), dict(limits or {})


class Node(Endpoint):

    """One board: `capabilities()` first, then `source(module)` and `sink(module)` for a
    loop, `actuator(kind)` for a machine. `identity`: type, device, link (the bus), unit."""

    #: Units by key, where the key says it; a family adds its own.
    UNITS = {'volts': 'V', 'amps': 'A', 'degrees': 'deg', 'seconds': 's', 'temp': 'C',
             'soc': '1'}

    #: The actuators this node can be, by kind: {'joint': Joint, ..}.
    ACTUATORS = {}

    def __init__(self, name, identity, modules):
        self.name, self.identity, self.modules = name, dict(identity), dict(modules)

    @property
    def type(self):
        return self.identity.get('type')

    def state(self):
        return dict(self.identity, name=self.name, modules=list(self.modules))

    def capabilities(self, *modules):
        """Every channel of the named modules (all by default), each read once."""
        out = []
        for name in modules or self.modules:
            module = self.modules[name]
            prefix = '%s.%s.' % (self.name, name)
            if module.read is not None:
                out += [Channel(prefix + key, 'in', self.UNITS.get(key.rpartition('.')[2], ''),
                                None, None) for key in sorted(flat(module.read() or {}))]
            out += [Channel(prefix + key, 'out', self.UNITS.get(key, ''),
                            *module.ranges.get(key, (None, None))) for key in module.writes]
        return out

    def source(self, module):
        """The module as a loop's source."""
        return Polled(self.modules[module].read)

    def sink(self, module):
        """The module as a loop's sink."""
        return self.modules[module].writer

    def actuator(self, kind, **settings):
        """This node as one of its ACTUATORS."""
        if kind not in self.ACTUATORS:
            raise MachineError('%s (%s) is no %s - it offers %s' % (
                self.name, self.type, kind, ', '.join(self.ACTUATORS) or 'none'))
        return self.ACTUATORS[kind](self, **settings)

    def identify(self, arming=None, again=False):
        """What a measurement says this board carries, e.g. {'hz': ..}: identical boards on
        a bus are told apart by it, never by a name. {} where nothing moves."""
        return {}

    def couple(self, machine):
        """A stand-in's physics: what it sees of the machine it serves. A board sees the world."""

    def told(self, clock) -> bool:
        """Whether this node runs on `clock` (`Told`) from now - a stand-in's world moved by
        its sleeps alone -, on the wall's again with None; a board keeps its own."""
        return False

    def clock(self):
        """(clock, sleep) for a Loop over this node: the wall's unless the node keeps its own."""
        return time.perf_counter, time.sleep

    def close(self):
        pass


class Nodes:

    """Nodes by name, in the order given."""

    def __init__(self, nodes):
        self.nodes = {}
        for node in nodes:
            if node.name in self.nodes:
                raise MachineError('two nodes named %s - name one' % node.name)
            self.nodes[node.name] = node

    @classmethod
    def discover(cls, port=None, execution_mode=HARDWARE, units=range(1, 17), peripherals=None,
                 families=FAMILIES, **kw):
        """Every board of every installed family on every bus this host reaches - `port`'s alone where one is
        named -, and the robot's other boards: `peripherals`, or off the bench the stand-in's pack and camera -
        an emulator runs the coaxial boards alone."""
        found = []
        try:
            for family in families:
                if importlib.util.find_spec(family.partition('.')[0]) is None:
                    continue
                found += importlib.import_module(family).discover(
                    port=port, execution_mode=execution_mode, units=units, **kw)
            if peripherals is None and execution_mode is not HARDWARE:
                from machine.rig.simulated import SimulatedBms, SimulatedCamera
                peripherals = [SimulatedBms(), SimulatedCamera()]
            return cls(found + list(peripherals or ()))
        except BaseException:
            for node in found:
                with suppress(Exception):
                    node.close()
            raise

    def of_type(self, kind):
        """The nodes of one type: 'bldc_inverter', 'bms', 'camera'."""
        return [node for node in self if node.type == kind]

    def offering(self, kind):
        """The nodes that can be a `kind` of actuator."""
        return [node for node in self if kind in node.ACTUATORS]

    def __getitem__(self, name):
        return self.nodes[name]

    def __iter__(self):
        return iter(self.nodes.values())

    def __len__(self):
        return len(self.nodes)

    def capabilities(self, *modules):
        return [c for node in self for c in node.capabilities(*modules)]

    def card(self, *modules, keys=None):
        """One line a node and direction: 'in' keys with units, 'out' keys with ranges.
        `keys` keeps only those keys (e.g. ('degrees', 'theta'))."""
        lines = []
        for node in self:
            lines.append('%s: %s %s, %s unit %s' % (
                node.name, node.type, node.identity['device'], node.identity['link'],
                node.identity['unit']))
            for direction in ('in', 'out'):
                shown = []
                for c in node.capabilities(*modules):
                    key = c.name[len(node.name) + 1:]
                    if c.direction != direction or (keys and key.rpartition('.')[2] not in keys):
                        continue
                    span = ' %g..%g' % (c.low, c.high) if c.low is not None else ''
                    shown.append('%s%s%s' % (key, ' ' + c.unit if c.unit else '', span))
                if shown:
                    lines.append('  %-3s %s' % (direction, ', '.join(shown)))
        return '\n'.join(lines)

    def loop(self, inputs=(), outputs=(), **kw):
        """A Loop whose sources are the '<node>.<module>' inputs and sinks the outputs."""
        def pick(spec):
            node, _, module = spec.partition('.')
            if node not in self.nodes or module not in self.nodes[node].modules:
                raise MachineError('no module %s - nodes %s; modules %s'
                                   % (spec, ', '.join(self.nodes),
                                      ', '.join(next(iter(self)).modules) if self.nodes else '-'))
            return self.nodes[node], module
        picked = [(s, pick(s)) for s in inputs]
        sources = {spec: node.source(module) for spec, (node, module) in picked}
        sinks = {spec: node.sink(module) for spec, (node, module)
                 in ((s, pick(s)) for s in outputs)}
        if picked and 'clock' not in kw and 'sleep' not in kw:
            kw['clock'], kw['sleep'] = picked[0][1][0].clock()
        return Loop(sources, sinks, **kw)

    def close(self):
        first = None
        for node in self:
            try:
                node.close()
            except Exception as exc:
                if first is None:
                    first = exc
        if first is not None:
            raise first

    def __enter__(self):
        return self

    def __exit__(self, *_exc):
        self.close()
