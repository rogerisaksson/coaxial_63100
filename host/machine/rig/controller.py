"""A controller: feedback loops over named float channels, sources in, sinks out.

    loop = Loop(sources={'drive': Polled(drive.state)}, sinks={'drive': drive})
    loop.add('speed', Feedback(SpeedPI(...), setpoint='w_target',
                               measured='drive.omega_hat', command='iq_ref',
                               sink='drive.iq_ref', prefilter=Slew(157.0),
                               measure=Gain(1 / 7), estimator=SpeedKalman(...)))
    loop.write(w_target=100.0)       # the hook: any channel - a script, a plan, a model
    loop.run(2.0); loop.move(2.0, w_target=50.0); loop.follow(steps)
    loop.read()                      # every channel after the last pass
    loop.save(path); Loop.load(path, sources, sinks); with loop.saving(path): ...

A feedback steps prefilter, measure, estimator, regulator; loops step in the order added.
A source's read() lands as '<source>.<key>' - nested dicts and lists as '<key>.<sub>',
numbers and bools (0/1) only; a source or sink name may itself be dotted ('knee.drive'). A
`Batch` answers several sources' channels, named, from one call a pass.
A channel read before its writer steps holds the last pass's value. Under it: parts wired
port by port (plug, wire, route) for what is not a feedback.
"""
import atexit
import contextlib
import json
import threading
import time

from machine.errors import MachineError, each
from machine.rig.parts import PI
from machine.rig.roles import Controller, Estimator, Filter, Input, Part, Regulator


def _float(value):
    """A number as a float, a bool as 0/1; anything else None."""
    if isinstance(value, bool):
        return 1.0 if value else 0.0
    if isinstance(value, (int, float)):
        return float(value)
    return None


def flat(reading, prefix=''):
    """{channel: float} of a reading: nested dicts and lists by dotted key, numbers only."""
    items = reading.items() if isinstance(reading, dict) else enumerate(reading)
    out = {}
    for key, value in items:
        name = prefix + str(key)
        if value.__class__ is float:
            out[name] = value
            continue
        if isinstance(value, (dict, list, tuple)):
            out.update(flat(value, name + '.'))
            continue
        f = _float(value)
        if f is not None:
            out[name] = f
    return out


class Feedback:

    """One feedback loop: setpoint -> prefilter -> (+) -> regulator -> command -> sink;
    measured -> measure -> estimator -> back into (+). A slot is a part or None; a channel
    None is unwired, but `command`, `ref`, `value`, `estimate` default to '<loop>/<name>'."""

    SLOTS = {'prefilter': Filter, 'measure': Filter, 'estimator': Estimator,
             'regulator': Regulator}
    #: The slots as a pass steps them: a ramp begins where the estimate stands.
    PASS = ('measure', 'estimator', 'prefilter', 'regulator')
    IO = ('setpoint', 'measured', 'command', 'sink', 'ref', 'value', 'estimate')

    def __init__(self, regulator=None, setpoint=None, measured=None, command=None, sink=None,
                 prefilter=None, measure=None, *, estimator=None, ref=None, value=None,
                 estimate=None):
        self.regulator = regulator or PI()
        self.prefilter, self.measure, self.estimator = prefilter, measure, estimator
        self.setpoint, self.measured, self.command, self.sink = setpoint, measured, command, sink
        self.ref, self.value, self.estimate = ref, value, estimate

    def slots(self):
        return {slot: getattr(self, slot) for slot in self.SLOTS}

    def config(self):
        return dict({k: getattr(self, k) for k in self.IO},
                    slots={s: _spec(p) if p is not None else None
                           for s, p in self.slots().items()})

    @classmethod
    def of(cls, cfg):
        slots = {s: _part(spec) if spec else None for s, spec in cfg['slots'].items()}
        return cls(**slots, **{k: cfg[k] for k in cls.IO})


class Loop(Controller):

    """Sources, feedback loops in order, sinks; one pass = read, step, write."""

    def __init__(self, sources, sinks, feedbacks=None, parts=None, wires=None, outputs=None,
                 rate_hz=25.0, *, clock=time.perf_counter, sleep=time.sleep):
        self.sources, self.sinks = dict(sources), dict(sinks)
        self.parts, self.feedbacks = dict(parts or {}), {}
        self.wires, self.outputs, self.setpoints = {}, {}, set()
        hz = float(rate_hz)
        if not hz > 0.0:
            raise MachineError('rate_hz must be positive, got %r' % (rate_hz,))
        self.pause = 1.0 / hz
        self._clock, self._sleep = clock, sleep
        self.bus = {'t': 0.0}
        self._laid = None
        self.wire(**(wires or {}))
        self.route(**(outputs or {}))
        for name, feedback in (feedbacks or {}).items():
            self.add(name, feedback)

    # -- feedback loops ----------------------------------------------------------------

    def add(self, name, feedback):
        """A feedback loop in as `name` - in place of one so named, else last."""
        if '.' in name or '/' in name:
            raise MachineError('a loop name has no . or /: %r' % name)
        order = list(self.feedbacks)
        if name in self.feedbacks:
            self.remove(name)
        else:
            order.append(name)
        self.feedbacks[name] = feedback
        self.feedbacks = {n: self.feedbacks[n] for n in order}
        f = feedback
        command, ref, value, est = (getattr(f, k) or '%s/%s' % (name, k)
                                    for k in ('command', 'ref', 'value', 'estimate'))
        setpoint, measured = f.setpoint, f.measured
        if f.measure is not None:
            self.plug(name + '/measure', f.measure, x=measured, y=value)
            measured = value
        if f.estimator is not None:
            self.plug(name + '/estimator', f.estimator, measured=measured, command=command,
                      estimate=est)
            measured = est
        if f.prefilter is not None:
            stands = {'stands': measured} if 'stands' in f.prefilter.INPUTS else {}
            self.plug(name + '/prefilter', f.prefilter, x=setpoint, y=ref, **stands)
            setpoint = ref
        self.plug(name + '/regulator', f.regulator, setpoint=setpoint, measured=measured,
                  command=command)
        if f.sink:
            self.route(**{f.sink: command})
        self._order()
        return feedback

    def remove(self, name):
        """The feedback loop `name` out, its parts and its sink route with it."""
        feedback = self.feedbacks.pop(name)
        for part in [p for p in self.parts if p.startswith(name + '/')]:
            self.unplug(part)
        if feedback.sink and feedback.sink in self.outputs:
            self.route(**{feedback.sink: None})
        return feedback

    def _order(self):
        """Feedback loops' parts in loop order and slot order, then the free parts."""
        self._laid = None
        owned = ['%s/%s' % (n, s) for n in self.feedbacks for s in Feedback.PASS]
        self.parts = dict([(p, self.parts[p]) for p in owned if p in self.parts]
                          + [(p, q) for p, q in self.parts.items() if p not in owned])

    # -- wiring ------------------------------------------------------------------------

    def ports(self):
        return ['%s.%s' % (n, p) for n, part in self.parts.items()
                for p in part.INPUTS + part.OUTPUTS]

    def wire(self, **wires):
        """'<part>.<port>': channel; None unwires it."""
        self._laid = None
        for key, channel in wires.items():
            if key not in self.ports():
                raise MachineError('no port %s - there are %s' % (key, ', '.join(self.ports())))
            if channel is None:
                self.wires.pop(key, None)
            else:
                self.wires[key] = channel
        return dict(self.wires)

    def route(self, **outputs):
        """'<sink>.<key>': channel, written to that sink every pass; None drops it."""
        self._laid = None
        for key, channel in outputs.items():
            if key.rpartition('.')[0] not in self.sinks:
                raise MachineError('no sink %s - there are %s' % (key, ', '.join(self.sinks)))
            if channel is None:
                self.outputs.pop(key, None)
            else:
                self.outputs[key] = channel
        return dict(self.outputs)

    def plug(self, name, part, before=None, **ports):
        """`part` in as `name` - in place of one so named, else before `before`, else last -
        and its ports wired: plug('kf', SpeedKalman(...), before='pi', measured='w')."""
        items = list(self.parts.items())
        names = [n for n, _ in items]
        if name in names:
            items[names.index(name)] = (name, part)
        else:
            items.insert(names.index(before) if before else len(items), (name, part))
        self.parts = dict(items)
        own = set(part.INPUTS + part.OUTPUTS)
        for key in [k for k in self.wires if k.partition('.')[0] == name]:
            if key.partition('.')[2] not in own:
                del self.wires[key]
        return self.wire(**{'%s.%s' % (name, port): ch for port, ch in ports.items()})

    def unplug(self, name):
        self._laid = None
        part = self.parts.pop(name)
        for key in [k for k in self.wires if k.partition('.')[0] == name]:
            del self.wires[key]
        return part

    def source_of(self, channel):
        """The source a channel comes from, or None."""
        return next((s for s in sorted(self.sources, key=len, reverse=True)
                     if channel.startswith(s + '.')), None)

    def reads(self):
        """Every channel a part reads or a sink is written from."""
        return ({ch for key, ch in self.wires.items()
                 if key.rpartition('.')[2] in self.parts[key.rpartition('.')[0]].INPUTS}
                | set(self.outputs.values()))

    def targets(self):
        """What a feedback loop is told: each one's setpoint channel."""
        return [f.setpoint for f in self.feedbacks.values() if f.setpoint]

    def controlled(self):
        """What each feedback loop holds: the channel its regulator measures."""
        return [self.wires['%s/regulator.measured' % n] for n in self.feedbacks
                if '%s/regulator.measured' % n in self.wires]

    def channel_of(self, name, port):
        """Where a part's port reads or publishes."""
        return self.wires.get('%s.%s' % (name, port), '%s.%s' % (name, port))

    def channels(self):
        """Every channel a pass knows: the sources' (read now if never read), the parts',
        the setpoints'."""
        if not any(self.source_of(k) for k in self.bus):
            self._read_sources()
        return sorted(set(self.bus) | set(self.wires.values()) | set(self.outputs.values())
                      | {self.channel_of(n, p) for n, part in self.parts.items()
                         for p in part.OUTPUTS})

    # -- the verbs ---------------------------------------------------------------------

    def state(self):
        return {'bus': dict(self.bus), 'wires': dict(self.wires), 'outputs': dict(self.outputs)}

    def write(self, **channels):
        """The hook: setpoints on any channel, floats (a bool is 0/1)."""
        for key, value in channels.items():
            f = _float(value)
            if f is None:
                raise MachineError('%s: a channel carries a float, not %r' % (key, value))
            self.bus[key] = f
            self.setpoints.add(key)
        return {k: self.bus[k] for k in channels}

    def read(self, count=None, timeout=None):
        return dict(self.bus)

    def reset(self):
        """Every part back to rest; the bus to its setpoints."""
        for part in self.parts.values():
            part.reset()
        self.bus = {'t': 0.0, **{k: self.bus[k] for k in self.setpoints if k in self.bus}}

    def _lay(self):
        """The pass as tables, laid again after any rewiring: each source with its name (None:
        a `Batch`, once however many names it has), each part with its inputs' channels and its
        outputs', each sink with its keys' channels. Looked up a pass, the 27 drives of a body
        with mass cost 0.16 of its 1.37 ms."""
        reads, batches = [], set()
        for name, source in self.sources.items():
            if not isinstance(source, Batch):
                reads.append((source, name))
            elif id(source) not in batches:
                batches.add(id(source))
                reads.append((source, None))
        steps = [(name, part, tuple((p, self.wires['%s.%s' % (name, p)]) for p in part.INPUTS
                                    if '%s.%s' % (name, p) in self.wires),
                  {p: self.channel_of(name, p) for p in part.OUTPUTS})
                 for name, part in self.parts.items()]
        writes = {}
        for key, channel in self.outputs.items():
            sink, _, what = key.rpartition('.')
            writes.setdefault(sink, []).append((what, channel))
        self._laid = (reads, steps, [(self.sinks[k], tuple(w)) for k, w in writes.items()])
        return self._laid

    def _read_sources(self):
        for source, name in (self._laid or self._lay())[0]:
            got = source.read()
            if name is None:
                self.bus.update(got)
                continue
            if got.get('fault'):
                raise MachineError('%s faulted mid-loop - %s; the loop is over'
                                   % (name, got['fault']))
            self.bus.update(flat(got, name + '.'))

    def poll(self):
        """What a pass would see, nothing commanded: the sources read, each feedback's
        measure stepped at dt 0 (no state moves), nothing written."""
        self._read_sources()
        for name in self.feedbacks:
            part = self.parts.get(name + '/measure')
            if part is not None:
                x = self.bus.get(self.wires.get(name + '/measure.x', ''), 0.0)
                self.bus[self.channel_of(name + '/measure', 'y')] = float(
                    part.step(0.0, x=x)['y'])
        return dict(self.bus)

    def step(self, dt):
        """One pass; every channel after it."""
        self._read_sources()
        _reads, steps, writes = self._laid or self._lay()
        bus = self.bus
        for name, part, ins, outs in steps:
            for port, value in part.step(dt, **{p: bus.get(ch, 0.0) for p, ch in ins}).items():
                bus[outs.get(port) or self.channel_of(name, port)] = float(value)
        for sink, pairs in writes:
            sink.write(**{what: bus.get(ch, 0.0) for what, ch in pairs})
        bus['t'] += dt
        return dict(bus)

    def run(self, seconds, watch=None):
        """Serve the loop for `seconds` of the clock; `watch(loop)` after every pass, and a
        true answer ends the block."""
        rows = []
        last = start = self._clock()
        while self._clock() - start < seconds:
            now = self._clock()
            # a block's first pass takes no time: stepped at 1e-6 s, a rate read the angle a
            # drive turned between blocks as 7549 rad/s and braked a rotor at 900 rpm into reverse
            rows.append(self.step(max(now - last, 1e-6) if rows else 0.0))
            last = now
            if watch is not None and watch(self):
                break
            self._sleep(self.pause)
        return rows

    def move(self, seconds, watch=None, **setpoints):
        self.write(**setpoints)
        return self.run(seconds, watch)

    def follow(self, steps, watch=None):
        """Setpoints in sequence: (seconds, {channel: value}) pairs - a table, or a
        generator that plans each block from what the loop reads."""
        rows = []
        for seconds, setpoints in steps:
            rows += self.move(seconds, watch, **setpoints)
        return rows

    def off(self):
        """Every paced part stopped, every sink to its safe state."""
        for part in self.parts.values():
            if isinstance(part, Paced):
                part.stop()
        out = {}
        each([lambda n=name, s=sink: out.__setitem__(n, s.off()) for name, sink in self.sinks.items()])
        return out

    # -- kept ---------------------------------------------------------------------------

    def config(self):
        """Feedback loops, free parts and their wires, setpoints: what save() writes."""
        routed = {f.sink for f in self.feedbacks.values() if f.sink}
        free = [p for p in self.parts if p.partition('/')[0] not in self.feedbacks]
        return {'rate_hz': 1.0 / self.pause,
                'feedbacks': {n: f.config() for n, f in self.feedbacks.items()},
                'parts': {n: _spec(self.parts[n]) for n in free},
                'wires': {k: v for k, v in self.wires.items() if k.partition('.')[0] in free},
                'outputs': {k: v for k, v in self.outputs.items() if k not in routed},
                'setpoints': {k: self.bus[k] for k in sorted(self.setpoints) if k in self.bus}}

    def save(self, path):
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(self.config(), handle, indent=1)
        return path

    @classmethod
    def load(cls, path, sources, sinks, **kw):
        """A saved loop on live sources and sinks, by their names."""
        with open(path, encoding='utf-8') as handle:
            cfg = json.load(handle)
        loop = cls(sources, sinks, {n: Feedback.of(f) for n, f in cfg['feedbacks'].items()},
                   {n: _part(s) for n, s in cfg['parts'].items()}, cfg['wires'],
                   cfg['outputs'], rate_hz=cfg['rate_hz'], **kw)
        loop.write(**cfg['setpoints'])
        return loop

    @contextlib.contextmanager
    def saving(self, path):
        """The block, then save(path) however it ended."""
        try:
            yield self
        finally:
            self.save(path)

    def save_at_exit(self, path):
        atexit.register(self.save, path)
        return path

    def __str__(self):
        from machine.rig.wiring import diagram
        return diagram(self, colour=False)


def _spec(part):
    if isinstance(part, Paced):
        return dict(_spec(part.part), hz=1.0 / part.pause)
    return {'kind': type(part).__name__, 'params': part.params()}


def _part(spec):
    kind = Part.KINDS.get(spec['kind'])
    if kind is None:
        raise MachineError('no part kind %s in this process - import the module that defines it; '
                       'known: %s' % (spec['kind'], ', '.join(sorted(Part.KINDS))))
    part = kind(**spec['params'])
    return Paced(part, spec['hz']) if 'hz' in spec else part


class _Run:

    """One thread's run of a paced part: whether it is let go, what it laid last, its fault."""

    def __init__(self):
        self.gone, self.ready, self.out, self.fault = threading.Event(), threading.Event(), {}, None


class Paced:

    """A part on its own thread at its own rate, answering the loop with its latest outputs.
    `feed()` -> {port: float} refreshes inputs between passes (an estimator faster than
    the loop reading its own measurement)."""

    def __init__(self, part, hz, feed=None, clock=time.perf_counter, sleep=time.sleep):
        rate = float(hz)
        if not rate > 0.0:
            raise MachineError('hz must be positive, got %r' % (hz,))
        self.part, self.pause, self.feed = part, 1.0 / rate, feed
        self._clock, self._sleep = clock, sleep
        self._lock, self._part_lock = threading.Lock(), threading.Lock()
        self._inputs, self.steps = {}, 0
        #: The run at hand with its thread, None while none runs. A flag for each of its ends outlived it: a thread
        #: `stop` had not waited out went on beside the next, two on one part.
        self._running: tuple[_Run, threading.Thread] | None = None

    #: How long `stop` waits for a part amid a step, s: one later still steps its last beside nothing.
    STOP_S = 5.0

    INPUTS = property(lambda self: self.part.INPUTS)
    OUTPUTS = property(lambda self: self.part.OUTPUTS)
    PARAMS = property(lambda self: self.part.PARAMS)

    def params(self):
        return self.part.params()

    def configure(self, **params):
        with self._part_lock:
            return self.part.configure(**params)

    def step(self, dt, **inputs):
        with self._lock:
            self._inputs = inputs
            if self._running is None:
                run = _Run()
                self._running = run, threading.Thread(target=self._run, args=(run,), daemon=True)
                self._running[1].start()
            run = self._running[0]
        run.ready.wait()
        if run.fault is not None:
            raise MachineError('%s faulted on its own thread: %s' % (type(self.part).__name__, run.fault)) \
                from run.fault
        with self._lock:
            return dict(run.out)

    def _run(self, run):
        """The part paced till `run` is let go; its fault kept and its loop woken to hear it - a part faulting before
        its first outputs held the loop's step waiting for good, one faulting later left it the last outputs unsaid."""
        last = self._clock()
        try:
            while not run.gone.is_set():
                now = self._clock()
                with self._lock:
                    inputs = dict(self._inputs)
                if self.feed is not None:
                    inputs.update(self.feed())
                with self._part_lock:
                    if run.gone.is_set():           # let go as it waited for the part: the next run's now
                        return
                    out = self.part.step(max(now - last, 1e-6) if self.steps else 0.0, **inputs)
                last = now
                with self._lock:
                    run.out = out
                    self.steps += 1
                run.ready.set()
                self._sleep(self.pause)
        except Exception as e:  # told the loop at its next step
            run.fault = e
        finally:
            run.ready.set()

    def reset(self):
        with self._part_lock:
            self.part.reset()

    def stop(self):
        with self._lock:
            running, self._running = self._running, None
        if running is not None:
            run, thread = running
            run.gone.set()
            thread.join(timeout=self.STOP_S)


class Polled(Input):

    """Any call that answers a dict, as a source: `Polled(drive.state)`."""

    def __init__(self, call):
        self.call = call

    def state(self):
        return self.call()

    def read(self, count=None, timeout=None):
        return self.call()


class Batch(Polled):

    """Several sources as one call answering their channels, each named '<source>.<key>': the
    loop reads it once a pass, under however many source names it is given."""
