"""The robot's worker process on its latent loop: paced to the clock, commands heard, state said."""
import ctypes
import functools
import gc
import math
import os
import queue
import time
from contextlib import suppress
from typing import Any
from machine.process import apart, fallen, felt, gaits, governed, sprung, worker_heard as _wh, worn
from machine.world import physics, referee, steps
from machine.body.figure import JOINTS
from machine.senses import edge
from machine.way import flight, indoors, peek, planner
from machine.law import latent, modal, se2
from machine.eyes import vision
from machine.identify import wear, wear_movers, wear_told
from machine.errors import BusFault, MachineError, noop as _noop

JUMP_CLEAR_S, JUMP_NONE_S, LATERAL_SWAY_EPS, GAIN_ACTIVE_EPS = (
    _wh.JUMP_CLEAR_S, _wh.JUMP_NONE_S, _wh.LATERAL_SWAY_EPS, _wh.GAIN_ACTIVE_EPS)
ZERO_TWIST, TINY_TWIST, STANCE_FLOOR, PACE_REST_DIV, STATE_QUEUE_CAP = (
    _wh.ZERO_TWIST, _wh.TINY_TWIST, 0.5, 4.0, 8)
heard, told_floor, told_rest = _wh.heard, _wh.told_floor, _wh.told_rest

#: A hop's charge, 0 to 1, when a `hop` is said without one (the page says it with; tools/sim/knobs.py `charge`).
HOP_CHARGE = 0.0
#: The robot's wear is read no further off the plumb than this (cosine, 60 deg): its bands were measured upright, and of 42
#: lies risen from the one not stood up from had four drives read wrong as it rolled over and told a share of their torque.
LEANS_COS = 0.5
#: A pass of the robot's world, s; its drives' torque, power and watts averaged over AVERAGE_S; a wear
#: window's passes.
DT = 1.0 / sprung.RATE_HZ
#: The environment's port the robot's loop's layers are served on (`introspect.attach`), unset none.
TELEMETRY = 'COAXIAL_TELEMETRY'
K = DT / sprung.AVERAGE_S
#: The commands only the robot's own process gives (`apply`), never `Running.send`: a checkpoint unpickles the
#: file it names, a hot swap compiles and runs code, a link taps shared memory. `send` is what a terminal's wire
#: reaches (`fusta_net`), and a checkpoint sent there ran any pickle a peer named.
OWN = ('checkpoint', 'hotswap', 'link')
#: What the robot's process says each WRITING_S as it ends with a recording its writer is yet to finish (`_written`).
WRITING, WRITING_S = {'writing': True}, 0.25


def _read_suite(texts):
    if texts is None:
        return None
    from machine.texts import dsp
    return dsp.read(dsp.SUITE, texts)


def session(every=sprung.STACK_EVERY, walks=False, heard=None, texts=None, ber=0.0,
            tier='in-process') -> dict[str, Any]:
    """The robot's run on the loop, paced by nothing, of its texts `texts` ({key: text}: the robot's
    gym's and the suite's) where given, else their files': its world `g`, the gym and what it says,
    the last refusal, when the robot fell, its drives' torque, power and watts, the epoch - a world
    laid anew each - and the passes in it. Each command heard goes to `heard` (a list's append, a queue's put)
    as (epoch, pass, t, command), each epoch's lay first."""
    suite = _read_suite(texts)
    s: dict[str, Any] = {
         'every': every, 'walks': walks, 'gym_name': sprung.GYMS[0], 'gym': sprung.entries(texts=texts, suite=suite),
         'texts': texts, 'suite': suite, 'each': [], 'links': [], 'tier': tier,
         'refused': None, 'epoch': -1, 'ratio': 1.0, 'headroom': 1.0, 'heard': heard or _noop,
         'ber': ber, 'worn': worn.Here(DT)}
    s['says'] = [s['gym_name']] + [entry[0] for entry in s['gym']]
    laid(s)
    return s


def _collect_cycles():
    # the last world let go whole: its parts, its law's body and their MuJoCo data hang in cycles the
    # collector alone frees, and its full passes count objects, blind to a world's native memory - left to
    # them, 16 worlds laid anew held 914 MB, a pass freeing 632 MB in 78 ms. Passes till one finds none: a
    # finalizer's garbage is freed a pass on
    while gc.collect():
        pass


def _ended(was):
    """The epoch that `was` ended: what kept its frames, and its world."""
    if was['keep'] is not None:
        was['keep'].close()
    was['world'].close()


def laid(s):
    """A new epoch: the robot's world laid anew, standing (walking where `walks`); camera ended,
    planner and vision kept."""
    import numpy as np
    was = s.get('g')
    if was is not None:
        _ended(was)
    g = s['g'] = sprung.laid(s['every'], texts=s['texts'], suite=s['suite'],
                             gym=s['gym'] if s.get('gym_name') == sprung.GYMS[0] else None,
                             tier=s.get('tier', 'in-process'))
    if was is not None:
        g['planner'], g['vision'], g['tread'] = was['planner'], was['vision'], was['tread']
    relaid = was is not None
    del was
    if s['walks']:
        sprung.walked(g)
    edge.noise(g['world'], s['ber'], seed=s['epoch'] + 2)
    n = len(g['world'].peak)
    torque, power = np.zeros(n), np.zeros(n)
    _paired, averaged, address = referee.passing()
    from tools.cores import quick_law
    s.update(fallen_at=None, shutdown=None, torque=torque, power=power, watts=0.0, epoch=s['epoch'] + 1,
             passes=0, wear=wear_movers.laid(g['body']), _wear_y=np.zeros(edge.SENSED), felt=felt.Kept(g['world']),
             _avg=(averaged, ctypes.byref(g['world'].passing), address(torque), address(power)))
    s['_post'] = quick_law.post_laid(s, K)
    s['worn'].laid(s['wear'])
    s['wear_told'] = wear_told.told(s['wear'])
    g['world'].trim[:] = 1.0
    if relaid:
        _collect_cycles()
    s['heard']((s['epoch'], 0, g['t'], {'laid': {'every': s['every'], 'walks': s['walks'], 'gym': s['gym_name'],
                                                 'room': physics.ROOM, 'sight': physics.SIGHT}}))


def _on_record(s, command):
    from machine.process import watch
    try:
        watch.recorded(s, command['record'])
    except (MachineError, OSError, ValueError) as error:
        s['refused'] = str(error)


def _on_link(s, command):
    from machine.process import tap
    try:
        hook, link = tap.attached(command['link'])
    except (MachineError, OSError, ValueError) as error:
        s['refused'] = str(error)
        return
    s['each'].append(hook)
    s['links'].append(link)


def _on_checkpoint(s, command):
    from machine.process import hotswap
    s['hotswap_last'], s['refused'] = hotswap.apply_checkpoint(s, command['checkpoint']), None


def _on_hotswap(s, command):
    from machine.process import hotswap
    s['hotswap_last'], s['refused'] = hotswap.apply_hotswap(s, command['hotswap']), None


def _on_gym(s, command):
    if command['gym'] not in sprung.GYMS:
        return
    s['gym_name'], s['gym'] = command['gym'], sprung.entries(name=command['gym'], texts=s['texts'], suite=s['suite'])
    s['says'], s['refused'] = [command['gym']] + [entry[0] for entry in s['gym']], None


_PRE_HEARD = {
    'checkpoint': _on_checkpoint,
    'hotswap': _on_hotswap,
    'gym': _on_gym,
}


def apply(s, command):
    """`command` heard at this pass, logged before it is done; a restart lays a new epoch, a link a
    tuner's hook on each pass (`tap.attached`). A recording begun or ended (`watch.recorded`)
    is not the robot's own: never logged, never replayed."""
    if 'record' in command:
        _on_record(s, command)
        return
    s['heard']((s['epoch'], s['passes'], s['g']['t'], command))
    if command.get('restart'):
        laid(s)
        s['refused'] = None
    if 'link' in command:
        _on_link(s, command)
    try:
        for key, fn in _PRE_HEARD.items():
            if key in command:
                fn(s, command)
        if 'text' in command:
            s['refused'] = None
            command = dict(command, entries=sprung.entries(command['text']))
        heard(s['g'], s['gym'], command)
        if 'scenario' in command:
            s['fallen_at'] = None
            s['worn'].emptied()
    except (SyntaxError, MachineError) as error:
        s['refused'] = str(error)


def spawned(here=False):
    """(the robot's planner, its vision - in this process where `here` -, its peeks' planner, the
    robot's wear) apart, spawned and booting, before its laying (`session`) and beside it: spawned after
    it, the robot's vision's boot held its first pass (`readied`), a third of its cold start."""
    up = []
    try:
        told, peeker = planner.Planner(), planner.Planner()
        for p in (told, peeker):
            p.start()
            up.append(p)
        if here:
            seen = vision.Here()
        else:
            seen = vision.Apart()
            seen.start()
            up.append(seen)
        worn_p = worn.Apart(DT)
        up.append(worn_p)
        worn_p.start()
        return told, seen, peeker, worn_p
    except BaseException:
        for p in up:
            p.close()
        raise


def readied(s):
    """The robot's processes apart booted before its first pass - its vision's C warm (`vision.Apart.ready`),
    its camera's model and renderer laid (`camera.Camera.ready`), its wear's body and regressor warm (`worn.ready`) -,
    beside its laying: its vision's boot held its first pass 0.66 s."""
    s['g']['vision'].ready()
    if s['g']['keep'] is not None:
        s['g']['keep'].ready()
    s['worn'].ready()


@functools.cache
def _errand():
    """`machine.way.errand`, imported at the robot's first pass and not walked again each (a package's
    fromlist)."""
    from machine.way import errand
    return errand


@functools.cache
def _cocoon():
    """`machine.way.cocoon`, as `_errand`."""
    from machine.way import cocoon
    return cocoon


@functools.cache
def _caught():
    """`machine.way.caught`, as `_errand`."""
    from machine.way import caught
    return caught


def _step_shutdown(s):
    g, world = s['g'], s['g']['world']
    g['t'] += DT
    world.advance()
    s['passes'] += 1
    s['_post']()
    for hook in s['each']:
        hook(s)


def _retry_cocoon_cut(s, g, kt):
    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    tw_c = _cocoon().refused(g, kt)
    asked = g.get('asked', ZERO_TWIST)
    still = ((sprung.doing(g) in ('stand', 'rest')) and (spd < se2.HALT_M_S)
             and (float(g['a'][modal.STANCE].min()) > STANCE_FLOOR)
             and (float(g['a'][modal.SWINGS].max()) <= 0.0)
             and (float(g['st'][latent.NOW][latent.GAIN]) <= GAIN_ACTIVE_EPS))
    pivoting = abs(float(asked[2])) > TINY_TWIST
    opened = (tw_c == kt) or (math.hypot(tw_c[0], tw_c[1]) > TINY_TWIST >= math.hypot(asked[0], asked[1]))
    if (not _wh.twist_norm_gt(kt, TINY_TWIST)
            or (still and (tw_c == kt or tw_c != asked))
            or (pivoting and opened)):
        _wh.key_told(g, s['gym'], tw_c)


def _step_cocoon(s, g):
    if gaits.in_stunt_transient(g):
        return
    kt = g.get('_key_twist', ZERO_TWIST)
    if _cocoon().blocked(g):
        g['_cocoon_cut'] = (g.get('_errand') is None) and _wh.twist_norm_gt(kt, TINY_TWIST)
        gaits.twist_with_rise(g, s['gym'], _cocoon().refused(g, g['asked']))
    elif g.get('_cocoon_cut') and g.get('_errand') is None and g.get('climb') is None:
        _retry_cocoon_cut(s, g, kt)


def _step_caught(s, g):
    """An arm of the robot's caught round a post as it goes: the errand that frees it begun (`caught.begun`)."""
    er = g.get('_errand')
    if (not g.get('_twist_active') or (er is not None and er['kind'] == 'caught') or g.get('played') is not None
            or gaits.in_stunt_transient(g)):
        return
    caught = _caught()
    side = caught.pinched(g, g['every'] * DT)
    if side is not None:
        caught.begun(g, s['gym'], side, heard)


def _wear_row(s, g, non_law):
    if not non_law:
        return g['sense']
    y, w = g['sense'], s['_wear_y']
    w[:edge.LOAD.start] = y[:edge.LOAD.start]
    w[edge.TAU.start:edge.GIVE.start] = y[edge.TAU.start:edge.GIVE.start]
    return w


def _leans(g):
    """Whether the robot's pelvis leans past LEANS_COS off the plumb, as its IMU has it."""
    _w, x, _y, z = g['sense'][edge.QUAT].tolist()
    return 1.0 - 2.0 * (x * x + z * z) < LEANS_COS


def _step_upright(s, g, world):
    non_law = bool(g['n'] % g['every'])
    if non_law:
        edge.contacts_into(world, s['_wear_y'])
    steps.ahead_early(g, world)
    gaits.halted(g, s['gym'])
    gaits.slowed(g)
    if g.get('_errand') is not None or g.get('relocalize'):
        er_mod = _errand()
        try:
            er_mod.step_errand(g, s['gym'], heard, gaits.heard_say)
        except MachineError as error:       # what it was to do there is refused, no fall
            s['refused'] = str(error)
            _wh.dropped(g)
        told_rest(g, er_mod.resting(g))
    else:
        g['fr'][modal.REST_ON] = 0.0
    flight.climbed(g, s['gym'], _wh.gait_told)
    indoors.trodden(g, DT)
    governed.govern_twist(g, s['gym'], DT)
    if not non_law:
        _step_cocoon(s, g)
        _step_caught(s, g)
    sprung.passed(g, DT)
    if _leans(g):
        s['worn'].emptied()                             # lying, or on its hands and knees, its model does not hold
    elif s['worn'].put(_wear_row(s, g, non_law), world.motor):
        s['worn'].shut(s['passes'])


def _step_wear_due(s, g):
    # a part of the robot's wear's window a pass, or its read apart; its load laid LAND passes on
    # (`worn`): in one pass the window held the robot's world 0.12 s
    t_wear = time.perf_counter()
    said = s['worn'].due(s['passes'], g)
    if said is not None:
        s['wear_told'] = said
        wear.trimmed(said, JOINTS, s['g']['world'].trim)
    s['_wear_s'] = time.perf_counter() - t_wear


def _step_active(s):
    g, world = s['g'], s['g']['world']
    try:
        if s['fallen_at'] is not None:
            fallen.lain(s)
        else:
            _step_upright(s, g, world)
        if s['worn'].due_at is not None:
            _step_wear_due(s, g)
    except BusFault as fault:
        s['shutdown'], s['fallen_at'] = str(fault), g['t']
        edge.off(world)
    except MachineError:
        s['fallen_at'] = g['t']
    finally:
        if world._ahead:
            steps.behind(world)
    s['_post']()
    for hook in s['each']:
        hook(s)


def _relaid(s):
    """The robot at rest where it fell: up by itself (`fallen.relaid`), or a new epoch."""
    if not fallen.relaid(s):
        laid(s)


_STEP_DISPATCH = {'shutdown': _step_shutdown, 'recover': _relaid, 'active': _step_active}


def stepped(s):
    """A pass of the robot's world, judged: fallen, it lies RECOVER_S, then gets up where it lies (`fallen.relaid`) or a new
    epoch is laid; shut down by a bus (`edge.held`), its drives stay off till a restart."""
    if s['shutdown'] is not None:
        key = 'shutdown'
    elif s['fallen_at'] is not None and s['g']['t'] - s['fallen_at'] >= sprung.RECOVER_S:
        key = 'recover'
    else:
        key = 'active'
    _STEP_DISPATCH[key](s)
    s['felt'].passed()


def told(s) -> dict:
    """The robot's state as the page hears it (`sprung.state`), the robot's epoch, its wear, what its skin bore in each pass since
    the last (`felt.Kept.said`) and the robot's docks foreseen (`peek.told`) beside it, as its last window left it."""
    return dict(sprung.state(s['g'], s['torque'], s['power'], s['watts'], s['ratio'], s['fallen_at'],
                             s['says'], refused=s['refused'], headroom=s['headroom']), epoch=s['epoch'], wear=s['wear_told'],
                shutdown=s['shutdown'], docks=peek.told(s), felt=s['felt'].said(s['g']['t']))


class Robot:

    """The robot's session (`session`) as `apart.paced` steps it: the robot's time, its epoch, a
    command applied, a pass - its wear's seconds left out of the pace -, the robot's state told at the robot's
    ratio and headroom."""

    def __init__(self, s):
        self.s = s

    @property
    def t(self):
        return self.s['g']['t']

    @property
    def epoch(self):
        return self.s['epoch']

    def apply(self, command):
        apply(self.s, command)

    def step(self):
        stepped(self.s)
        with suppress(MachineError):
            peek.peeked(self.s)
        return self.s.pop('_wear_s', 0.0)

    def wake(self):
        pf = self.s['g'].get('_prefetch')
        if pf is not None:
            pf.hot()

    def said(self, ratio, headroom=1.0):
        if ratio is not None:
            self.s['ratio'], self.s['headroom'] = ratio, headroom
        return told(self.s)


def _attach_telemetry(s):
    from machine.process import introspect
    return introspect.attach(s, int(os.environ[TELEMETRY]))


def _close_server(server):
    with suppress(Exception):
        server.shutdown()
    with suppress(Exception):
        server.server_close()


def _stop_recording(s):
    from machine.process import watch
    with suppress(Exception):
        watch.recorded(s, None)


def _written(s, states):
    """The robot's session's recordings let go and waited for as their writers write them (`gate_writer.writing`), said on `states`
    each WRITING_S, before anything else of it is closed: the page waits a second past what it hears as it ends this
    process (`Running.close`), its eyes and its planner take longer, and a writer yet to start took its recording along."""
    from machine.rig import gate_writer
    _stop_recording(s)
    for writer in gate_writer.writing():
        while writer.is_alive():
            apart.put(states, dict(WRITING))
            writer.join(timeout=WRITING_S)


def close_session(s):
    if s.get('recording') is not None:
        _stop_recording(s)
    for link in s.get('links', ()):
        with suppress(Exception):
            link.closed()
    g = s.get('g')
    if g is None:
        return
    keep = g.get('keep')
    if keep is not None:
        with suppress(Exception):
            keep.close()
    with suppress(Exception):
        g['world'].close()


def run(commands, states, shown, heard=None, every=sprung.STACK_EVERY, walks=False, realtime=True, *, ber=0.0,
        tier='in-process'):
    """The worker: stands on the loop, paced (`realtime`) or flat out; commands logged to `heard`,
    state said, led no further than `shown` (`apart.paced`). Vision, planner and wear boot warm
    before the first pass (`readied`)."""
    physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, 1.0, 1.0
    booting, s, server = (), None, None
    try:
        booting = spawned()
        s = session(every, walks, heard.put if heard is not None else None, ber=ber, tier=tier)
        s['g']['planner'], s['g']['vision'], s['peeker'], s['worn'] = booting
        s['worn'].laid(s['wear'])
        s['worn'].paced = realtime
        s['gets_up'] = True
        readied(s)
        if os.environ.get(TELEMETRY):
            server = _attach_telemetry(s)
        apart.paced(Robot(s), commands, states, shown=shown, realtime=realtime, say_s=sprung.SAY_S,
                    rest_s=sprung.SAY_S / PACE_REST_DIV, slice_s=sprung.SLICE_S)
        _written(s, states)         # asked to end: one that died says its fault alone
    finally:
        if server is not None:
            _close_server(server)
        if s is not None:
            close_session(s)
        for part in booting:
            with suppress(Exception):
                part.close()


class Running(apart.Apart):

    """The robot's worker process on the loop (`run`, apart): `send` it commands, read its `latest` state
    and the commands it has `heard`, tell it what the robot's page has `shown` - from `shown`, none held
    back till told; laid, it stands at rest unless `walks`."""

    def __init__(self, every=sprung.STACK_EVERY, walks=False, realtime=True, shown=math.inf, ber=0.0,
                 tier='in-process'):
        self._heard = apart.CONTEXT.Queue()
        super().__init__(functools.partial(run, ber=ber, tier=tier), self._heard, every, walks, realtime, states=STATE_QUEUE_CAP,
                         kept=(self._heard,), shown=shown)

    def close(self, wait=1.0, heard=None):
        """The robot's process ended (`Apart.close`), waited for past `wait` s while it says it writes a recording."""
        super().close(wait, heard or (lambda state: state == WRITING))

    def send(self, **command):
        """{'say': the gym's entry by its place, in place of what was to come} | {'walk': True}:
        the robot's walk from rest | {'entries': [(label, wire, names)]} | {'gym': one of GYMS} |
        {'text': orthokinematics, begun now} | {'push': (x, y, z) N, 'seconds': s} |
        {'restart': True}: laid anew | {'record': a file's name, or None}: recorded (`watch.recorded`) |
        {'tread': a share}: how softly it treads in its lodge (`machine.way.indoors`).
        Any other key is refused, said with the robot's state; one of OWN raises, nothing sent."""
        own = sorted(set(command) & set(OWN))
        if own:
            raise MachineError('%s: the robot\'s own process\'s command, not a terminal\'s' % ', '.join(own))
        super().send(**command)

    def heard(self):
        """The commands the robot has heard since this was last asked, (epoch, pass, t, command) each:
        none is dropped, as a state can be - but those its worker had not yet piped as it died, its
        pipe then at its end (EOFError, OSError)."""
        out = []
        try:
            while True:
                out.append(self._heard.get_nowait())
        except (queue.Empty, EOFError, OSError):
            pass
        return out
