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
from machine.process import apart, gaits, governed, sprung, worker_heard as _wh, worn
from machine.world import physics, referee, steps
from machine.body.figure import JOINTS
from machine.senses import edge
from machine.way import peek, planner
from machine.law import latent, modal, se2
from machine.eyes import vision
from machine.identify import wear
from machine.errors import BusFault, MachineError, noop as _noop

JUMP_CLEAR_S, JUMP_NONE_S, LATERAL_SWAY_EPS, GAIN_ACTIVE_EPS = (
    _wh.JUMP_CLEAR_S, _wh.JUMP_NONE_S, _wh.LATERAL_SWAY_EPS, _wh.GAIN_ACTIVE_EPS)
ZERO_TWIST, TINY_TWIST, STANCE_FLOOR, PACE_REST_DIV, STATE_QUEUE_CAP = (
    _wh.ZERO_TWIST, _wh.TINY_TWIST, 0.5, 4.0, 8)
heard, told_floor, told_rest = _wh.heard, _wh.told_floor, _wh.told_rest

#: A hop's charge, 0 to 1, when a `hop` is said without one (the page says it with; tools/sim/knobs.py `charge`).
HOP_CHARGE = 0.0
#: A pass of the robot's world, s; its drives' torque, power and watts averaged over AVERAGE_S; a wear
#: window's passes.
DT = 1.0 / sprung.RATE_HZ
#: The environment's port the robot's loop's layers are served on (`introspect.attach`), unset none.
TELEMETRY = 'COAXIAL_TELEMETRY'
K = DT / sprung.AVERAGE_S


def _identity(_s, value):
    return value


def _read_suite(texts):
    from machine.texts import dsp
    return dsp.read(dsp.SUITE, texts)


_SUITE_OF = (_noop, _read_suite)


def session(every=sprung.STACK_EVERY, walks=False, heard=None, texts=None, ber=0.0,
            tier='in-process') -> dict[str, Any]:
    """The robot's run on the loop, paced by nothing, of its texts `texts` ({key: text}: the robot's
    gym's and the suite's) where given, else their files': its world `g`, the gym and what it says,
    the last refusal, when the robot fell, its drives' torque, power and watts, the epoch - a world
    laid anew each - and the passes in it. Each command heard goes to `heard` (a list's append, a queue's put)
    as (epoch, pass, t, command), each epoch's lay first."""
    suite = _SUITE_OF[texts is not None](texts)
    s: dict[str, Any] = {
         'every': every, 'walks': walks, 'gym_name': sprung.GYMS[0], 'gym': sprung.entries(texts=texts, suite=suite),
         'texts': texts, 'suite': suite, 'each': [], 'links': [], 'tier': tier,
         'refused': None, 'epoch': -1, 'ratio': 1.0, 'headroom': 1.0, 'heard': heard or _noop,
         'ber': ber, 'worn': worn.Here(DT)}
    s['says'] = [s['gym_name']] + [entry[0] for entry in s['gym']]
    laid(s)
    return s


def _close_keep(keep):
    keep.close()


def _close_prev_world(was):
    (_noop, _close_keep)[was['keep'] is not None](was['keep'])
    was['world'].close()


def _carry_vision(g, was):
    g['planner'], g['vision'] = was['planner'], was['vision']


def _collect_cycles():
    # the last world let go whole: its parts, its law's body and their MuJoCo data hang in cycles the
    # collector alone frees, and its full passes count objects, blind to a world's native memory - left to
    # them, 16 worlds laid anew held 914 MB, a pass freeing 632 MB in 78 ms. Passes till one finds none: a
    # finalizer's garbage is freed a pass on
    while gc.collect():
        pass


def laid(s):
    """A new epoch: the robot's world laid anew, standing (walking where `walks`); camera ended,
    planner and vision kept."""
    import numpy as np
    was = s.get('g')
    relaid = was is not None
    (_noop, _close_prev_world)[relaid](was)
    g = s['g'] = sprung.laid(s['every'], texts=s['texts'], suite=s['suite'],
                             gym=(None, s['gym'])[s.get('gym_name') == sprung.GYMS[0]],
                             tier=s.get('tier', 'in-process'))
    (_noop, _carry_vision)[relaid](g, was)
    del was
    (_noop, sprung.walked)[bool(s['walks'])](g)
    edge.noise(g['world'], s['ber'], seed=s['epoch'] + 2)
    n = len(g['world'].peak)
    torque, power = np.zeros(n), np.zeros(n)
    _paired, averaged, address = referee.passing()
    from tools.cores import quick_law
    s.update(fallen_at=None, shutdown=None, torque=torque, power=power, watts=0.0, epoch=s['epoch'] + 1,
             passes=0, wear=wear.laid(g['body']), _wear_y=np.zeros(edge.SENSED),
             _avg=(averaged, ctypes.byref(g['world'].passing), address(torque), address(power)))
    s['_post'] = quick_law.post_laid(s, K)
    s['worn'].laid(s['wear'])
    s['wear_told'] = wear.told(s['wear'])
    g['world'].trim[:] = 1.0
    (_noop, _collect_cycles)[relaid]()
    s['heard']((s['epoch'], 0, g['t'], {'laid': {'every': s['every'], 'walks': s['walks'], 'gym': s['gym_name'],
                                                 'room': physics.ROOM, 'sight': physics.SIGHT}}))


def _on_record(s, command):
    from machine.process import watch
    try:
        watch.recorded(s, command['record'])
    except (MachineError, OSError, ValueError) as error:
        s['refused'] = str(error)


def _on_restart(s):
    laid(s)
    s['refused'] = None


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
    s['gym_name'], s['gym'] = command['gym'], sprung.entries(name=command['gym'], texts=s['texts'], suite=s['suite'])
    s['says'], s['refused'] = [command['gym']] + [entry[0] for entry in s['gym']], None


def _on_text(s, command):
    s['refused'] = None
    return dict(command, entries=sprung.entries(command['text']))


def _on_scenario_applied(s):
    s['fallen_at'] = None
    s['worn'].emptied()


_TEXT_CMD = (_identity, _on_text)


def _apply_command(s, command):
    s['heard']((s['epoch'], s['passes'], s['g']['t'], command))
    (_noop, _on_restart)[bool(command.get('restart'))](s)
    (_noop, _on_link)['link' in command](s, command)
    try:
        (_noop, _on_checkpoint)['checkpoint' in command](s, command)
        (_noop, _on_hotswap)['hotswap' in command](s, command)
        (_noop, _on_gym)[command.get('gym') in sprung.GYMS](s, command)
        command = _TEXT_CMD['text' in command](s, command)
        heard(s['g'], s['gym'], command)
        (_noop, _on_scenario_applied)['scenario' in command](s)
    except (SyntaxError, MachineError) as error:
        s['refused'] = str(error)


_APPLY_ROUTES = (_apply_command, _on_record)


def apply(s, command):
    """`command` heard at this pass, logged before it is done; a restart lays a new epoch, a link a
    tuner's hook on each pass (`tap.attached`). A recording begun or ended (`watch.recorded`)
    is not the robot's own: never logged, never replayed."""
    _APPLY_ROUTES['record' in command](s, command)


def _spawn_vision_apart(up):
    seen = vision.Apart()
    seen.start()
    up.append(seen)
    return seen


def _spawn_vision_here(_up):
    return vision.Here()


_SPAWN_VISION = (_spawn_vision_apart, _spawn_vision_here)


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
        seen = _SPAWN_VISION[bool(here)](up)
        worn_p = worn.Apart(DT)
        up.append(worn_p)
        worn_p.start()
        return told, seen, peeker, worn_p
    except BaseException:
        for p in up:
            p.close()
        raise


def _ready_keep(keep):
    keep.ready()


def readied(s):
    """The robot's processes apart booted before its first pass - its vision's C warm (`vision.Apart.ready`),
    its camera's model and renderer laid (`camera.Camera.ready`), its wear's body and regressor warm (`worn.ready`) -,
    beside its laying: its vision's boot held its first pass 0.66 s."""
    s['g']['vision'].ready()
    (_noop, _ready_keep)[s['g']['keep'] is not None](s['g']['keep'])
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


def _step_shutdown(s):
    g, world = s['g'], s['g']['world']
    g['t'] += DT
    world.advance()
    s['passes'] += 1
    s['_post']()
    for hook in s['each']:
        hook(s)
    return None


def _clear_rest_on(_s, g):
    g['fr'][modal.REST_ON] = 0.0


def _step_errand_pass(s, g):
    er_mod = _errand()
    er_mod.step_errand(g, s['gym'], heard, gaits.heard_say)
    told_rest(g, er_mod.resting(g))


_ERRAND_PASS = (_clear_rest_on, _step_errand_pass)


def _apply_cocoon_retry(s, g, kt, tw_c):
    g['_cocoon_cut'] = (tw_c != kt) and _wh.twist_norm_gt(kt, TINY_TWIST)
    gaits.twist_with_rise(g, s['gym'], tw_c)


def _retry_cocoon_cut(s, g, kt):
    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
    tw_c = _cocoon().refused(g, kt)
    still = ((sprung.doing(g) in ('stand', 'rest')) and (spd < se2.HALT_M_S)
             and (float(g['a'][modal.STANCE].min()) > STANCE_FLOOR)
             and (float(g['a'][modal.SWINGS].max()) <= 0.0)
             and (float(g['st'][latent.NOW][latent.GAIN]) <= GAIN_ACTIVE_EPS))
    fire = (not _wh.twist_norm_gt(kt, TINY_TWIST)) or (still and ((tw_c == kt) or (tw_c != g.get('asked'))))
    (_noop, _apply_cocoon_retry)[fire](s, g, kt, tw_c)


def _apply_cocoon_block(s, g, kt):
    g['_cocoon_cut'] = (g.get('_errand') is None) and _wh.twist_norm_gt(kt, TINY_TWIST)
    gaits.twist_with_rise(g, s['gym'], _cocoon().refused(g, g['asked']))


_COCOON_PASS = (_noop, _retry_cocoon_cut, _apply_cocoon_block)


def _step_cocoon(s, g):
    kt = g.get('_key_twist', ZERO_TWIST)
    can_check = not gaits.in_stunt_transient(g)
    blocked = can_check and bool(_cocoon().blocked(g))
    retry = can_check and (not blocked) and bool(g.get('_cocoon_cut')) and (g.get('_errand') is None)
    _COCOON_PASS[2 * blocked + retry](s, g, kt)


def _shut_worn(s):
    s['worn'].shut(s['passes'])


def _wear_row_law(_s, g):
    return g['sense']


def _wear_row_nonlaw(s, g):
    y, w = g['sense'], s['_wear_y']
    w[:edge.LOAD.start] = y[:edge.LOAD.start]
    w[edge.TAU.start:edge.GIVE.start] = y[edge.TAU.start:edge.GIVE.start]
    return w


_WEAR_ROW = (_wear_row_law, _wear_row_nonlaw)


def _step_upright(s, g, world):
    non_law = bool(g['n'] % g['every'])
    (_noop, edge.contacts_into)[non_law](world, s['_wear_y'])
    steps.ahead_early(g, world)
    gaits.halted(g, s['gym'])
    gaits.slowed(g)
    _ERRAND_PASS[(g.get('_errand') is not None) or bool(g.get('relocalize'))](s, g)
    governed.govern_twist(g, s['gym'], DT)
    (_noop, _step_cocoon)[not non_law](s, g)
    sprung.passed(g, DT)
    (_noop, _shut_worn)[bool(s['worn'].put(_WEAR_ROW[non_law](s, g), world.motor))](s)


def _step_fallen(s, g, world):
    # fallen the robot lies with its drives let go, as the bench's STO drops them: driven on
    # through the fall the rest law fought the ground - 1 658 deg/s, 3 793 N into it
    # supine, 40 deg/s and 45 N let go - the spasm of every fall and tipped lie.
    s['worn'].emptied()
    g['surety'] = 0.0
    edge.felt(world, g['sense'])
    edge.off(world)
    g['t'] += DT
    world.advance()


_ACTIVE_BODY = (_step_upright, _step_fallen)


def _set_wear_told(s, said):
    s['wear_told'] = said
    wear.trimmed(said, JOINTS, s['g']['world'].trim)


def _step_wear_due(s, g):
    # a part of the robot's wear's window a pass, or its read apart; its load laid LAND passes on
    # (`worn`): in one pass the window held the robot's world 0.12 s
    t_wear = time.perf_counter()
    said = s['worn'].due(s['passes'], g)
    (_noop, _set_wear_told)[said is not None](s, said)
    s['_wear_s'] = time.perf_counter() - t_wear


def _step_active(s):
    g, world = s['g'], s['g']['world']
    try:
        _ACTIVE_BODY[s['fallen_at'] is not None](s, g, world)
        (_noop, _step_wear_due)[s['worn'].due_at is not None](s, g)
    except BusFault as fault:
        s['shutdown'], s['fallen_at'] = str(fault), g['t']
        edge.off(world)
    except MachineError:
        s['fallen_at'] = g['t']
    finally:
        (_noop, steps.behind)[bool(world._ahead)](world)
    s['_post']()
    for hook in s['each']:
        hook(s)


_STEP_STATES = (_step_shutdown, laid, _step_active)


def stepped(s):
    """A pass of the robot's world, judged: fallen, it lies RECOVER_S, then a new epoch is laid; shut down
    by a bus (`edge.held`), its drives stay off till a restart."""
    g, fallen = s['g'], s['fallen_at']
    recovering = (fallen is not None) and ((g['t'] - (0.0, fallen)[fallen is not None]) >= sprung.RECOVER_S)
    state = (2 - int(recovering), 0)[s['shutdown'] is not None]
    return _STEP_STATES[state](s)


def told(s) -> dict:
    """The robot's state as the page hears it (`sprung.state`), the robot's epoch, its wear and the
    robot's docks foreseen (`peek.told`) beside it, as its last window left it."""
    return dict(sprung.state(s['g'], s['torque'], s['power'], s['watts'], s['ratio'], s['fallen_at'],
                             s['says'], refused=s['refused'], headroom=s['headroom']), epoch=s['epoch'], wear=s['wear_told'],
                shutdown=s['shutdown'], docks=peek.told(s))


def _wake_prefetch(pf):
    pf.hot()


def _set_pace(s, ratio, headroom):
    s['ratio'], s['headroom'] = ratio, headroom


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
        (_noop, _wake_prefetch)[pf is not None](pf)

    def said(self, ratio, headroom=1.0):
        (_noop, _set_pace)[ratio is not None](self.s, ratio, headroom)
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


def _close_keep_safe(keep):
    with suppress(Exception):
        keep.close()


def _close_session_world(g):
    keep = g.get('keep')
    (_noop, _close_keep_safe)[keep is not None](keep)
    with suppress(Exception):
        g['world'].close()


def close_session(s):
    (_noop, _stop_recording)[s.get('recording') is not None](s)
    for link in s.get('links', ()):
        with suppress(Exception):
            link.closed()
    (_noop, _close_session_world)[s.get('g') is not None](s.get('g'))


def _heard_put(heard_q):
    return heard_q.put


_HEARD_SINK = (_noop, _heard_put)
_TELEMETRY_ATTACH = (_noop, _attach_telemetry)


def run(commands, states, shown, heard=None, every=sprung.STACK_EVERY, walks=False, realtime=True, *, ber=0.0,
        tier='in-process'):
    """The worker: stands on the loop, paced (`realtime`) or flat out; commands logged to `heard`,
    state said, led no further than `shown` (`apart.paced`). Vision, planner and wear boot warm
    before the first pass (`readied`)."""
    physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, 1.0, 1.0
    booting, s, server = (), None, None
    try:
        booting = spawned()
        s = session(every, walks, _HEARD_SINK[heard is not None](heard), ber=ber, tier=tier)
        s['g']['planner'], s['g']['vision'], s['peeker'], s['worn'] = booting
        s['worn'].laid(s['wear'])
        readied(s)
        server = _TELEMETRY_ATTACH[bool(os.environ.get(TELEMETRY))](s)
        apart.paced(Robot(s), commands, states, shown=shown, realtime=realtime, say_s=sprung.SAY_S,
                    rest_s=sprung.SAY_S / PACE_REST_DIV, slice_s=sprung.SLICE_S)
    finally:
        (_noop, _close_server)[server is not None](server)
        (_noop, close_session)[s is not None](s)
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

    def send(self, **command):
        """{'say': the gym's entry by its place, in place of what was to come} | {'walk': True}:
        the robot's walk from rest | {'entries': [(label, wire, names)]} | {'gym': one of GYMS} |
        {'text': orthokinematics, begun now} | {'push': (x, y, z) N, 'seconds': s} |
        {'restart': True}: laid anew | {'record': a file's name, or None}: recorded (`watch.recorded`).
        Any other key is refused, said with the robot's state."""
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
