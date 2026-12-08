"""The robot's worker process on its latent loop: paced to the clock, commands heard, state said."""
import ctypes
import functools
import gc
import math
import os
import queue
import time
from machine import libm
from machine.process import apart, gaits, governed, sprung, worn
from machine.world import physics, referee
from machine.senses import edge
from machine.way import peek, planner
from machine.law import modal, se2
from machine.eyes import vision
from machine.identify import wear
from machine.errors import BusFault, MachineError


def _twist_with_rise(g, gym, tw, has_say=False):
    rise_ae = (g['active_entry'] if g.get('active_entry') in se2.RISE_OF.values()
               and sprung.doing(g) not in se2.RISE_OF else None)
    if rise_ae is not None:
        g['active_entry'] = g.pop('_post_stunt', 'stand')
    se2.heard_twist(g, gym, tw, has_say, gaits.heard_say)
    if rise_ae is not None and g.get('active_entry') not in se2.STUNT_MODES and not _cocoon().clear_of_rise(g):
        g['_post_stunt'], g['active_entry'] = g['active_entry'], rise_ae


def _apply_say(g, gym, by, command, errand_step):
    from machine.way import errand
    from machine.texts import maneuver
    from machine.law import se2
    sc = command['say']
    sc_str = sprung.ALIASES.get(str(sc), str(sc))
    if not errand_step and errand.start_errand(g, gym, sc_str, heard, gaits.heard_say, command.get('at')):
        return
    is_idx = (isinstance(sc, int) or (isinstance(sc, str) and sc.isdigit())) and 0 <= int(sc) < len(gym)
    entry = gym[int(sc)] if is_idx else by.get(sc_str)
    if entry is None:
        return
    if entry[0] == 'hop' and not errand_step and _cocoon().hop_blocked(g):
        kt = g.get('_key_twist', (0.0, 0.0, 0.0))
        g['_cocoon_cut'] = max(abs(kt[0]), abs(kt[1]), abs(kt[2])) > 1e-6
        return _twist_with_rise(g, gym, (0.0, 0.0, 0.0))
    if entry[0] == 'hop' and 'charge' not in command and g.get('_jump_until', 0.0) <= g['t']:
        g['_hop_charge'] = HOP_CHARGE
    if 'twist' not in command and entry[0] != 'hop' and not (g.get('_twist_active') and entry[0] in se2.WASD_GAITS):
        g['_twist_active'], g['_twist_stop_until'], g['_halt_at'] = False, 0.0, None
        g['twist'] = g['governed'] = g['asked'] = (0.0, 0.0, 0.0)
    if 'heading' not in command and entry[0] in gaits.TURN_ALL:
        g['target_heading'], g['has_heading'] = 0.0, 0.0
    if entry[0] != 'hop':
        g.pop('_post_stunt', None)
    from machine.moves import clocked
    g['programs'] = dict(clocked.BOUND[entry[0]]) if entry[0] in clocked.BOUND else g['programs']
    gaits.heard_say(g, gym, maneuver.said(g, entry, command.get('at')))


@functools.cache
def _heard_mods():
    """Modules and valid command keys `heard` reads, laid once instead of imported every 1 kHz pass."""
    from machine.law import latent, modal, se2, stride
    from machine.moves import leap
    from machine.process import joints
    from machine.stack import wbc
    valid = frozenset(sprung.HEARD) | frozenset(joints.HEARD) | {'_errand_cmd'}
    return latent, modal, se2, stride, leap, joints, wbc, valid


def heard(g, gym, command):
    latent, modal, se2, stride, leap, joints, wbc, valid = _heard_mods()
    errand_step = bool(command.get('_errand_cmd'))
    if not valid.issuperset(command):
        unknown = sorted(set(command) - valid)
        raise MachineError('the loop hears %s: not %s' % (', '.join(sprung.HEARD), ', '.join(unknown)))
    if not errand_step and any(k in command for k in ('scenario', 'twist', 'say', 'walk', 'entries')):
        g['_errand'] = None
        if 'heading' not in command:
            g['target_heading'], g['has_heading'] = 0.0, 0.0
    if 'scenario' in command:
        sprung.reset_for_scenario(g, command['scenario'])
    if ('say' in command or command.get('walk') or command.get('entries')) and g['st'][latent.NOW][latent.GAIN] < 1e-6 and g.get('_jump_until', -9.0) + 0.03 <= g['t']:
        g['st'][latent.THETA] = 0.0
    if 'joints' in command:
        joints.said(g, command)
    elif not errand_step and any(k in command for k in ('say', 'entries', 'scenario')):
        joints.ended(g)
    if errand_step or any(k in command for k in ('scenario', 'walk', 'entries')) or ('say' in command and command['say'] != 'hop'):
        g['_key_twist'], g['_cocoon_cut'] = (0.0, 0.0, 0.0), False
    if 'twist' in command and ('say' in command or not joints.scooted(g, command['twist'])):
        if not errand_step and 'say' not in command:
            raw = command['twist']
            kt = (0.0, 0.0, 0.0) if raw is None else (float(raw[0]), float(raw[1]), float(raw[2]))
            g['_key_twist'], g['_cocoon_cut'] = kt, False
        if not errand_step and 'say' not in command and gaits.in_stunt_transient(g):
            if gaits.rise_until(g) > g['t']:
                tw_c = (0.0, 0.0, 0.0) if command['twist'] is None else _cocoon().refused(g, command['twist'])
                g['_cocoon_cut'] = command['twist'] is not None and tw_c != g['_key_twist']
                gaits.queue_post_rise(g, gym, tw_c)
            elif g.get('_post_stunt') is not None:
                tw_c = (0.0, 0.0, 0.0) if command['twist'] is None else _cocoon().refused(g, command['twist'])
                g['_cocoon_cut'] = command['twist'] is not None and tw_c != g['_key_twist']
                g['asked'] = (float(tw_c[0]), float(tw_c[1]), float(tw_c[2]))
                g['governed'] = g['twist'] = (0.0, 0.0, 0.0)
                g['_twist_active'] = max(abs(tw_c[0]), abs(tw_c[1]), abs(tw_c[2])) > 0.01
        else:
            tw = (command['twist'] if errand_step or 'say' in command or command['twist'] is None
                  else _cocoon().refused(g, command['twist']))
            if not errand_step and 'say' not in command and command['twist'] is not None:
                g['_cocoon_cut'] = tw != g['_key_twist']
            _twist_with_rise(g, gym, tw, 'say' in command)
    has_charge, has_say, has_walk = 'charge' in command, 'say' in command, bool(command.get('walk'))
    if has_charge or has_say or has_walk:
        by = {e[0]: e for e in gym}
        if has_charge:
            g['_hop_charge'] = max(0.0, min(1.0, float(command['charge'])))
        if has_charge and not has_say and g.get('_jump_until', 0.0) > g['t']:
            leap.update_leap_charge(g, by, se2._WALK_ON_WIRE, g['_hop_charge'])
        if has_say:
            _apply_say(g, gym, by, command, errand_step)
        # the walk from rest, once: a row laid ahead (a twist heard with it) is a start begun - laid again, each
        # row's targets summed (`latent.step`) and the robot ran backward into a fall at 2.5 s
        if has_walk and not (abs(float(g['out'][latent.SWAY][modal.DRIVE])) > stride.STIRS
                             or abs(float(g['out'][latent.SWAY][modal.LATERAL])) > 0.08
                             or g['st'][latent.NOW][latent.GAIN] > 0.05
                             or (g['tab'][:, latent.AT] > g['t']).any()):
            gaits.start_mode(g, by, by['walk'], at=g['t'] + 0.001) if 'walk' in by else sprung.walked(g)
    for entry in command.get('entries', ()):
        sprung.said(g, *entry)
    if 'heading' in command:
        g['has_heading'] = 0.0 if command['heading'] is None else 1.0
        g['target_heading'] = 0.0 if command['heading'] is None else float(command['heading'])
    if 'push' in command:
        g['world'].push(command['push'], command.get('seconds', sprung.SHOVE_S))
    if 'grip' in command:
        g['grip'][:] = g['grip_prior'][:] = min(float(command['grip']), wbc.MU)
    if 'floor' in command:
        told_floor(g, command['floor'])


def told_floor(g, profile):
    """A floor told the robot into its frame's map (`modal.MAP_*`): (along, rise) m from where the
    robot stands along its heading, its heights over the floor under the robot; None forgets it."""
    import numpy as np
    fr = g['fr']
    fr[modal.MAP_N] = 0.0
    if profile is None:
        return
    pts, hd = np.array(profile, float)[:modal.MAP_K], float(g['heading'])
    fr[modal.MAP_AT], fr[modal.MAP_WAY] = (g['est']['pos'][0], g['est']['pos'][2]), (libm.sin(hd), libm.cos(hd))
    fr[modal.MAP_ALONG][:len(pts)], fr[modal.MAP_RISE][:len(pts)] = pts[:, 0], pts[:, 1]
    fr[modal.MAP_N] = float(len(pts))


def told_rest(g, at):
    """A point told the robot to come to rest over into its frame (`modal.REST_*`): x and z in its estimate's
    frame; None forgets it."""
    fr = g['fr']
    fr[modal.REST_ON] = float(at is not None)
    if at is not None:
        fr[modal.REST_AT] = at


#: A hop's charge, 0 to 1, when a `hop` is said without one (the page says it with; tools/sim/knobs.py `charge`).
HOP_CHARGE = 0.0
#: A pass of the robot's world, s; its drives' torque, power and watts averaged over AVERAGE_S; a wear
#: window's passes.
DT = 1.0 / sprung.RATE_HZ
#: The environment's port the robot's loop's layers are served on (`introspect.attach`), unset none.
TELEMETRY = 'COAXIAL_TELEMETRY'
K = DT / sprung.AVERAGE_S


def session(every=sprung.STACK_EVERY, walks=False, heard=None, texts=None, ber=0.0):
    """The robot's run on the loop, paced by nothing, of its texts `texts` ({key: text}: the robot's
    gym's and the suite's) where given, else their files': its world `g`, the gym and what it says,
    the last refusal, when the robot fell, its drives' torque, power and watts, the epoch - a world
    laid anew each - and the passes in it. Each command heard goes to `heard` (a list's append, a queue's put)
    as (epoch, pass, t, command), each epoch's lay first."""
    from machine.texts import dsp
    suite = None if texts is None else dsp.read(dsp.SUITE, texts)
    s = {'every': every, 'walks': walks, 'gym_name': sprung.GYMS[0], 'gym': sprung.entries(texts=texts, suite=suite),
         'texts': texts, 'suite': suite, 'each': [], 'links': [],
         'refused': None, 'epoch': -1, 'ratio': 1.0, 'headroom': 1.0, 'heard': heard or (lambda entry: None),
         'ber': ber, 'worn': worn.Here(DT)}
    s['says'] = [s['gym_name']] + [entry[0] for entry in s['gym']]
    laid(s)
    return s


def laid(s):
    """A new epoch: the robot's world laid anew, standing (walking where the session `walks`); the last one's
    camera ended, its planner and its vision kept, the rest of it collected."""
    import numpy as np
    if s.get('g') is not None and s['g']['keep'] is not None:
        s['g']['keep'].close()
    was = s.get('g')
    g = s['g'] = sprung.laid(s['every'], texts=s['texts'], suite=s['suite'],
                             gym=s['gym'] if s.get('gym_name') == sprung.GYMS[0] else None)
    relaid = was is not None
    if relaid:
        g['planner'], g['vision'] = was['planner'], was['vision']
    del was
    if s['walks']:
        sprung.walked(g)
    edge.noise(g['world'], s['ber'], seed=s['epoch'] + 2)
    n = len(g['world'].peak)
    torque, power = np.zeros(n), np.zeros(n)
    _paired, averaged, address = referee.passing()
    s.update(fallen_at=None, shutdown=None, torque=torque, power=power, watts=0.0, epoch=s['epoch'] + 1,
             passes=0, wear=wear.laid(g['body']),
             _avg=(averaged, ctypes.byref(g['world'].passing), address(torque), address(power)))
    s['worn'].laid(s['wear'])
    s['wear_told'] = wear.told(s['wear'])
    if relaid:
        # the last world let go whole: its parts, its law's body and their MuJoCo data hang in cycles the
        # collector alone frees, and its full passes count objects, blind to a world's native memory - left to
        # them, 16 worlds laid anew held 914 MB, a pass freeing 632 MB in 78 ms. Passes till one finds none: a
        # finalizer's garbage is freed a pass on
        while gc.collect():
            pass
    s['heard']((s['epoch'], 0, g['t'], {'laid': {'every': s['every'], 'walks': s['walks'], 'gym': s['gym_name'],
                                                 'room': physics.ROOM, 'sight': physics.SIGHT}}))


def apply(s, command):
    """`command` heard at this pass, logged before it is done; a restart lays a new epoch, a link a
    tuner's hook on each pass (`tap.attached`). A recording begun or ended (`watch.recorded`)
    is not the robot's own: never logged, never replayed."""
    if 'record' in command:
        from machine.process import watch
        watch.recorded(s, command['record'])
        return
    s['heard']((s['epoch'], s['passes'], s['g']['t'], command))
    if command.get('restart'):
        laid(s)
        s['refused'] = None
    if 'link' in command:
        from machine.process import tap
        hook, link = tap.attached(command['link'])
        s['each'].append(hook)
        s['links'].append(link)
    try:
        if 'checkpoint' in command:
            from machine.process import hotswap
            s['hotswap_last'], s['refused'] = hotswap.apply_checkpoint(s, command['checkpoint']), None
        if 'hotswap' in command:
            from machine.process import hotswap
            s['hotswap_last'], s['refused'] = hotswap.apply_hotswap(s, command['hotswap']), None
        if command.get('gym') in sprung.GYMS:
            s['gym_name'], s['gym'] = command['gym'], sprung.entries(name=command['gym'], texts=s['texts'], suite=s['suite'])
            s['says'], s['refused'] = [command['gym']] + [entry[0] for entry in s['gym']], None
        if 'text' in command:
            command, s['refused'] = dict(command, entries=sprung.entries(command['text'])), None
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
            return told, vision.Here(), peeker, worn.Apart(DT).start()
        seen = vision.Apart()
        seen.start()
        up.append(seen)
        return told, seen, peeker, worn.Apart(DT).start()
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


def stepped(s):
    """A pass of the robot's world, judged: fallen, it lies RECOVER_S, then a new epoch is laid; shut down
    by a bus (`edge.held`), its drives stay off till a restart."""
    g, world = s['g'], s['g']['world']
    if s['shutdown'] is not None:
        g['t'] += DT
        world.advance()
        s['passes'] += 1
        return None
    if s['fallen_at'] is not None and g['t'] - s['fallen_at'] >= sprung.RECOVER_S:
        return laid(s)
    try:
        if s['fallen_at'] is None:
            gaits.halted(g, s['gym'])
            gaits.slowed(g)
            if g.get('_errand') is not None or g.get('relocalize'):
                er_mod = _errand()
                er_mod.step_errand(g, s['gym'], heard, gaits.heard_say)
                told_rest(g, er_mod.resting(g))
            elif g['fr'][modal.REST_ON] != 0.0:
                g['fr'][modal.REST_ON] = 0.0
            governed.govern_twist(g, s['gym'], DT)
            if g['n'] % g['every'] == 0:
                kt = g.get('_key_twist', (0.0, 0.0, 0.0))
                if g.get('_cocoon_cut') and g.get('_errand') is None and not gaits.in_stunt_transient(g):
                    spd = math.hypot(float(g['est']['vel'][0]), float(g['est']['vel'][2]))
                    tw_c = _cocoon().refused(g, kt)
                    still = (sprung.doing(g) in ('stand', 'rest') and spd < se2.HALT_M_S
                             and float(g['a'][modal.STANCE].min()) > 0.5)
                    if max(abs(kt[0]), abs(kt[1]), abs(kt[2])) <= 1e-6 or (
                            still and (tw_c == kt or tw_c != g.get('asked'))):
                        g['_cocoon_cut'] = tw_c != kt and max(abs(kt[0]), abs(kt[1]), abs(kt[2])) > 1e-6
                        _twist_with_rise(g, s['gym'], tw_c)
                elif not gaits.in_stunt_transient(g) and _cocoon().blocked(g):
                    g['_cocoon_cut'] = g.get('_errand') is None and max(abs(kt[0]), abs(kt[1]), abs(kt[2])) > 1e-6
                    _twist_with_rise(g, s['gym'], _cocoon().refused(g, g['asked']))
            sprung.passed(g, DT)
            if s['worn'].put(g['sense'], world.motor):
                s['worn'].shut(s['passes'])
        else:
            # fallen the robot lies with its drives let go, as the bench's STO drops them: driven on
            # through the fall the rest law fought the ground - 1 658 deg/s, 3 793 N into it
            # supine, 40 deg/s and 45 N let go - the spasm of every fall and tipped lie.
            s['worn'].emptied()
            g['surety'] = 0.0
            edge.felt(world, g['sense'])
            edge.off(world)
            g['t'] += DT
            world.advance()
        if s['worn'].due_at is not None:
            # a part of the robot's wear's window a pass, or its read apart; its load laid LAND passes on
            # (`worn`): in one pass the window held the robot's world 0.12 s
            t_wear = time.perf_counter()
            said = s['worn'].due(s['passes'], g)
            if said is not None:
                s['wear_told'] = said
            s['_wear_s'] = time.perf_counter() - t_wear
    except BusFault as fault:
        s['shutdown'], s['fallen_at'] = str(fault), g['t']
        edge.off(world)
    except MachineError:
        s['fallen_at'] = g['t']
    if s['fallen_at'] is None and referee.fallen(g, world):
        s['fallen_at'] = g['t']
    s['passes'] += 1
    avg_fn, p_ref, t_at, p_at = s['_avg']
    avg_fn(p_ref, K, t_at, p_at)
    s['watts'] += K * (world.drawn() - s['watts'])
    for hook in s['each']:
        hook(s)


def told(s) -> dict:
    """The robot's state as the page hears it (`sprung.state`), the robot's epoch, its wear and the
    robot's docks foreseen (`peek.told`) beside it, as its last window left it."""
    return dict(sprung.state(s['g'], s['torque'], s['power'], s['watts'], s['ratio'], s['fallen_at'],
                             s['says'], s['refused'], s['headroom']), epoch=s['epoch'], wear=s['wear_told'],
                shutdown=s['shutdown'], docks=peek.told(s))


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


def run(commands, states, shown, heard=None, every=sprung.STACK_EVERY, walks=False, realtime=True, ber=0.0):
    """The worker: the robot stands on the loop, paced to the clock (`realtime`, or flat out without it);
    commands heard - each put on `heard` at its pass -, the robot's state said. Laid, the robot stands at rest
    unless `walks`. Run apart (`apart.paced`), no further than its lead past what the robot's page has
    `shown`. The robot's registry's things are its eyes' (`physics.SIGHT`: its stereo pair drawn
    and matched, its map classified), the robot's vision's panel their view - the world's boxes are the robot's
    page's drawing alone; its planner and its vision (`vision.Apart`) spawned warm, the robot's
    vision and its camera waited for warm before its first pass (`readied`); placed as a loop's
    by the process it is run in (`apart.looped`)."""
    physics.ROOM, physics.CAMERA, physics.SIGHT = 1.0, 1.0, 1.0
    booting, s, server = (), None, None
    try:
        booting = spawned()
        s = session(every, walks, heard.put if heard is not None else None, ber=ber)
        s['g']['planner'], s['g']['vision'], s['peeker'], s['worn'] = booting
        s['worn'].laid(s['wear'])
        readied(s)
        if os.environ.get(TELEMETRY):
            from machine.process import introspect
            server = introspect.attach(s, int(os.environ[TELEMETRY]))
        apart.paced(Robot(s), commands, states, shown=shown, realtime=realtime, say_s=sprung.SAY_S,
                    rest_s=sprung.SAY_S / 4.0, slice_s=sprung.SLICE_S)
    finally:
        from contextlib import suppress
        if server is not None:
            with suppress(Exception):
                server.shutdown()
            with suppress(Exception):
                server.server_close()
        if s is not None:
            if s.get('recording') is not None:
                from machine.process import watch
                with suppress(Exception):
                    watch.recorded(s, None)
            for link in s.get('links', ()):
                with suppress(Exception):
                    link.closed()
            if s.get('g') is not None and s['g'].get('keep') is not None:
                with suppress(Exception):
                    s['g']['keep'].close()
        for part in booting:
            with suppress(Exception):
                part.close()


class Running(apart.Apart):

    """The robot's worker process on the loop (`run`, apart): `send` it commands, read its `latest` state
    and the commands it has `heard`, tell it what the robot's page has `shown` - from `shown`, none held
    back till told; laid, it stands at rest unless `walks`."""

    def __init__(self, every=sprung.STACK_EVERY, walks=False, realtime=True, shown=math.inf, ber=0.0):
        self._heard = apart.CONTEXT.Queue()
        super().__init__(run, self._heard, every, walks, realtime, ber, states=8, kept=(self._heard,),
                         shown=shown)

    def send(self, **command):
        """{'say': the gym's entry by its place, in place of what was to come} | {'walk': True}:
        the robot's walk from rest | {'entries': [(label, wire, names)]} | {'gym': one of GYMS} |
        {'text': orthokinematics, begun now} | {'push': (x, y, z) N, 'seconds': s} |
        {'restart': True}: laid anew | {'record': a file's name, or None}: recorded (`watch.recorded`).
        Any other key is refused, said with the robot's state."""
        super().send(**command)

    def heard(self):
        """The commands the robot has heard since this was last asked, (epoch, pass, t, command) each:
        none is dropped, as a state can be."""
        out = []
        try:
            while True:
                out.append(self._heard.get_nowait())
        except queue.Empty:
            pass
        return out

