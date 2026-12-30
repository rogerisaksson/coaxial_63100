"""The robot's state as its page hears it: stage, modes, horizon, things; its tilt as the world has it.

    now = page.state(g, torque, power, watts, ratio, fallen_at)     # `sprung.state`: what the robot's page is said
    page.tilt(g), page.staged(g, fallen_at)                          # deg off its stance; fallen, air, walk, stand
"""
import functools
import math

from machine import libm
from machine.body import tipped
from machine.eyes import wholes
from machine.law.se2 import doing
from machine.moves import leap
from machine.rig import links
from machine.senses import situation
from machine.texts import ortho

#: The greatest ratio shown, two digits' room.
DISPLAY_RATIO_CAP = 99.0


@functools.cache
def _state_mods():
    """Modules read when building page state at 60 Hz, imported once."""
    import numpy as np
    from machine.body.figure import JOINTS
    from machine.eyes import registry
    from machine.law import latent, modal
    return np, JOINTS, registry, latent, modal

#: The robot's stage (`staged`): walking past WALK_M_S, or with a sole off the floor within STEP_S; fallen, it
#: lies RECOVER_S before it gets up or a new epoch is laid (`worker`, `fallen`).
WALK_M_S, STEP_S, RECOVER_S = 0.1, 1.0, 3.0


def named(g):
    """The robot's things by what each is, the one thing each is of and the buildings they make (`wholes.read`), told
    anew only as they change: the page names none - 59 things took 12 ms a scan there; keyed by `registry.keyed`."""
    registry = _state_mods()[2]
    things = g['things']
    if g.get('_named_of') is things:  # the same list the robot's things are as last keyed: nothing writes into them
        return g['_named'][1:]
    key = registry.keyed(things)
    if g.get('_named', (None,))[0] != key:
        g['_named'] = (key,) + wholes.read(things)
    g['_named_of'] = things
    return g['_named'][1:]


def tilt(g):
    """The robot's pelvis's lean off the way it stands, deg, as the world has it (`tipped.leant`): the referee's, not the
    robot's law's."""
    return tipped.leant(g['world'].data.qpos[3:7])


def staged(g, fallen_at):
    """The robot's stage as measured: fallen; in the air, neither sole bearing `leap.TOUCH_N`; walking,
    its pelvis faster than WALK_M_S or a sole off the floor within STEP_S; else standing. Read off
    the robot's gait's amplitude it said stand at 0.9 m/s."""
    if fallen_at is not None:
        return 'fallen'
    if max(g['loads']) < leap.TOUCH_N:
        return 'air'
    d = g['world'].data
    going = math.hypot(float(d.qvel[0]), float(d.qvel[2])) > WALK_M_S
    return 'walk' if going or g['t'] - g.get('lifted', -math.inf) < STEP_S else 'stand'


def state(g, torque, power, watts, ratio, fallen_at, says=(), *, refused=None, headroom=1.0):
    """The robot's state as the page hears it: stage, modes, joint torque/power/temp, physical velocity, and
    the robot's law's horizon - its centre of mass, its capture point, its soles,
    which stand (world), its shoulders' range; `ratio` its pace to the wall, `headroom` the
    robot's process's flat out."""
    np, JOINTS, _registry, latent, modal = _state_mods()
    world, out, d, hd = g['world'], g['out'], g['world'].data, float(g['heading'])
    # the robot's modes compiled (`motion.laid`'s g['modes']): numpy's read was 204 us of the 607 a state is
    # said in
    z = g.get('modes', modal.read)(g['y'], g['fr'], g['a'][modal.STANCE])[0]
    # the robot's angles at once: numpy's degrees math.degrees' product by 180/pi, each joint's read and turned
    # were 17 us
    angles = dict(zip(JOINTS, np.degrees(d.qpos[world.qadr[:len(JOINTS)]]).tolist()))
    shoulder = g.get('_shoulder_at')
    if shoulder is None:
        shoulder = g['_shoulder_at'] = [j for j, dv in zip(JOINTS, g['body'].driven) if dv].index('left_shoulder')
    k = len(ortho.MODES)
    vxz = (float(d.qvel[0]), float(d.qvel[2]))
    y, om = g['y'], float(g['fr'][modal.OMEGA])
    horizon = {'com': tuple(y[modal.COM].tolist()), 'xi': (float(y[modal.COM][0] + y[modal.VCOM][0] / om),
                                                           float(y[modal.COM][2] + y[modal.VCOM][2] / om)),
               'soles': tuple(tuple(s) for s in y[modal.SOLE].reshape(2, 3).tolist()),
                'stance': tuple(g['a'][modal.STANCE].tolist()),
                'shoulder': tuple(min(max(float(v), -math.pi), math.pi) for v in g['rng'][shoulder])}
    buses = {b.name: b.stats() for b in (getattr(world, 'limb_buses', None) or ())}
    props = world.props()
    return {'t': g['t'], 'angles': dict(angles, **world.loose()), 'set': angles,
            'torque': dict(zip(JOINTS, torque.tolist())), 'power': dict(zip(JOINTS, power.tolist())),
            'temp': dict(zip(JOINTS, g['temp'].tolist())), 'peak': dict(zip(JOINTS, world.peak.tolist())),
            'watts': float(watts), 'where': tuple(d.qpos[0:3].tolist()), 'turn': tuple(d.qpos[3:7].tolist()),
            'heading': hd, 'twist': tuple(g.get('twist', (0.0, 0.0, 0.0))),
            'twist_actual': tuple(g.get('twist_actual', (0.0, 0.0, 0.0))),
            'speed': float(vxz[0] * libm.sin(hd) + vxz[1] * libm.cos(hd)), 'velocity': vxz,
            'phase': float(g['st'][latent.THETA]) / math.tau, 'cadence': float(out[latent.TURNS]) / math.tau,
            'stage': staged(g, fallen_at),
            'fallen': fallen_at is not None, 'loads': tuple(g['loads']), 'props': props, 'rounds': world.rounds(props), 'dents': world.dents(),
            'eyes': bool(g.get('eyes')), 'seen': g['keep'].view() if g['keep'] is not None else None,
            'things': g['things'], **dict(zip(('named', 'groups', 'buildings'), named(g))),
            'doing': doing(g), 'entry': g.get('active_entry'),
            'playing': (g.get('played') or {}).get('name'), 'leaving': (g.get('_errand') or {}).get('kind') == 'leave',
            'recover': None if fallen_at is None else RECOVER_S - (g['t'] - fallen_at),
            'ratio': min(ratio, DISPLAY_RATIO_CAP), 'headroom': min(headroom, DISPLAY_RATIO_CAP), 'says': tuple(says), 'refused': refused,
            'buses': buses,
            'scenario': g.get('scenario', 'flat'), 'situation': situation.told(g['situations'], g['into']), 'horizon': horizon,
            'modes': list(zip(ortho.MODES, out[latent.REF][:k].tolist(), np.asarray(z)[:k].tolist(),
                              out[latent.KS][:k].tolist(), out[latent.DS][:k].tolist()))}


def _page_noop(*_args):
    return None


def emulated_limb(state, say, limb_cls, told=None):
    """Attach the robot's buses on Renode to `state` (`terminal.boards.EmulatedBody`: as many as the host has cores
    for), their linking's steps `told` (share, words), and report their nodes via `say`."""
    try:
        emu = limb_cls(state['emu_port'], told=told, sim_running=True)
    except TypeError:
        emu = limb_cls(state['emu_port'], told=told)
    state['origin'] = emu.origin
    say('ok', 'boards', '%d of %d STM32H753 nodes on %d Renode (%s, %s), the rest SIL'
        % (len(emu.rigs), emu.asked, getattr(emu, 'renodes', 1), emu.limb, emu.origin.port))
    for bus, why in emu.failed:
        say('warn', 'renode', '%s on the stand-in: %s' % (bus, str(why)[:60]))
    return emu if emu.rigs else None


def _report_emu_info(info, say):
    """Report server-owned RS-485/Renode bus driver status via `say`."""
    say('ok', 'boards', '%d of %d STM32H753 nodes on %d Renode (%s, %s), the rest SIL'
        % (info['rigs'], info['asked'], info['renodes'], info['limb'], info['port']))
    for bus, why in info.get('failed', ()):
        say('warn', 'renode', '%s on the stand-in: %s' % (bus, str(why)[:60]))


def _emu_told(body, state, say):
    """The emulated boards as the body's process tells them."""
    emu = getattr(body, 'emu', None)
    state['emu'] = emu
    if emu is not None:
        state['origin'] = emu.origin
    _report_emu_info(body.emu_info, say)
    return


def _sync_emu_state(state, step, span, say, limb_cls):
    """Ensure the FuSta server owns the RS-485/Renode buses and report their status to the terminal."""
    body = state.get('body')
    if body is not None and getattr(body, 'emu_info', None) is not None:
        return _emu_told(body, state, say)
    if body is not None and not getattr(body, 'local_spawned', True):
        return
    lo, hi = span
    step(lo, 'RENODE BUSES')
    emu = emulated_limb(state, say, limb_cls, told=lambda share, words: step(lo + (hi - lo) * share, words))
    state['emu'] = emu
    if emu is not None and body is not None and hasattr(body, 'attach_emu'):
        body.attach_emu(emu)


def _push_first(state, first):
    state['playback'].push([first])


def world_spec(state):
    """The robot's world's arguments as its page lays it: paced to the wall unless flat out (`max`), held from its
    start at what the page has shown, its bus's error rate - the front page's hover keeps one of the same."""
    import os
    from machine.process.fusta_net import ENV_FUSTA
    from machine.senses import edge
    spec = {'realtime': not state.get('max', False), 'shown': 0.0, 'ber': edge.LINE_BER,
            'fusta': state.get('fusta') or os.environ.get(ENV_FUSTA) or links.LOCALHOST}
    if state.get('emu_port'):
        spec['emu_port'] = state['emu_port']
    return spec


def made_world(spec, *, emu_factory=None, emu_told=None):
    """The robot's world, its Soft RT FuSta Ethernet client, of `spec` (`world_spec`)."""
    from machine.process import fusta_net
    target = spec.get('fusta') or fusta_net.DEFAULT_HOST
    kw = {k: v for k, v in spec.items() if k != 'fusta'}
    return fusta_net.FuStaClient(target, spec=kw, server_cls=fusta_net.FuStaServer,
                                 emu_factory=emu_factory, emu_told=emu_told)


def boot_humanoid(state, boot, say, ahead_cls, limb_cls, taken=None):
    """Boot the humanoid worker, optional Renode limb, and renderer ahead of the terminal page; the worker the front
    page kept (`taken(spec)`, None where none) where it holds one of the same arguments."""
    import os
    import time
    from machine.body import figure, peripherals
    from machine.rig import modes
    from machine.rig.routines import TYPES
    from machine.way import indoors
    sp = peripherals.world()['sprung']
    drives = sum(len(s.actuators) for s in TYPES['gynoid'].body)
    st0, st1, st2, st3 = sp['boot_stages']
    with boot('LINKING %d SERVOS' % drives) as step:
        step(st0, 'MUJOCO & LISP')
        spec = world_spec(state)
        emu_told = (lambda share, words: step(st1 + (st2 - st1) * share, words)) if state.get('emu_port') else None
        body = state['body'] = ((taken(spec) if taken is not None else None)
                                or made_world(spec, emu_factory=limb_cls, emu_told=emu_told))
        body.send(tread=indoors.SOFTLY)
        say('ok', 'body', '%.1f kg, %d drives, MuJoCo at 1 kHz via FuSta Ethernet (%s)%s'
            % (figure.mass(), drives, getattr(body, 'endpoint', links.LOCALHOST),
               (', paced to the wall', ', flat out')[bool(state.get('max'))]))
        say('ok', 'tier', modes.told(os.cpu_count() or 1, drives))
        (_page_noop, _sync_emu_state)[bool(state.get('emu_port'))](state, step, (st1, st2), say, limb_cls)
        step(st2, 'SHADER, RASTER & MESHES')
        ahead = state['ahead'] = ahead_cls('coaxial.graphics.gynoid', 'render')
        name = ahead.name or 'a process apart, dots'
        say('ok', 'drawing', name)
        step(st3, 'SETTLING STAND')
        left, first = int(sp['boot_polls']), None
        while left > 0 and first is None and body.alive():
            first = body.latest()
            left -= 1
            (_page_noop, time.sleep)[first is None and body.alive() and left > 0](sp['boot_poll_s'])
        (_page_noop, _push_first)[first is not None](state, first)
        step()
    return body, name

