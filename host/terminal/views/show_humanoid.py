#!/usr/bin/env python3
"""A slender gynoid on its latent loop under gravity: a body with mass, each joint a drive."""
import argparse
import collections
import contextlib
import functools
import math
import os
import sys
import time
from typing import Any

from rich.text import Text

from coaxial.audio import heard as _heard, robot as _robot
from coaxial.comm.session import Origin

from machine.rig.links import EMULATOR_URL
from coaxial.draw import gauges as _gauges
from coaxial.graphics import arrows as _arrows, avionics_retro, gynoid, horizon, likeness
from coaxial.graphics.callouts import packed
from machine.body import figure
from machine.process import sprung
from machine.body.figure import JOINTS, quat
from machine.rig import links
from terminal import boards
from terminal.loader import answer
from terminal.views import gym, viewpoint
from terminal.views.humanoid_column import AMBIENT_C, RAD_S, actual, boxes, telemetry_core
from terminal.views.humanoid_keys import CHARGE_MAX_N, PAD, charging, clicked, frame, heard, left, pad, rows_of
from terminal.views.playback import Playback
from terminal.views.scanner import VisionScanner, docked_vision
from terminal.ui import ahead as _ahead, beat as _beat, bindings, crt_fx, recorder, screen as _screen
from terminal.ui.ahead import GRACE_S as _AHEAD_GRACE_S
from terminal.ui.marquee import Marquee
from terminal.ui.screen import PORT, FPS_CAP, closing, run_view, say
from terminal.ui.stage import boot, frame_of, stage
from terminal.ui.taskbar import footer, help_rows, helped, room

_screen.CHATTER = False

TITLE = 'HUMANOID'
ORIGIN = Origin(False, 'dynamic', 0, 'dynamic', 'GRAVITY 9.81 - MUJOCO', 'dynamic', 0)

BOX_GROUND, TORQUE_INK, DRIVE_INK, BRAKE_INK, TEMP_INK, NUMBER_INK, DARK_INK, LIGHT_INK = (
    (38, 46, 58), (255, 184, 80), (96, 214, 255), (255, 96, 128), (255, 116, 64), (214, 220, 228),
    (16, 18, 22), (236, 240, 244))
#: A callout's cells, the change its number waits for, and a meter's cells.
CALLOUT_W, CALLOUT_HYST, METER = 4, 0.35, 21
#: The states the robot's drawings were last asked at, the newest last: the one a drawing `behind` them shows.
ASKED = 32
#: A charging push's mark: its light at the start and what the whole charge adds.
CHARGE_DIM, CHARGE_GAIN = 0.3, 0.7
#: The smallest viewport, cells, with a badge, and the narrowest with the balance's strip.
BADGE_MIN_W, STRIP_MIN_W = 30, 54
#: The badge's ink and ground, and the strip's ink by its tag: critical, alert, nominal.
BADGE_INK, BADGE_GROUND = (120, 220, 255), (10, 22, 35)
CRITICAL_INK, ALERT_INK, NOMINAL_INK = (255, 96, 96), (255, 196, 80), (96, 214, 200)
#: The span over which a heat's patch goes from dark to whole, C.
TEMP_SPAN_C = 85.0
#: The console's size where none is told: piped to a file.
PIPED_COLS, PIPED_ROWS = 110, 44
#: The greatest torque the VU meter's line has three digits for, N m.
VU_MOST_NM = 999.0
#: The stress the screen shows of a robot that falls and of one near a fall.
STRESS_CRITICAL, STRESS_ALERT = 0.95, 0.55


def meter(value, marks):
    lo, hi, word = marks[0][0], marks[-1][0], marks[1][1]
    cell = lambda v: max(0, min(METER - 1, round((v - lo) / (hi - lo) * (METER - 1))))
    start, dot = max(0, min(METER - len(word), cell(marks[1][0]) - len(word) // 2)), cell(value)
    out, lit = Text(marks[0][1] + ' ', style='bar.dim'), start <= dot < start + len(word)
    for i in range(METER):
        in_w = start <= i < start + len(word)
        out.append(word[i - start] if in_w else ('\u25cf' if i == dot else '\u2500'),
                   style='bar' if (lit if in_w else i == dot) else 'bar.dim')
    out.append(' ' + marks[-1][1], style='bar.dim')
    return out


CHARGES = ((0.0, '0'), (CHARGE_MAX_N / 2.0, 'N'), (CHARGE_MAX_N, '%.0f' % CHARGE_MAX_N))
LANDED_S = 0.5
CHARGE_INK, LANDED_INK = (255, 96, 128), (236, 240, 244)


def torso(now):
    at, turn = figure.frames(now['angles'], now['where'], quat(*now['turn']))['torso']
    return figure.add(at, figure.apply(turn, figure.shares()['torso'][1]))


def marked(state, now, clock):
    if now is None:
        return None
    charge, landed = charging(state, clock), state.get('landed')
    if charge:
        k = CHARGE_DIM + CHARGE_GAIN * charge / CHARGE_MAX_N
        return torso(now), tuple(int(c * k) for c in CHARGE_INK)
    if landed and clock - landed[0] < LANDED_S:
        return torso(now), LANDED_INK
    return None


def _bar4(val):
    n = max(0, min(4, round(max(0.0, min(1.0, float(val))) * 4)))
    return '\u25b0' * n + '\u25b1' * (4 - n)


PROMPT_INK = (255, 196, 80)


def badge(width, height, state):
    """The viewport's corners: the tour's step and LLM command feed at its top, the robot's balance
    strip under it, the interactive LLM prompt bar and what Space and F offer at its foot
    (`gym.prompt`)."""
    if width < BADGE_MIN_W or height < 6:
        return {}
    out, ink = {}, packed(BADGE_INK, BADGE_GROUND)
    if gym.touring(state):
        tr = state['tour']
        th, cm = getattr(tr, 'last_thought', ''), getattr(tr, 'last_cmd', '')
        line0 = (' [TOUR] %s  LLM \u25b8 %s (%s) ' % (tr.current_label(), th, cm)) if th else (' [TOUR] %s ' % tr.current_label())
        out.update({(0, 1 + i): (ord(ch), ink) for i, ch in enumerate(line0[:width - 2])})
    # a said prompt's thought and command live in the chat pane alone: echoed here too the page
    # wore two prompt lines
    offer = gym.prompt(state)
    if offer:
        p_ink = packed(PROMPT_INK, BADGE_GROUND)
        out.update({(height - 2, max(0, (width - len(offer) - 2) // 2) + i): (ord(ch), p_ink)
                    for i, ch in enumerate(' %s ' % offer[:width - 2])})
    now = state.get('now')
    if now is not None and width >= STRIP_MIN_W and height >= 10:
        bal, thm, stb, tag = telemetry_core(now)
        strip = f' BAL {_bar4(bal)}  THM {_bar4(thm)}  STB {_bar4(stb)}  [{tag}] '
        fg = CRITICAL_INK if tag == 'CRITICAL' else (ALERT_INK if tag == 'ALERT' else NOMINAL_INK)
        s_ink = packed(fg, BADGE_GROUND)
        out.update({(1, 1 + i): (ord(ch), s_ink) for i, ch in enumerate(strip[:width - 2])})
        out.update(avionics_retro.esper_joint_badge(now, width, height, taken=out))
    return out


def gauges(state):
    out = Text()
    charge = charging(state, time.monotonic())
    if charge:
        out.append(' PUSH ', style='bar.dim')
        out.append_text(meter(charge, CHARGES))
        return out
    bal, thm, stb, tag = telemetry_core(state.get('now'))
    st_v = 'alarm' if tag == 'CRITICAL' else 'bar'
    for lbl, val, st_b in ((' BAL ', bal, st_v), ('  THM ', thm, 'bar'), ('  STB ', stb, st_v)):
        out.append(lbl, style='bar.dim')
        out.append(_gauges.gauge(val, 6, colour=False), style=st_b)
    return out


SAYS = {'torque': 'TORQUE N m, of the drive\'s peak', 'power': 'POWER W, driving | braking', 'temp': 'TEMP C, winding'}


def _mixed(a, b, k):
    return tuple(int(x + (y - x) * max(0.0, min(1.0, k))) for x, y in zip(a, b))


def steady_int(raw, held, key):
    if held is None:
        return '%.0f' % raw
    prev = held.get(key)
    val = prev if (prev is not None and abs(raw - prev) <= 0.5 + CALLOUT_HYST) else round(raw)
    held[key] = val
    return '%d' % int(val)


def _patch(now, joint, shown, held=None):
    torque, power, peak = now['torque'][joint], now['power'][joint], max(1.0, float(now['peak'][joint]))
    if shown == 'power':
        ink = DRIVE_INK if power >= 0.0 else BRAKE_INK
        return steady_int(abs(power), held, ('power', joint)), _mixed(BOX_GROUND, ink, math.sqrt(abs(power) / (peak * RAD_S)))
    if shown == 'temp':
        deg_c = float((now.get('temp') or {}).get(joint, AMBIENT_C))
        return (steady_int(deg_c, held, ('temp', joint)),
                _mixed(BOX_GROUND, TEMP_INK, max(0.0, min(1.0, (deg_c - AMBIENT_C) / TEMP_SPAN_C))))
    return steady_int(abs(torque), held, ('torque', joint)), _mixed(BOX_GROUND, TORQUE_INK, math.sqrt(abs(torque) / peak))


def _ink_on(ground):
    # known(BT.601 luma, its weights to two digits)
    return DARK_INK if 0.3 * ground[0] + 0.59 * ground[1] + 0.11 * ground[2] > 128 else LIGHT_INK


def legend(shown, width):
    cells = [(c, NUMBER_INK, None) for c in f' T: {SAYS[shown]} ']
    if shown == 'power':
        cells += ([(' ', NUMBER_INK, _mixed(BOX_GROUND, DRIVE_INK, k / 3.0)) for k in range(4)] + [(' ', None, None)]
                  + [(' ', NUMBER_INK, _mixed(BOX_GROUND, BRAKE_INK, k / 3.0)) for k in range(4)])
    else:
        ink = TEMP_INK if shown == 'temp' else TORQUE_INK
        cells += [(' ', NUMBER_INK, _mixed(BOX_GROUND, ink, k / 7.0)) for k in range(8)]
    return cells[:width]


CALLED = {'strong': tuple(j for j in JOINTS if j == 'spine' or j.endswith(
    ('_hip', '_hip_roll', '_knee', '_ankle'))), 'all': JOINTS, 'none': ()}


def labels(now, called, shown='torque', held=None):
    return {j: [[(c, _ink_on(g), g) for c in t.rjust(CALLOUT_W)[-CALLOUT_W:]]]
            for j in CALLED[called] for t, g in (_patch(now, j, shown, held=held),)}


chat_box = gym.chat_box


def size_of(console, args, up=0.0, below=0, pad=None):
    """(width, height) of the robot's drawing: the room beside the column, the rows the band, the bar, `up`
    of the help - `pad`'s, the page's own unless told - and the `below` its chat's drawer takes leave."""
    size = console.size if console.is_terminal else None
    width = args.width or max(24, room(size.width if size else PIPED_COLS))
    bar = footer(PAD['bar']).row_count + help_rows((pad or PAD)['groups'], up)
    return width, args.height or max(12, (size.height if size else PIPED_ROWS) - 5 - bar - below)


def _seen(state):
    return state['skin'] if state['skin'] in ('mechanism', 'actuators') else None


#: The robot's speed over the floor past which it goes and the chase camera follows, m/s.
GOING_M_S = 0.1


def scripted(state, keys):
    """`--keys`: the frame's key typed as the console would, a key a frame from the first, '.'
    none - a page rendered under a key (tools/render/page.py)."""
    k = state.get('frame', 0)
    state['frame'] = k + 1
    if k < len(keys) and keys[k] != '.':
        bindings.act_on(PAD, [keys[k]], state)


def _chase_dt(state, now):
    """The seconds of the robot's clock since the chase camera's last frame; None where it has none, or they are no frame's."""
    if now is None:
        return None
    sim_t, prev_t = float(now['t']), state.get('chase_t')
    state['chase_t'] = sim_t
    return sim_t - prev_t if prev_t is not None and 0.0 <= sim_t - prev_t <= 0.25 else None


def _step_frame(state, dt):
    """A frame's commands: the tour's due, what the robot's keys hold (`humanoid_keys.frame`); the chase
    camera eased behind the current blended state on the playback clock."""
    if gym.touring(state):
        state['tour'].step(state, dt)
    t_mono, now = time.monotonic(), state.get('now')
    heading = float(now.get('heading') or 0.0) if now else 0.0
    frame(state, t_mono, heading)
    going = bool(now) and (math.hypot(*now['velocity']) > GOING_M_S or now.get('stage') == 'walk')
    viewpoint.chased(state, heading, going, t_mono, dt=_chase_dt(state, now))
    return t_mono


def _sound(state):
    """The page's sound: none's where nothing began one."""
    return state.setdefault('sound', _heard.Deaf())


def _blank(width, height):
    return '\n'.join(' ' * width for _ in range(height))


def _draw_viewport(state, now, width, height, terminal):
    """(This frame's drawing of the robot, the state it was asked at): the frame before's where each drawing
    is waited for, the newest drawn's on a live page (`Ahead.waits`, `Ahead.behind`), blank before the
    first; its own at `now` asked for the next (`state['ahead']`, in its own process)."""
    if now is None:
        return _blank(width, height), state.get('drawn')
    x, y, z = now['where']
    camera, offer = state['follow']((x, z), now['velocity'], now['t']), gym.offered(state)
    docked = docked_vision(state['scanner'], now, width, height, offer)
    inset = {**gym.ballooned(state, offer, width, height, camera, docked), **docked, **badge(width, height, state),
             **recorder.corner(state.get('recording'), width)}
    from coaxial.graphics import retro_meters
    torqs = now.get('torque') or {}
    pk_t = max((abs(float(v)) for v in torqs.values()), default=0.0)
    inset.update(retro_meters.vu_meter(
        pk_t / 60.0, width, height, clock=float(now.get('t', 0.0)),
        title='VU TORQUE', told=lambda peak: '%.0f/%.0fNM' % (min(VU_MOST_NM, pk_t), min(VU_MOST_NM, peak * 60.0)),
        channel='humanoid', taken=inset))
    ahead, pan = state['ahead'], viewpoint.panned(state)
    lines = ahead.drawn(
        now['angles'], width, height, yaw=state['yaw'], pitch=state['pitch'], pan=pan,
        zoom=state['zoom'], colour=terminal, travel=camera, lit=True,
        root=((x - camera[0], y, z - camera[1]), quat(*now['turn'])),
        labels=labels(now, state['called'], state['shown'], held=state.setdefault('callout_held', {})),
        props=now.get('props'), dents=now.get('dents'),
        rounds=now.get('rounds'), mark=marked(state, now, time.monotonic()),
        legend=legend(state['shown'], width) if state['called'] != 'none' else None,
        dressed=state['skin'] in ('dressed', 'sheer'), sheer=state['skin'] == 'sheer', like=likeness.FOUND, see=_seen(state), inset=inset,
        arrows=(_arrows.arrow_state(now), state.get('pad')),
        hosed=None if state['skin'] == 'dressed' else now['t'], own_head=True, built=True, clock=now['t'],
        horizon=horizon.segments(now, now.get('props') or (), state.get('horizon') or 'off') or None)
    asked = state.setdefault('asked', collections.deque(maxlen=ASKED))
    asked.append((now, _robot.heard_from(gynoid.seen_from(state['yaw'], state['pitch'], state['zoom'], camera, pan), now['where'])))
    state['drawn'], eye = asked[max(0, len(asked) - 1 - ahead.behind)]
    _sound(state).switched(state.get('loud', True))
    _sound(state).shows(state['drawn'], eye, _beat.drawn_at())
    return (_blank(width, height), now) if lines is None else (Marquee.of(lines, centred=True), state['drawn'])


def _boot_humanoid(_board_view, state):
    """The robot laid, its drawing apart reading its own lines into runs (`Ahead`'s `laid`)."""
    from terminal.ui import worlds
    return sprung.boot_humanoid(state, boot, say, functools.partial(_ahead.take, laid=True), boards.EmulatedBody,
                                taken=lambda spec: worlds.take('humanoid', spec))


def _compiled():
    """The robot's control system compiled for its sources before it is laid (`tools.sim.warmed`), on the
    boot's strip where it is behind: the robot's first pass on its C, not numpy's own a part at a time."""
    from tools.sim import warmed
    if warmed.current():
        return
    with boot('COMPILING CONTROL SYSTEM') as step:
        ok, told = warmed.ensure(step)
    say('ok' if ok else 'fail', 'control system', told)


def _asked(argv):
    """The command line's arguments."""
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--port', default=PORT)
    parser.add_argument('--hz', type=float, default=FPS_CAP)
    parser.add_argument('--simulated', action='store_true')
    parser.add_argument('--max', action='store_true', help='run flat out without real-time pacing')
    for flag in ('--frames', '--width', '--height'):
        parser.add_argument(flag, type=int, default=0)
    parser.add_argument('--keys', default='', help="a key a frame from the first, '.' none")
    parser.add_argument('--live', action='store_true', help='the drawing never waited for, --frames too, as on a terminal')
    parser.add_argument('--tour', action='store_true', help='start the autonomous room tour on launch')
    parser.add_argument('--prompt', default='', help='send an initial natural-language LLM prompt to the robot')
    parser.add_argument('--telemetry', type=int, default=0,
                        help='serve the robot\'s latent, impedance and wrench live on 127.0.0.1:PORT (machine.process.introspect)')
    parser.add_argument('--fusta', default=None,
                        help='Soft RT FuSta Ethernet controller host[:port] (default: persisted or localhost)')
    for flag in ('--yaw', '--pitch', '--zoom'):
        parser.add_argument(flag, type=float, default=None)
    parser.add_argument('--pan', type=float, nargs=2, default=None)
    return parser.parse_args(argv)


@contextlib.contextmanager
def _telemetered(port):
    """The robot's streams served on `port` where one is asked, the environment as it was after."""
    if not port:
        yield
        return
    from machine.process import worker
    was = os.environ.get(worker.TELEMETRY)
    os.environ[worker.TELEMETRY] = str(port)
    try:
        yield
    finally:
        if was is None:
            os.environ.pop(worker.TELEMETRY, None)
        else:
            os.environ[worker.TELEMETRY] = was


def _opened(args) -> dict[str, Any]:
    """The page's state as it opens: the view the command line asks, the robot's home else."""
    from terminal import fusta_link
    state = {'body': None, 'orbit': False, **viewpoint.HOME, 'side': 1.0, 'last_t': None,
             'called': 'strong', 'follow': gynoid.Follow(), 'recording': None, 'recorded': None,
             'playback': Playback.steady(), 'shown': 'torque', 'skin': 'dressed', 'scanner': VisionScanner(),
             'now': None, 'tour': None, 'pad': pad(), 'max': args.max, 'loud': True, 'sound': _heard.begun(_robot, 'robot', not args.frames),
             'fusta': args.fusta or (links.LOCALHOST if args.frames else fusta_link.current()),
             'emu_port': args.port if (not args.simulated and str(args.port).startswith(EMULATOR_URL)) else None,
             'emu': None, 'origin': ORIGIN, 'chat_rows': [gym.CHAT_GREETING]}
    state.update((k, float(getattr(args, k))) for k in ('yaw', 'pitch', 'zoom') if getattr(args, k) is not None)
    if args.pan is not None:
        state['pan'] = (float(args.pan[0]), float(args.pan[1]))
    return state


def _told(state):
    """The state the robot's page draws now: those its body said since the last frame heard, recorded and played back,
    the Renodes' drives on to it."""
    said = []
    state['body'].latest(into=said)
    heard(state, state['body'].heard())
    _sound(state).took(said)
    if state['recording'] is not None:
        recorder.added(state['recording'], rows_of(state, said))
    state['playback'].push(said)
    now = state['now'] = state['playback'].at(_beat.drawn_next())
    if now is not None:
        state['body'].shown(now['t'])
    return now


def _frame(state, args, board_view, name):
    """One frame: the robot's state, its keys' commands, the drawing asked and the one shown, its column, its drawer."""
    scripted(state, args.keys)
    now = _told(state)
    t_mono = _step_frame(state, 1.0 / max(1.0, args.hz))
    actual(now, state['pad'])
    if now is not None:
        viewpoint.orbited(state, now['t'])
        gym.refused_told(state, now)
    gym.drain_plan(state)
    up, below = helped(t_mono), gym.drawer(state, t_mono)
    pad_ = gym.DOCK.helped(state, PAD)
    w_vp, h_vp = size_of(board_view, args, up, below, pad_)
    # Drawn ahead: this frame shows the state its drawing was asked at, its boxes too - built where the column
    # shows them (Tab): hidden, the rail stands in its place and they were a quarter of the page's own work.
    art, shown = _draw_viewport(state, now, w_vp, h_vp, board_view.is_terminal)
    _b, _th, _st, tag = telemetry_core(shown)
    crt_fx.set_stress(STRESS_CRITICAL if tag == 'CRITICAL' else (STRESS_ALERT if tag == 'ALERT' else 0.0),
                      alarm=tag == 'CRITICAL')
    column = boxes(state, shown, name) if bindings.UX['column'] else []
    return frame_of(board_view, state['origin'], TITLE, art, column, pad_,
                    under=chat_box(state, w_vp) if below else None, under_rows=below,
                    gauges=gauges(state))


def _unplugged(emu):
    """The Renodes' boards let go, their machines' stop told where any runs."""
    if emu is None:
        return
    renode_n = getattr(emu, 'renodes', 0)
    if renode_n > 0:
        with boot('STOPPING %d RENODE' % renode_n) as step:
            emu.close(told=step)
    else:
        emu.close()
    from terminal.ui import renodes
    renodes.invalidate()


def _let_go(state, body):
    """Everything the page holds let go, each whatever becomes of the one before: the recording written first - a
    recording R left running, the robot's loop's own let go before its process ends -, what it came to."""
    target = body or state['body']
    with contextlib.ExitStack() as ends:
        ends.callback(lambda: state['ahead'].close() if state.get('ahead') is not None else None)
        ends.callback(_sound(state).close)
        ends.callback(lambda: target.close() if target is not None else None)
        ends.callback(lambda: _unplugged(
            target.detach_emu() if (target is not None and hasattr(target, 'detach_emu')
                                    and state.get('emu') is not None) else state.get('emu')))
        ends.callback(gym.release, state)
        try:
            return left(state)
        except OSError as exc:
            return 'not written: %s' % exc


def main(argv=None):
    args, board_view = _asked(argv), stage()
    terminal, body, leaving, written = board_view.is_terminal, None, None, None
    state = _opened(args)

    def draw():
        return _frame(state, args, board_view, name)

    with _telemetered(args.telemetry):
        try:
            if not args.frames:
                state['scanner'].warm()
                gym.warm(state)
                _compiled()
            body, name = _boot_humanoid(board_view, state)
            # A live page never waits for its drawing; a smoke's frames each its own state's, but --live's.
            state['ahead'].waits = bool(args.frames) and not args.live
            state['ahead'].grace_s = 0.0 if state['ahead'].waits else _AHEAD_GRACE_S
            if args.tour:
                gym.toggle_tour(state)
            if args.prompt:
                gym.submit_prompt(state, args.prompt)
            wheeled = lambda _keys, wheel: viewpoint.zoomed(state, max(0.5, 1.0 + wheel)) if wheel else None
            with recorder.kept(lambda: left(state)):
                leaving = run_view(board_view, terminal, 1.0 / max(1.0, args.hz), args.frames, draw, on_input=wheeled,
                                   pad=PAD, state=state, **viewpoint.mouse(state, lambda: size_of(
                                       board_view, args, below=state['drawer']['rows']), clicked))
        finally:
            written = _let_go(state, body)
            sys.stdout.write('\n')
            emu = state.get('emu')
            closing([('body', 'stopped, the robot\'s process ended'),
                     ('boards', emu.closed_note() if emu else 'none - every drive was simulated')]
                    + ([('recording', written)] if written else []), terminal, 0)
    return answer(leaving)


if __name__ == '__main__':
    sys.exit(main())
