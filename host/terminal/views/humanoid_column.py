"""The HUMANOID page's column: the robot's body, buses, drives, service, eyes and agent.

Each a box of the robot's state as its drawing shows it, and the balance it reads (`telemetry_core`).
"""
import math
import os

from coaxial.draw import cross_section, gauges as _gauges
from coaxial.graphics import arrows, retro_sync
from machine.law import se2
from machine.process import sprung
from machine.rig.routines import TYPES
from terminal.views import gym
from terminal.ui import marquee, recorder, screen as _screen
from terminal.ui.stage import hud

#: A drive's power drawn to its peak torque at this speed, rad/s.
RAD_S = 4.0

#: The balance and stability shown while a stunt or a transfer runs: near whole, half in a controlled fall.
_STUNT_BAL = dict.fromkeys(
    frozenset(sprung.STUNT_PHASES) | {'sit_chair', 'lie_bed', 'lie_floor', 'lean', 'parry_shove', 'catch', 'restore'},
    (0.95, 0.95))
_STUNT_BAL['controlled_fall'] = (0.55, 0.55)
#: The soles' loads where none are told, N, and the two together that count as standing.
SOLES_N, STANDING_N = (160.0, 160.0), 240.0
#: The trunk's height that counts as upright, m.
UPRIGHT_M = 0.85
#: The heat's margin: the power where none is told and the power that costs none, W, the watts that take all of the
#: margin; the joints' heat that does, C.
WATTS_IDLE, WATTS_FREE, WATTS_SPAN, TEMP_NONE_C = 45.0, 40.0, 1160.0, 125.0
#: The worst of balance, heat and stability under which the robot is critical, and under which alert.
WORST_CRITICAL, WORST_ALERT = 0.35, 0.65
#: The cells a joint's name has in its row, and what the row calls a joint whose name is wider.
NAMED, SHORT = 10, {'shoulder_roll': 'shldr_roll'}
#: A joint's heat where none is told, C; the greatest reading a joint's row has three digits for, W or N m.
AMBIENT_C, ROW_MOST = 25.0, 999.0
#: A board's mark on the bus row: the heat, C, and the share of its peak torque that light it hot, the share that lights
#: it busy; its colours of the 256, hot, busy and calm.
BOARD_HOT_C, BOARD_HOT, BOARD_BUSY = 85.0, 0.85, 0.35
BOARD_HOT_INK, BOARD_BUSY_INK, BOARD_CALM_INK = 208, 214, 44
#: A sole's bar, whole at this load, N; the power's at this, W; the hours to the next service where none are told.
SOLE_FULL_N, WATTS_FULL, SERVICE_H = 350.0, 800.0, 500.0


def _live_bal_stb(now):
    turn = now.get('turn', (1.0, 0.0, 0.0, 0.0))
    qx, qz = float(turn[1]), float(turn[3])
    bal = max(0.0, min(1.0, (1.0 - 2.0 * (qx * qx + qz * qz) - 0.5) / 0.5))
    loads = now.get('loads', SOLES_N)
    load_norm = min(1.0, (float(loads[0]) + float(loads[1])) / STANDING_N)
    where_y = float((now.get('where') or gym.TRUNK_AT)[1])
    return bal, max(0.0, min(1.0, 0.5 * load_norm + 0.5 * min(1.0, where_y / UPRIGHT_M)))


def telemetry_core(now):
    if not now:
        return 1.0, 1.0, 1.0, 'NOMINAL'
    watts = float(now.get('watts', WATTS_IDLE))
    thm = max(0.0, min(1.0, 1.0 - max(0.0, watts - WATTS_FREE) / WATTS_SPAN))
    temps = now.get('temp')
    thm = min(thm, max(0.0, min(1.0, (TEMP_NONE_C - max(float(v) for v in temps.values())) / 100.0))) if temps else thm
    if now.get('fallen'):
        return 0.0, thm, 0.0, 'CRITICAL'
    doing = str(now.get('doing', 'rest'))
    bal, stb = _STUNT_BAL[doing] if doing in _STUNT_BAL else _live_bal_stb(now)
    worst = min(bal, thm, stb)
    return bal, thm, stb, ('CRITICAL' if worst < WORST_CRITICAL else ('ALERT' if worst < WORST_ALERT else 'NOMINAL'))


def actual(now, keys):
    """The twist the robot makes now, (vx, vy, wz) in its own frame, as its keys `keys` read it."""
    if not now:
        return (0.0, 0.0, 0.0)
    hd = arrows.pelvis_yaw(now)
    return arrows.actual_twist(now, keys, math.sin(hd), math.cos(hd), str(now.get('doing', 'rest')), True)


_ANSI = {}


def _ansi(raw):
    got = _ANSI.get(raw)
    if got is not None:
        return got
    if len(_ANSI) > 512:
        _ANSI.clear()
    _ANSI[raw] = got = marquee.ansi_text(raw)
    return got


def joint_row(now, joint, label, shown):
    get = lambda k, d=0.0: float((now.get(k) or {}).get(joint, d)) if now else d
    deg, tau, pwr, deg_c, pk = (get('angles'), abs(get('torque')), get('power'), get('temp', AMBIENT_C),
                                max(1.0, get('peak', 100.0)))
    p_cl = max(-ROW_MOST, min(ROW_MOST, pwr))
    if shown == 'power':
        cls = cross_section.WATTS if pwr >= 0.0 else cross_section.SOA_WARN
        bar = _gauges.gauge(0.5 + 0.5 * max(-1.0, min(1.0, pwr / (pk * RAD_S))), 6, cls=cls, centre=0.5)
        tail = '%+4.0fW %3.0f\u00b0C' % (p_cl, deg_c)
    elif shown == 'temp':
        bar = _gauges.gauge(_gauges.temp_share(deg_c), 6, cls=_gauges.thermometer_class(deg_c))
        tail = '%3.0f\u00b0C %+4.0fW' % (deg_c, p_cl)
    else:
        bar, tail = _screen.gauge(min(1.0, tau / pk), 6), '%3.0fNm %3.0f\u00b0C' % (min(ROW_MOST, tau), deg_c)
    return ((SHORT[label] if label in SHORT else label).rjust(NAMED), _ansi('%+5.0f\u00b0 %s %s' % (deg, bar, tail)))


def _bus_row(now, name, joints, renode=False):
    """A bus's boards, each by its drive's load and heat, led by where they run: a diamond on Renode
    (`renode`), the stand-in's tee else. The robot's wear's alarms are SERVICE's - red here, a seat's and
    a fall's misread drift was taken for its buses' errors."""
    from machine.body import drives
    get = lambda k, j, d=0.0: float((now.get(k) or {}).get(j, d)) if now else d
    nodes, pk_share, max_c = ['\x1b[38;5;214m\u25c6' if renode else '\x1b[38;5;66m\u251c'], 0.0, AMBIENT_C
    for u in range(7):
        if u >= len(joints):
            nodes.append('\x1b[38;5;66m\u2500')
            continue
        j = joints[u]
        pas, deg_c = drives.passive(j), get('temp', j, AMBIENT_C)
        max_c = max(max_c, deg_c)
        if pas:
            nodes.append('\x1b[38;5;66m\u25b1')
        else:
            sh = min(1.0, abs(get('torque', j)) / max(1.0, get('peak', j, float(drives.peak(j)))))
            pk_share = max(pk_share, sh)
            c = BOARD_HOT_INK if (deg_c > BOARD_HOT_C or sh > BOARD_HOT) else (
                BOARD_BUSY_INK if sh > BOARD_BUSY else BOARD_CALM_INK)
            nodes.append(f'\x1b[38;5;{c}m\u25b0')
    strip = ''.join(nodes) + '\x1b[0m'
    cls = cross_section.SOA_WARN if max_c > BOARD_HOT_C else (cross_section.WATTS if pk_share > 0.5 else cross_section.SOA_OK)
    bar = _gauges.gauge(pk_share, 6, cls=cls)
    return (name.replace('_', ' ').rjust(10), _ansi('%s %d/%d %s %3.0f\u00b0C' % (strip, len(joints), len(joints), bar, max_c)))


def _tier_row(state, now, emu):
    """The BUSES box's tier row: where the robot's boards run - its own process's SIL, or on Renode those
    of the asked its host had cores for (`terminal.boards.EmulatedBody`), the rest SIL -, its process paced to
    the wall (rt) or flat out (max), and how many times real time it could run (`headroom`)."""
    where = 'renode %d/%d' % (len(emu.rigs), emu.asked) if emu else 'in-process sil'
    return '%s  %s %.1fx' % (where, 'max' if state.get('max') else 'rt', float((now or {}).get('headroom', 1.0)))


def _safe(share):
    """The class a share of balance or stability is drawn in: safe, warned of, tripped."""
    if share < WORST_CRITICAL:
        return cross_section.SOA_TRIP
    return cross_section.SOA_WARN if share < WORST_ALERT else cross_section.SOA_OK


def _pace(speed):
    """A forward speed's place on its bar, backward at its left end, the run at its right."""
    return 0.5 + 0.5 * max(-1.0, min(1.0, speed / se2.RUN_SPEED))


def _asked(state, now):
    """The twist asked of the robot, (vx, vy, wz): its keys' setpoint, else the one it makes, else its stunt's nominal."""
    keys, still = state.get('pad'), (0.0, 0.0, 0.0)
    told = (keys.get('setpoint') or still) if keys is not None else still
    made, nominal = (now.get('twist', still), se2.NOMINAL_TWIST.get(now.get('doing', ''), still)) if now else (still, still)
    return next((t for t in (told, made, nominal) if any(abs(v) > 1e-4 for v in t)), still)


def _move_rows(state, now):
    """BODY's rows of how the robot moves and stands: its speed, twist, rhythm, soles and power."""
    made, asked = actual(now, state.get('pad')), float(_asked(state, now)[0])
    loads, watts = (now['loads'], float(now['watts'])) if now else ((0.0, 0.0), 0.0)
    cadence, phase = (float(now['cadence']), float(now['phase'])) if now else (0.0, 0.0)
    hot = max((float(v) for v in now['temp'].values()), default=AMBIENT_C) if (now and now.get('temp')) else AMBIENT_C
    speed = _gauges.gauge(_pace(made[0]), 8, centre=0.5, marks=((_pace(asked), _gauges.MARK),))
    left, right = (_gauges.gauge(min(1.0, load / SOLE_FULL_N), 5) for load in loads)
    return [
        ('     speed', _ansi('%+5.2f m/s %s %+5.2f' % (made[0], speed, asked))),
        ('     twist', 'vx%+5.2f vy%+5.2f wz%+5.2f' % made),
        ('    rhythm', _ansi('%4.2f Hz  phase   %s' % (cadence, _gauges.gauge(phase, 8)))),
        ('     soles', _ansi('%3.0fN %s %s %3.0fN' % (loads[0], left, right, loads[1]))),
        ('     power', _ansi('%4.0f W  %s  %4.0f \u00b0C' % (watts, _screen.gauge(watts / WATTS_FULL, 8), hot)))]


def _recorded(state):
    """What R's recording is at: how long it has run, its file once written, else its key."""
    if state['recording'] is not None:
        return recorder.badge(state['recording']) + ' - R saves'
    return os.path.basename(state['recorded'])[:25] if state['recorded'] else 'R starts'


def _body(state, now, name):
    """The BODY box: what moves the robot and what it does, its balance, its motion, its world; drawn by `name`."""
    bal, _thm, stb, tag = telemetry_core(now)
    core = '%s %3.0f%% stb %s %3.0f%%' % (_gauges.gauge(bal, 4, cls=_safe(bal)), bal * 100.0,
                                          _gauges.gauge(stb, 4, cls=_safe(stb)), stb * 100.0)
    tour, shown = state.get('tour'), state.get('shown', 'torque')
    return hud('BODY', [
        ('   control', '%s  [%s]' % ('tour' if gym.touring(state) else 'keys', tag)),
        ('    status', ((now or {}).get('shutdown') or gym.status(now))[:25]), ('   balance', _ansi(core)),
        *(('sync scope' if i == 0 else '', ln) for i, ln in enumerate(retro_sync.sync_scope(now, bal, stb, tag))),
        *_move_rows(state, now),
        ('   physics', 'x%.1f real time  T:%s' % (now['ratio'], shown) if now else '-'),
        (' autopilot', tour.current_label()[:25] if tour and not tour.done else 'manual'),
        ('    record', _recorded(state)), ('   horizon', '%s  Z cycles' % (state.get('horizon') or 'off')),
        ('  drawn by', name[:25])])


def _buses(state, now):
    """The BUSES box: each bus's boards, its protocol, the frames lost and refused, where its boards run."""
    from machine.senses import edge
    emu, buses = state.get('emu'), (now.get('buses') if now else None) or {}
    lost = sum(int(v[1]) for v in buses.values() if len(v) > 1)
    return hud('BUSES  10M RS485', [
        _bus_row(now, b, jnts, emu is not None and b in emu.on_renode) for b, jnts in edge.LIMBS] + [
        ('    modbus', emu.mode_badge() if emu else '5x10M 27/27 sil'),
        ('   refused', emu.badge(lost) if emu else ('crc %d write 0 arm 0' % lost)),
        ('      tier', _tier_row(state, now, emu))])


def _service(now):
    """The SERVICE box: what the robot carries, its next service, its joints that drift."""
    wear = (now.get('wear') if now else None) or {}
    drifts, load = wear.get('alarms') or (), wear.get('load') or {}
    left, right, trunk = (float((load.get(part) or (0.0,))[0]) for part in ('left_hand', 'right_hand', 'torso'))
    return hud('SERVICE', [
        ('     hands', ('%+.2f kg L  %+.2f kg R' % (left, right))[:25]),
        ('     torso', ('%+.2f kg  due %.0fh' % (trunk, float(wear.get('left_h', SERVICE_H))))[:25]),
        ('      wear', ('%d drift: %s' % (len(drifts), drifts[0][0]) if drifts else 'none')[:25])])


def _vision(scanner, now):
    """The VISION box: what names the robot's things, the nearest its eyes hold and what the robot would do with it."""
    seen = scanner.seen(now)
    return hud('VISION (EYES)', [
        ('     model', scanner.model_name()[:25]), ('  detected', (seen[0]['label'] if seen else 'none')[:25]),
        ('    action', (seen[0]['affordances'][0][1] if (seen and seen[0]['affordances']) else '-')[:25])])


def _agent(state):
    """The AGENT box: the last prompt, what came of it, its feed."""
    touring = gym.touring(state)
    thought, command = (state.get('llm_last') or (
        state['tour'].current_label() if touring else 'idle', 'tour' if touring else '-'))[:2]
    return hud('AGENT / LLM', [
        ('    prompt', (state.get('llm_prompt_last') or '/ ask LLM  H tour')[:25]),
        ('   thought', thought[:25]),
        ('   command', command[:25])] + [
        ('      feed', cm[:25]) for _th, cm in (state.get('llm_feed') or ())[-2:]])


def boxes(state, now, name):
    """The column's boxes of the robot's state `now`, its drawing made by `name`."""
    shown, scanner = state.get('shown', 'torque'), state.get('scanner')
    out = gym.boxes(now, tour=state.get('tour')) + [_body(state, now, name), _buses(state, now)]
    for sub in TYPES['gynoid'].body:
        out.append(hud(sub.name.replace('_', ' ').upper(), [
            joint_row(now, j, j.split('_', 1)[-1] if sub.name != 'axis' else j, shown) for j in sub.actuators]))
    out.append(_service(now))
    if scanner is not None and now is not None:
        out.append(_vision(scanner, now))
    return out + [_agent(state)]
