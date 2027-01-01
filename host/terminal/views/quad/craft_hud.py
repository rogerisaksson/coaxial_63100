"""Shared 5-panel aircraft HUD composer (`FLIGHT`, `WIND`, `ROTORS`, `HEIGHT/POWER`, `BUS/PEAK TEMP`)."""
import math

from rich.text import Text

from coaxial.draw.gauges import policy_word
from machine.aircraft import flightpack, pull
from terminal.ui import bindings, crt_retro
from terminal.ui.scroll import HUD_WIDTH
from terminal.ui.stage import frame_of, hud
from terminal.views.quad import flight as flown
from terminal.views.quad import keys as craft_keys
from terminal.views.quad import said, traces, wind

#: The rotors, round the frame: front left, front right, rear right, rear left.
ROTORS = ('FL', 'FR', 'RR', 'RL')
#: The share of a board's most current from which its row is told as hot.
HOT_SHARE = 0.9


def _lifted(craft, rotors, frame, flight, plain):
    """(FLIGHT's rows of the height and the thrust, the trace's heading) of a craft: the `plain` quad's by its rotors'
    speed, another's as its controls turn its thrust."""
    if plain:
        lift, thrust = sum(craft.K_THRUST * r['w'] * r['w'] for r in rotors), '%8.1f of %.1f N'
        rows = [('height', '%5.2f m, %+.1f m/s, %+.1f g' % (frame['h'], frame['v'], frame['a'] / craft.GRAVITY))]
        heading = 'HEIGHT m, POWER x4  last %.0f s'
    else:
        ctrl0 = frame.get('controls', flight.get('controls', (0.0, 0.0, 0.0, 0.0)))[0]
        lift, thrust = float(frame.get('lift', craft.K_THRUST * rotors[0]['w'] ** 2 * ctrl0)), '%+8.1f of %.1f N'
        rows = [('height', '%8.2f m' % frame['h']),
                ('climb', '%+8.1f m/s, %+.1f g' % (frame['v'], frame['a'] / craft.GRAVITY))]
        heading = 'HEIGHT m, POWER OF BOTH  last %.0f s'
    return [*rows, ('thrust', thrust % (lift, craft.MASS_KG * craft.GRAVITY))], heading


def _lapped(flight, frame):
    """FLIGHT's row of the course - the lap, the gate, the speed over the ground -, of the figures' apex off it."""
    lap = flight.get('lap')
    if not lap:
        return 'apex', '%8.1f m' % flight['apex']
    return 'lap', '%8s gate %d, %.1f m/s' % ('%d/%d' % (lap['laps'] + 1, lap['of']), lap['gate'],
                                             math.hypot(float(frame['vel'][0]), float(frame['vel'][2])))


def _flight_rows(rotors, frame, flight, flown_mod, raised):
    """The FLIGHT box's rows: the stage, the height and the thrust (`raised`), the lean, the course, the boards, the
    pack."""
    name, cells, peak = flight['stage'], flight['cells'], flight['peak']
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(frame['turn'][1][1])))))
    worst = max(((r['budget'] or {}).get('worst') or 0.0) for r in rotors)
    over = max(r['amps'] for r in rotors) > pull.I_MAX
    tight = min((r['budget'] or {}).get('hold_amps', pull.I_MAX) < pull.I_MAX for r in rotors)
    pulled = 'WEP %.1fs' % flight['over'] if over else 'pull %.0f%%' % (100.0 * flight['share'])
    return [
        ('stage', Text(('%s %s' % (name, said.struck(flight))).upper().strip(), style='alarm'
                       if name in ('full tilt', 'burn', 'swap', 'cool', 'limping home', 'down on three', flown.CRASHED)
                       else 'value')),
        *raised,
        ('tilt', '%8.1f deg, %.2f m off' % (tilt, math.hypot(frame['at'][0], frame['at'][2]))),
        _lapped(flight, frame),
        ('TH OBS', said.observers(rotors)),
        ('SOA', Text('%s %6.0f%% worst, %s' % (crt_retro.soa_icon(worst, over, tight), 100.0 * worst, pulled),
                     style='alarm' if tight or over else 'value')),
        ('bus', '%s %6.1f V, low %.1f' % (crt_retro.bus_icon(cells['volts'], peak['low']),
                                          cells['volts'], peak['low'])),
        ('pack', Text('%s %5.0f%% left, %.1f A' % (
            crt_retro.pack_icon(cells['left']), 100.0 * cells['left'], cells['amps']),
                      style='alarm' if cells['left'] <= flightpack.RESERVE else 'value')),
        ('power x%d' % len(rotors), '%8.0f W, peak %.0f' % (cells['watts'], peak['watts']))]


def _rotor_row(label, rotor):
    """The ROTORS box's row of one rotor: its speed, current, what its board spends, its thermal observer's word; of one that has lost a part, how fast its blades turn, and which."""
    budget = rotor['budget'] or {}
    if rotor.get('gone'):
        return label, Text('%4.0f rpm %4.1f A  %s LOST' % (rotor['own'][0] * 60.0 / math.tau, rotor['amps'], rotor['gone'].upper()), style='alarm')
    held = budget.get('hold_amps', pull.I_MAX) < pull.I_MAX
    hot = rotor['amps'] >= HOT_SHARE * pull.I_MAX or held or budget.get('tripped')
    return label, Text('%4.0f rpm %4.1f A %3.0f%% %s' % (
        rotor['w'] * 60.0 / math.tau, rotor['amps'], 100.0 * (budget.get('worst') or 0.0),
        'THR' if held else policy_word(rotor['ident'])[0]),
        style='alarm' if hot else 'value')


def compose_craft(console, origin, rotors, frame, flight, trace, now, *, art, yaw, title, craft,
                  flown_mod, extra_row=None, pad=craft_keys.PAD, under=None, under_rows=None):
    """One frame for any coaxial aircraft: the 3D viewport and the 5-box side HUD (`FLIGHT`,
    `WIND`, `ROTORS`, `HEIGHT/POWER`, `BUS/PEAK TEMP`), its chat `under` the viewport, `under_rows` of it, the page's `pad`."""
    if not bindings.UX['column']:
        return frame_of(console, origin, title, art, [], pad, under=under, under_rows=under_rows)
    raised, power_hdr = _lifted(craft, rotors, frame, flight, extra_row is None)
    lines = [_rotor_row(label, rotor) for label, rotor in zip(getattr(flown_mod, 'ROTORS', ROTORS), rotors)]
    if extra_row is not None:
        lines.append(extra_row)
    lines.extend(crt_retro.rotor_tail_rows(rotors, pull.I_MAX))
    return frame_of(console, origin, title, art,
                    [hud('FLIGHT', _flight_rows(rotors, frame, flight, flown_mod, raised)),
                     hud('WIND  the way the wind blows, in the view',
                         wind.pointer(flight['air'], frame['h'], yaw)),
                     hud('ROTORS  rpm, current, SOA, TH OBS', lines),
                     hud(power_hdr % traces.TRACE_S, traces.heights(trace, now, HUD_WIDTH - 4)),
                     hud('BUS V, PEAK TEMP C', traces.buses(trace, now, HUD_WIDTH - 4))],
                    pad, under=under, under_rows=under_rows)
