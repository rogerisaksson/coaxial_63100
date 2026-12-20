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
from terminal.views.quad import traces, wind

#: The rotors, round the frame: front left, front right, rear right, rear left.
ROTORS = ('FL', 'FR', 'RR', 'RL')
#: The share of a board's most current from which its row is told as hot.
HOT_SHARE = 0.9


def compose_craft(console, origin, rotors, frame, flight, trace, now, art, yaw, title, craft,
                  flown_mod, extra_row=None):
    """One frame for any coaxial aircraft: the 3D viewport and the 5-box side HUD (`FLIGHT`,
    `WIND`, `ROTORS`, `HEIGHT/POWER`, `BUS/PEAK TEMP`)."""
    if not bindings.UX['column']:
        return frame_of(console, origin, title, art, [], craft_keys.PAD)
    name, cells, peak, share = flight['stage'], flight['cells'], flight['peak'], flight['share']
    n_rotors = len(rotors)
    weight = craft.MASS_KG * craft.GRAVITY
    if extra_row is None:
        lift = sum(craft.K_THRUST * r['w'] * r['w'] for r in rotors)
        height_rows = [('height', '%5.2f m, %+.1f m/s, %+.1f g' % (
            frame['h'], frame['v'], frame['a'] / craft.GRAVITY))]
        thrust_fmt, power_hdr = '%8.1f of %.1f N', 'HEIGHT m, POWER x4  last %.0f s'
    else:
        ctrl0 = frame.get('controls', flight.get('controls', (0.0, 0.0, 0.0, 0.0)))[0]
        lift = float(frame.get('lift', craft.K_THRUST * rotors[0]['w'] ** 2 * ctrl0))
        height_rows = [('height', '%8.2f m' % frame['h']),
                       ('climb', '%+8.1f m/s, %+.1f g' % (frame['v'], frame['a'] / craft.GRAVITY))]
        thrust_fmt, power_hdr = '%+8.1f of %.1f N', 'HEIGHT m, POWER OF BOTH  last %.0f s'
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(frame['turn'][1][1])))))
    worst = max(((r['budget'] or {}).get('worst') or 0.0) for r in rotors)
    lap, over = flight.get('lap'), max(r['amps'] for r in rotors) > pull.I_MAX
    tight = min((r['budget'] or {}).get('hold_amps', pull.I_MAX) < pull.I_MAX for r in rotors)
    flying = hud('FLIGHT', [
        ('stage', Text(('%s %s' % (name, flown_mod.struck(flight))).upper().strip(), style='alarm'
                       if name in ('full tilt', 'burn', 'swap', 'cool', flown.CRASHED)
                       else 'value')),
        *height_rows,
        ('thrust', thrust_fmt % (lift, weight)),
        ('tilt', '%8.1f deg, %.2f m off' % (tilt, math.hypot(frame['at'][0], frame['at'][2]))),
        ('lap', '%8s gate %d, %.1f m/s' % (
            '%d/%d' % (lap['laps'] + 1, lap['of']), lap['gate'],
            math.hypot(float(frame['vel'][0]), float(frame['vel'][2]))))
        if lap else ('apex', '%8.1f m' % flight['apex']),
        ('TH OBS', flown_mod.observers(rotors)),
        ('SOA', Text('%s %6.0f%% worst, %s' % (
            crt_retro.soa_icon(worst, over, tight), 100.0 * worst,
            'WEP %.1fs' % flight['over'] if over else 'pull %.0f%%' % (100.0 * share)),
                     style='alarm' if tight or over else 'value')),
        ('bus', '%s %6.1f V, low %.1f' % (crt_retro.bus_icon(cells['volts'], peak['low']),
                                          cells['volts'], peak['low'])),
        ('pack', Text('%s %5.0f%% left, %.1f A' % (
            crt_retro.pack_icon(cells['left']), 100.0 * cells['left'], cells['amps']),
                      style='alarm' if cells['left'] <= flightpack.RESERVE else 'value')),
        ('power x%d' % n_rotors, '%8.0f W, peak %.0f' % (cells['watts'], peak['watts']))])
    lines = []
    for label, rotor in zip(getattr(flown_mod, 'ROTORS', ROTORS), rotors):
        budget = rotor['budget'] or {}
        held = budget.get('hold_amps', pull.I_MAX) < pull.I_MAX
        hot = rotor['amps'] >= HOT_SHARE * pull.I_MAX or held or budget.get('tripped')
        lines.append((label, Text('%4.0f rpm %4.1f A %3.0f%% %s' % (
            rotor['w'] * 60.0 / math.tau, rotor['amps'], 100.0 * (budget.get('worst') or 0.0),
            'THR' if held else policy_word(rotor['ident'])[0]),
            style='alarm' if hot else 'value')))
    if extra_row is not None:
        lines.append(extra_row)
    lines.extend(crt_retro.rotor_tail_rows(rotors, pull.I_MAX))
    return frame_of(console, origin, title, art,
                    [flying, hud('WIND  the way the wind blows, in the view',
                                 wind.pointer(flight['air'], frame['h'], yaw)),
                     hud('ROTORS  rpm, current, SOA, TH OBS', lines),
                     hud(power_hdr % traces.TRACE_S, traces.heights(trace, now, HUD_WIDTH - 4)),
                     hud('BUS V, PEAK TEMP C', traces.buses(trace, now, HUD_WIDTH - 4))],
                    craft_keys.PAD)
