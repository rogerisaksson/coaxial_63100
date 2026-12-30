#!/usr/bin/env python3
"""The crafts' sound held to measurements and closed forms; no card asked for, nothing played.

`tools.cores.sound`'s engine on `tools/sim/soundbench.py`'s rigs: a motor alone on a silent brake, its propeller at still
speeds and thrown, a rotor over an arm, a wing and rods in a wind; NASA's small rotors (NTRS 20160009054, 20180001470) and
Gutin's propeller; the doppler, the floor, the ways' joints. The noise's colour and a wing's beat: sound_noise_kit. The same to
the bit on every machine: sound_stand_kit. The page's side - what is played when, and a host with no card -: sound_played_kit. What it all
was held against: docs/findings/sound.md."""
import math
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import numpy as np

from tools.dev.focus import chosen
from sound_field_kit import TESTS as FIELD_TESTS
from sound_loose_kit import TESTS as LOOSE_TESTS
from sound_noise_kit import (test_a_wing_hisses_from_where_it_is, test_blades_a_wing_and_rods_in_the_wind, test_each_noise_has_its_sources_colour,
                             test_the_wings_beat_is_heard)
from sound_played_kit import (test_a_flight_is_played_as_it_is_shown, test_a_host_with_no_card_flies_silent,
                              test_a_loaded_computer_is_heard_in_step, test_a_page_that_stands_still_falls_silent,
                              test_a_torn_row_is_not_read, test_this_systems_card_takes_silence)
from sound_robot_kit import TESTS as ROBOT_TESTS
from sound_stand_kit import test_a_file_holds_a_sound_whole, test_every_machine_makes_the_same_sound
from starts_kit import test_a_motor_is_heard_from_its_first_turn
from structure_kit import HOST, Report
from coaxial.audio import acoustics, fields, loads, score, voiced
from machine.solver import aero
from tools.cores import sound
from tools.sim import soundbench as bench

#: What stands about a craft, as an engine is laid it.
OUT = fields.around('heli700')
#: Where among a hub's places how far its blades are stalled is told (sound_places.h's SD_H_STALL).
STALL = 10
#: How loud a craft ten metres off may be, dB(A), where that is over a small one's.
LOUDEST = {'heli700': 90.0}


def _still(load):
    return lambda _t: bench.Told([load])


def _laid(size):
    """{a place of sound_places.h's or sound_score.h's: the number it is in a library built for `size`}."""
    said = {'SD_' + k.upper(): str(v) for k, v in size._asdict().items()}
    for name in ('sound_places.h', 'sound_score.h'):
        with open(os.path.join(HOST, 'tools', 'cores', name), encoding='utf-8') as f:
            for row in re.finditer(r'^#define (SD_\w+)[ \t]+([^/\n]+)', f.read(), re.M):
                said.setdefault(row.group(1), re.sub(r'(?<=\d)U\b', '', row.group(2).strip()))
    out = {}
    while len(out) < len(said):
        for name, text in said.items():
            told = re.sub(r'SD_\w+', lambda at: str(out.get(at.group(0), at.group(0))), text)
            if name not in out and 'SD_' not in told:
                out[name] = told if re.search(r'[^-\d. ()+*]', told) else eval(told, {'__builtins__': {}})      # noqa: S307 - numbers alone
    return out


def test_the_air_and_the_blades_are_the_tables(r):
    """What the air takes of a tone is ISO 9613-2's table 2's at 20 C and 70 %; a blade's strips carry what its elements do, and
    where; sound_places.h's are the binding's."""
    table = {63: 0.1, 125: 0.3, 250: 1.1, 500: 2.8, 1000: 5.0, 2000: 9.0, 4000: 22.9, 8000: 76.6}
    here = {hz: 1000.0 * acoustics.air_db_m(hz, 20.0, 0.7) for hz in table}
    r.check('the air takes what ISO 9613-2 says, dB a km', all(abs(here[hz] - db) < 0.05 + 0.015 * db for hz, db in table.items()),
            ' '.join('%d:%.1f' % kv for kv in here.items()))
    stations, chord = aero.propeller_stations(0.4064, 0.3556)
    at, thrust, torque, volume = acoustics.strips(stations, 0.2032, chord)
    middle = sum(s[0] * s[3] for s in stations) / sum(s[3] for s in stations) * 0.2032
    whole = acoustics.SECTION * acoustics.THICK * chord * chord * 0.2032 * sum(s[2] * s[2] * s[1] for s in stations)
    here = sum(a * b for a, b in zip(at, thrust)) / middle, sum(thrust), sum(torque), sum(volume) / whole
    r.check("a blade's strips carry what its elements do", all(abs(v - 1.0) < 1e-12 for v in here), here)
    slots, teeth = bench.motor()[0].slots, [voiced.wheel_teeth(ratio) for ratio in (3.0, 6.0)]
    r.check("a motor's slots and a gear's teeth follow from the specs", slots == 12 and teeth == [60, 72], (slots, teeth))
    told = [acoustics.level(math.hypot(*acoustics.gear_pa(watt)) / math.sqrt(2.0)) + acoustics.ROUND_DB for watt in (1000.0, 100.0)]
    r.check("a gear's sound's power is VDI 2159's by what it carries", abs(told[0] - 77.1) < 0.01 and abs(told[1] - 64.8) < 0.01, told)
    for size in (sound.CRAFT, sound.ROBOT):
        said, mine = _laid(size), {'BLOCK': sound.BLOCK, 'HUBS': size.hubs, 'BLADES': size.blades, 'LANES': size.lanes, 'LIMBS': size.limbs,
                                   'STRIPS': sound.STRIPS, 'TONES': sound.TONES, 'BODY': sound.NOISES, 'WAYS': sound.WAYS, 'STATE': size.state,
                                   'RAW': size.raw, 'OF_HUB': sound.OF_HUB, 'LAID': sound.LAID, 'AIR': len(sound.Air._fields),
                                   'GROUND': len(sound.Ground._fields) - 1 + 2 * size.limbs, 'ROOM': len(sound.Room._fields), 'FIELDS': sound.FIELDS,
                                   'FIELD_OWN': len(OUT.laid()) - sound.FIELDS * len(OUT.fields[0].laid()), 'FIELD_LAID': len(OUT.fields[0].laid())}
        r.check("sound_places.h's places are the binding's", all(said['SD_' + k] == v for k, v in mine.items()), mine)


def test_a_motor_on_a_silent_brake(r):
    """No propeller: its loudest tone twice its electrical frequency, to the line, louder by its speed and by its load as its
    winding's flux grows beside its magnets', and nothing heard between its tones, on a gear of no whole ratio either."""
    of, hub = bench.motor()
    x = bench.Rig([hub]).recorded(bench.braked(bench.steps(bench.SPEEDS), lambda _t: bench.BRAKE_NM), bench.STEP_S * 4)
    levels = [bench.level_db(bench.step_of(x, k)) for k in range(4)]
    lines = [bench.line_db(bench.step_of(x, k), 2.0 * of.pairs * w / math.tau) for k, w in enumerate(bench.SPEEDS)]
    off = max(abs(at - 2.0 * of.pairs * w / math.tau) for (_db_, at), w in zip(lines, bench.SPEEDS))
    r.check('its tone is at 14 a turn, whatever its speed', off < 1.0 and all(whole - line[0] < 0.5 for whole, line in zip(levels, lines)),
            '%.2f Hz off at the most, %s dB' % (off, ' '.join('%.1f' % v for v in levels)))
    x = bench.Rig([hub]).recorded(bench.braked(lambda _t: bench.BRAKE_RAD_S, bench.steps(bench.LOADS)), bench.STEP_S * 5)
    levels = [bench.level_db(bench.step_of(x, k)) for k in range(5)]
    want = [20.0 * math.log10(math.hypot(1.0, acoustics.ARMATURE * of.flux * bench.amps_of(bench.BRAKE_RAD_S, nm))) for nm in bench.LOADS]
    r.check('... louder by its load, its winding beside its magnets',
            all(abs((a - levels[0]) - (b - want[0])) < 0.3 for a, b in zip(levels, want)) and levels[-1] - levels[0] > 8.0,
            ' '.join('%.1f' % v for v in levels))
    f, p = bench.spectrum(bench.step_of(x, 4))
    tones = [k * of.pairs * bench.BRAKE_RAD_S / math.tau for k, _share in acoustics.MOTOR_ORDERS]
    apart = np.all([np.abs(f - hz) > 40.0 for hz in tones], axis=0) & (f > 100.0) & (f < 20000.0)
    r.check('... and nothing between its tones', p[apart].sum() < 1e-5 * p.sum(), '%.1f dB under' % (10.0 * math.log10(p[apart].sum() / p.sum())))
    x = bench.Rig([hub._replace(orders=(2 * of.pairs * bench.UNEVEN,))]).recorded(_still(sound.Load(bench.GEARED_RAD_S, 0.0, 0.0, tones=(0.1,))), 1.0)
    f, p = bench.spectrum(x[4800:])
    apart = np.abs(f - 2 * of.pairs * bench.UNEVEN * bench.GEARED_RAD_S / math.tau) > 20.0
    r.check('... geared 10.1 to 1 it is as whole', p[apart].sum() < 1e-5 * p.sum(), '%.1f dB under' % (10.0 * math.log10(p[apart].sum() / p.sum())))


def test_a_propeller_on_the_bench(r):
    """The quad's propeller at a still speed is Gutin's, tone by tone; thrown up and let back its blade tone goes with it; in even air its
    arm adds the tones a drone is known by."""
    w, thrust, torque, at_m = 467.0, 18.0, 0.62, 0.16
    zero = (0.0,) * 3
    one = sound.Hub(2, (0.0,) * 3, bench.AXES, at_m, (at_m, 0.1, 0.1, 0.1), (1.0, *zero), (1.0, *zero), (0.0,) * 4)
    worst = 0.0
    for deg in (-30.0, 0.0, 40.0):
        x = bench.Rig([one], 60.0, deg).recorded(_still(sound.Load(w, thrust, torque)), 1.0)[4800:]
        off = math.radians(90.0 - deg)
        for m in (1, 2, 3):
            z = 2 * m * w * at_m / loads.C * math.sin(off)
            bessel = np.mean(np.cos(2 * m * (t := (np.arange(4096) + 0.5) * math.pi / 4096) - z * np.sin(t)))
            gutin = abs(m * w / (math.sqrt(2.0) * math.pi * loads.C * 60.0) * (
                thrust * math.cos(off) - torque * loads.C / (w * at_m * at_m)) * bessel)
            if acoustics.level(gutin) > 5.0:
                worst = max(worst, abs(acoustics.level(gutin) - acoustics.level(bench.tone(x, m * w / math.pi))))
    r.check("a steady strip's tones are Gutin's", worst < 0.1, '%.3f dB off at the most' % worst)
    hub, by = bench.propelled()
    speed = bench.thrown(5.5)
    x = bench.Rig([hub]).recorded(by(speed), 3.0)
    off = []
    for t in (0.2, 1.6, 2.0, 2.9):
        hz = speed(t - 0.006) / math.pi
        off.append(abs(bench.line_db(x[round((t - 0.1) * sound.RATE):round((t + 0.1) * sound.RATE)], hz, 25.0)[1] / hz - 1.0))
    r.check('thrown up and let back its blade tone goes with it', max(off) < 0.06, ' '.join('%.3f' % v for v in off))
    free, over = (bench.Rig([its]).recorded(turned(lambda _t: 400.0, gusts=0.0), 1.2)[9600:] for its, turned in (bench.propelled(False), bench.propelled(True)))
    high = [sum(bench.tone(v, k * 400.0 / math.pi) ** 2 for k in (3, 4, 5, 6)) for v in (free, over)]
    r.check('over its arm the higher blade tones come up', high[1] > 30.0 * high[0], '%.0f dB' % (10.0 * math.log10(high[1] / high[0])))


def test_nasas_rotor_free_and_over_a_rod(r):
    """Blade tones as measured: free within 2 dB from 45 degrees over the plane to 22.5 under it and within 4 at 45, and
    over a rod, by its gap, within 1.5 dB: nothing in the engine is fitted to these."""
    free, over = bench.nasas_tones()
    r.check("the free rotor's blade tone is NASA's", all(abs(free[d] - m) < (4.0 if d == -45.0 else 2.0) for d, m in bench.BLADE_TONE.items()),
            ' '.join('%+.0f: %.1f/%.1f' % (d, free[d], m) for d, m in bench.BLADE_TONE.items()))
    r.check('over a rod its tones grow as NASA measured, gap by gap',
            abs(over[None] - bench.FREE_DB) < 2.0 and all(abs(over[g] - m) < 1.5 for g, m in bench.ROD_GAP.items()),
            'free %.1f/%.1f, ' % (over[None], bench.FREE_DB) + ' '.join('%.1f R: %.1f/%.1f' % (g, over[g], m) for g, m in bench.ROD_GAP.items()))


def test_a_pitch_pulled_up_snaps(r):
    """The helicopter hung still, its collective pulled up and down in 40 ms: its roar comes up as a filmed 3D helicopter's does, and
    is chopped at its blades' rate; as it stands less, and as it flies on its comb falls as that one's."""
    hung = [bench.pitched(seed=seed)[:3] for seed in bench.SEEDS]
    rise, chopped = np.mean([bench.snapped(snap, hz) for _calm, snap, hz in hung], 0)
    r.check('its roar comes up in 60 ms, and is chopped', bench.ROAR_RISE_DB[0] <= rise <= bench.ROAR_RISE_DB[1] + 3.0
            and bench.CHOPPED[0] <= chopped <= bench.CHOPPED[1], '%.1f dB, %.2f' % (rise, chopped))
    still, held = np.mean([bench.snapped(calm, hz) for calm, _snap, hz in hung], 0)
    r.check('... as it stands no more than a calm flight filmed', still < 5.0 and bench.CALM_CHOPPED[0] < held < min(bench.CALM_CHOPPED[1], chopped - 0.05),
            '%.1f dB, %.2f' % (still, held))
    fall = [here - there for here, there in zip(bench.flown_comb(), bench.CALM_COMB)]
    r.check('its comb falls as a filmed one', max(abs(v) for v in fall[3:]) < 8.0 and max(abs(v) for v in fall) < 11.0, ' '.join('%+.0f' % v for v in fall))


def test_a_wash_comes_late(r):
    """A rotor's wash after its pitch is pulled: none of it at once, its thrust's own in the end; walked in a thousand steps or in one
    the same, from none, from more and from the other way."""
    held, off = acoustics.wash_m_s(300.0, math.pi * 0.625 ** 2, loads.RHO), []
    for was, holds in ((0.0, held), (2.0 * held, held), (-held, held), (held, -0.5 * held), (held, 0.0)):
        for seconds in (0.004, 0.02, 0.1):
            now = was
            for _ in range(1000):
                half = now + 0.5e-3 * seconds * acoustics.WASH_TURN / 0.625 * (holds * abs(holds) - now * abs(now))
                now += 1e-3 * seconds * acoustics.WASH_TURN / 0.625 * (holds * abs(holds) - half * abs(half))
            off.append(abs(acoustics.washed(was, holds, 0.625, seconds) - now) / held)
    r.check('a wash comes as fast as its air can', max(off) < 1e-4 and acoustics.washed(0.0, held, 0.625, 0.0) == 0.0
            and abs(acoustics.washed(0.0, held, 0.625, 9.0) / held - 1.0) < 1e-9, max(off))
    r.check('sunk into its own at its own speed alone', acoustics.sunk(5.0, -5.0) == 1.0 and acoustics.sunk(5.0, 0.0) == acoustics.sunk(5.0, 3.0) == 0.0
            and acoustics.sunk(-5.0, 5.0) == 1.0, (acoustics.sunk(5.0, -5.0), acoustics.sunk(5.0, 0.0)))


def _passed(vel, ear, ear_vel=(0.0,) * 3, at=(0.0, 60.0, 0.0), since=0.8, seconds=1.0):
    """A bare tone of 1 040.6 Hz carried from `at` at `vel`, heard by an `ear` that goes at `ear_vel`: the straight way's pressure
    from `since` its start on, as its first sound has come."""
    _of, hub = bench.motor()
    engine = voiced.engine([hub._replace(orders=(14,))])
    assert engine is not None
    out, n = [], 0
    for k in range(round(100 * seconds)):
        t = since + k * 0.01
        while n * 0.02 < t + 0.14:
            engine.said(sound.state(n * 0.02, [a + v * n * 0.02 for a, v in zip(at, vel)], vel, bench.STILL, (0.0,) * 3,
                                    [sound.Load(467.0, 0.0, 0.0, tones=(0.1,))], []))
            n += 1
        ends = [[e + v * s for e, v in zip(ear, ear_vel)] + [1.0, 0.0, 0.0, *ear_vel] for s in (t, t + 0.01)]
        engine.block(t, t + 0.01, *ends)
        out.append(np.array(engine.pressed()[0], float))
    return np.concatenate(out)[4800:]


def test_the_doppler_and_the_floor(r):
    """A tone carried toward the ear, away from it, met by an ear on its way and kept company, each to a part in a million, and pure:
    nothing 400 Hz off it, as often as the engine's stretches come; the floor's echo's first dip where the two ways differ by
    half a wave."""
    f0, c, v = 14.0 * 467.0 / math.tau, loads.C, 20.0
    cases = (((v, 0.0, 0.0), (200.0, 60.0, 0.0), (0.0,) * 3, 1.0 / (1.0 - v / c)), ((-v, 0.0, 0.0), (200.0, 60.0, 0.0), (0.0,) * 3, 1.0 / (1.0 + v / c)),
             ((0.0,) * 3, (200.0, 60.0, 0.0), (-v, 0.0, 0.0), 1.0 + v / c), ((v, 0.0, 0.0), (-6.0, 60.0, 0.0), (v, 0.0, 0.0), 1.0))
    off, rough = [], []
    for vel, ear, goes, ratio in cases:
        x = _passed(vel, ear, goes)
        still = x * np.exp(-2j * math.pi * f0 * ratio * np.arange(len(x)) / sound.RATE)
        turns = np.unwrap(np.angle(np.convolve(still, np.hanning(961), 'valid')))
        f, p = np.fft.fftfreq(len(x), 1.0 / sound.RATE), np.abs(np.fft.fft(still * np.hanning(len(x)))) ** 2
        rough.append(10.0 * math.log10(p[(np.abs(f) > 350.0) & (np.abs(f) < 450.0)].sum() / p[np.abs(f) < 50.0].sum()))
        off.append(np.polyfit(np.arange(len(turns)) / sound.RATE, turns, 1)[0] / (math.tau * f0 * ratio) * 1e6)
    r.check('coming, going, met and kept company', max(abs(v) for v in off) < 1.0, ' '.join('%+.1f' % v for v in off) + ' ppm')
    r.check('... and pure', max(rough) < -60.0, ' '.join('%.0f' % v for v in rough) + ' dB')
    engine = voiced.engine([bench.motor()[1]._replace(blades=2)])
    assert engine is not None
    ear, out = [0.0, 1.7, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0], []
    for n in range(20):
        engine.said(sound.state(n * 0.02, (15.0, 5.0, 0.0), (0.0,) * 3, bench.STILL, (0.0,) * 3, [sound.Load(467.0, 0.0, 0.0, 0.5, 2000.0)], []))
    for k in range(400):
        if k % 2 == 0:
            engine.said(sound.state(0.4 + k * 0.01, (15.0, 5.0, 0.0), (0.0,) * 3, bench.STILL, (0.0,) * 3, [sound.Load(467.0, 0.0, 0.0, 0.5, 2000.0)], []))
        engine.block(0.2 + k * 0.01, 0.21 + k * 0.01, ear, ear)
        out.append(np.array(engine.pressed(), float))
    straight, echo = np.concatenate(out, 1)[:, 4800:]
    n = 4096
    power = lambda x: (np.abs(np.fft.rfft(x[:len(x) // n * n].reshape(-1, n) * np.hanning(n), axis=1)) ** 2).mean(0)
    f, ratio = np.fft.rfftfreq(n, 1.0 / sound.RATE), power(straight + echo) / power(straight)
    dip = c / (2.0 * (math.hypot(15.0, 6.7) - math.hypot(15.0, 3.3)))
    near = (f > 0.6 * dip) & (f < 1.4 * dip)
    r.check("the floor's first dip is the ways' difference's", abs(f[near][np.argmin(ratio[near])] / dip - 1.0) < 0.08,
            '%.0f Hz of %.0f' % (f[near][np.argmin(ratio[near])], dip))


def _loud(hz):
    """How loud, dB(A), a tone of `hz` is that a bare hub sounds as loud as at any other."""
    _of, hub = bench.motor()
    rig = bench.Rig([hub._replace(orders=(1,))])
    rig.recorded(_still(sound.Load(math.tau * hz, 0.0, 0.0, tones=(0.1,))), 0.5)
    return rig.levels[-1]


def test_an_ear_weighs_what_it_hears(r):
    """A tone counts by the A curve, 200 Hz 10.9 dB under 1 kHz and 100 Hz 19.1; and what no ear hears, a wing's beat, is not
    put out."""
    k, low, lower = _loud(1000.0), _loud(200.0), _loud(100.0)
    r.check('an ear weighs a tone by the A curve', abs(low - k + 10.9) < 1.5 and abs(lower - k + 19.1) < 1.5, '%.1f %.1f' % (low - k, lower - k))
    r.check('... and a beat of 16 Hz is not heard', _loud(16.0) < 5.0, '%.1f dB(A)' % _loud(16.0))


def _flown(kind, voice, t, fast=9.0, up=5.0):
    """The state at `t` of a craft flown round the ear at `fast` m/s, `up` m over the ground, its drives and its controls swung."""
    base = {'quad': 420.0, 'helicopter': 700.0, 'heli700': 2330.0, 'ornithopter': 650.0, 'aerobat': 400.0}[kind]
    a, turn = 0.9 * t, 0.6 * math.sin(2.1 * t)
    c, s = math.cos(turn), math.sin(turn)
    vel = (fast * math.cos(a), 0.0, -fast * math.sin(a))
    drives = [v for k in range(4) for v in ((base * (1.0 + 0.1 * math.sin(3.0 * t + k)), 20.0) if k < voice.drives else (0.0, 0.0))]
    return [t, 0.0, 10.0 * math.sin(a), up, 10.0 * math.cos(a), *vel, c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0, *vel,
            0.5 + 0.3 * math.sin(2.0 * t), 0.1, 0.1, 0.3, 0.1, *drives, 1.0, 2.0, -1.0, 4.0]


def test_a_crafts_state_is_told_as_it_loads(r):
    """What a state sounds like is the same by the C's laws and by their twin here, state after state; and standing in still air the
    helicopter's rotors take the power their thrust does, by a figure of merit a rotor can have: a tail told its most torque at any
    pitch hums over its whole craft."""
    least = np.full(sound.STATE, 1e-6)
    least[-2:] = 1.0, 1e-3                                       # a grain a second, as its wash begins to throw them
    least[sound.MOVES + STALL:sound.MOVES + sound.HUBS * sound.OF_HUB:sound.OF_HUB] = 1e-3         # ... and a thousandth of a stall
    for kind in voiced.KINDS:
        voice, told, off = voiced.voice(kind), voiced.voice(kind), 0.0
        laws = score.Score(voiced.engine(told.hubs), told)
        for n in range(200):
            raw = _flown(kind, voice, 0.02 * n, up=2.6 + 2.5 * math.sin(0.06 * n))      # ... down into its own grains and up
            row, said = np.array(voice.row(raw)), np.array(laws.voiced(told.told(raw)))
            off = max(off, float(np.max(np.abs(said - row) / np.maximum(least, np.abs(row)))))
        r.check("the %s's state is the C's as its twin's" % kind, off < 1e-7, '%.1e' % off)
    heli = voiced.voice('helicopter')
    merits = [math.sqrt(abs(thrust) ** 3 / (2.0 * loads.RHO * made.part.disc_m2)) / abs(torque * w)
              for (w, thrust, torque, *_), made in zip(heli.works(heli.seen(_flown('helicopter', heli, 0.0, fast=0.0))[0]), heli.made)]
    r.check("the helicopter's rotors turn on what their thrust takes", all(0.4 < m < 1.0 for m in merits), ' '.join('%.2f' % m for m in merits))


def test_every_craft_is_heard_without_a_crack(r):
    """Each craft flown round the ear, its drives and its controls swung: finite, within one, as loud as a few kilos in the air
    are ten metres off, dB(A) - the 700 class helicopter's tips go at 183 m/s, and noise by their speed's sixth power -, and no joint of
    its blocks or its states sharper than what lies between them."""
    for kind in voiced.KINDS:
        voice = voiced.voice(kind)
        engine = voiced.engine(voice.hubs)
        assert engine is not None
        ear, blocks, pressures, loud, n = [0.0, 1.7, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0], [], [], [], 0
        for k in range(200):
            while n * 0.02 < 0.2 + k * 0.01 + 0.12:
                engine.said(voice.row(_flown(kind, voice, n * 0.02)))
                n += 1
            loud.append(engine.block(0.2 + k * 0.01, 0.21 + k * 0.01, ear, ear))
            blocks.append(np.array(engine.out))
            pressures.append(np.array(engine.pressed()[0], float))
        x, p = np.concatenate(blocks), np.concatenate(pressures)[4800:]
        sharp = np.abs(np.diff(p, 2))
        joint = np.isin(np.arange(len(sharp)) % 120, (117, 118, 119, 0))
        r.check('the %s is heard' % kind, bool(np.isfinite(x).all()) and np.abs(x).max() < 1.0 and 40.0 < float(np.median(loud)) < LOUDEST.get(kind, 80.0)
                and np.percentile(sharp[joint], 99.5) < 1.5 * np.percentile(sharp[~joint], 99.5) and sharp.max() < 25.0 * np.percentile(sharp, 90.0),
                '%.0f dB(A), joints %.2g, between %.2g, most %.2g' % (np.median(loud), np.percentile(sharp[joint], 99.5), np.percentile(sharp[~joint], 99.5), sharp.max()))


TESTS = [test_the_air_and_the_blades_are_the_tables, test_a_motor_on_a_silent_brake, test_a_motor_is_heard_from_its_first_turn, test_a_propeller_on_the_bench,
         test_nasas_rotor_free_and_over_a_rod, test_blades_a_wing_and_rods_in_the_wind, test_each_noise_has_its_sources_colour,
         test_the_wings_beat_is_heard, test_a_wing_hisses_from_where_it_is, test_a_pitch_pulled_up_snaps,
         test_a_wash_comes_late, test_the_doppler_and_the_floor,
         test_an_ear_weighs_what_it_hears, test_a_crafts_state_is_told_as_it_loads, test_every_craft_is_heard_without_a_crack,
         test_every_machine_makes_the_same_sound, test_a_file_holds_a_sound_whole, test_a_flight_is_played_as_it_is_shown,
         test_a_loaded_computer_is_heard_in_step, test_a_page_that_stands_still_falls_silent, test_a_torn_row_is_not_read, test_this_systems_card_takes_silence,
         test_a_host_with_no_card_flies_silent, *FIELD_TESTS, *LOOSE_TESTS, *ROBOT_TESTS]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    if sound.library() is None:
        report.skip("the crafts' sound", 'no C compiler here: the crafts fly silent')
    else:
        for test in chosen(TESTS, sys.argv[1:] if argv is None else argv):
            print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
            test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
