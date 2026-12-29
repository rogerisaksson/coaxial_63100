#!/usr/bin/env python3
"""A craft's parts heard alone on a bench: motor, propeller, blades and a wing in the wind.

    python -X utf8 tools/sim/soundbench.py                      # every scene, its levels told: brake, propeller, wind, pull, beat, measured
    python -X utf8 tools/sim/soundbench.py brake wind --wav A.wav   # ... these, and what they sound like, into a file

    rig = Rig(hubs)                                             # an engine whose craft stands still (`tools.cores.sound`)
    pressure = rig.recorded(told, seconds)                         # Pa at the microphone, `told(t)` its `Told` then
    level_db(pressure), line_db(pressure, hz), tone(pressure, hz)

No card is asked for and nothing is played: what is heard is reckoned, and written where a file is named. The scenes are the
suite's too (tests/test_sound.py), held there to what was measured on benches like them.
"""
import argparse
import math
import os
import sys
import wave
from typing import NamedTuple

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np

from coaxial.audio import acoustics, voiced
from machine.aircraft import compile as aircraft_compile, pull, quad
from machine.solver import aero
from tools.cores import sound

#: Where the microphone stands, m off and degrees over the rotor's plane, and how high the rig hangs, m: the floor far away.
MIC_M, MIC_DEG, HUNG_M = 2.0, 30.0, 200.0
#: A state's time, s, and how far ahead of what is heard the rig is told, s.
STATE_S, AHEAD_S = 0.02, 0.14
#: What a scene begins with is left out of its levels, s.
SETTLED_S = 0.3
STILL = (1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0)
AXES = (voiced.ACROSS, voiced.AHEAD, voiced.UP)
#: The brake's torque as the speeds are stepped, N m; the speeds, rad/s, and the loads at BRAKE_RAD_S, N m; each step's s.
BRAKE_NM, SPEEDS, BRAKE_RAD_S, LOADS, STEP_S = 0.3, (100.0, 250.0, 467.0, 650.0), 467.0, (0.0, 0.6, 1.2, 2.4, 3.4), 1.2
#: A 700 class head's gear, no whole ratio, and its speed, rad/s: its motor's tones close on themselves in no turn of it.
UNEVEN, GEARED_RAD_S = 10.1, 205.0
#: The propeller's still speeds; what it is thrown between, rad/s, and when up, s.
PROP_SPEEDS, IDLE, TOP, UP_S = (200.0, 400.0, 600.0, 700.0), 190.0, 680.0, ((0.5, 2.2), (3.2, 3.6), (4.2, 4.6))
#: How long it is thrown about, s, and when it stands at its top.
THROWN_S, AT_TOP_S = 5.5, (1.4, 2.1)
#: The wind's speeds, m/s, on a wing (m2, m of chord) and on two rods (m across, m long, their lift's swing).
WINDS, WING, BARS = (5.0, 10.0, 20.0, 30.0), (0.35, 0.25), ((0.012, 0.5, 0.3), (0.0346, 0.42, 0.3))
#: The propeller across a wind: its speed, rad/s, and where it is heard: on its axis, deg.
ACROSS_RAD_S, ON_AXIS_DEG = 400.0, 90.0
#: NASA's 9443 rotor at RPM: its radius, m, thrust, N, torque, N m (its thrust's at a figure of merit of 0.6), mean chord over
#: radius, thickness and pitch, m; the microphone, m; its blade tone there by elevation, dB (NTRS 20160009054, figure 14a).
RPM, ROTOR_M, ROTOR_N, ROTOR_NM, ROTOR_CHORD, ROTOR_THICK, ROTOR_PITCH = 5400.0, 0.1192, 2.10, 0.0274, 0.155, 0.10, 0.1092
AT_M, BLADE_TONE = 1.905, {45.0: 41.5, 22.5: 46.5, 0.0: 49.5, -22.5: 50.0, -45.0: 48.0}
#: The same over a rod this wide, m: its first BLADE_TONES blade tones together 45 deg under it, dB, by the gap over the radius
#: (NTRS 20180001470, figure 8a, microphone 5), and with none.
ROD_HALF_M, ROD_GAP, FREE_DB, BLADE_TONES = 0.00805, {0.1: 57.7, 0.2: 49.8, 0.3: 48.2}, 46.2, 20
#: ... where that microphone stands, deg under the plane and off the rod; how long each is heard, s, from when.
UNDER_DEG, OFF_ROD_DEG, TONES_S, SINCE_S = -45.0, 90.0, 0.8, 0.1
#: The helicopter hung still, its motor's speed, rad/s, its tail's pitch, a share, and what its collective is pulled between, from
#: when and how long, s: a hover's, whole up, whole down, back; where it is heard, m off and deg over its disc.
HELI_RAD_S, TAIL, HOVERS, PULLS, PULL_S, HELI_M, HELI_DEG = 640.0, 0.3, 0.16, ((1.0, 1.0), (1.25, -1.0), (1.5, 1.0), (1.75, 0.16)), 0.04, 10.0, -25.0
#: What its motor takes, A; how long it is heard, s, when it stands and when it is pulled about; how fast it goes as it flies on, m/s; the
#: seeds its noise is read over: by one alone a harmonic scatters 1 dB.
HELI_AMPS, PULLED_S, CALM_S, SNAP_S, FLIES_M_S, SEEDS = 40.0, 2.4, (0.3, 0.95), (0.95, 1.9), 8.0, (1, 2, 3)
#: How it is read: the roar's Hz, a look's time and what a rise is taken over, s; the comb's harmonics.
ROAR_HZ, LOOK_S, RISE_S, HARMONICS = (800.0, 5000.0), 0.02, 0.06, 12
#: A filmed 3D helicopter (youtu.be/QSiwyoQldfo): its blade tone's harmonics from the first over that one as it flies on, dB, in the
#: mean of three calm stretches; its roar's rise as its pitch is pulled, dB in 60 ms; the share of it chopped at its blades' rate then.
CALM_COMB, ROAR_RISE_DB, CHOPPED = (0.0, 0.0, 0.0, -10.0, -6.0, -10.0, -15.0, -16.0), (7.0, 12.0), (0.29, 0.57)
#: The ornithopter flying past: its motors' speed, rad/s, what they take, A, how fast it goes, m/s, and how long, s; where it is heard,
#: m off and deg over it; what of it is read, Hz.
BEAT_RAD_S, BEAT_AMPS, BEAT_M_S, BEAT_S, BEAT_M, BEAT_DEG, BEAT_HZ = 700.0, 25.0, 12.0, 2.4, 8.0, 10.0, (300.0, 8000.0)
#: A file's silence between two scenes, s, how long each is faded in and out, s, and its samples' span.
GAP_S, FADED_S, SPAN = 0.3, 0.02, 32000.0


class Told(NamedTuple):

    """What a rig is told of a moment: its hubs' loads, its airframe's noises, its way through the air, m/s, in its own axes."""

    loads: list
    noises: list = []
    through: tuple = (0.0, 0.0, 0.0)


class Rig:

    """An engine of `hubs` whose craft hangs still, heard by a microphone `m` off, `deg` over its plane and `round_deg` about
    it; `stereo` the blocks as an ear used to them has them, `levels` how loud each is, dB(A)."""

    def __init__(self, hubs, m=MIC_M, deg=MIC_DEG, round_deg=0.0, seed=1):
        engine = voiced.engine(hubs, voiced.air()._replace(floor=0.0), seed)
        if engine is None:
            raise RuntimeError('no C compiler here: no engine')
        up, about = math.radians(deg), math.radians(round_deg)
        self.engine, self.told, self.now, self.stereo, self.levels = engine, 0, 0.0, [], []
        self.ear = [m * math.cos(up) * math.cos(about), HUNG_M + m * math.sin(up), m * math.cos(up) * math.sin(about),
                    0.0, 0.0, 1.0, 0.0, 0.0, 0.0]

    def recorded(self, told, seconds):
        """The pressure, Pa, `seconds` s on: the straight way's, the rig as `told` by its own time."""
        out = []
        for _ in range(round(seconds * sound.RATE / sound.BLOCK)):
            while self.told * STATE_S < self.now + AHEAD_S:
                t = self.told * STATE_S
                now = told(t)
                if isinstance(now, Told):
                    now = sound.state(t, (0.0, HUNG_M, 0.0), (0.0,) * 3, STILL, now.through, now.loads, now.noises)
                self.engine.said(now)
                self.told += 1
            then = self.now + sound.BLOCK / sound.RATE
            self.levels.append(self.engine.block(self.now, then, self.ear, self.ear))
            self.stereo.append(np.array(self.engine.out))
            out.append(np.array(self.engine.pressed()[0], float))
            self.now = then
        return np.concatenate(out)


def spectrum(x):
    """(Hz, Pa^2 a Hz) of the pressure `x`, its still part left out."""
    x = x - x.mean()
    w = np.hanning(len(x))
    return np.fft.rfftfreq(len(x), 1.0 / sound.RATE), np.abs(np.fft.rfft(x * w)) ** 2 * 2.0 / ((w * w).sum() * sound.RATE)


def level_db(x, over_hz=20.0):
    """How loud the pressure `x` is over `over_hz`, dB."""
    f, p = spectrum(x)
    return acoustics.level(math.sqrt(p[f > over_hz].sum() * f[1]))


def line_db(x, hz, half_hz=6.0):
    """(how loud `x` is within `half_hz` of `hz`, dB, the frequency it is loudest at there)."""
    f, p = spectrum(x)
    near = np.abs(f - hz) < half_hz
    return acoustics.level(math.sqrt(p[near].sum() * f[1])), float(f[near][np.argmax(p[near])])


def tone(x, hz):
    """The rms of the pressure `x`'s part at `hz`, Pa, over whole turns of it."""
    n = round(int(len(x) * hz / sound.RATE) * sound.RATE / hz)
    w = np.hanning(n)
    return float(abs(np.sum(x[:n] * w * np.exp(-2j * math.pi * hz * np.arange(n) / sound.RATE))) * math.sqrt(2.0) / w.sum())


def thirds(x):
    """(the middles, Hz, of the third octaves from 50 Hz to 16 kHz, how loud `x` is in each, dB)."""
    f, p = spectrum(x)
    middles = [1000.0 * 2.0 ** (k / 3.0) for k in range(-13, 13)]
    return middles, [acoustics.level(math.sqrt(p[(f >= hz * 2.0 ** (-1.0 / 6.0)) & (f < hz * 2.0 ** (1.0 / 6.0))].sum() * f[1])) for hz in middles]


def steps(levels, each_s=STEP_S, ease_s=0.2):
    """A knob by time: `levels` one after another, `each_s` s each, eased into."""
    def at(t):
        k = min(len(levels) - 1, int(t / each_s))
        u = min(1.0, (t - k * each_s) / ease_s)
        was = levels[max(0, k - 1)]
        return was + (levels[k] - was) * u * u * (3.0 - 2.0 * u)
    return at


def step_of(x, k, each_s=STEP_S):
    """The `k`-th step's of a stepped scene's pressure, settled."""
    return x[round((k * each_s + SETTLED_S) * sound.RATE):round((k + 1) * each_s * sound.RATE)]


def motor():
    """(the crafts' motor, the hub its tones are locked to: no blade on it)."""
    of = voiced.Motor(aircraft_compile.MOTOR)
    none = (0.0,) * sound.STRIPS
    return of, sound.Hub(0, (0.0,) * 3, AXES, quad.DISC_R, (0.1,) * sound.STRIPS, none, none, none, orders=(of.order,))


def amps_of(w, nm):
    """What the crafts' motor takes to hold `nm` N m at `w` rad/s, A."""
    return (nm + pull.ROTOR.b * w) / pull.ROTOR.kt


def braked(speed, brake):
    """The motor alone on a silent brake: its `speed` rad/s and the `brake`'s N m by time."""
    of, _hub = motor()

    def told(t):
        w = speed(t)
        return Told([sound.Load(w, 0.0, 0.0, tones=of.tones(w, amps_of(w, brake(t))))])
    return told


def propelled(over_arm=False):
    """(the quad's propeller on its motor, `over_arm` its arm under it, as a hub; its `told` by its speed's time, and a wind's
    across it, its hiss `loud`, a share)."""
    of, bare = motor()
    blade, part = voiced.propeller(2.0 * quad.DISC_R, quad.PITCH_M)
    arm = (voiced.QUAD_ARM_HALF_M, quad.DISC_M - voiced.QUAD_ARM_UP_M, float(over_arm))
    r, thrust, torque, volumes = blade
    hub = bare._replace(blades=2, radii=r, thrust=thrust, torque=torque, volumes=volumes, colour=acoustics.PROPELLER_COLOUR)
    calm, wash = voiced.Seen(0.0, (0.0,) * 4, 0.0, 0.0, (), 0.0), voiced.Wash()

    def by(speed, across=lambda _t: 0.0, loud=1.0):
        def told(t):
            w = speed(t)
            nm = quad.K_DRAG * w * w
            load = voiced.load(part, w, quad.K_THRUST * w * w, nm, of.tones(w, amps_of(w, nm)), calm._replace(t=t), wash=wash, beneath=arm)
            return Told([load._replace(hiss=loud * load.hiss)], [], (across(t), 0.0, 0.0))
        return told
    return hub, by


def thrown(seconds):
    """A propeller's speed by time, thrown from idle to its top and let back (UP_S), as its drive's own current turns it."""
    w, out = IDLE, []
    for k in range(round(seconds / STATE_S) + 8):
        w = pull.spin(w, TOP if any(a <= k * STATE_S < b for a, b in UP_S) else IDLE, STATE_S)
        out.append(w)
    return lambda t: out[min(len(out) - 1, round(t / STATE_S))]


def blown(wind, wing=None, rods=()):
    """A `wing` and `rods` held still in a `wind`, m/s by time; the bare hub beside them stands."""
    return lambda t: Told([sound.Load(0.0, 0.0, 0.0)], voiced.shed(rods, wing, wind(t)))


def headed(collective, m_s=0.0):
    """(the helicopter's hubs, its `told` hung in air that goes past at `m_s`: whole as it flies, its `collective` by time)."""
    voice, still = voiced.voice('helicopter'), (0.0,) * 3

    def told(t):
        return voice.row([t, 0.0, 0.0, HUNG_M, 0.0, *still, *STILL, 0.0, 0.0, m_s, collective(t), 0.0, 0.0, TAIL, 0.0, HELI_RAD_S, HELI_AMPS,
                          *still, *still])
    return voice.hubs, told


def beaten(hubs=None, rig=None):
    """The ornithopter's pressure as it flies on evenly, its `hubs` its own where none are told; into `rig`'s, where one is."""
    voice, none = voiced.voice('ornithopter'), (0.0,) * 3
    row = [0.0, 0.0, 0.0, HUNG_M, 0.0, *none, *STILL, 0.0, 0.0, BEAT_M_S, 1.0, 0.0, 0.0, 0.0, 0.1, *(BEAT_RAD_S, BEAT_AMPS) * 2, *(0.0,) * 4]
    rig = rig or Rig(hubs or voice.hubs, BEAT_M, BEAT_DEG)
    return rig.recorded(lambda t: voice.row([t, *row[1:]]), BEAT_S)[round(SETTLED_S * sound.RATE):]


def swung(x, hz):
    """How much the pressure `x` between BEAT_HZ grows and fades `hz` times a second, a share."""
    f = np.fft.fftfreq(len(x), 1.0 / sound.RATE)
    env = np.abs(np.fft.ifft(np.where((f > BEAT_HZ[0]) & (f < BEAT_HZ[1]), 2.0 * np.fft.fft(x), 0.0)))
    return float(2.0 * abs(np.mean(env * np.exp(-2j * math.pi * hz * np.arange(len(env)) / sound.RATE))) / env.mean())


def pulled(t):
    """The collective at `t`: held at a hover's, then pulled up, down, up and back in PULL_S each."""
    now = HOVERS
    for (since, to), was in zip(PULLS, (HOVERS, *(to for _since, to in PULLS))):
        if t >= since:
            now = was + (to - was) * min(1.0, (t - since) / PULL_S)
    return now


def pitched(m_s=0.0, seed=1):
    """(its pressure as it is held, as it is pulled about, its blades' Hz) of the helicopter whose collective is `pulled` in air that goes
    past at `m_s`, its noise by `seed`, its `Rig`."""
    hubs, told = headed(pulled, m_s)
    rig = Rig(hubs, HELI_M, HELI_DEG, seed=seed)
    x = rig.recorded(told, PULLED_S)
    calm, snap = (x[round(a * sound.RATE):round(b * sound.RATE)] for a, b in (CALM_S, SNAP_S))
    return calm, snap, 2.0 * HELI_RAD_S / voiced.head_gear() / math.tau, rig


def comb(x, hz):
    """The pressure `x`'s harmonics of `hz`, dB over the first."""
    of = [line_db(x, k * hz, 4.0)[0] for k in range(1, HARMONICS + 1)]
    return [db - of[0] for db in of]


def flown_comb():
    """The comb of the helicopter as it flies on, dB, over its noise's SEEDS."""
    of = [comb(calm, hz) for calm, _snap, hz, _rig in (pitched(FLIES_M_S, seed) for seed in SEEDS)]
    return [sum(row) / len(row) for row in zip(*of)]


def roar(x):
    """The envelope of the pressure `x` between ROAR_HZ, Pa a sample."""
    f = np.fft.fftfreq(len(x), 1.0 / sound.RATE)
    return np.abs(np.fft.ifft(np.where((f > ROAR_HZ[0]) & (f < ROAR_HZ[1]), 2.0 * np.fft.fft(x), 0.0)))


def snapped(x, hz):
    """(how much the roar of `x` rises in RISE_S at the most, dB; the most it is chopped at the blades' `hz` in a tenth of a second,
    a share)."""
    env, look, tenth = roar(x), round(LOOK_S * sound.RATE), round(0.1 * sound.RATE)
    db = [acoustics.level(math.sqrt(float((env[k:k + look] ** 2).mean()))) for k in range(0, len(env) - look, look)]
    over = round(RISE_S / LOOK_S)
    chops = []
    for k in range(0, len(env) - tenth, tenth // 2):
        y = env[k:k + tenth]
        turn = np.exp(-2j * math.pi * hz * np.arange(len(y)) / sound.RATE) * np.hanning(len(y))
        chops.append(2.0 * abs(np.sum(y * turn)) / float(np.sum(y * np.hanning(len(y)))))
    return max(b - a for a, b in zip(db, db[over:])), max(chops)


def nasas(clear=None):
    """(NASA's rotor as a hub, free or `clear` of its radius over the rod, its `told`: still at RPM)."""
    r, w = ROTOR_M, RPM * math.tau / 60.0
    stations, chord = aero.propeller_stations(2.0 * r, ROTOR_PITCH, chord_m=ROTOR_CHORD * r)
    blade_m2, disc_m2 = 2.0 * chord * r, math.pi * r * r
    gap = 1.0 if clear is None else clear * r + ROD_HALF_M
    pull = 0.0 if clear is None else acoustics.arm_pull(ROD_HALF_M, gap, acoustics.mean_lift(ROTOR_N, blade_m2, w * r, voiced.RHO), blade_m2, disc_m2)
    hub = sound.Hub(2, (0.0,) * 3, AXES, r, *acoustics.strips(stations, r, chord, thick=ROTOR_THICK))
    return hub, lambda _t: Told([sound.Load(w, ROTOR_N, ROTOR_NM, gap=gap, pull=pull)])


def nasas_tones():
    """({elevation: the free rotor's blade tone, dB}, {gap, None for the free one: its first BLADE_TONES together, dB})."""
    hz = 2.0 * RPM / 60.0

    def heard(clear, deg, round_deg=0.0):
        hub, told = nasas(clear)
        return Rig([hub], AT_M, deg, round_deg).recorded(told, TONES_S)[round(SINCE_S * sound.RATE):]
    free = {deg: acoustics.level(tone(heard(None, deg), hz)) for deg in BLADE_TONE}
    over = {}
    for clear in (None, *ROD_GAP):
        x = heard(clear, UNDER_DEG, OFF_ROD_DEG)
        over[clear] = acoustics.level(math.sqrt(sum(tone(x, k * hz) ** 2 for k in range(1, BLADE_TONES + 1))))
    return free, over


def _stepped(rig, told, levels, words):
    x = rig.recorded(told, STEP_S * len(levels))
    for k, level in enumerate(levels):
        print('  %-28s %6.1f dB' % (words % level, level_db(step_of(x, k))))


def scene_brake():
    """The inverter's motor with no propeller on a silent brake: stepped in speed, then in load, then swept."""
    rig = Rig([motor()[1]])
    _stepped(rig, braked(steps(SPEEDS), lambda _t: BRAKE_NM), SPEEDS, 'no propeller, %.0f rad/s')
    again = Rig([motor()[1]])
    _stepped(again, braked(lambda _t: BRAKE_RAD_S, steps(LOADS)), LOADS, 'at 467 rad/s, %.1f N m')
    swept = Rig([motor()[1]])
    swept.recorded(braked(lambda t: IDLE + (TOP - IDLE) * math.sin(math.pi * min(t / 4.0, 1.0)) ** 2, lambda _t: BRAKE_NM), 4.0)
    return [rig, again, swept]


def scene_propeller():
    """The same motor under its propeller: at still speeds, then thrown up and let back, free and over its arm."""
    hub, by = propelled()
    rig = Rig([hub])
    _stepped(rig, by(steps(PROP_SPEEDS)), PROP_SPEEDS, 'propeller, %.0f rad/s')
    out = [rig]
    for over_arm in (False, True):
        hub, by = propelled(over_arm)
        out.append(Rig([hub]))
        x = out[-1].recorded(by(thrown(THROWN_S)), THROWN_S)
        a, b = (round(t * sound.RATE) for t in AT_TOP_S)
        print('  thrown up%-19s %6.1f dB at its top' % (', over its arm' if over_arm else '', level_db(x[a:b])))
    return out


def scene_wind():
    """The propeller held at a speed across a wind stepped up, heard on its axis; then a wing, and two rods, held still in it."""
    hub, by = propelled()
    out = [Rig([hub], deg=ON_AXIS_DEG)]
    _stepped(out[0], by(lambda _t: ACROSS_RAD_S, steps(WINDS)), WINDS, 'propeller across %.0f m/s')
    for words, wing, rods in (('wing', WING, ()), ('rods', None, BARS)):
        out.append(Rig([motor()[1]]))
        _stepped(out[-1], blown(steps(WINDS), wing, rods), WINDS, words + ' in %.0f m/s')
    return out


def scene_pull():
    """The helicopter hung still, its pitch held, then pulled up, down, up and back: its comb, its roar, beside a filmed one's."""
    calm, snap, hz, rig = pitched()
    print('  its comb, dB over the first    %s' % ' '.join('%4.0f' % db for db in comb(calm, hz)))
    print('  ... as it flies on at %2.0f m/s   %s' % (FLIES_M_S, ' '.join('%4.0f' % db for db in flown_comb())))
    print('  ... the filmed one\'s calm      %s' % ' '.join('%4.0f' % db for db in CALM_COMB))
    rise, chopped = snapped(snap, hz)
    print('  its comb as it is pulled       %s' % ' '.join('%4.0f' % db for db in comb(snap, hz)))
    print('  its roar up %.0f dB in 60 ms, filmed %.0f to %.0f; chopped %.0f %%, filmed %.0f to %.0f; %.0f dB calm, %.0f pulled' % (
        rise, *ROAR_RISE_DB, 100.0 * chopped, *(100.0 * v for v in CHOPPED), level_db(calm), level_db(snap)))
    return [rig]


def scene_beat():
    """The ornithopter flying on evenly: how it flutters with its wings' beat, and as if they weighed nothing."""
    voice = voiced.voice('ornithopter')
    rig = Rig(voice.hubs, BEAT_M, BEAT_DEG)
    even = [hub._replace(slows=0.0, heaves=0.0, flips=0.0) for hub in voice.hubs]
    twice = 4.0 * motor()[0].pairs * BEAT_RAD_S / voice.hubs[0].orders[0] / math.tau
    for words, x in (('as it flies', beaten(rig=rig)), ('its wings weightless', beaten(even))):
        print('  %-28s %6.1f dB, %.0f %% of it at %.0f Hz, twice a beat' % (words, level_db(x, BEAT_HZ[0]), 100.0 * swung(x, twice), twice))
    return [rig]


def scene_measured():
    """NASA's small rotor, free and over a rod: its blade tones here and as measured."""
    free, over = nasas_tones()
    for deg, db in BLADE_TONE.items():
        print('  free, %+5.1f deg%14s %6.1f dB, measured %.1f' % (deg, '', free[deg], db))
    for clear, db in ((None, FREE_DB), *ROD_GAP.items()):
        print('  %-28s %6.1f dB, measured %.1f' % ('free, its tones together' if clear is None else 'over a rod, %.1f R clear' % clear, over[clear], db))
    return []


SCENES = {'brake': scene_brake, 'propeller': scene_propeller, 'wind': scene_wind, 'pull': scene_pull, 'beat': scene_beat,
          'measured': scene_measured}


def written(path, rigs):
    """What the `rigs` heard, as an ear used to it has it, one after another into the WAV `path`."""
    gap, ramp, out = np.zeros(2 * round(GAP_S * sound.RATE)), np.repeat(np.linspace(0.0, 1.0, round(FADED_S * sound.RATE)), 2), []
    for rig in rigs:
        x = np.concatenate(rig.stereo)
        x[:len(ramp)] *= ramp
        x[-len(ramp):] *= ramp[::-1]
        out += [x, gap]
    x = np.concatenate(out)
    with wave.open(path, 'wb') as f:
        f.setnchannels(2)
        f.setsampwidth(2)
        f.setframerate(round(sound.RATE))
        f.writeframes((x * SPAN).astype('<i2').tobytes())
    print('%s: %.0f s' % (path, len(x) / (2.0 * sound.RATE)))


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    p.add_argument('scene', nargs='*', help='which scenes of %s; every one where none is named' % ', '.join(SCENES))
    p.add_argument('--wav', help='what they sound like, into this file')
    args = p.parse_args(argv)
    if not set(args.scene) <= set(SCENES):
        p.error('no scene %s: %s' % (', '.join(sorted(set(args.scene) - set(SCENES))), ', '.join(SCENES)))
    rigs = []
    for name in args.scene or SCENES:
        print('%s: %s' % (name, (SCENES[name].__doc__ or '').strip()))
        rigs += SCENES[name]()
    if args.wav:
        written(args.wav, rigs)
    return 0


if __name__ == '__main__':
    sys.exit(main())
