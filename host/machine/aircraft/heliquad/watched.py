"""Whether a rotor of the heliquad has lost a part, and which, told as it flies.

    watch = watched.Watch()
    lost = watch.step(state, wind, controls, dt)      # a pass on, the `controls` those the state was flown on: None, or (`heads.LOST` or 'drive', which rotor)

Three things tell it. The craft is thrown: what turns it is set against what its four rotors turn it by, as their servos stand by now, and what is left, along one rotor's own arms and as large as
half of what that rotor should bear, is that rotor's. A drive says odd things on its bus: it turns nothing, or its speed goes up and down as no motor's can that has its rotor on. And that drive's
own board's instruments rattle: something loose knocks about at its end of the hull. In rough and hard flying the craft is thrown for a moment by what no reckoning has - three of its own roughness
for 12 ms at the most in the show and the laps -, so alone that has to stand for 20 ms; where that rotor's drive is odd too, 8 do. Thrown, with an odd drive, a rotor has lost its blades, any other
its rod: what knocks about throws the craft as well, so a rattle alone hurries nothing. A drive that is odd and rattles, and whose corner bears yet, has lost its belt. One that is dead says so.
"""
import functools

from machine import blas, libm
from machine.aircraft import compile as aircraft_compile, pull, servoed
from machine.aircraft.heliquad import blades
from machine.aircraft.heliquad.airframe import (GEAR, GOV_RAD_S, HEAD, INERTIA, INFLOW_FLOOR, INFLOW_J0, K_DRAG, K_EACH, PITCH_PER_RAD, ROTOR, ROTOR_AT, ROTORS, SHAFTS, STALL, TIP_R, WAKE_FLOOR_M_S,
                                                pitches)
from machine.aircraft.heliquad.limp import BY

#: Over how long what is left is told, s, and how rough that is; how rough it is taken for as a flight begins, N m.
TOLD_S, ROUGH_S, CALM_NM = 0.010, 1.5, 2.0
#: A rotor is lost where it lacks so much of what it should bear, a share, at the least so much, N, along its own arms to so much (a cosine), over so many times the roughness, for so long, s.
LACKS, LEAST_N, ALONG, ROUGHER, STANDS_S = 0.5, 8.0, 0.9, 3.0, 0.020
#: ... and so much of what the four bear in the mean: at 7 g in rough air the reckoning was a fifth of that off for 20 ms, and a rotor that bore next to nothing there was called lost for it.
OF_ALL = 0.35
#: ... and for how long where its drive is odd besides, s.
SEEN_S = 0.008
#: A drive turns nothing under so much of what its bare blades take, a share, over so long, s; or where its speed changed, within LATELY_S, as its rotor would by this many times all it gives: twice
#: that is the most, its blades' whole drag beside it, and a motor alone goes fifteen times as quickly - its loop then hunts. Odd so, and rattling, for so long while its corner bears, it is a belt, s.
TURNS_NOTHING, BORNE_S, HURRIES, LATELY_S, SURE_S = 0.5, 0.010, 3.0, 0.020, 0.012
#: A board rattles where its instruments were shaken within LATELY_S by so many times what they are as a rule, and by so much at the least, m/s^2.
LOUDER, LOUD_M_S2 = 3.0, 5.0
_BARE_NM, _MOST_NM = HEAD.profile * K_DRAG * GOV_RAD_S * GOV_RAD_S, pull.I_WEP * ROTOR.kt
#: A pass's input: the frame's turn, its turning, its speed, the wind, the pitches its servos hold, its motors' speeds, the seconds; what is kept: the turning before, what is left, its roughness,
#: whether a pass was, how long each rotor has lacked; what is told: how much each lacks, what each should bear, N, and how long it has lacked so, s.
I_SPIN, I_VEL, I_WIND, I_STOOD, I_SPEEDS, I_DT, TOLD = 9, 12, 15, 18, 22, 26, 27
M_LEFT, M_ROUGH, M_BEGUN, M_LACKED, KEPT = 3, 6, 7, 8, 12


def watched_np(mem, inp, out):
    """A pass: `out` (3, ROTORS): what each rotor lacks, what it should bear, N, and for how long that has told."""
    import numpy as np
    turn, spin, wind = inp[0:9].reshape(3, 3), inp[I_SPIN:I_SPIN + 3], inp[I_WIND:I_WIND + 3]
    stood, w, dt = inp[I_STOOD:I_STOOD + ROTORS], np.maximum(inp[I_SPEEDS:I_SPEEDS + ROTORS], 1.0), inp[I_DT]
    inertia, at, shafts, by = np.array(INERTIA, dtype=float), np.array(ROTOR_AT, dtype=float), np.array(SHAFTS, dtype=float), np.array(BY)[1:]
    u = blas.mm(turn.T, inp[I_VEL:I_VEL + 3] - wind)
    airs = blas.mm(shafts, u) + (at[:, 1] * shafts[:, 2] - at[:, 2] * shafts[:, 1]) * spin[0] + (at[:, 2] * shafts[:, 0] - at[:, 0] * shafts[:, 2]) * spin[1] + (
        at[:, 0] * shafts[:, 1] - at[:, 1] * shafts[:, 0]) * spin[2]
    edge = 1.0 + (1.0 - INFLOW_FLOOR) * np.minimum(INFLOW_FLOOR, libm.hypot(u[0], u[2]) / np.maximum(w * TIP_R, WAKE_FLOOR_M_S))
    pulls = K_EACH * w * w * np.clip(stood - airs / (INFLOW_J0 * np.maximum(1.0, PITCH_PER_RAD * w)), -STALL, STALL) * edge
    hubs = blades.craft_np(w / GEAR, blades.COLL_RAD * stood, pulls, (u[0], u[1], u[2]), (spin[0], spin[1], spin[2]))
    change = inertia * (spin - mem[0:3]) / dt
    gyro = np.stack([(INERTIA[2] - INERTIA[1]) * spin[1] * spin[2], (INERTIA[0] - INERTIA[2]) * spin[2] * spin[0], (INERTIA[1] - INERTIA[0]) * spin[0] * spin[1]])
    begun = np.where(mem[M_BEGUN] > 0.5, 1.0, 0.0)
    left = mem[M_LEFT:M_LEFT + 3] + begun * dt / TOLD_S * (change + gyro - blas.mm(by, pulls) - hubs - mem[M_LEFT:M_LEFT + 3])
    size, arms = np.sum(left * left), np.sum(by * by, 0)
    rough = mem[M_ROUGH] + begun * dt / ROUGH_S * (size - mem[M_ROUGH])
    lacks = -blas.mm(by.T, left) / arms
    along = lacks * lacks * arms
    least = np.maximum(LEAST_N, OF_ALL / ROTORS * np.sum(np.abs(pulls)))
    lost = (lacks * np.copysign(1.0, pulls) > np.maximum(least, LACKS * np.abs(pulls))) & (along > ALONG * ALONG * size) & (along > ROUGHER * ROUGHER * rough)
    mem[0:3], mem[M_LEFT:M_LEFT + 3], mem[M_ROUGH], mem[M_BEGUN] = spin, left, rough, 1.0
    mem[M_LACKED:M_LACKED + ROTORS] = np.where(lost, mem[M_LACKED:M_LACKED + ROTORS] + dt, 0.0)
    out[0], out[1], out[2] = lacks, pulls, mem[M_LACKED:M_LACKED + ROTORS]


@functools.cache
def _compiled():
    """`watched_np` compiled."""
    from tools.cores import bodied
    return bodied.on_args(watched_np, 'heliquad_watched', (0, 1, 2))


class Watch:

    """One heliquad's rotors, watched pass by pass."""

    def __init__(self):
        import numpy as np
        self._mem, self._inp, self._out = np.zeros(KEPT), np.zeros(TOLD), np.zeros((3, ROTORS))
        self._rack = servoed.Rack(aircraft_compile.part('servos')['heliquad'])
        self.reset()

    def reset(self):
        """Nothing seen yet."""
        self._mem[:], self._mem[M_ROUGH] = 0.0, CALM_NM * CALM_NM
        self._out[:] = 0.0
        self._rack.reset()
        self._stood, self._were, self.borne, self.hurried = [0.0] * ROTORS, None, [_BARE_NM] * ROTORS, [0.0] * ROTORS
        self.shaken, self.rule, self.sure = [0.0] * ROTORS, [LOUD_M_S2 / LOUDER] * ROTORS, [0.0] * ROTORS

    def step(self, state, wind, controls, dt):
        """`dt` s on: the `state` as it is told now, flown on the law's `controls`: (what is lost, which rotor), or None. The state's 'drives' the motors' speeds, rad/s, its 'borne' what each
        drive gives, N m, its 'dead' the drives whose boards say so, its 'shakes' how hard each board's instruments are shaken, m/s^2."""
        speeds = state['drives']
        self._rack.load[:] = blades.asked(self._out[1].tolist(), speeds, self._stood)
        self._stood = pitches(self._rack.step(controls, dt))
        inp = self._inp
        inp[0:9], inp[I_SPIN:I_SPIN + 3], inp[I_VEL:I_VEL + 3], inp[I_WIND:I_WIND + 3] = [c for row in state['turn'] for c in row], state['spin'], state['vel'], wind
        inp[I_STOOD:I_STOOD + ROTORS], inp[I_SPEEDS:I_SPEEDS + ROTORS], inp[I_DT] = self._stood, speeds, dt
        _compiled()(self._mem, inp, self._out)
        self._drives(state, speeds, dt)
        return self._named(state.get('dead') or (), self._rattles(state.get('shakes') or (0.0,) * ROTORS, dt), dt)

    def _named(self, dead, rattles, dt):
        """(what is lost, which rotor) by the signs there are now, `dt` s on, or None: the drives whose boards say they are `dead`, which of them `rattles`, and what `step` has reckoned of the
        craft's being thrown and of its drives."""
        odd = [nm < TURNS_NOTHING * _BARE_NM or more > HURRIES * _MOST_NM for nm, more in zip(self.borne, self.hurried)]
        lacked = self._out[2].tolist()
        self.sure = [(had + dt) * (strange and loud and lacks == 0.0) for had, strange, loud, lacks in zip(self.sure, odd, rattles, lacked)]
        lost = [('drive', k) for k, says in enumerate(dead) if says] + [('belt', k) for k, long in enumerate(self.sure) if long >= SURE_S]
        most, strange, k = max(zip(lacked, odd, range(ROTORS)))
        lost += [(('rod', 'blades')[strange], k)] * (most >= (STANDS_S, SEEN_S)[strange])
        return lost[0] if lost else None

    def _rattles(self, shakes, dt):
        """Whether something loose knocks about where each drive's board is, its instruments shaken by `shakes` m/s^2 now."""
        self.shaken = [max(now, had * (1.0 - dt / LATELY_S)) for now, had in zip(shakes, self.shaken)]
        loud = [felt > max(LOUD_M_S2, LOUDER * rule) for felt, rule in zip(self.shaken, self.rule)]
        self.rule = [rule + (now - rule) * dt / ROUGH_S * (not said) for now, rule, said in zip(shakes, self.rule, loud)]
        return loud

    def _drives(self, state, speeds, dt):
        """What each drive gives its rotor past its own bearings and what hurries it on, N m, over the last BORNE_S, and the most that has hurried it, N m, of late."""
        given, were = state.get('borne'), self._were or speeds
        self._were, hurries = speeds, [ROTOR.j * (w - was) / dt for w, was in zip(speeds, were)]
        self.hurried = [max(abs(nm), had * (1.0 - dt / LATELY_S)) for nm, had in zip(hurries, self.hurried)]
        if given is not None:
            now = (max(-_MOST_NM, nm - ROTOR.b * w - more) for nm, w, more in zip(given, speeds, hurries))
            self.borne = [had + (nm - had) * min(1.0, dt / BORNE_S) for had, nm in zip(self.borne, now)]
