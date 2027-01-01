"""What sounds at a hub, and how loud: blades, motor, gear and wash; an airframe in the wind.

    motor, part = Motor('outrunner_63100', turns), Part(...)       # what is there, once
    got = load(part, w, thrust, torque, motor.tones(w, amps), seen)     # a `Load` of it in a state, as the engine hears it
    noises = shed(rods, wing, m_s)                                      # what its airframe sheds in a wind

Sound as `acoustics` has it, a hub's own numbers here; the crafts laid of these are `voiced`'s. `law` and `sheds` are the same as the
numbers the score reckons a state by in C (sound_score.h).
"""
import json
import math
import os
from typing import Any, Callable, NamedTuple

from coaxial.audio import acoustics, cogging, grit, loose, scrub, told
from coaxial.audio.laws import APART_S, C, LAWS, LET_GO, PULLED_LIFT, RHO, SLOW_RAD_S, SURGE_LIFT, SURGES, WASH_LEAST
from coaxial.devices.drive import PROFILES
from machine.body import mechatronics
from tools.cores import sound

_LIB = mechatronics.library()
#: The craft's axes: across to its right, up its thrust's way, ahead.
ACROSS, UP, AHEAD = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)
#: An airframe's noises' colours: its rods', then its wing's.
BODY = (acoustics.ROD_COLOUR,) * (sound.NOISES - 1) + (acoustics.WING_COLOUR,)
#: So few grains a second are none.
NO_GRAIN = 1e-30


class Seen(NamedTuple):

    """What a hub's load is reckoned of: the flight's time, s, the craft's controls, the air up its own axis and across the floor,
    m/s, each drive's (rad/s, A), the air's unrest, m/s rms, how far over the ground the hub asked of is, m."""

    t: float
    controls: tuple
    along: float
    level: float
    drives: tuple
    rough: float
    up: float = math.inf


class Part(NamedTuple):

    """A rotor or a pair of wings as noise has it: its blades' area, m2, a blade's chord, m, its disc's area, m2, its tips' m a
    radian of its hub, its hump's Strouhal number, the mean lift coefficient it stalls from, how much louder than the helicopters'
    law has it a blade of it hisses, dB, its blades; the chord of a wing that is a film, m, none of a blade."""

    blade_m2: float
    chord_m: float
    disc_m2: float
    reach_m: float
    strouhal: float
    stalls: float = acoustics.ROTOR_STALLS
    louder_db: float = 0.0
    blades: int = 2
    film_m: float = 0.0


class Wash:

    """The air a rotor has set going through its disc, m/s along its thrust, state after state: late after a pitch pulled up."""

    def __init__(self):
        self.t, self.now = -math.inf, 0.0

    def blown(self, t, thrust, part):
        """(the wash at `t`, the one `thrust` holds in the end)."""
        held, gone = acoustics.wash_m_s(thrust, part.disc_m2, RHO), t - self.t
        self.now = acoustics.washed(self.now, held, math.sqrt(part.disc_m2 / math.pi), gone) if 0.0 < gone < APART_S else held
        self.t = t
        return self.now, held


class Motor:

    """An outrunner as its tones have it, `turns` of its shaft a turn of the hub they are locked to."""

    def __init__(self, name, turns=1.0):
        spec = _LIB['motors'][name]
        self.pairs, self.turns = int(spec['pole_pairs']), turns
        with open(os.path.join(PROFILES, name + '.json'), encoding='utf-8') as f:
            self.slots = int(json.load(f)['slots'])
        self.can_m2 = math.pi * float(spec['can_m']) * float(spec['height_m'])
        self.flux = float(spec['lq_h']) / float(spec['flux_vs'])
        self.order = acoustics.MOTOR_ORDERS[0][0] * self.pairs * turns
        self.cogs = cogging.cogs(self.slots, self.pairs, self.can_m2, float(spec['can_m']), C)

    def tones(self, w, amps):
        """The tones, Pa at 1 m, at `w` rad/s of its shaft on `amps`."""
        loud, (cogs, falls) = acoustics.force_wave_pa(self.slots, self.pairs, self.can_m2, w, abs(amps) * self.flux), self.cogs
        *waves, (last, _share) = acoustics.MOTOR_ORDERS
        cogged = cogs / math.hypot(1.0, last * self.pairs * w / math.tau / falls) * min(1.0, abs(w) / SLOW_RAD_S) * min(1.0, abs(amps) / cogging.HELD_A)
        return (*(loud * share * _kept(k * self.pairs * w) for k, share in waves), cogged * _kept(last * self.pairs * w))


class Made(NamedTuple):

    """What sounds at a hub: its blades (a `Part`), its motor (None: another hub's turns it), a body `beneath` its blades - half its
    width, its gap, m, its share -, its `Wash` (None: told as its thrust holds it), the shell its motor and its gear are in (`acoustics.cloth`), the
    gear's teeth a turn; how much of its lift comes and goes with its beat, a share, and what of its craft it holds up, kg (`scrub.drums`)."""

    part: Part
    motor: Any = None
    beneath: tuple = (0.0, 1.0, 0.0)
    wash: Any = None
    shell: tuple = acoustics.BARE
    teeth: float = 0.0
    hops: tuple = (0.0, 1.0)


class Voice(NamedTuple):

    """A craft's: its `hubs`, how many drives turn them, what each hub `works` (of a `Seen`: rad/s, N, N m, its drive's A, what its gear
    carries, W), what sounds there (`Made`), its rods, its wing (area, m2, chord, m, which of its axes that lies along), what of its first hub's wash
    each of its airframe's noises stands in (`washed`), a share; where it has no wing what hums, `hollow` (`loose.hollow`)."""

    hubs: tuple
    drives: int
    works: Callable
    made: tuple
    rods: tuple
    wing: Any = None
    washed: tuple = ()
    hollow: tuple = ()

    @property
    def body(self):
        """The colours of what its airframe sheds."""
        return (*BODY[:-1], (BODY[-1], loose.HUM_COLOUR)[int(bool(self.hollow))])

    def seen(self, raw):
        """(a state `raw` (`told`'s places) as its hubs are reckoned of, a `Seen`; its way through the air in its own axes)."""
        (a, b, c, d, e, f, g, h, i), (x, y, z) = raw[told.TURN:told.AIR], raw[told.AIR:told.CONTROLS]
        through = (a * x + d * y + g * z, b * x + e * y + h * z, c * x + f * y + i * z)
        drives = tuple((raw[k], raw[k + 1]) for k in range(told.DRIVES, told.DRIVES + 2 * self.drives, 2))
        return Seen(raw[told.T], tuple(raw[told.CONTROLS:told.ROUGH]), through[1], math.hypot(x, z), drives, raw[told.ROUGH]), through

    def told(self, raw):
        """A state as the score is told it (sound_score.h's RAW)."""
        seen, through = self.seen(raw)
        works = self.works(seen)
        out = [raw[told.T], *raw[told.AT:told.AIR], *through, raw[told.ROUGH], *(v for hub in works for v in hub)]
        out += [0.0] * (sound.RAW - sound.FLOWN - sound.CRAFT.limbs * sound.OF_LIMB - sound.NOISES - len(out)) + self._rubs(works, seen)
        return out + [0.0] * (sound.RAW - sound.FLOWN - len(out)) + list(raw[told.ABOUT:told.RAW])

    def _rubs(self, works, seen):
        """How fast the air of its first hub's wash goes past what makes each of its airframe's noises, over what flies past, m/s."""
        half = 0.5 * seen.along
        faster = 2.0 * max(0.0, math.sqrt(half * half + max(0.0, works[0][1]) / (2.0 * RHO * self.made[0].part.disc_m2)) - abs(half))
        return [share * faster for share in self.washed] + [0.0] * (sound.NOISES - len(self.washed))

    def laws(self):
        """What the score makes a state's sound by (`tools.cores.sound.Score`): the laws' numbers, each hub's law, the airframe's noises."""
        return LAWS, [v for made in self.made for v in law(made)], [v for noise in sheds(self.rods, self.wing, self.hollow) for v in noise]

    def row(self, raw):
        """A state's row (`tools.cores.sound.state`)."""
        seen, through = self.seen(raw)
        high, stands = raw[told.AT + 1], raw[told.TURN + 3:told.TURN + 6]
        ups = [max(0.0, high + _raised(stands, hub.at)) for hub in self.hubs]
        loads = [filmed(made.part, load(made.part, w, thrust, torque, _tones(made, w, amps, watt), seen._replace(up=up), wash=made.wash, beneath=made.beneath),
                        watt) for made, up, (w, thrust, torque, amps, watt) in zip(self.made, ups, self.works(seen))]
        field, x, z, crowns, whips, watt, slides, bears, fell, skin, loose = raw[told.ABOUT:told.RAW]
        ends = [scrub.drums(made.hops[0], made.hops[1], thrust, bears / len(self.made), w) for made, (w, thrust, *_rest) in zip(self.made, self.works(seen))]
        about = (field, acoustics.needles_pa(crowns, RHO, C), acoustics.needles_hz(crowns), x, z, 0.0, *self._thrown(stands, ups, loads), max(_dips(hub, stands, high) for hub in self.hubs) * (1.0 - min(1.0, whips)), whips,
                 *scrub.scrubbed(watt, slides, bears), scrub.fallen(fell), max(ends), slides, skin, loose)
        return sound.about(sound.state(raw[told.T], raw[told.AT:told.VEL], raw[told.VEL:told.TURN], raw[told.TURN:told.AIR], through, loads,
                           shed(self.rods, self.wing, math.hypot(*through), through, self._rubs(self.works(seen), seen), self.hollow)), about)

    def _thrown(self, stands, ups, loads):
        """(how many grains a second the hubs' washes throw into their blades, on bare ground, their middles `ups` over it; a large one's knock, Pa)."""
        upright = [_raised(stands, hub.axes[2]) for hub in self.hubs]
        discs = [math.sqrt(made.part.disc_m2 / math.pi) for made in self.made]
        grains = [grit.grains(made.wash.now if made.wash else acoustics.wash_m_s(got.thrust, made.part.disc_m2, RHO), up, disc, so)
                  for made, got, up, disc, so in zip(self.made, loads, ups, discs, upright)]
        knocks = [grit.GRIT * sound.OUT * abs(got.omega) * made.part.reach_m for made, got in zip(self.made, loads)]
        return sum(grains), sum(many * loud for many, loud in zip(grains, knocks)) / max(sum(grains), NO_GRAIN)


def _dips(hub, stands, high):
    """How deep in the ground the lowest tips of the head `hub` go, m, the craft's middle `high` and its axes `stands` up in the world: over it, or no head
    with grips (`sound.Hub.loose`), none."""
    low = hub.radius * math.sqrt(max(0.0, 1.0 - _raised(stands, hub.axes[2]) ** 2))
    return max(0.0, low - high - _raised(stands, hub.at)) if hub.loose.clicks > 0.0 else 0.0


def _raised(stands, place):
    """How far up in the world a `place` of the craft's own lies over its middle, m, as its axes `stands` up there."""
    (across, up, ahead), (x, y, z) = stands, place
    return across * x + up * y + ahead * z


def _tones(made, w, amps, watt):
    """The tones of what is `made` at a hub that turns at `w` rad/s: its motor's on `amps`, its gear's by the `watt` it carries, as its shell lets them
    out."""
    if not made.motor:
        return ()
    turn = abs(w) / math.tau
    orders = (*(k * made.motor.pairs * made.motor.turns for k, _share in acoustics.MOTOR_ORDERS), made.teeth, 2.0 * made.teeth)
    tones = (*made.motor.tones(w * made.motor.turns, amps), *acoustics.gear_pa(watt))
    return tuple(tone * acoustics.let_out(turn * order, made.shell) for tone, order in zip(tones, orders))


def shed(rods, wing, m_s, through=(0.0,) * 3, rubs=(0.0,) * sound.NOISES, hollow=()):
    """The noises, (Pa rms at 1 m, Hz) each, of `rods` and a `wing` (or None) in a wind of `m_s` and a wash of `rubs` past each, as `Voice.body` colours them; the
    wing's louder and lower where the flow has left it, by its way `through` the air; without a wing what a `hollow` hums."""
    out = [(acoustics.shed_pa(wide, long_, lift, m_s + rub, RHO, C), acoustics.shed_hz(wide, m_s + rub)) for (wide, long_, lift), rub in zip(rods, rubs)]
    out += [(0.0, 0.0)] * (len(BODY) - 1 - len(out))
    goes = m_s + rubs[-1]
    if hollow:
        pa, by, hz, hz_by, _chord, at = hollow
        return out + [(pa * goes ** by * loose.sung(goes, at), hz * max(goes, acoustics.CALM) ** hz_by)]
    if not wing:
        return out
    louder, lower = acoustics.parted(through, wing[2] if len(wing) > 2 else 0, rubs[-1])
    return out + [(louder * acoustics.wing_pa(wing[0], goes), lower * acoustics.wing_hz(wing[1], goes))]


def _kept(rad_s):
    """What of a tone at `rad_s` is kept under half the samples a second."""
    low, high = LET_GO
    return min(1.0, max(0.0, (high - abs(rad_s) / (math.tau * sound.RATE)) / (high - low)))


def _passed(part, w, lift, seen, wash, beneath):
    """(how far under the blades of `part` what they pass once a turn is, m, what that adds to a blade's load, what the vortex of the blade before
    does): a body `beneath` them (half its width, its gap, m, its share), and that vortex as near as the `wash` (now, held in the end) has
    left it: in a wash that changes, or that they sink into, it is no even screw they pass over."""
    now, held = wash
    half, gap, share = beneath
    pull = share * acoustics.arm_pull(half, gap, max(lift, PULLED_LIFT), part.blade_m2, part.disc_m2)
    torn = min(1.0, math.hypot((held - now) / max(abs(held), abs(now), WASH_LEAST), acoustics.sunk(now, seen.along)))
    miss = acoustics.CORE * part.chord_m + abs(now + seen.along) * math.tau / (part.blades * max(abs(w), SLOW_RAD_S))
    return gap + (miss - gap) * torn, pull * (1.0 - torn), acoustics.slap(part.chord_m, miss) * torn


def load(part, w, thrust, torque, tones, seen, *, wash=None, beneath=(0.0, 1.0, 0.0)):
    """A `Load` of `part` at `w` rad/s of its hub under the laws' `thrust` and `torque`, all of it gone with its turning: its `wash` (a
    `Wash`, None: held) late, its blades stand at more than they will, and stall; `beneath` them what they pass (`_passed`)."""
    tip = w * part.reach_m
    meets, on = sound.OUT * abs(tip), min(1.0, abs(w) / SLOW_RAD_S)
    now, held = wash.blown(seen.t, thrust, part) if wash is not None else (acoustics.wash_m_s(thrust, part.disc_m2, RHO),) * 2
    lift = max(acoustics.LIFT_LEAST, acoustics.mean_lift(thrust, part.blade_m2, tip, RHO))
    late = (held - now) * math.copysign(1.0, thrust) / max(meets, 1.0)
    surged = min(max(SURGE_LIFT, lift), max(acoustics.LIFT_LEAST, lift + acoustics.SLOPE * late))
    more = min(SURGES, surged / lift)
    louder, lower = acoustics.stalled(surged, part.stalls)
    hiss = acoustics.broadband_pa(part.blade_m2, tip, more * thrust, RHO, C, small_db=part.louder_db) * louder / math.sqrt(part.blades)
    hiss *= acoustics.tripped(meets, part.chord_m, more * thrust, part.blade_m2, tip, RHO)
    rough = math.hypot(seen.rough, acoustics.churned_m_s(now, seen.along, seen.up, math.sqrt(part.disc_m2 / math.pi)))
    eddy_m = 2.0 * math.sqrt(part.disc_m2 / math.pi)
    gap, pull, slap = _passed(part, w, surged, seen, (now, held), beneath)
    return sound.Load(w, more * thrust, more * torque, hiss * on, lower * acoustics.hump_hz(part.chord_m, meets, part.strouhal),
                      acoustics.unrest(rough, lift, meets), meets / (math.tau * eddy_m), gap, pull * on, slap * on,
                      acoustics.left(surged, part.stalls), tuple(x * on for x in tones))


def filmed(part, got, watt):
    """The `Load` `got` of a `part` whose wings are film (`Part.film_m`): their creases hiss by the `watt` they work, and slack they flutter; as it is of any
    other."""
    if not part.film_m:
        return got
    meets = sound.OUT * abs(got.omega) * part.reach_m
    return got._replace(hiss=acoustics.creases_pa(watt / part.blades, RHO, C) * min(1.0, abs(got.omega) / SLOW_RAD_S), hump=acoustics.creases_hz(),
                        gust=acoustics.FLUTTER, gusts=acoustics.STROUHAL_FILM * meets / part.film_m)


def law(made):
    """What is `made` at a hub as its law's numbers (sound_score.h's SD_LAW): `load`'s, all that no state changes reckoned."""
    part, motor, (half, gap, share), wash = made[:4]
    pull = share * acoustics.arm_pull(half, gap, 1.0, part.blade_m2, part.disc_m2)
    hiss = acoustics.broadband_pa(part.blade_m2, C, acoustics.LIFT / acoustics.MEAN_LIFT * RHO * part.blade_m2 * C * C, RHO, C, small_db=part.louder_db)
    film = (acoustics.creases_pa(1.0 / part.blades, RHO, C), acoustics.creases_hz(), acoustics.STROUHAL_FILM / part.film_m) if part.film_m else acoustics.NO_FILM
    turned = (acoustics.force_wave_pa(motor.slots, motor.pairs, motor.can_m2, 1.0, 0.0), acoustics.ARMATURE * motor.flux, motor.pairs, motor.turns,
              acoustics.gear_pa(1e3)[0]) if motor else (0.0,) * 5
    return (part.reach_m, acoustics.MEAN_LIFT / (RHO * part.blade_m2), 1.0 / (2.0 * RHO * part.disc_m2), math.sqrt(part.disc_m2 / math.pi),
            float(wash is not None), hiss / (C ** 3 * math.sqrt(acoustics.LIFT * part.blades)), acoustics.hump_hz(part.chord_m, 1.0, part.strouhal),
            part.stalls, part.chord_m, part.blades, gap, pull, *turned, *made.shell, *film, *(motor.cogs if motor else (0.0, 1.0)), *made.hops)


def sheds(rods, wing, hollow=()):
    """The airframe's noises as laws (sound_score.h's SD_OF_SHED each): Pa at 1 m by the wind to a power, Hz by it to another, a wing's chord's axis, the wind a
    `hollow` sings best in."""
    out = [(acoustics.shed_pa(wide, long_, lift, 1.0, RHO, C), 3.0, acoustics.shed_hz(wide, 1.0), 1.0, 0.0, 0.0) for wide, long_, lift in rods]
    out += [(0.0, 1.0, 0.0, 1.0, 0.0, 0.0)] * (len(BODY) - 1 - len(out))
    if hollow or not wing:
        return out + [hollow or (0.0, 1.0, 0.0, 1.0, 0.0, 0.0)]
    return out + [(acoustics.wing_pa(wing[0], 1.0), 2.5, acoustics.wing_hz(wing[1], 1.0), 1.0 - acoustics.PLATE_BY, float(wing[2]), 0.0)]
