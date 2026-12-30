"""What the quad's rotors can pull: its action space, computed from motor, propeller and pack.

    w = pull.top(left, amps)                 # the four's steady top on the pack, rad/s
    w = pull.ceiling(volts, amps)            # a rotor's, its link held at those volts
    a = pull.reach(w, volts, amps)           # what its speed gains there at the most, rad/s^2
    t = pull.given(w, volts, amps)           # what its drive gives it there, N m
    p = pull.watts(w, iq, amps)              # what its stage takes, W

A rotor's top is where its clamp's current or its link's volts end: the propeller's torque
K w |w| and the rotor's own b w on the motor's 1.5 p lambda a q amp - on a clamp a root -,
the voltage that takes - R i and w lambda along q, w Lq i across it - inside V_FRAC of the
link's over sqrt 3: a row a volt (LINK) and, the four drawing alike through the pack's ohms,
a row a share of its charge (PACK), laid once and read between two. No branch: a choice is a
number of 0 or 1, a bound a least or a most.
"""
import functools
import math
from typing import NamedTuple

from machine.aircraft import compile as aircraft_compile, flightpack, quad
from machine.solver import drivetrain


class Rotor(NamedTuple):

    """A motor and what turns on it: ohm, H across its magnets, V s, pole pairs; kg m^2 and
    N m s with its propeller on, and that propeller's drag, N m s^2."""

    r: float
    lq: float
    lam: float
    pairs: float
    j: float
    b: float
    drag: float

    @property
    def kt(self):
        """The motor's torque a q amp, N m."""
        return 1.5 * self.pairs * self.lam


_PULL = aircraft_compile.part('pull')
ROTORS = int(_PULL['rotors'])

#: The 63100's can and the loaded quad's propeller on it, kg m^2 (`motors.toml`, `crafts.toml`).
CAN_J, PROP_J = _PULL['can_j'], quad.PROP_INERTIA
#: The quad's as built: the crafts' shared 63100 as its boards' record has it (the profile named
#: by `crafts.toml`'s shared motor), its can and its propeller turning.
ROTOR = Rotor(_PULL['r'], _PULL['lq'], _PULL['lam'], _PULL['pairs'], CAN_J + PROP_J, _PULL['b'], quad.K_DRAG)
#: Open-circuit volts of a full pack, V (`flightpack.open_volts`).
FULL_VOLTS = flightpack.open_volts(1.0)

#: The clamp a flight is planned on and war emergency power's, A: the space's two shells.
I_MAX, I_WEP = _PULL['i_max'], _PULL['i_wep']

#: The share of the link's volts over sqrt 3 the law's vector may use (the record's
#: drv_v_frac).
V_FRAC = _PULL['v_frac']
#: What war emergency power's vector has of that circle's, on its turn's mean: the law lets it out to the space
#: vector's hexagon (`drive_hex_clamp`, granted), whose radius over its inscribed circle's is (6 / pi) ln sqrt 3.
HEX = 1.0490974576981793

#: The tables' rows: a link's volts from VOLTS[0] to VOLTS[1], a row every VOLTS[2]; the
#: pack's charge from none to full in CHARGES rows, its cells' curve's corners among them.
VOLTS, CHARGES = _PULL['volts'], _PULL['charges']

#: A top is sought under this, rad/s, the span halved this often.
OVER_RAD_S, OVER_X, HALVINGS = _PULL['over_rad_s'], _PULL['over_x'], _PULL['halvings']


def torque(w, rotor=ROTOR):
    """What a rotor takes to turn at `w`, N m: its propeller's drag and its own."""
    return rotor.drag * w * abs(w) + rotor.b * w


def room(w, volts, rotor=ROTOR, wep=0.0):
    """The q current a link's `volts` leave a rotor at `w`, A: the most whose vector - R i and
    w lambda along q, w Lq i across it - is inside V_FRAC of them over sqrt 3; none where its
    back-EMF is past that. `wep` 1, war emergency power granted: inside the hexagon's mean (HEX) of that."""
    we, most = rotor.pairs * w, (1.0 + wep * (HEX - 1.0)) * V_FRAC * volts / math.sqrt(3.0)
    a, b = (we * rotor.lq) ** 2 + rotor.r ** 2, rotor.r * we * rotor.lam
    return max(0.0, (math.sqrt(max(0.0, b * b - a * ((we * rotor.lam) ** 2 - most * most))) - b) / a)


def watts(w, iq, amps, rotor=ROTOR):
    """What a rotor's stage takes at `w`, W, `iq` A across its magnets of `amps` in all: its
    copper's and its back-EMF's - given back, braked. The law's own v . i is under it: its
    duties wait a period and its vector meets the rotor that much turned, 1 % at a hover, 21
    at 680 rad/s."""
    return 1.5 * (rotor.r * amps * amps + rotor.pairs * w * rotor.lam * iq)


def held(amps, rotor=ROTOR):
    """A rotor's steady top on a clamp of `amps`, rad/s: where turning takes all of them."""
    return (math.sqrt(rotor.b ** 2 + 4.0 * rotor.drag * rotor.kt * amps) - rotor.b) / (
        2.0 * rotor.drag)


def over(rotor=ROTOR):
    """The fastest a link's top is sought at for `rotor`, rad/s: OVER_X of its own motor's no-load speed on
    the table's highest volts, to the thousand - another motor's bound shifted its table's bits."""
    return float(round(OVER_X * drivetrain.noload_rad_s(VOLTS[1], rotor.pairs, rotor.lam), -3))


def linked(volts, rotors=0, rotor=ROTOR, wep=0.0, pack=None):
    """A rotor's steady top on its link, rad/s: the fastest it turns on a current the link's
    volts leave it - `volts` held or, `rotors` drawing alike through the pack's ohms - their craft's own `pack`'s -, its open
    ones (`flightpack.sagged`)."""
    low, high = 0.0, over(rotor)
    for _ in range(HALVINGS):
        w = 0.5 * (low + high)
        need = torque(w, rotor) / rotor.kt
        bus = flightpack.sagged(volts, rotors * watts(w, need, need, rotor), pack)
        fits = float(need <= room(w, bus, rotor, wep))
        low, high = low + fits * (w - low), high - (1.0 - fits) * (high - w)
    return low


@functools.lru_cache(maxsize=None)
def packs(rotor=ROTOR, rotors=ROTORS, wep=0.0, pack=None):
    """Steady top speeds across pack state of charge for `rotors` identical `rotor` drives on their craft's own `pack`; `wep` 1, granted
    war emergency power (`room`)."""
    return tuple(linked(flightpack.open_volts(k / (CHARGES - 1.0), pack), rotors, rotor, wep, pack) for k in range(CHARGES))


PACK = packs(ROTOR, ROTORS)


def between(rows, x):
    """`rows` read `x` rows along, between two; an end's at it and past it."""
    x = max(0.0, min(len(rows) - 1.0, x))
    k = min(int(x), len(rows) - 2)
    return rows[k] + (rows[k + 1] - rows[k]) * (x - k)


@functools.lru_cache(maxsize=None)
def whole(amps, rotor=ROTOR, rotors=ROTORS, pack=None):
    """The fastest each of `rotors` drives turns with all of `amps` still there to be ordered, rad/s, by the share of its pack's charge left, a row each
    (`between`): drawn, they sag the pack (`flightpack.sagged`); past that speed its back-EMF leaves fewer of them (`room`), past the volts none, and
    its board trips."""
    def at(volts):
        low, high = 0.0, over(rotor)
        for _ in range(HALVINGS):
            w = 0.5 * (low + high)
            fits = float(amps <= room(w, flightpack.sagged(volts, rotors * watts(w, amps, amps, rotor), pack), rotor))
            low, high = low + fits * (w - low), high - (1.0 - fits) * (high - w)
        return low
    return tuple(at(flightpack.open_volts(k / (CHARGES - 1.0), pack)) for k in range(CHARGES))


@functools.lru_cache(maxsize=None)
def links(rotor):
    """`LINK` for `rotor`."""
    return tuple(linked(VOLTS[0] + k * VOLTS[2], 0, rotor)
                 for k in range(int(round((VOLTS[1] - VOLTS[0]) / VOLTS[2])) + 1))


def drive(inertia, drag, motor=aircraft_compile.MOTOR):
    """`(Rotor, steady top on a full pack at I_MAX)` for reflected blade `inertia` and `drag`, on `motor`
    (`motors.toml`'s name; the crafts' shared one by default)."""
    ohm, lq, lam, pairs, can_j, b = aircraft_compile.motor_rotor(motor)
    r = Rotor(ohm, lq, lam, pairs, can_j + inertia, b, drag)
    return r, ceiling(FULL_VOLTS, I_MAX, r)


def laden(rotor, load):
    """`rotor` at `load` of its whole drag, as its blades' pitch lays it."""
    return rotor._replace(drag=rotor.drag * load)


def lifted(k_thrust, mass_kg, w_top):
    """The pull, m/s^2, a craft of `mass_kg` holds on drives that turn their whole load at `w_top`: a rotor of one pitch, at that speed."""
    return k_thrust * w_top * w_top / mass_kg


def ceiling(volts, amps, rotor=ROTOR):
    """A rotor's steady top on a clamp of `amps`, its link held at `volts`, rad/s."""
    return min(held(amps, rotor), between(links(rotor), (volts - VOLTS[0]) / VOLTS[2]))


def top(left, amps, rotor=ROTOR, rotors=ROTORS, wep=0.0, pack=None):
    """`rotors` identical `rotor` drives' steady top on a clamp of `amps` each, `left` of the
    pack's charge in it, rad/s; `wep` 1, with war emergency power granted their drives (`room`): the board's
    thermal grant is its drive's too, and the four turned 3 % past a top that knew the circle alone."""
    return min(held(amps, rotor), between(packs(rotor, rotors, wep, pack), left * (CHARGES - 1.0)))


#: The four's steady top on a full pack at the flight's clamp, rad/s: the clamp's, or the link's
#: where the link ends it first - a motor of more torque an amp turns no faster than its volts carry.
TOP = top(1.0, I_MAX)


def given(w, volts, amps, rotor=ROTOR):
    """What a drive gives its rotor at `w`, N m: on `amps`, or what of them its link's `volts` leave it."""
    return rotor.kt * min(amps, room(w, volts, rotor))


def reach(w, volts, amps, rotor=ROTOR):
    """What a rotor's speed gains at `w` at the most, rad/s^2: on `amps`, or what of them its
    link's `volts` leave it, over what turning takes."""
    return (given(w, volts, amps, rotor) - torque(w, rotor)) / rotor.j


def spin(w, ask, dt, rotor=ROTOR, load=1.0, volts=FULL_VOLTS, amps=I_WEP):
    """A rotor's speed `dt` s on from `w` toward `ask`, rad/s: coasting down on its propeller's
    `load`-scaled drag when cut (`ask <= 0`), or moving inside its loop's slew and its drive's
    torque and link reach on `volts` and `amps`."""
    drag = load * rotor.drag * w * abs(w) + rotor.b * w
    cut = float(ask <= 0.0)
    coast = max(0.0, w - (drag / rotor.j) * dt)
    avail = given(w, volts, amps, rotor)
    lim = slew(amps, w, rotor)
    up = min(lim, (avail - drag) / rotor.j)
    dn = min(lim, (avail + drag) / rotor.j)
    moved = max(0.0, w + max(-dn * dt, min(up * dt, ask - w)))
    return cut * coast + (1.0 - cut) * moved


#: The speed, rad/s, above which the loop's slew reaches WEP's; at idle it is the flight's clamp's.
W_SLEW_RAD_S = _PULL['w_slew_rad_s']


def slew(amps=I_WEP, w=math.inf, rotor=ROTOR, i_max=I_MAX, w_slew=W_SLEW_RAD_S, idle=quad.IDLE_RAD_S):
    """A rotor's loop's own slew on a clamp of `amps`, rad/s^2: half of them to turn the can
    and its propeller; at `w`, bounded by the estimate's reach on the stand-in from the
    flight's clamp at idle to WEP's at speed."""
    base = 0.5 * rotor.kt * amps / rotor.j
    least = 0.5 * rotor.kt * min(amps, i_max) / rotor.j
    span = max(1e-6, w_slew - idle)
    frac = min(1.0, max(0.0, (w - idle) / span))
    return least + frac * (base - least)


def caught(w, rotor=ROTOR, least=0.0, bemf=math.inf):
    """The stepper start's current for a rotor still turning `w` rad/s, A: `least` where it stands or turns past
    its board's back-EMF speed, `bemf` electrical rad/s - the board's frame starts on it there -; under that,
    twice what the vector's well, 2 kt I a pole pair, takes to catch its turning, J w^2 / 2. Past the flight's
    clamp the rotor is left to run down first. Cut, 21 pole pairs coasting 13 rad/s under a 20 inch propeller
    slipped 15 A's vector and tripped the board; at 27 rad/s no current the clamp allows caught it."""
    under = float(abs(w) * rotor.pairs < bemf)
    return max(least, under * 2.0 * rotor.pairs * rotor.j * w * w / (4.0 * rotor.kt))


def thrust(w, along=0.0):
    """The rotors' thrust at `w` each, N, the air `along` their discs' axis taking its share
    (`quad.inflow`)."""
    return ROTORS * quad.K_THRUST * w * w * quad.inflow(along, w)
