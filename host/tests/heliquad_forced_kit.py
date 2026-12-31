"""The heliquad on all it has: blades that bend and break, loops told their loads, the course's bounds."""
import math

import numpy as np

#: How a blade is marched: its elements, its steps a turn, its turns; how near its hub's moment, N m, and its tip's lean, m, are to come to what the plant has them at, shares of the most.
ELEMENTS, STEPS, TURNS, NEAR = 60, 240, 9, 0.08
#: What a rotor is marched in: the frame's way through the air, m/s, its turning, rad/s, its blades' pitch, rad, the air its thrust draws through its disc, m/s.
HELD = (((0.0, 0.0, 0.0), (8.0, 0.0, 0.0), 0.20, 6.0), ((0.0, 0.0, 0.0), (0.0, 0.0, 8.0), 0.20, 6.0), ((0.0, 0.0, 28.0), (0.0, 0.0, 0.0), 0.20, 3.0), ((0.0, -8.0, 26.0), (-7.0, 0.0, 4.0), 0.15, 3.0))
#: A load that comes on as in a bend: from and to, N m, in so long, s; how long the loop is watched and a pass of its own, s; the most of its speed a rotor may lose told it ahead, and the least it does untold.
COMES, IN_S, WATCHED_S, PASS_S, TOLD, UNTOLD = (0.3, 2.6), 0.04, 0.2, 0.001, 0.004, 0.010
#: How far a line is moved to see a bound's slopes, at the most: its places, axes, pulls, spans, noses; what of that is a step; on how many nodes; how far off a slope may be, of the most of its kind.
MOVED, STEP, NODES, SLOPED = (0.3, 0.3, 0.3, 0.03, 0.03, 0.03, 3.0, 0.002, 0.03), 1e-5, 90, 0.12


def _marched(rotor, way_, spin, pitch, drawn):
    """((3,) one rotor's hub's moment of its blades, N m, but about its shaft, (3,) its tips' lean, m, (thrust, N)) of blades marched round by their elements, bent in the first shape of a beam held at its
    root: each element meets the air of the frame's way, its turning, its own round and its flapping, and is flung as all of those have it."""
    from machine.aircraft import heliquad_blocks
    from machine.aircraft.heliquad import airframe as a
    from machine.body import mechatronics
    from machine.solver import aero_flaps as flaps
    blade, made_of = heliquad_blocks.bladed(mechatronics.crafts(), mechatronics.library(), mechatronics.materials())
    long, turns, x = blade.tip - blade.root, a.GOV_RAD_S / a.GEAR, (np.arange(ELEMENTS) + 0.5) / ELEMENTS
    r, dr, kg, bent = blade.root + long * x, long / ELEMENTS, blade.kg / long, np.array([flaps.shape(float(v)) for v in x])
    up, slope, bend = bent[:, 0], bent[:, 1] / long, bent[:, 2] / (long * long)
    mass, lifts = kg * dr * float(up @ up), 0.5 * a.RHO * blade.chord * blade.slope
    stiff = dr * float(flaps.stiffness(blade, made_of) * bend @ bend + 0.5 * kg * turns * turns * ((blade.tip ** 2 - r * r) * slope) @ slope)
    shaft, sense, across, spin = np.array(a.SHAFTS[rotor]), -a.SPINS[rotor], np.array([1.0, 0.0, 0.0]), np.array(spin)
    beside, hub = np.cross(shaft, across), np.array(way_) + np.cross(spin, a.ROTOR_AT[rotor])
    at, goes, dt, rows = 0.0, 0.0, math.tau / turns / STEPS, []
    for n in range(TURNS * STEPS):
        c, s = math.cos(turns * dt * n), sense * math.sin(turns * dt * n)
        out, on = c * across + s * beside, sense * np.cross(shaft, c * across + s * beside)
        spot, moves = r[:, None] * out + (up * at)[:, None] * shaft, turns * r[:, None] * on + (up * goes)[:, None] * shaft
        normal, through = shaft - (slope * at)[:, None] * out, hub + np.cross(spin, spot) + moves
        meets, under = through @ on, (through * normal).sum(1) + drawn
        lift = lifts * (meets * meets * pitch - meets * under)
        flung = -turns * turns * r[:, None] * out + 2.0 * np.cross(spin, moves) + np.cross(spin, np.cross(spin, spot))
        gains = (dr * float(up @ (lift - kg * (flung @ shaft))) - stiff * at) / mass
        force = lift[:, None] * normal - kg * (flung + (up * gains)[:, None] * shaft)
        rows.append((*(blade.blades * dr * np.cross(spot, force).sum(0)), *(2.0 * at * out), blade.blades * dr * lift.sum()))
        goes += gains * dt
        at += goes * dt
    mean = np.array(rows[-2 * STEPS:]).mean(0)
    return mean[:3] - (mean[:3] @ shaft) * shaft, mean[3:6], float(mean[6])


def test_a_blade_bends_as_one_marched_does(report):
    """What the plant has a rotor's hub turned by and its tips leant by, against its blades marched round element by element: turned either way, edge on at speed, and all at once."""
    from machine.aircraft.heliquad import airframe as a, blades
    worst, most = np.zeros(2), np.zeros(2)
    for way_, spin, pitch, drawn in HELD:
        moment, lean, thrust = _marched(1, way_, spin, pitch, drawn)
        gives, many = blades.Blades(), a.ROTORS
        for _ in range(60):
            puts = gives.step(np.full(many, thrust), np.full(many, a.GOV_RAD_S), np.full(many, pitch / a.COLL_RAD), (way_, spin), (np.zeros((many, 3)), np.zeros((many, 3))), 0.002)
        _up, along, beside = gives.told()[:, 1]
        told = along * np.array([1.0, 0.0, 0.0]) + beside * np.cross(a.SHAFTS[1], [1.0, 0.0, 0.0])
        worst = np.maximum(worst, [np.linalg.norm(np.array(puts[1][3:]) - moment), np.linalg.norm(told - lean)])
        most = np.maximum(most, [np.linalg.norm(moment), np.linalg.norm(lean)])
    report.check('its hub is turned by what the elements turn it by', worst[0] < NEAR * most[0], '%.1f N m off at the most, of %.1f' % (worst[0], most[0]))
    report.check('and its tips lean as theirs', worst[1] < NEAR * most[1], '%.1f mm off at the most, of %.1f' % (1e3 * worst[1], 1e3 * most[1]))


def test_what_strikes_breaks_its_own_rotor(report):
    """A blade in its own boom is that rotor's; on its back all four's tips are on the ground."""
    from machine.aircraft import heliquad
    from machine.aircraft.heliquad import airframe as a
    sky = heliquad.Sky()
    sky.hit = 'boom'
    report.check('one blade in its boom: one rotor', sky.struck(first=True) == [sky.flaps.nearest()], str(sky.struck(first=True)))
    sky.data.qpos[:7] = (0.0, a.TIPS_M, 0.0, 0.0, 0.0, 0.0, 1.0)
    sky._mj.mj_forward(sky.model, sky.data)
    sky.hit = 'floor'
    report.check('on its back: all four', sorted(sky.struck(first=True)) == list(range(a.ROTORS)), str(sky.struck(first=True)))


def test_a_loop_told_its_load_ahead_keeps_its_speed(report):
    """A bend loads a rotor's blades in 40 ms. The board's own loop, asked by the shaft as the page asks it, holds its speed where it is told that load ahead; where not, the rotor sinks."""
    from machine.aircraft import pull
    from machine.aircraft.heliquad.airframe import GOV_RAD_S, ROTOR
    from machine.rig.parts import Slew, SpeedPI
    from terminal.views.heliquad import shaft

    def sinks(told):
        """How much of its speed a rotor loses at the most."""
        loop, slew = SpeedPI(shaft.LOOP_HZ, pull.I_WEP, ROTOR.kt, ROTOR.j, ROTOR.b, ROTOR.drag), Slew(shaft.SLEWS * pull.slew(pull.I_WEP, math.inf, ROTOR))
        feeds, w, least = shaft.Shaft(), GOV_RAD_S, 1.0
        slew.y = loop.was = GOV_RAD_S
        loop.x = COMES[0] / ROTOR.kt - ROTOR.drag * GOV_RAD_S * GOV_RAD_S / ROTOR.kt
        for k in range(int((WATCHED_S + IN_S) / PASS_S)):
            load = COMES[0] + (COMES[1] - COMES[0]) * min(1.0, max(0.0, k * PASS_S - 0.5 * WATCHED_S) / IN_S)
            ask = GOV_RAD_S + (feeds.fed([load], PASS_S)[0] if told else 0.0)
            amps = loop.step(PASS_S, slew.step(PASS_S, ask)['y'], w)['command']
            w += PASS_S * (ROTOR.kt * amps - load - ROTOR.b * w) / ROTOR.j
            least = min(least, w / GOV_RAD_S)
        return 1.0 - least
    ahead, late = sinks(True), sinks(False)
    report.check('told its load a rotor keeps its speed', ahead < TOLD, '%.1f %% lost' % (100.0 * ahead))
    report.check('and untold it does not', late > UNTOLD, '%.1f %%' % (100.0 * late))


def test_the_course_is_sought_by_the_slopes_its_bounds_have(report):
    """Every bound of the search is told straight near the line: its slopes are what comes of moving that a little, all its unknowns at once."""
    from machine.aircraft.heliquad import lap_rows
    from machine.sown import uniform
    from tools.sim import direct_bounds, direct_motion, heliquad_race
    lap = heliquad_race.renoded(heliquad_race.read(lap_rows.LINES['lap']), NODES)
    craft, course = heliquad_race.craft(), heliquad_race._among(heliquad_race._lap(lap))
    way_ = np.array(MOVED)[:, None] * uniform(np.random.default_rng(3), -1.0, 1.0, (direct_motion.KINDS, NODES))
    leans = way_[3:6].T
    way_[3:6] = (leans - (leans * lap.up).sum(1)[:, None] * lap.up).T
    here, more, less = (list(direct_bounds.bounds(craft, course, direct_motion.stepped(lap, by * way_), 0.05)) for by in (0.0, STEP, -STEP))
    off, most = {}, {}
    for bound, past, under in zip(here, more, less):
        came = (past.past - under.past) / (2.0 * STEP)
        on = np.isfinite(came) & (np.abs(came) < 1e6)
        told = np.asarray(bound.slopes() @ way_.ravel()).ravel()
        off[bound.name] = max(off.get(bound.name, 0.0), float(np.abs(told - came)[on].max(initial=0.0)))
        most[bound.name] = max(most.get(bound.name, 1e-9), float(np.abs(came)[on].max(initial=0.0)))
    wrong = {name: round(off[name] / most[name], 3) for name in off if off[name] > SLOPED * most[name]}
    report.check('each bound changes as its slopes tell', not wrong and len(off) > 12, '%d kinds; %s' % (len(off), wrong or 'none off by more than %.2f of its most' % max(off[n] / most[n] for n in off)))
