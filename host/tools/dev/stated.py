#!/usr/bin/env python3
"""The specs' stated values, counted, and what the static solver derives from them, fingerprinted.

    python tools/dev/stated.py            # each spec file's stated values, its tables by size
    python tools/dev/stated.py --json     # ... as JSON
    python tools/dev/stated.py --solved   # every machine's solved parts, a SHA-256 each

A spec states construction alone - what a machine is built of - and the static solver derives the rest
(`machine.body.mechatronics`, `machine.body.compile`, `machine.aircraft.compile`): every value a spec states -
a number, a name, each member of a list - is an input someone must know to configure a robot, a quad or an
aircraft. CEILING holds each file's count, held by test_metacompiler: a value more is an input the solver was
to derive; a value fewer lowers its ceiling with it, so the count only falls.

An input that goes leaves what is solved as it was: `--solved` at the tree before and at the tree after says
the same lines - each humanoid build's subtrees, servos, gait, stacks, DC link, model and peripherals (a
process a build: ROBOT is a process's) and the crafts' blocks and parts, equal texts for equal bits.
"""
import argparse
import glob
import hashlib
import json
import os
import subprocess
import sys
import tomllib

HOST = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, HOST)

#: Where the specs lie, from the host folder.
SPECS = ('machine/library/*.toml', 'machine/humanoids/*.toml', 'machine/aircraft/*.toml')
#: The values each spec file states, at most: its count as the solver stands. The robot's rose by 71 with its
#: guards (`[guards]`): new construction - what its limbs and its trunk are built of in place of its shells -,
#: no value the solver could derive.
CEILING = {
    # 72: aerobat wing_chord_m and tail_arm_m derived from Extra 300 geometry (`aerobat_form`); 77: the
    # receiver's servo bus and each craft's servos as bought (`servoed`); 113: a helicopter of our own beside it, of the 700 class - a
    # blade as bought (its mass, its root, how often it flaps a turn), its motor, its head's speed, how far its horns turn, its own
    # pack of cells and leads, its eyes' tilt, bow and ends: parts bought and construction, none the solver derives; 136: a quad of the
    # helicopters' kind beside the quad, the heliquad - its motor, rotor, servo and pack as bought, its mass as weighed of its solids, how
    # far its blades are swung and how fast their tips go, how far its eyes turn: construction; where its parts are is its form's (`heliquad_form`); 141: the stereo board those
    # eyes are, as bought - its lenses apart, how wide each sees, the px of its row, how near its two pictures are matched: a
    # part's own, none the solver derives; 145: the heliquad's three packs as sold - their cells in series, a cell's charge and its
    # ohms, none abreast -, how far its linkage reaches and the g its arms and its barrels are reckoned for: construction
    'machine/aircraft/crafts.toml': 145,
    # 990: board_link_f moved from [pack] onto the inverter board's `[input]` stage in `inverters.toml`; 1013: the
    # shoulder's roll as built - its joint, axis and anchor on the gimbal, its drive on the chest, its four-bar, its
    # pitch drive on the gimbal, its cloth: construction, none of it the solver's to derive; 1022: its chest's mount, a
    # collar and an arch
    'machine/humanoids/gynoid_mesomorph_medium.toml': 1022,
    # 119: the coaxial calf - new construction (its drives' places, parts, clamped levers, heel bar and its strut,
    # struts, the foot's keel, the thigh's leant run, the knee's stop, its guards: the arm's on its back, the
    # shin's alone on the calf; every inverter of the leg on its motor's back); its straight parallelogram rod pair
    # stated once on `ankle`, mirrored across x onto `ankle_roll`; 177: the trunk's guards drawn after the figure -
    # each its outline's power, taper and slant -, the four carbon hoops they clip on and how far in toward the frame
    # they follow the figure, the elbow's round cap and its hoop (`[guards]`): new construction, no value the solver
    # could derive; 179: the elbow turned, its board and its hose's fittings in toward the body (`[mounts]` elbow);
    # 184: each shoulder pitch drive's inverter off the shoulder on the upper torso (`[boards]` shoulder);
    # 182: horizontal belly slats, 64 mm human stereo baseline, full round chest cups and two dorsal/belly hoops;
    # 175: belly slats and front lower hoop removed so the bowed trunk keeps clear of the hips' yaw drives; 177: the
    # shoulder's pitch drive on its gimbal's arbor as built, its gearbox in toward the trunk (`[mounts]` shoulder);
    # 192: the chest's drives set back, their boards apart on the robot's middle - where each board stands, how far
    # behind the left's the right's, the linkage's plane and the collar's strut (`[boards]`, `[mounts]`,
    # `[linkage.planar]`, `[skeleton.held]` shoulder_roll): construction; 195: how the robot stands still - its back's
    # hollow, its knee and its legs' lean (`[figure.stand]`): a posture chosen, none the solver derives; 196: a thigh's
    # guard wider at its top, over the hip (`[guards]` thigh): its outline, construction; 191: the chest's drives' boards
    # coaxial on their motors again, the library's 70 mm one (`[drives.inverters]`) - where a board apart stood, and
    # how far behind it its twin, are stated no more; 189: the stance's knee and its legs' lean are stated no more - the
    # knee the walk's own, the lean found for the mass over the soles' middle
    # 39: a study of the coaxial build on drives as bought - which joints take which unit, the pieces printed
    # solid, its hips' roll's pair and its ankles' balls laid for its units: construction, none of it the
    # solver's to derive; 40: how high its hips' yaw units stand, over its folded thighs; 41: the reserve its
    # prints' derived sizes carry; 64: its one pack of power cells in one bay - its cell's mass, ohms and charge, its
    # case, its mount - and what its trunk and its head hold as counted, where the stock's are lumps: construction;
    # 62: its pack names its cell in the library, the cell's three figures gone from it; 63: the volts its pack's
    # BMS stops its charge at, what the robot calls full - a setting of the pack's, none the solver derives; 65:
    # the spine's and the shoulders' boards on their own units' backs, no bay - where a board sits is construction;
    # 66: its chest a block - the abduction drives' mounts stood on the trunk's drives' housing: construction too;
    # 75: its trunk's drives' lay - the joint's height over the yaw drives, a hub, a crank, a pelvis's pin -,
    # searched for its own units among what its chest carries: where its drives stand is construction; 76: its
    # pelvis's yoke a frame of plates out of its room; 78: the frame's three prints solid; 84: how its pack's
    # brick of cells is laid - end to end, up, deep: how a pack is built is construction; 85: how thick its guards
    # are printed, pads that take a blow; 87: its neck's and its head's boards the library's 70 mm one - which board
    # a joint takes is a part chosen, and two of 100 mm have no place in its chest; 88: how thick its trunk's
    # levers' eyes are printed, as its guards: the room before its cranks is its abduction drives'; 91: where its
    # neck's and head's boards stand - on its pack's front, its spine's tube taken end to end: where a board
    # stands is construction, as the stock's spec states it; 92: its hips' yaw's hose a loop hung behind the drive -
    # how a hose is led is construction: an arch over the lid stands in its bowed chest's and its rods' way; 93:
    # how far its pelvis stands tipped, the hollow of its back - a posture chosen, none the solver derives; 96: the
    # study takes none of the stance of the build under it - a back's lean, a knee and the legs' lean as a straight
    # back's (`[figure.stand]`): the same posture kept, stated where the build under the study now states another
    'machine/humanoids/gynoid_mesomorph_medium_bought.toml': 96,
    # 226: what lies down the coaxial build's back - two runs of plates and a shoulder blade a side: how large, how round and how
    # thick, what holds them and where, and how far a blade follows its arm (`[guards.lapped]`): construction, none of it the solver's;
    # 231: its shoulders' lift turned back to front, a four-bar of its own behind the chest's drives, and the two flat plates over those a
    # domed cup a side (`[guards.cup]`): how a drive stands and what covers it are construction
    'machine/humanoids/gynoid_mesomorph_medium_coax.toml': 231,
    # 14: the robot's own build with a hand on each arm: the torque it closes with, and what its parts weigh and where they sit, the
    # thumb's its own - construction, held to the hand's own numbers (test_hands)
    'machine/humanoids/gynoid_mesomorph_medium_hands.toml': 14,
    'machine/humanoids/gynoid_mesomorph_medium_packs.toml': 2,
    'machine/humanoids/gynoid_mesomorph_medium_performance.toml': 9,
    'machine/humanoids/gynoid_mesomorph_medium_r80.toml': 3,
    'machine/humanoids/gynoid_mesomorph_medium_s105.toml': 2,
    'machine/humanoids/gynoid_mesomorph_medium_s95.toml': 2,
    # 35: a cell a pack is built of - its mass, charge, ohms, limits off its maker's sheet, and the fifteen points
    # of its rest volts by the charge left off its maker's discharge curve: parts bought, what no solver derives;
    # 46: its 2-RC polarization (r1/tau1, r2/tau2), OCV hysteresis (hyst_v, hyst_ah), thermal mass and resistance
    # (c_th_j_k, r_th_k_w), Arrhenius activation (r_temp_k), low-SoC knee (r_soc_low), and coulombic efficiency;
    # 47: low-SoC ohmic knee threshold (soc_low_knee) paired with r_soc_low
    'machine/library/cells.toml': 47,
    'machine/library/control.toml': 7,
    # 13: a hand's spur gears as bought: a module, a face, a length, what steel bears at a tooth's root, four counts of teeth with
    # their bores and bosses - a stock sheet's, no solver's
    'machine/library/gears.toml': 13,
    # 11: datasheet wave-drive gearboxes (B, A, S, B45: diameter, ratio, efficiency, backlash, L10 life); 27: two
    # planetary gearboxes as bought on their motors (P36_96, P40_57), each its maker's table's eight figures -
    # its mass and its momentary torque with them, stated where the wave boxes' are derived; 31: each's output's
    # own bearing's two loads, as its maker states them - what no solver derives of a bought unit; 35: each's
    # nose, what stands proud of its body's face at its output's end - its diameter, its length; 41: the screws
    # each's body is hung by - how many, their circle, their thread
    'machine/library/gearboxes.toml': 41,
    # 41: where a board's protection cuts in over what its bus is run at - the board's own, stated by its maker;
    # 55: board power-input impedance stage from `hot_swap.asc` and `half_bridge.asc` (Cbulk/Rbulk, Cdamp/Rdamp,
    # Rsense, CMC L/K/R, PCB input L, EMI C0G caps, UVLO/OVLO divider ladder, and TVS clamp)
    'machine/library/inverters.toml': 55,
    # 64: the bus's robot hose ([hoses]: its radius, its weight, its two stiffnesses, its least bend, its damping)
    # and a board's leads ([leads]: a phase's, a bus's, a signal's - each its copper and its outside) - parts
    # bought, no other value tells; 81: what a print is screwed together with ([fasteners]: a thread's clearance
    # bore, its heat-set insert's bore and length, M3 to M6) - parts bought as well; 90: a flanged bush printed
    # of a tribological filament ([bushes]: its maker's pressure, pv and friction, its wall, a face's least width,
    # its journal's steel band, a drive's play in its housing, the faces' air, a keeper's least ties); 92: the
    # least wall a frame's piece is printed with, where the sketches held it, and the disc on a bought
    # unit's flange - what a drive's drums are laid from; 94: the hard elastomer under a joint's shims - its
    # modulus, the strain it bears, its thickness -, the faces' air gone with it; 95: the load the faces are
    # shimmed to bear at rest; 98: what a joint's fit weighs by - aluminium's density, the bush's, the elastomer's;
    # 118: a guard's filament, a hard urethane's seven figures off its maker's sheet; 129: a canopy's panes', a
    # polyetherimide's five, its marks', a PETG's
    # seven, and its hull's, an ASA's six
    'machine/library/materials.toml': 136,
    # 82: the three bought units' motors (G8115, G8108, G4310), six figures each off their maker's table, and
    # the two's rotor's share of their mass, which their maker's stated inertia gives; 106: a 700 class helicopter's, eight; 114: the heliquad's, eight
    'machine/library/motors.toml': 114,
    # 24: the 700 class helicopter's main blades and its tail's as bought, three figures each; 26: the speed either is sold for; 31: the heliquad's - how
    # many, their radius, chord and mass, where their bolt stands
    'machine/library/propellers.toml': 31,
    # 77: seven bought model servos (HBL880, RAZOR_C1, RAZOR_T1, BLS272SV, BLS276SV, BLS177SV, BLS173SV), eleven figures each off
    # their makers' sheets - two bus voltages, a 60-degree time and a stall torque at each, neutral, frame, dead
    # band, mass and travel; 104: a finger's micro servo, twelve such figures and fifteen of its drawing - its case, its lugs, their
    # holes, its shaft; 115: a ninth, the heliquad's pitch servo (X15_855X)
    'machine/library/servos.toml': 115,
    # 85: physical atmosphere, indoor floor tribology, 15S LiPo cells, navigation sensors and boundary-layer wind
    'machine/library/world.toml': 93,
}
#: The peripherals the solver derives of a humanoid build (`machine.body.peripherals`), each by its name.
PERIPHERALS = ('bus', 'thermal', 'cooling', 'harness', 'eyes', 'world', 'service', 'identify', 'mujoco')
#: The crafts' compiled parts (`machine.aircraft.compile.part`), each by its name.
PARTS = ('pack', 'pull', 'aerokin', 'wingborne', 'aerobat', 'mpc', 'mujoco', 'gimbal', 'instruments', 'servos')
#: What a process of a build's own is asked: its solved parts' fingerprints as one line of JSON.
ASKED = 'import json; from tools.dev import stated; print(json.dumps(stated.build()))'


def leaves(value):
    """The values a table states: a table's and a list's are their members', anything else one."""
    if isinstance(value, dict):
        return sum(leaves(v) for v in value.values())
    if isinstance(value, list):
        return sum(leaves(v) for v in value)
    return 1


def counted():
    """{spec file: (its stated values, {table: its values})}, each file by its path from the host folder."""
    out = {}
    for pattern in SPECS:
        for path in sorted(glob.glob(os.path.join(HOST, *pattern.split('/')))):
            with open(path, 'rb') as f:
                spec = tomllib.load(f)
            out[os.path.relpath(path, HOST).replace(os.sep, '/')] = (leaves(spec), {k: leaves(v) for k, v in spec.items()})
    return out


def _sha(value):
    """A solved value's fingerprint: its JSON's SHA-256, its keys in order, an array as its list."""
    text = json.dumps(value, sort_keys=True, default=lambda o: o.tolist() if hasattr(o, 'tolist') else repr(o))
    return hashlib.sha256(text.encode('utf-8')).hexdigest()


def build():
    """{part: fingerprint} of what the solver derives of this process's build (`mechatronics.ROBOT`)."""
    from machine.body import compile as body, dclink, drives, mjcf, peripherals
    whole = {'subtrees': body.subtrees(), 'servos': body.servos(), 'gait': body.gait(), 'stacks': drives.STACKS,
             'link': [dclink.PACK_OHM, dclink.CHARGE_A, dclink.LINK_F, dclink.CLAMP_V, dclink.ONSET_V],
             'model': mjcf.mjcf()}
    whole.update({name: getattr(peripherals, name)() for name in PERIPHERALS})
    return {part: _sha(value) for part, value in whole.items()}


def crafts():
    """{part: fingerprint} of the crafts' compiled blocks, parts, weather and defaults."""
    from machine.aircraft import compile as craft
    whole = {'blocks': craft.blocks(), 'weather': craft.weather(), 'defaults': craft.defaults()}
    whole.update({name: craft.part(name) for name in PARTS})
    return {part: _sha(value) for part, value in whole.items()}


def solved():
    """{machine: {part: fingerprint}}: every humanoid build's, a process each, and the crafts'."""
    from machine.body import mechatronics
    out = {}
    for name in mechatronics.robots():
        got = subprocess.run([sys.executable, '-X', 'utf8', '-c', ASKED], cwd=HOST, check=True, capture_output=True,
                             text=True, env=dict(os.environ, COAXIAL_ROBOT=name, PYTHONPATH=HOST))
        out[name] = json.loads(got.stdout.splitlines()[-1])
    out['crafts'] = crafts()
    return out


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('--json', action='store_true', help='the counts, or with --solved the fingerprints, as JSON')
    p.add_argument('--solved', action='store_true', help="every machine's solved parts, a SHA-256 each")
    args = p.parse_args(argv)
    got = solved() if args.solved else counted()
    if args.json:
        print(json.dumps(got))
        return 0
    if args.solved:
        for machine, parts in got.items():
            for part, sha in parts.items():
                print('%s  %-11s %s' % (sha[:16], part, machine))
        return 0
    for path, (total, tables) in got.items():
        print('%4d of %4d  %-58s %s' % (total, CEILING.get(path, 0), path, ', '.join(
            '%s %d' % item for item in sorted(tables.items(), key=lambda item: -item[1])[:8])))
    print('%4d of %4d  values stated in %d files' % (
        sum(total for total, _tables in got.values()), sum(CEILING.values()), len(got)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
