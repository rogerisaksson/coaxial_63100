"""What of the robot is heard: its joints, its limbs on the floor, its clothes, the lodge about it.

    engine, voice = robot.heard_by()                  # what sounds of it, and what that is heard by: on the lodge's boards, in the lodge
    score = score.Score(engine, voice)
    score.took([robot.raw(state, scene), ..], frames) # its states (`machine.process.page.state`), what its page shows
"""
import functools
import math
import time
from typing import Any, NamedTuple

from coaxial.audio import acoustics, lounge, trains
from coaxial.audio.laws import C, LAWS, RHO, SLOW, SOFT, air
from coaxial.graphics import cloth_weight, sneaker
from machine.body import build, drives, figure, mechatronics
from machine.senses import edge
from machine.world import room
from tools.cores import sound

#: The robot's joints that have a drive, in its joints' order: its engine's hubs.
DRIVEN = tuple(joint for joint in figure.JOINTS if not drives.passive(joint))
#: The motors as made: a stator's slots, a rotor's pole pairs (T-Motor: 36N42P on their 80 mm stators, 24N28P on the smaller; the bought modules' alike, GIM8115, GIM8108 and GIM4310).
WOUND = {**dict.fromkeys(('U8', 'U8_LITE', 'U10', 'U12', 'R80', 'RO80', 'LA8308', 'G8115', 'G8108'), (36, 21)), **dict.fromkeys(('MN6007', 'R60', 'G4310'), (24, 14))}
MEASURED = 'outrunner_8015_21p'
#: A bought module's planets: a stage's ring's teeth and how many go round in it, assumed.
RING, PLANETS = 60, 3
#: How much louder its gear is than a housed one with teeth, dB: a strain wave's teeth 65 dB, rollers on smooth rings under 50 (IMSystems).
ROLLS_DB = -8.0
#: How fast the air goes through the cloth over a joint, m/s, under so many Pa.
AIRED, AIRED_PA = {'jeans': 0.035, 'tee': 1.0}, 100.0
#: What of it strikes the ground, a limb of the engine's each: its skin's segments (`edge.SKIN`).
LIMBS = (('left_foot', 'left_toes'), ('right_foot', 'right_toes'), ('left_upper_arm', 'left_forearm', 'left_hand', 'left_fingers'),
         ('right_upper_arm', 'right_forearm', 'right_hand', 'right_fingers'), ('left_shank',), ('right_shank',), ('pelvis', 'left_thigh', 'right_thigh'),
         ('torso', 'neck', 'head'))
FEET, SEAT = 2, 6
#: How much of what a limb bears goes into the boards, a share; a pelvis over so high, m, sits on something.
ON_BOARDS, OFF_A_CHAIR, THROUGH_FOAM, SITS_M = 1.0, 0.5, 0.0, 0.4
#: A robot that sits: how many of its pads bear how much of it, a share.
SEAT_PADS, SEAT_SHARE = 4, 2.0 / 3.0
#: The lodge's floor: its boards' thickness, m; its joists apart, m; the boards' stiffness, Pa, and weight, kg/m3; what of a beat goes a radian, assumed.
BOARD_M, JOISTS_M, SPRUCE_PA, SPRUCE_KG_M3, BOARDS_LOSE = 2.0 * room.DECK_T, 0.9, 11.0e9, 470.0, 0.35
#: How much of its sole is down as a blow comes, a share of it: an edge of its ball, the rest rolled on after.
COMES_DOWN = 0.1
#: What the lodge takes of a sound that meets it at 500 Hz, a share (Kuttruff, Room Acoustics, table 10.1's kinds).
TIMBER, GLASS, BEDDING, DULL_HZ = 0.10, 0.05, 0.6, 8000.0
#: What a home takes in all, m2 a m2 of its floor: Britain's living rooms, 0.33 s in 39 m3 (Burgess and Utley), 2.5 m high.
FURNISHED = 1.2
#: How much of the room a listener at a screen is given, a share, assumed. How far off the robot it is listened to, m, at the most.
ASIDE, MIC_M = 0.4, 1.2
#: The floor's own image of what sounds over it: what it gives back, a share, and its pole, Hz: varnished boards.
FLOOR, FLOOR_HZ = 0.9, 9000.0
#: Under this many rad/s of its motor a joint's tones go with its turning, and under the next its cogs are the softer.
SLOW_RAD_S, SOFT_RAD_S = 3.0, 10.0
#: What rubs, m/s, how loud, Pa at 1 m of a metre a second to a power: jeans, sleeves, what it lies on; assumed.
CLOTH_BY, JEANS_PA, TEE_PA, SHEETS_PA = 2.0, 0.5e-3, 0.3e-3, 1.5e-3
#: Where a cloth's rubbing has its hump, Hz, and its colour (sound_places.h's SD_COLOUR): filmed jeans' third octaves to 0.6 dB, as they are however fast those rub.
CLOTH_HZ, CLOTH_COLOUR = 607.0, (14.1, 0.62, 1.71, 40.0)
#: What is noise about it, each of its own colour: three cloths, its soles.
BODY = (CLOTH_COLOUR,) * 3 + (sound.PLAIN,)
#: A sole's own hiss on the boards, its gum and the air pressed out from under it. Laid after forty recorded clips of steps, most of them in hard shoes, 10 dB more an octave higher, the robot clattered.
TREAD_PA, TREAD_HZ = 6.0e-10, 500.0
#: How far off a thigh's joint the thighs meet, a knee's and an elbow's cloth folds, a sleeve hangs off its shoulder, m.
THIGHS_M, FOLDS_M, SLEEVES_M = 0.2, 0.05, 0.12
#: The states the page tells: time, scene, pelvis's place, speed, turn (w, x, y, z), each joint's angle, deg, and torque, N m; soles' places, m; what each limb bears; the passes told.
T, SCENE, AT, VEL, TURN, ANGLES = 0, 1, 2, 5, 8, 12
TORQUES = ANGLES + len(DRIVEN)
SOLES = TORQUES + len(DRIVEN)
HARD = SOLES + FEET
PASSES = HARD + len(LIMBS)
BEARS, MOST = PASSES + 1, 40
RAW = BEARS + MOST * len(LIMBS)
#: States further apart than this are not one motion, s.
APART_S = 0.1


class Motor(NamedTuple):

    """A joint's drive as its tones have it: its stator's slots, its rotor's pole pairs, its can's round, m2, its
    winding's flux over its magnets' an amp, how many turns of it a turn of the joint takes, how many of it turn the
    joint, the joint's torque an amp, N m."""

    slots: int
    pairs: int
    can_m2: float
    flux: float
    turns: float
    many: int
    kt: float


@functools.cache
def _segment_of():
    """{a segment of its skin: the limb it is of}."""
    return {name: k for k, names in enumerate(LIMBS) for name in names}


@functools.cache
def _limbs():
    """The skin's segments summed into limbs: a row a segment, a column a limb."""
    import numpy as np
    out = np.zeros((len(edge.SKIN), len(LIMBS)))
    for row, name in enumerate(edge.SKIN):
        out[row, _segment_of()[name]] = 1.0
    return out


def _borne_by(where, soles):
    """How much of what each limb bears goes into the floor's boards."""
    x, up, z = where
    abed = up > SITS_M and abs(x - room.BED_AT[0]) < room.BED[0] and abs(z - room.BED_AT[1]) < room.BED[2]
    body = THROUGH_FOAM if abed else OFF_A_CHAIR if up > SITS_M else ON_BOARDS
    return [THROUGH_FOAM if sole[1] > 0.5 * SITS_M else ON_BOARDS for sole in soles] + [body] * (len(LIMBS) - FEET)


def raw(state, scene):
    """A state of the robot (`machine.process.page.state`) as RAW doubles, of scene number `scene`."""
    last, bears = state['felt']
    rows = (bears[-MOST:] @ _limbs()).ravel().tolist()
    angles, torque, soles = state['angles'], state['torque'], state['horizon']['soles']
    vx, vz = state['velocity']
    return [last, float(scene), *map(float, state['where']), float(vx), 0.0, float(vz), *map(float, state['turn']),
            *(float(angles[j]) for j in DRIVEN), *(float(torque[j]) for j in DRIVEN), *(float(sole[2]) for sole in soles),
            *_borne_by(state['where'], soles), float(len(rows) // len(LIMBS)), *rows, *([0.0] * (MOST * len(LIMBS) - len(rows)))]


def _turned(w, x, y, z):
    """A turn (w, x, y, z) as nine, a row an axis of the world."""
    return (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y), 2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - w * x), 2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y))


def _swept(motor, kv):
    """How much torque a cubic metre of a `motor`'s can gives an amp, over all but a constant."""
    return 1.0 / (kv * motor['can_m'] ** 2 * motor['height_m'])


@functools.cache
def motor(joint):
    """The `Motor` of a driven `joint`."""
    lib = mechatronics.library()['motors']
    name, _size = drives.of(joint)
    spec, like = lib[name], lib[MEASURED]
    slots, pairs = WOUND[name]
    flux = float(like['lq_h']) / float(like['flux_vs']) * _swept(spec, spec['kv']) / _swept(like, like['kv'])
    return Motor(slots, pairs, math.pi * spec['can_m'] * spec['height_m'], flux, drives.ratio(joint), drives.motors(joint), drives.kt(joint))


@functools.cache
def _stands():
    """{a driven joint: its place in the pelvis's axes as the robot stands, m}."""
    placed = figure.frames(figure.stand(), (0.0, 0.0, 0.0), figure.IDENT)
    last = {joints[-1][0]: name for name, _parent, joints, *_ in figure.SEGMENTS if joints}
    return {joint: placed[joint if joint in placed else last[joint]][0] for joint in DRIVEN}


@functools.cache
def drive(joint):
    """A driven `joint`'s kind (`trains.Drive`), its motor's turns its hub's: a motor and its box in one housing, clamped in printed pockets."""
    of, box = motor(joint), float(drives.box(joint)['ratio'])
    name, _size = drives.of(joint)
    own = of.turns * math.radians(drives.speed(joint))
    watt = float(mechatronics.library()['motors'][name]['peak_nm']) * own
    stages = int(drives.box(joint).get('stages', 0))                                   # planets; a wave generator's rollers have none
    slower = box ** (1.0 / stages) if stages else 1.0
    wheels = tuple(trains.ringed(RING, slower ** -(k + 1.0), slower ** -float(k), PLANETS, trains.QUICKER ** k) for k in range(stages)) or (trains.geared(box, 1.0),)
    return trains.Drive(of.pairs, of.slots, 1.0, own, sum(weighs().values()) / len(DRIVEN), watt, 'clamped', wheels, ((1.0, trains.MOTOR_BALLS),), smooth=not stages)


def _hub(joint):
    """A driven `joint` as the engine has it."""
    none = (0.0,) * sound.STRIPS
    return sound.Hub(0, _stands()[joint], figure.IDENT, 0.5 * drives.FRAMES[drives.of(joint)[0]][0], none, none, none, none,
                     orders=(float(acoustics.MOTOR_ORDERS[0][0] * motor(joint).pairs), float(drives.box(joint)['ratio'])), runout=acoustics.RUNOUT,
                     train=trains.of(drive(joint)))


@functools.cache
def worn(joint):
    """The cloth over a `joint` (`acoustics.cloth`), as the build dresses it (`[cloth]`)."""
    garment = 'jeans' if joint.endswith(figure.LEG) else 'tee'
    dressed = float(mechatronics.robot()['cloth'][drives.kind(joint)]) > mechatronics.BARE
    return acoustics.cloth(cloth_weight.MASS[garment], AIRED_PA / AIRED[garment], RHO, C) if dressed else acoustics.BARE


def _law(joint):
    """What the score makes a `joint`'s sound by (sound_score.h's SD_LAW): nothing of a rotor's."""
    of = motor(joint)
    alike = math.sqrt(of.many)                                                          # two of a pair are heard beside each other
    whine = alike * acoustics.force_wave_pa(of.slots, of.pairs, of.can_m2, 1.0, 0.0)
    rolls = 10.0 ** (ROLLS_DB / acoustics.TENFOLD_DB) * acoustics.gear_pa(1e3)[0]
    return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 0.0, whine, acoustics.ARMATURE * of.flux, of.pairs, 1.0, rolls, *worn(joint),
            *acoustics.NO_FILM, 0.0, 1.0, 0.0, 1.0, alike * trains.runs(drive(joint)))         # its board's law makes its cogging good


@functools.cache
def weighs():
    """{a part of it: its kg}, as it is built."""
    return {name: kg for name, (kg, _centre, _spread) in build.segments().items()}


def _foot_hz():
    """How often what swings with a foot beats on its sole as that comes down."""
    return math.sqrt(_sole_n_m() / sum(weighs()['left_' + name] for name in ('foot', 'toes', 'shank'))) / math.tau


def _pad_hz(kg):
    """... and `kg` of the robot on one of its pads, as stiff as the build's (`compile_peripherals`)."""
    across, thick = sum(pad[4] for pad in figure.PADS) / len(figure.PADS), figure.PAD_M
    stiff = 1e6 * float(mechatronics.robot()['elastomers']['pad']['modulus_mpa']) * (1.0 + across / thick) * math.tau * across
    return math.sqrt(stiff / kg) / math.tau


def ground():
    """The lodge's floor under the robot (`sound.Ground`)."""
    soft, whole = mechatronics.robot()['elastomers'], sum(weighs().values())
    lost = float(soft['pad']['loss'])
    foot, seat = (_foot_hz(), float(soft['sole']['loss'])), (_pad_hz(SEAT_SHARE * whole / SEAT_PADS), lost)
    padded = _pad_hz(whole / (2.0 * len(figure.PADS))), lost
    return sound.Ground(acoustics.board_hz(BOARD_M, JOISTS_M, SPRUCE_PA, SPRUCE_KG_M3), BOARDS_LOSE, acoustics.boards_pa(BOARD_M * SPRUCE_KG_M3, RHO), TREAD_PA,
                        (foot,) * FEET + (padded,) * (SEAT - FEET) + (seat,) * (len(LIMBS) - SEAT))


def lodge():
    """The lodge as a sound has it (`sound.Room`)."""
    wide, long_, high = 2.0 * room.WIDE, room.TO - room.FROM, room.HIGH
    ridge = room.roof_y(0.0) - high
    gable = wide * (high + 0.5 * ridge)
    timber = wide * long_ + 2.0 * long_ * math.hypot(0.5 * wide, ridge) + 2.0 * long_ * high + gable
    bed = 4.0 * room.BED[0] * room.BED[2]
    volume = long_ * gable
    takes = max(FURNISHED * wide * long_, TIMBER * timber + GLASS * gable + BEDDING * bed)
    return sound.Room(ASIDE * acoustics.room_share(takes), acoustics.lasts_s(volume, takes, C), DULL_HZ, volume)


def heard_from(eye, where):
    """(The ear's place, its right hand's way) for an `eye` told."""
    place, right = eye
    near = MIC_M / max(MIC_M, math.dist(place, where))
    return tuple(b + near * (a - b) for a, b in zip(place, where)), right


class Voice:

    """The robot's: its `hubs`."""

    def __init__(self):
        self.hubs = tuple(_hub(joint) for joint in DRIVEN)
        self.motors = tuple(motor(joint) for joint in DRIVEN)
        self.last: Any = None
        #: What plays in the lodge beside the robot (`lounge.Lounge`), None.
        self.plays: Any = None

    def laws(self):
        """What the score makes a state's sound by (`tools.cores.sound.Score`)."""
        rubs = ((JEANS_PA, CLOTH_BY, CLOTH_HZ, 0.0, 0.0), (TEE_PA, CLOTH_BY, CLOTH_HZ, 0.0, 0.0), (SHEETS_PA, CLOTH_BY, CLOTH_HZ, 0.0, 0.0),
                (0.0, 1.0, TREAD_HZ, 0.0, 0.0))
        slow = tuple({SLOW: SLOW_RAD_S, SOFT: SOFT_RAD_S}.get(k, v) for k, v in enumerate(LAWS))
        return slow, [v for joint in DRIVEN for v in _law(joint)], [v for rub in rubs for v in (*rub, 0.0)]

    def told(self, raw_):
        """A state (`raw`) as the score is told it (sound_score.h's RAW)."""
        was, self.last = self.last or raw_, raw_
        gone, torques = raw_[T] - was[T], raw_[TORQUES:SOLES]
        gone = gone if was[SCENE] == raw_[SCENE] and 0.0 < gone < APART_S else math.inf
        speeds = [math.radians(b - a) / gone for a, b in zip(was[ANGLES:TORQUES], raw_[ANGLES:TORQUES])]
        hubs = [v for w, torque, drive in zip(speeds, torques, self.motors)
                for v in (w * drive.turns, 0.0, 0.0, abs(torque) / drive.kt, abs(torque * w))]
        bays = [_bay(z) for z in raw_[SOLES:HARD]] + [_bay(raw_[AT + 2])] * (len(LIMBS) - FEET)
        limbs = [v for hard_bay in zip(raw_[HARD:PASSES], bays) for v in hard_bay]
        return [*raw_[:1], *raw_[AT:TURN], *_turned(*raw_[TURN:ANGLES]), 0.0, 0.0, 0.0, 0.0, *hubs, *self._rubs(raw_, speeds), *limbs, *[0.0] * sound.FLOWN]

    @staticmethod
    def _rubs(raw_, speeds):
        """How fast what rubs goes, m/s: its thighs, its sleeves, what it sits or lies on."""
        at = dict(zip(DRIVEN, speeds))
        thighs = THIGHS_M * abs(at['left_hip'] - at['right_hip']) + FOLDS_M * (abs(at['left_knee']) + abs(at['right_knee']))
        sleeves = SLEEVES_M * (abs(at['left_shoulder']) + abs(at['right_shoulder'])) + FOLDS_M * (abs(at['left_elbow']) + abs(at['right_elbow']))
        borne = _bears(raw_)
        lies = sum(borne[SEAT:]) / max(1.0, sum(borne))
        return thighs, sleeves, lies * math.hypot(*raw_[VEL:TURN]), 0.0

    @staticmethod
    def bears(raw_):
        """(when it was last told of what its limbs bear, the rows): `sound.Score.bears`'s."""
        return raw_[T], raw_[BEARS:BEARS + int(raw_[PASSES]) * len(LIMBS)]


@functools.cache
def _sole_n_m():
    """A sneaker's sole's stiffness as it comes down, N/m."""
    half, _up, _ahead = figure.CONTACTS[0][2]
    deep = sum(sneaker.SOLE_M) / len(sneaker.SOLE_M)
    return COMES_DOWN * 1e6 * float(mechatronics.robot()['elastomers']['sole']['modulus_mpa']) * 2.0 * half * (figure.BALL + figure.HEEL) / deep


def _bay(z):
    """Where along the boards' bay between two joists the place `z` is, a share."""
    return z / JOISTS_M - math.floor(z / JOISTS_M)


def _bears(raw_):
    """What each limb bears in the last pass a state tells of, N."""
    end = BEARS + int(raw_[PASSES]) * len(LIMBS)
    return raw_[end - len(LIMBS):end] if raw_[PASSES] else [0.0] * len(LIMBS)


def heard_by(_kind='robot'):
    """(the engine the robot is heard by in the lodge, None where this host makes none; its `Voice`)."""
    voice = Voice()
    made = sound.engine(voice.hubs, air(FLOOR, FLOOR_HZ, strays=0.0), BODY, size=sound.ROBOT)
    if made is None:
        return None, voice
    voice.plays = lounge.Lounge(made.lib, time.time_ns() % (1 << 32))
    return made.within(ground(), lodge()), voice
