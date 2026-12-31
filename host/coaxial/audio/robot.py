"""What of the robot is heard: its joints, its limbs on the floor, its clothes, the lodge about it.

    engine, voice = robot.heard_by()                  # what sounds of it, and what that is heard by: on the lodge's boards, in the lodge
    score = score.Score(engine, voice)
    score.took([robot.raw(state, scene), ..], frames) # its states (`machine.process.page.state`), what its page shows

A joint is a hub with no blade: its motor's tones by how fast that turns and what it carries, its rollers' by the watts through them.
What its skin bears is told a pass apart (`machine.process.felt`), a thousand times a second: a sole gives that on to the boards, those ring
between their joists (sound_struck.c). A robot that stands still makes none of it: its drives feel for their rotors at 25 kHz. A number that is measured has its source beside it, one
that is not says so; what they were held against: docs/findings/sound.md.
"""
import functools
import math
from typing import Any, NamedTuple

from coaxial.audio import acoustics
from coaxial.audio.laws import C, LAWS, RHO, SLOW, air
from coaxial.graphics import cloth_weight, sneaker
from machine.body import build, drives, figure, mechatronics
from machine.senses import edge
from machine.world import room
from tools.cores import sound

#: The robot's joints that have a drive, in its joints' order: its engine's hubs.
DRIVEN = tuple(joint for joint in figure.JOINTS if not drives.passive(joint))
#: The motors as their maker has them: a stator's slots, a rotor's pole pairs (T-Motor: U8 36N42P, MN6007 24N28P); the one whose windings'
#: flux beside its magnets' is measured, the others' by their torque over their cans' volume.
WOUND, MEASURED = {'U8': (36, 21), 'MN6007': (24, 14)}, 'outrunner_8015_21p'
#: What of a motor's sound gets out of its drive's housing, a share of its pressure: 2 mm of aluminium (`[frame]`) and a printed cover on each gable
#: keep in 25 dB and more at 1 kHz, so what counts is how much of its round is open for its leads, its air and its joint: a quarter, assumed.
HOUSED = 0.5
#: How much louder its gear is than a housed one with teeth, dB. The drives' are the build's boxes B and B45: rollers in a cage pushed round a ring
#: of 30 or 45 waves, that mesh with nothing. In one test a strain wave gear's teeth made up to 65 dB, a drive that rolls on smooth rings under
#: 50 (IMSystems, Quiet Gearboxes for Robot Joints): on waves between the two, assumed.
ROLLS_DB = -8.0
#: How fast the air goes through the cloth over a joint, m/s, under so many Pa: denims of 0.30 to 0.33 kg/m2 have 0.027 to 0.042 (Mandre, Plamus
#: and Krumme, Materials Science 27, 485), jerseys of 0.11 have 0.9 to 1.4 (Vidhya and Parveen Banu, Tekstil ve Konfeksiyon 31, 297).
AIRED, AIRED_PA = {'jeans': 0.035, 'tee': 1.0}, 100.0
#: What of it strikes the ground, a limb of the engine's each: its skin's segments (`edge.SKIN`).
LIMBS = (('left_foot', 'left_toes'), ('right_foot', 'right_toes'), ('left_upper_arm', 'left_forearm', 'left_hand', 'left_fingers'),
         ('right_upper_arm', 'right_forearm', 'right_hand', 'right_fingers'), ('left_shank',), ('right_shank',), ('pelvis', 'left_thigh', 'right_thigh'),
         ('torso', 'neck', 'head'))
FEET, SEAT = 2, 6
#: How much of what a limb bears goes into the floor's boards: all of a foot's, a knee's and a hand's on them; off a chair as its four legs share
#: it, each elsewhere between the joists; nothing through a mattress. A pelvis over so high, m, sits on something.
ON_BOARDS, OFF_A_CHAIR, THROUGH_FOAM, SITS_M = 1.0, 0.5, 0.0, 0.4
#: A robot that sits: how many of its pads bear how much of it, a share.
SEAT_PADS, SEAT_SHARE = 4, 2.0 / 3.0
#: The lodge's floor: spruce boards as thick as its deck's, that lie flush with them, m, on joists so far apart, m, that way of the lodge's
#: length; their stiffness along the grain, Pa, their weight, kg/m3; what of a beat goes a radian, assumed: a nailed floor's own loss is
#: 0.05 to 0.1, the rest goes on into the bays beside it, that are as free to swing.
BOARD_M, JOISTS_M, SPRUCE_PA, SPRUCE_KG_M3, BOARDS_LOSE = 2.0 * room.DECK_T, 0.9, 11.0e9, 470.0, 0.35
#: How much of its sole is down as a blow comes, a share of it: an edge of its ball, the rest rolled on after. A third of it, as stiff as that is,
#: gave each step on to the boards at 98 Hz, 15 dB over a shoe's; what the simulator's soles jump by in a pass is not theirs.
COMES_DOWN = 0.1
#: What the lodge takes of a sound that meets it at 500 Hz, a share (Kuttruff, Room Acoustics, table 10.1's kinds): timber on studs, a pane, a
#: mattress with its cover; what a home's own cloth and things take beside those, m2: assumed, so that a sound lasts there 0.6 s - as living rooms
#: are measured, 0.5 s and more the larger -; over how many Hz it lasts half as long, assumed.
TIMBER, GLASS, BEDDING, HOME_M2, DULL_HZ = 0.10, 0.05, 0.6, 12.0, 8000.0
#: How much of the room a listener at a screen is given, a share, assumed: in the room itself two ears set aside what comes after (Koenig, JASA 22,
#: 61), a loudspeaker lays it over all. How far off the robot it is listened to, m, at the most: a film's microphone hangs just out of the
#: picture. At the page's eye, 3.2 m off, the room was 16 dB over the robot, and any step a drum's.
ASIDE, MIC_M = 0.5, 1.2
#: The floor's own image of what sounds over it: what it gives back, a share, and its pole, Hz: varnished boards.
FLOOR, FLOOR_HZ = 0.9, 9000.0
#: Under this many rad/s of its motor a joint's tones go with its turning.
SLOW_RAD_S = 3.0
#: What rubs, m/s, and how loud, Pa at 1 m of a metre a second to a power, its hump, Hz: a thigh past the other in jeans, sleeves, what it
#: sits or lies on. Cloth goes by the speed squared (a sportswear's 16 dB from 0.2 to 0.5 m/s); how loud each is, assumed: 22, 18 and 32 dB at
#: half a metre a second.
CLOTH_BY, JEANS_PA, TEE_PA, SHEETS_PA, CLOTH_HZ = 2.0, 1.0e-3, 0.6e-3, 3.0e-3, 4000.0
#: A sole's own hiss on the boards, its gum and the air pressed out from under it: how loud, Pa rms at 1 m of the newtons a second that come on to it,
#: to the power 1.5, and its hump, Hz: assumed, a sneaker's. Laid after forty recorded clips of steps, most of them in hard shoes, 10 dB more an
#: octave higher, the robot clattered.
TREAD_PA, TREAD_HZ = 6.0e-10, 500.0
#: How far off a thigh's joint the thighs meet, a knee's and an elbow's cloth folds, a sleeve hangs off its shoulder, m.
THIGHS_M, FOLDS_M, SLEEVES_M = 0.2, 0.05, 0.12
#: The states the page tells: the time, the scene, the pelvis's place, its speed, its turn (w, x, y, z), each driven joint's angle, deg, and its
#: torque, N m; its soles' places along the boards, m; how much of what each limb bears goes into those; how many passes it is told of, and
#: each limb's force in each, N.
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

    """A joint's drive as its tones have it: its stator's slots, its rotor's pole pairs, its can's round, m2, its winding's flux over its magnets' an
    amp, how many turns of it a turn of the joint takes, how many of it turn the joint, the joint's torque an amp, N m."""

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
    """How much of what each limb bears goes into the floor's boards, its pelvis at `where` and its `soles` there: by what is under it."""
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


def _hub(joint):
    """A driven `joint` as the engine has it: no blade, its motor's tones on that one's turns, its rollers' - each pushed out once a turn - too."""
    none = (0.0,) * sound.STRIPS
    drive, box = motor(joint), drives.box(joint)
    return sound.Hub(0, _stands()[joint], figure.IDENT, 0.5 * drives.FRAMES[drives.of(joint)[0]][0], none, none, none, none,
                     orders=(float(acoustics.MOTOR_ORDERS[0][0] * drive.pairs), float(box['ratio'])), runout=acoustics.RUNOUT)


@functools.cache
def worn(joint):
    """The cloth over a `joint` (`acoustics.cloth`), as the build dresses it (`[cloth]`): a leg's in the jeans, the rest of what is dressed in the tee."""
    garment = 'jeans' if joint.endswith(figure.LEG) else 'tee'
    dressed = float(mechatronics.robot()['cloth'][drives.kind(joint)]) > mechatronics.BARE
    return acoustics.cloth(cloth_weight.MASS[garment], AIRED_PA / AIRED[garment], RHO, C) if dressed else acoustics.BARE


def _law(joint):
    """What the score makes a `joint`'s sound by (sound_score.h's SD_LAW): nothing of a rotor's; its motor's in its housing, its gear's as that rolls,
    both under its clothes."""
    drive = motor(joint)
    alike = math.sqrt(drive.many)                                                       # two of a pair are heard beside each other
    whine = HOUSED * alike * acoustics.force_wave_pa(drive.slots, drive.pairs, drive.can_m2, 1.0, 0.0)
    rolls = 10.0 ** (ROLLS_DB / acoustics.TENFOLD_DB) * acoustics.gear_pa(1e3)[0]
    return (0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0, 0.0, whine, acoustics.ARMATURE * drive.flux, drive.pairs, 1.0, rolls, *worn(joint),
            *acoustics.NO_FILM, 0.0, 1.0, 0.0, 1.0)                                                # its board's law makes its joints' cogging good


@functools.cache
def weighs():
    """{a part of it: its kg}, as it is built."""
    return {name: kg for name, (kg, _centre, _spread) in build.segments().items()}


def _foot_hz():
    """How often what swings with a foot beats on its sole as that comes down."""
    return math.sqrt(_sole_n_m() / sum(weighs()['left_' + name] for name in ('foot', 'toes', 'shank'))) / math.tau


def _pad_hz(kg):
    """... and `kg` of the robot on one of its pads, as stiff as the build reckons one (`compile_peripherals`)."""
    across, thick = sum(pad[4] for pad in figure.PADS) / len(figure.PADS), figure.PAD_M
    stiff = 1e6 * float(mechatronics.robot()['elastomers']['pad']['modulus_mpa']) * (1.0 + across / thick) * math.tau * across
    return math.sqrt(stiff / kg) / math.tau


def ground():
    """The lodge's floor under the robot (`sound.Ground`): its soles, its arms' and its shanks' pads, its share of it on each, its seat's."""
    soft, whole = mechatronics.robot()['elastomers'], sum(weighs().values())
    lost = float(soft['pad']['loss'])
    foot, seat = (_foot_hz(), float(soft['sole']['loss'])), (_pad_hz(SEAT_SHARE * whole / SEAT_PADS), lost)
    padded = _pad_hz(whole / (2.0 * len(figure.PADS))), lost
    return sound.Ground(acoustics.board_hz(BOARD_M, JOISTS_M, SPRUCE_PA, SPRUCE_KG_M3), BOARDS_LOSE, acoustics.boards_pa(BOARD_M * SPRUCE_KG_M3, RHO), TREAD_PA,
                        (foot,) * FEET + (padded,) * (SEAT - FEET) + (seat,) * (len(LIMBS) - SEAT))


def lodge():
    """The lodge as a sound has it (`sound.Room`): its boards, its panes, its bed, what else a home has in it."""
    wide, long_, high = 2.0 * room.WIDE, room.TO - room.FROM, room.HIGH
    ridge = room.roof_y(0.0) - high
    gable = wide * (high + 0.5 * ridge)
    timber = wide * long_ + 2.0 * long_ * math.hypot(0.5 * wide, ridge) + 2.0 * long_ * high + gable
    bed = 4.0 * room.BED[0] * room.BED[2]
    volume = long_ * gable
    takes = TIMBER * timber + GLASS * gable + BEDDING * bed + HOME_M2
    return sound.Room(ASIDE * acoustics.room_share(takes), acoustics.lasts_s(volume, takes, C), DULL_HZ, volume)


def heard_from(eye, where):
    """(The ear's place, its right hand's way) for an `eye` told so (`gynoid.seen_from`) on the robot that stands `where`: on the way to it, MIC_M off
    the robot at the most."""
    place, right = eye
    near = MIC_M / max(MIC_M, math.dist(place, where))
    return tuple(b + near * (a - b) for a, b in zip(place, where)), right


class Voice:

    """The robot's: its `hubs`; each state told on from the one before, its joints' speeds what they turned between."""

    def __init__(self):
        self.hubs = tuple(_hub(joint) for joint in DRIVEN)
        self.motors = tuple(motor(joint) for joint in DRIVEN)
        self.last: Any = None

    def laws(self):
        """What the score makes a state's sound by (`tools.cores.sound.Score`)."""
        rubs = ((JEANS_PA, CLOTH_BY, CLOTH_HZ, 0.0, 0.0), (TEE_PA, CLOTH_BY, CLOTH_HZ, 0.0, 0.0), (SHEETS_PA, CLOTH_BY, CLOTH_HZ, 0.0, 0.0),
                (0.0, 1.0, TREAD_HZ, 0.0, 0.0))
        slow = tuple(SLOW_RAD_S if k == SLOW else v for k, v in enumerate(LAWS))
        return slow, [v for joint in DRIVEN for v in _law(joint)], [v for rub in rubs for v in (*rub, 0.0)]

    def told(self, raw_):
        """A state (`raw`) as the score is told it (sound_score.h's RAW): each driven joint's rad/s since the state before, none where that is
        another motion's."""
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
        """How fast what rubs goes, m/s: its thighs, its sleeves, what it sits or lies on; its soles' rubber goes by the force on it."""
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
    """A sneaker's sole's stiffness as it comes down, N/m: as deep as it is worn, from the heel to the ball."""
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
    """(the engine the robot is heard by, on the lodge's boards and in the lodge, None where this host makes none; its `Voice`)."""
    voice = Voice()
    made = sound.engine(voice.hubs, air(FLOOR, FLOOR_HZ, strays=0.0), size=sound.ROBOT)
    return made.within(ground(), lodge()) if made is not None else None, voice
