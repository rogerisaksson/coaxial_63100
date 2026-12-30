"""What stands about a craft as it is heard: walls, a hall it flies through, what is paved, trees.

    engine = fields.outdoors('heli700', voiced.engine(voice.hubs))      # the airfield, and the course its laps are flown on
"""
import math

from coaxial.audio import acoustics
from coaxial.audio.laws import C
from machine.aircraft import airfield, grounds, runway
from tools.cores import sound

#: What is paved gives a sound back this far either side of the runway's middle, m: as wide as it is drawn.
RUNWAY_HALF_M = 1.35
#: Where a tree's needles are heard from, a share of its crown's height up it: a cone's side's middle.
CROWN_MIDDLE = 1.0 / 3.0
#: What of a sound a hall's boards take, a share, and the grass it stands on, and over how many Hz it lasts half as long: a barn's, assumed.
HALL_TAKES, GRASS_TAKES, HALL_HZ = 0.2, 0.4, 4000.0
#: The kinds that fly their course on the airfield too.
AT_HOME = ('aerobat',)
#: Each craft's belly as drawn, m: the disc it is as wide as, half across, and how far under its middle.
BELLY = {'quad': (0.10, 0.03), 'heliquad': (0.12, 0.06), 'helicopter': (0.12, 0.06), 'heli700': (0.14, 0.06), 'ornithopter': (0.07, 0.05), 'aerobat': (0.12, 0.05)}


def _tree(x, z, high, crown):
    """A tree as a field has it: its crown's middle, how loud its needles are over a cubic metre's, by a cone's."""
    tall = (1.0 - grounds.CROWN) * high
    return x, grounds.CROWN * high + CROWN_MIDDLE * tall, z, math.sqrt(math.pi / 3.0 * crown * crown * tall)


def _box(x, z, wide, deep, wall, ridge):
    """A house as a field has it: its middle and how high it is midway up its roof, half as wide, half as deep."""
    return x, 0.5 * (wall + ridge), z, 0.5 * wide, 0.5 * deep


def _field(of):
    """The `of` ground's (`machine.aircraft.airfield`, `grounds`) as the engine has it."""
    paved = [(x, z, math.radians(way), 0.5 * side, 0.5 * side) for x, z, side, way in of.PADS]
    if of is airfield:
        (lo, hi), (x, z) = runway.RUNWAY_ALONG, runway.placed(0.5 * sum(runway.RUNWAY_ALONG), 0.0)
        paved.append((x, z, runway.RUNWAY_RAD, 0.5 * (hi - lo), RUNWAY_HALF_M))
    return sound.Field(tuple(_box(*house) for house in of.HOUSES + of.HALLS), _box(*of.HALLS[0]) if of.HALLS else None, tuple(paved),
                       tuple(_tree(*tree) for tree in of.TREES))


def hall():
    """The course's hall as a room (`tools.cores.sound.Room`): what its boards take, its grass, and its windows whole."""
    x, z, wide, deep, wall, ridge = grounds.HALLS[0]
    large = wide * deep * 0.5 * (wall + ridge)
    open_m2 = sum(side * side for gx, _up, gz, _way, side in grounds.GATES if abs(gx - x) <= 0.5 * wide and abs(abs(gz - z) - 0.5 * deep) <= grounds.WALL_M)
    takes = HALL_TAKES * (wide * deep + 2.0 * (wide + deep) * wall) + GRASS_TAKES * wide * deep + open_m2
    return sound.Room(acoustics.room_share(takes), acoustics.lasts_s(large, takes, C), HALL_HZ, large)


def around(kind):
    """The fields a craft of that `kind` is heard over: the airfield its figures are flown on, then its course's own."""
    own = airfield if kind in AT_HOME else grounds
    return sound.Outdoors((acoustics.WALL, acoustics.WALL_HZ), (acoustics.PAVED, acoustics.PAVED_HZ),
                          (acoustics.pa(acoustics.EAR_DB - acoustics.CAP_DB) / acoustics.EAR_M_S ** acoustics.EAR_BY, acoustics.EAR_BY, acoustics.EAR_HZ,
                           acoustics.BASKET_DB / acoustics.TENFOLD_DB * math.log(10.0)),
                          BELLY[kind], acoustics.NEEDLES_COLOUR, acoustics.EAR_COLOUR, (_field(airfield), _field(own)))


def outdoors(kind, engine):
    """The `engine` a craft of that `kind` is heard by, where it flies; None where there is none."""
    return None if engine is None else engine.within(room=hall(), outdoors=around(kind))
