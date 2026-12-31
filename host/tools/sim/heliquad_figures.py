"""The heliquad's show as it is asked for: its figures in order, where each goes and how fast.

    laying = heliquad_figures.show()                 # a `heliquad_laying.Laying`, every figure solved
    laying = heliquad_figures.show(acts=2)           # ... its first two acts

x along the runway as the spectator sees it, y up, z toward them. The craft's thrust goes either way, so it stops as hard as it starts, its frame as it was. Straight up
off its pad and down to a smack on the deck, a cube of stops, two loops and low rolls down the runway, a knife edge into a metronome; tic-tocs and rolls on the spot; flips,
then chaos: flips whose axis its nose goes round; a funnel round the spectator's front, its nose down; on its head on its pad, its blades' tips on it, once round there; up
from that as fast as it goes, and down again to a stop at their feet.
"""
import math

from machine.aircraft.heliquad import line
from machine.aircraft.heliquad.airframe import TIPS_M
from tools.sim import heliquad_laying

#: The stage's ways: up, along the runway, toward the spectator. The front, where the craft stands still for them.
UP, RIGHT, NEAR, FRONT = (0.0, 1.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 5.0
#: The cube's near face and how high its floor and its roof are; how high the rolls, the loops and the metronome go by.
CUBE_Z, FLOOR, ROOF = 3.0, 1.45, 5.4
#: The loops' radius and pace, the funnel's radius, height and pace, m and m/s: 2.7 g and 2.8 toward their middles, with a third of the drives' torque left
#: over: at 3.8 there was none to bring it back to its circle by.
LOOP, ROUND = (2.9, 8.8), (2.9, 1.15, 8.8)
#: A tic-toc's seconds, how far to either side of level it rocks, rad, and its beats: thrown up at each end, it falls 0.2 m between them. At two beats a second it fell 0.03 and seemed
#: to hang there on its side.
TOCS = (2.8, 1.0, 3)
#: How low it stops on the deck, m: its skids a hand over it; how deep its blades' tips are asked into its pad as it stands on its head there, and what that is of its middle's height.
SMACK, DEEP = 0.32, 0.005
ON_HEAD = TIPS_M - DEEP


def _run_out(laying, high, seconds):
    """The place it comes to, `high` up, where what speed it has over the ground is braked evenly in so many `seconds`: that leans it the least, so it stands upright there."""
    (x, _y, z), (u, _v, w) = laying.at, laying.flown.vel
    return x + 0.5 * seconds * u, high, z + 0.5 * seconds * w


def _corners(laying):
    """Up off its pad, down to a smack on the deck, up again, across the runway and through a cube's corners. known(form: its places, m)"""
    laying.go('shot', (0.0, 7.6, FRONT), split=0.55, facing=NEAR)
    laying.go('smack', (0.0, SMACK, FRONT), signs=(-1.0, 1.0))
    laying.go('bounce', (0.0, 1.9, FRONT))
    laying.go('slam', (6.4, 1.35, CUBE_Z))
    laying.go('shuttle', (-6.4, 1.35, CUBE_Z), signs=(-1.0, 1.0))
    laying.go('cube', (-2.4, 1.35, CUBE_Z))
    laying.go('cube', (-2.4, ROOF, CUBE_Z))
    laying.go('cube', (2.6, ROOF, CUBE_Z))
    laying.go('cube', (2.6, FLOOR, CUBE_Z), signs=(-1.0, 1.0))
    laying.go('cube', (-9.0, FLOOR, CUBE_Z), signs=(-1.0, 1.0), facing=NEAR)                     # its nose to the spectator all down the runway: loops and rolls go about that


def _down_the_runway(laying):
    """Off along the runway into two loops, rolled twice as it flies on out of them, a knife edge into the metronome. known(form: its places, m, its paces, m/s, its turns and seconds)"""
    radius, fast = LOOP
    laying.go('lunge', (-4.2, FLOOR, CUBE_Z), (fast, 0.0, 0.0), signs=(1.0, 1.0), split=0.45, begun=((38.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
    middle = laying.beside(up=radius)
    for _ in range(4):
        laying.loop('loops', middle, NEAR, math.pi, fast)
    laying.spin('rolls', 0.92, 0.0, 1.0, 2.0)
    laying.go('knife', laying.beside(right=4.6, up=0.4), (3.0, 0.0, 0.0), split=0.4, most_g=4.0)
    laying.rock('metronome', *TOCS)
    x, y, _z = laying.at
    laying.go('catch', (x - 2.0, y + 0.6, CUBE_Z), signs=(1.0, 1.0), facing=NEAR)


def _on_the_spot(laying):
    """Home before the spectator, thrown from side to side there, rolled three times; away from them, flipped twice, then flipped on while its nose goes round.
    known(form: its places, m, its turns, its swing, rad, and its seconds)"""
    laying.go('home', (0.0, 2.3, CUBE_Z), signs=(1.0, 1.0), facing=NEAR)
    laying.rock('tic-tocs', *TOCS)
    laying.go('pop', (0.0, 2.4, 1.0), signs=(1.0, 1.0), facing=NEAR)
    laying.go('hop', _run_out(laying, 3.0, 1.2), signs=(1.0, 1.0), most_g=1.6)                    # straight up and gently, so it stands upright where the rolls begin, and the flips
    laying.spin('snap rolls', 1.1, 0.0, 1.0, 3.0)
    laying.go('away', (0.0, 2.2, -CUBE_Z), signs=(1.0, 1.0), facing=NEAR)
    laying.go('hop', _run_out(laying, 2.8, 1.2), signs=(1.0, 1.0), most_g=1.6)
    laying.spin('flips', 1.1, 1.0, 0.0, 2.0)
    laying.go('hop', _run_out(laying, 3.5, 1.2), signs=(1.0, 1.0), most_g=1.6)
    laying.spin('chaos', 2.6, 1.0, 0.0, 3.0, nosed=math.tau)


def _round(laying):
    """Round and round before the spectator, its rotors to the middle and its nose down. known(form: its places, m, the thrusts it is sought from)"""
    radius, high, fast = ROUND
    laying.go('aside', (0.0, 2.07, FRONT - 1.9 * radius), signs=(1.0, 1.0), facing=RIGHT)           # its nose to the middle, that goes down as it leans in
    laying.go('round', (-radius, high, FRONT - radius), (0.0, 0.0, fast), signs=(1.0, 1.0), begun=((-20.0, 5.0, 25.0), (30.0, 0.0, 10.0)))
    for _ in range(4):
        laying.loop('funnel', (0.0, high, FRONT - radius), UP, math.pi, fast, carried=True)
    laying.go('stop', (0.0, 2.3, FRONT), signs=(1.0, 1.0), facing=NEAR, most_g=3.5)               # its nose comes half round as it brakes: that takes its share of the pull


def _on_its_head(laying):
    """Up over its pad and over on its head, down on its blades till their tips are on it, once round there, and up from that as it is; over up there, and burned to a stand
    over its pad. known(form: its places, m, its paces, m/s, its seconds)"""
    laying.go('hop', _run_out(laying, 2.7, 1.2), signs=(1.0, 1.0), most_g=1.6)
    laying.go('hop', _run_out(laying, 3.1, 0.7), signs=(1.0, 1.0), seconds=0.7)                   # ... to the degree, for it is to come down level on its blades
    laying.spin('over', 0.6, 1.0, 0.0, 0.5)
    laying.go('head down', _run_out(laying, 0.5, 0.7), signs=(1.0, -1.0))
    laying.level('settle', 0.28, 1.0, sign=-1.0)
    laying.level('kiss', ON_HEAD, 0.5, sign=-1.0)
    laying.level('scrape', ON_HEAD, 1.6, sign=-1.0, nosed=math.tau)
    laying.go('rocket', _run_out(laying, 12.0, 1.0), (0.0, 16.0, 0.0), signs=(-1.0, -1.0), begun=((0.0, 34.0, 0.0), (0.0, 10.0, 0.0)))
    laying.go('top', _run_out(laying, 19.5, 0.0), signs=(-1.0, 1.0), seconds=0.68, begun=((0.0, 5.0, 0.0), (0.0, -40.0, 0.0)))
    laying.spin('over', 0.6, 1.0, 0.0, 0.0)
    laying.go('dive', (0.0, 12.0, FRONT), (0.0, -15.0, 0.0), signs=(-1.0, -1.0), seconds=0.95, begun=((0.0, -30.0, 0.0), (0.0, -12.0, 0.0)))
    laying.go('burn', (0.0, 1.4, FRONT), signs=(1.0, 1.0), seconds=1.1, split=0.4, begun=((0.0, -5.0, 0.0), (0.0, 30.0, 0.0)))


ACTS = (_corners, _down_the_runway, _on_the_spot, _round, _on_its_head)


def show(acts=len(ACTS)):
    """The show laid from its pad, its first `acts` acts."""
    laying = heliquad_laying.Laying(line.START, line.NOSE)
    for act in ACTS[:acts]:
        act(laying)
    return laying
