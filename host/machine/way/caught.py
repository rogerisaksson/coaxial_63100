"""The robot's arm caught round a post: it stops, backs out, steps aside and goes on as told.

    side = caught.pinched(g, dt)          # a law pass: the arm caught, 0 its left, 1 its right; None, neither
    caught.begun(g, gym, side, heard)     # the errand that frees it, what the robot was told kept in it
    caught.rows(nothing)                  # its phases (`errand.on_rows`)

An arm's joints all pitch: it gives way fore and aft and never across. A hand outside a door's post with its upper arm
inside is a hook, and walked on the robot was thrown back at up to 2.5 m/s, its pull 250 N. What tells it from an arm
that slides by is that the hand is pushed out and the upper arm in at once (`pinched`): 214 N on the caught arm, 0 on
one that passed with 120 N on its upper arm alone.
"""
import math

from machine import libm
from machine.body import figure
from machine.law import support
from machine.senses import edge, touch

#: Each side's way out across the robot, its left +: its left arm's, its right's.
OUT = (1.0, -1.0)
#: The arms' segments among the skin's, its left's upper arm, forearm, hand and fingers, then its right's.
_SEGS = [k for segs in touch.ARMS for k in segs]
#: How long a pinch is felt before it counts, s: a contact's chatter is no hook.
PINCH_S = 0.05
#: How far aside of where its arm was caught the robot goes on, m: its fist's width past the post, and as much again as
#: its walk sways.
ASIDE_M = 4.0 * figure.FIST_R
#: The joints whose skin's peak tells whether an arm feels anything (`upper.arm_touch`): a shoulder a side.
_FELT = tuple(int(k) for k in support.ARM_DRIVEN[::2])


def pinched(g, dt):
    """The robot's arm caught round a thing this pass, 0 its left, 1 its right, None neither: its hand pushed out across
    the robot and its upper arm in at once, harder than a touch (`edge.TOUCHED_N`) over PINCH_S."""
    held, peak = g.get('_pinch', (0.0, 0.0)), g['_arm_f']
    if max(held) <= 0.0 and max(float(peak[k]) for k in _FELT) < edge.TOUCHED_N:
        return None
    yaw, w = edge.yaw(g['sense']), min(1.0, dt / PINCH_S)
    push, turn = g['sense'][edge.TOUCH].reshape(-1, 3)[_SEGS], g['body'].d.xmat[g['_skin_ids'][_SEGS]]
    # each segment's push across the robot, its left +: the world's x and z of it, turned out of the segment's frame
    across = (libm.cos(yaw) * (turn[:, :3] * push).sum(axis=1) - libm.sin(yaw) * (turn[:, 6:] * push).sum(axis=1)).reshape(2, 4)
    (uppers, hands) = across[:, 0] + across[:, 1], across[:, 2] + across[:, 3]
    left, right = max(0.0, min(float(hands[0]), -float(uppers[0]))), max(0.0, min(-float(hands[1]), float(uppers[1])))
    g['_pinch'] = held = (held[0] + w * (left - held[0]), held[1] + w * (right - held[1]))
    side = int(held[1] > held[0])
    return side if held[side] > edge.TOUCHED_N else None


def begun(g, gym, side, heard_fn):
    """The errand that frees the arm of `side`: the robot stopped, where it was caught and which way it went, and what it
    was told - its key, its heading, the errand it was at - kept to be told again (`over`)."""
    from machine.way import furniture, steer, tour, words
    at, yaw = furniture.where(g), edge.yaw(g['sense'])
    er = dict(words.looking(g, 'caught', None), phase='caught', through=True, side=side, was=g.get('_errand'),
              key=g.get('_key_twist'), heading=(g.get('has_heading', 0.0), g.get('target_heading', 0.0)),
              caught_at=(float(at[0]), float(at[2])), hdd=yaw)
    g['_errand'], g['_pinch'] = er, (0.0, 0.0)
    steer.tell(g, gym, heard_fn, {'twist': tour.STOP})


def rows(nothing):
    """The errand's phases (`errand.on_rows`): stopped and its soles bearing alike (`dock.even`), back till its hand hangs
    clear of the post, aside, on. The tread back told as the rhythm stopped, the stand still stepping the feet even, the
    robot's mass went on aside at 0.17 m/s and the robot ran 0.3 to 0.5 m off its line from 2 starts of 9."""
    from machine.way import dock
    from machine.way.phases import STOOD_S, TROD_S, Body, Phase
    still = lambda c, er: c['idle'] and c['still']
    even = lambda c, er: still(c, er) and dock.even(c.g, er)
    return {
        'caught': Phase(((even, 'unhook', back),), nothing, Body.STANDS, STOOD_S, ('unhook', back)),
        'unhook': Phase(((come, 'aside', aside),), nothing, Body.TREADS, TROD_S, ('aside', aside)),
        'aside': Phase(((come, 'freed', nothing),), nothing, Body.TREADS, TROD_S, ('freed', nothing)),
        'freed': Phase(((still, 'freed', over),), nothing, Body.STANDS, STOOD_S, ('freed', over))}


def come(c, er):
    """Whether the robot has come to the point told it (`leave.landed`), or comes no nearer it: what it treads against
    holds it off, and two strides on it goes on from where it stands."""
    from machine.law import poise, se2
    from machine.way import errand, leave
    mid, t = errand.soles_mid(c.g, c['gx'], c['gz']), c.g['t']
    off = math.hypot(mid[0] - er['rest'][0], mid[1] - er['rest'][1])
    if off < er['nearest'] - poise.MARGIN_M:
        er['nearest'], er['nearer_at'] = off, t
    return leave.landed(c, er) or t - er['nearer_at'] >= 2.0 * se2.BRAKE_S


def _trodden(g, er, c, along, across, spread=None):
    """The point `along` the way the robot went as it was caught and `across` it, left +, told it to tread onto on that
    heading, landed within `spread` m of it across (`dock.placed`), unsaid a stop's own."""
    from machine.law import se2
    from machine.way import errand
    nx, nz = libm.sin(er['hdd']), libm.cos(er['hdd'])
    mid = errand.soles_mid(g, c['gx'], c['gz'])
    er.update(x_dock=c['gx'], z_dock=c['gz'], nx=nx, nz=nz, tx=nz, tz=-nx, lat_tol=se2.STOP_SPREAD_M if spread is None else spread,
              nearest=math.inf, nearer_at=g['t'],
              rest=(mid[0] + along * nx + across * nz, mid[1] + along * nz - across * nx))
    g['has_heading'], g['target_heading'] = 1.0, er['hdd']


def back(g, _gym, er, c, _heard_fn, _say_fn):
    """Stopped: back by as far as its hand is held behind the robot, and its toes' reach more: past the post aside, its
    toes struck it."""
    from machine.law import poise
    hand = g['body'].d.xpos[g['_skin_ids'][touch.ARMS[er['side']][2]]]
    nx, nz, at = libm.sin(er['hdd']), libm.cos(er['hdd']), g['est']['pos']
    behind = -((float(hand[0]) - float(at[0])) * nx + (float(hand[2]) - float(at[2])) * nz)
    _trodden(g, er, c, -(max(0.0, behind) + poise.HALF_M + figure.TOE_M), 0.0)


def aside(g, _gym, er, c, _heard_fn, _say_fn):
    """The hand out: onto the line ASIDE_M aside of where it was caught, away from the arm's side, landed as near it across
    as a tread lands along (`poise.MARGIN_M`): within a stop's spread, 0.13 m for a step of 0.12, the robot ended 0.03 to
    0.13 m aside by where in its stride it was caught, under half the step from 4 starts of 9."""
    from machine.law import poise
    nx, nz, (x, z) = libm.sin(er['hdd']), libm.cos(er['hdd']), er['caught_at']
    off = (x - c['gx']) * nz - (z - c['gz']) * nx
    _trodden(g, er, c, 0.0, off - OUT[er['side']] * ASIDE_M, 2.0 * poise.MARGIN_M)


def over(g, gym, er, c, heard_fn, heard_say_fn):
    """Free and still: the errand it was at taken up again, its phase begun anew (`phases.entered`), or its key told anew as
    its cocoon lets it (`worker`)."""
    g['_errand'], g['_pinch'] = er['was'], (0.0, 0.0)
    (er['was'] or {}).pop('clock', None)
    g['has_heading'], g['target_heading'] = er['heading']
    if er['was'] is None and er['key'] and math.hypot(er['key'][0], er['key'][1]) > 0.0:
        g['_key_twist'], g['_cocoon_cut'] = er['key'], True
