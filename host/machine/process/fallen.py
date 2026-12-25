"""The robot fallen: its drives let go as it lies, then up by itself where it fell.

    fallen.lain(s)             # a pass of it lying, its drives off
    fallen.relaid(s)           # at rest: its states laid anew where it lies, its rise off the floor said; False where it may not

`machine.process.worker.stepped` passes it: fallen the robot lies `sprung.RECOVER_S`, then gets up where it lies
(floor_exit.lisp) and goes on with the errand it fell on, where its session lets it (`s['gets_up']`, the page's does);
RISES falls running, or where it may not, its world is laid anew, the robot standing at its middle.
"""
import math

from machine import libm
from machine.process import sprung
from machine.senses import edge

#: The falls in a row the robot gets up from, a fall within STOOD_S s of a rise one of the row.
RISES, STOOD_S = 3, 10.0
#: What each part of the robot is told to bear as it lies, of its weight (`ortho.MANIFOLDS`, its soles first): all may.
LAIN = 0.01


def lain(s):
    """A pass of the robot fallen, its drives let go as the bench's STO drops them: driven on through the fall the rest law
    fought the ground - 1 658 deg/s, 3 793 N into it supine, 40 deg/s and 45 N let go -, the spasm of every fall and
    tipped lie."""
    g, world = s['g'], s['g']['world']
    s['worn'].emptied()
    g['surety'] = 0.0
    edge.felt(world, g['sense'])
    edge.off(world)
    g['t'] += sprung.LOCKSTEP_S
    world.advance()


def relaid(s):
    """The robot at rest where it fell told to rise, every state of its own laid anew there (`sprung.relaid_here`), its errand begun
    again once it stands (`leave.over`); False, nothing told, where its session does not let it or it has
    fallen RISES times running."""
    from machine.law import latent
    from machine.process import worker_heard
    from machine.way import dock
    g = s['g']
    row = s.get('fell', 0) + 1 if g['t'] - s.get('rose_at', -math.inf) < STOOD_S + sprung.RECOVER_S else 1
    if not s.get('gets_up') or row > RISES:
        s['fell'] = 0
        return False
    er = g.get('_errand') or {}
    q = [float(v) for v in g['world'].data.qpos[3:7]]
    sprung.relaid_here(g, libm.arctan2(2.0 * (q[0] * q[2] + q[1] * q[3]), 1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2])))
    for part in (latent.NOW, latent.FROM, latent.TO):
        g['st'][part][latent.MANIFOLD] = LAIN
    g['told'] = g['st'][latent.NOW][latent.MANIFOLD].copy()
    s['fell'], s['fallen_at'], s['refused'] = row, None, None
    worker_heard.heard(g, s['gym'], {'say': 'rise_floor'})
    s['rose_at'] = g['t']
    g['_errand']['said'] = {'say': er['kind'], 'at': er.get('at')} if er.get('kind') in dock.docks() else er.get('said')
    return True
