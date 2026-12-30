"""The robot's law's numpy compiled: each part the law asks every pass its C, built and held once.

    compiled.laid(g)     # `g['latent']`, `g['impedance']`, .. (`tools.cores.bodied`), as `motion.laid` lays the law
"""
from machine.body import bemf, capsules
from machine.law import barrier, brace, impedance, latent, modal, postures, release, schema, somatic, support, upper
from machine.moves import cascade, emancipation, seated
from machine.senses import estimate, field, grip, inekf, observer, situation
from machine.way import beside, cocoon, wayfinder

#: How many arguments the caps of the robot's ask take (`somatic.capped`).
CAPPED_ARITY = 11


def laid(g):
    """The law's numpy compiled, a part each (`tools.cores.bodied`)."""
    from tools.cores import bodied
    g['estimated'] = bodied.on_body(estimate.step, 'estimate', (0, 2), body=1)
    g['felt'] = bodied.on_args(grip.felt, 'felt', (0, 1, 2, 3, 4, 5, 6, 8))
    g['weighed'] = bodied.on_args(observer.weighed, 'weighed', (0, 1, 2, 3))
    g['clear'] = bodied.on_body(capsules.felt, 'clear', (1,))
    g['gap'] = bodied.on_shapes(wayfinder.gap, 'gap', (0, 1, 2, 3, 4, 5))
    g['corridor_sides'] = bodied.on_shapes(wayfinder.corridor_sides, 'corridor_sides', tuple(range(7)))
    wayfinder.laid(g)
    g['sides'] = bodied.on_shapes(beside.sides, 'sides', tuple(range(7)))     # what each arm passes
    beside.laid(g)
    g['rooms'] = bodied.on_shapes(cocoon.rooms_of, 'rooms', (0, 1, 2, 3, 4, 5))     # the cocoon's room along a way
    g['outside'] = bodied.on_args(grip.outside, 'outside', (0, 1))
    g['sloped'] = bodied.on_args(grip.sloped, 'sloped', (0, 1))     # each sole's slope (`ask['mu']`): numpy's 24 us
    g['readings'] = bodied.on_args(situation.readings, 'readings', (0, 1, 2, 3, 4, 5))
    g['read'] = bodied.on_args(situation.read, 'read', (0, 1))
    g['modes'] = bodied.on_args(modal.read, 'modes', (0, 1, 2))     # the robot's modes said to its page (`sprung.state`)
    g['pitched'] = bodied.on_args(modal.pitched, 'pitched', (0, 1))     # the robot's trunk reclined (`modal.given`)
    g['capped'] = bodied.on_args(somatic.capped, 'capped', tuple(range(CAPPED_ARITY)))     # the robot's ask's caps (`somatic.asked`)
    g['told_on'] = bodied.on_args(emancipation.on_floor, 'told_on', tuple(range(6)))     # `emancipation.told_on`
    g['settling'] = bodied.on_args(emancipation.settling, 'settling', tuple(range(10)))     # `emancipation.settled`
    g['bounds'] = bodied.on_args(bemf.bounds, 'bounds', (0, 1))     # the robot's drives' torque bounds at their speeds
    g['gripped'] = bodied.on_args(situation.gripped, 'gripped', tuple(range(9)))
    g['sured'] = bodied.on_args(brace.sured, 'sured', tuple(range(8)))     # the robot's ask and posture by its surety
    g['released'] = bodied.on_args(release.released, 'released', (0, 1, 2, 3, 5))     # the joints' clamps' shares
    g['poses'] = bodied.on_args(postures.poses, 'poses', (0, 1, 2, 3, 4, 5, 6, 7, 9, 10))
    g['ringed'] = bodied.on_shapes(barrier.ringed, 'ringed', (0, 1, 2, 3, 4, 5, 6))
    g['ringed_ahead'] = list(barrier.HULLS)
    g['modal_sensed'] = bodied.on_args(modal.sensed, 'modal_sensed', (0, 1, 2))     # the robot's sensing's arrays walked in C
    # the robot's edge's `y` an input of each, not a constant: guarded as one, a world laid anew (its own `y`) traced
    # and held both again, each held kept (`kept`) - 13 MB a world
    g['inekf_points'] = bodied.on_body(inekf.points, 'inekf_points', (1, 2, 3))
    g['inekf_step'] = bodied.on_args(inekf.step, 'inekf', (0, 1, 2, 3, 4))
    from tools.cores import inekf as c_inekf
    g['inekf_glue'] = c_inekf.glued()     # `inekf.stepped`'s arithmetic around its points and step, in C
    g['seek'] = bodied.on_args(field.seek, 'seek', (0, 1, 2, 3, 4, 5, 6, 8))
    g.update(cascade.compiled())
    g['kept'] = bodied.on_args(seated.kept, 'kept', (0, 1, 2, 3, 4, 5))
    g['shield'] = bodied.on_args(schema.shield, 'shield', (0, 1, 2, 3, 4, 5, 6))
    g['impedance'] = bodied.on_args(impedance.ask, 'impedance', (0, 1, 2, 3))
    g['latent'] = bodied.on_shapes(latent.step, 'latent', (0, 1, 2, 3, 4))
    g['_tab_pad'] = latent.pads()
    g['couple'] = bodied.on_args(support.couple, 'couple', (0, 1, 2, 3, 4, 5))
    g['arm_touch'] = bodied.on_args(upper.arm_touch, 'arm_touch', (0, 1))
    g['admit'] = bodied.on_args(support.admit, 'admit', tuple(range(10)))
    g['arm_clamp'] = bodied.on_args(support.clamped, 'arm_clamp', (0, 1, 2, 3))
