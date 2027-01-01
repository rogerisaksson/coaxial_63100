"""A look of the robot's eyes on a CUDA card held to the processor's (test_gaze): every bit of it."""
import math

import numpy as np

#: The gazes it is taken at, yaw and pitch, deg.
GAZES = ((0.0, 0.0), (17.0, 25.0))


def _looked(eyes, world, head, gz):
    """What a look at the gaze `gz` comes to."""
    told, disp, kept = eyes.stereo(world, head, gz)
    return [np.asarray(a) for a in (told.left, told.right, disp, kept, eyes.squint.w, eyes.squint.cov)]


def test_a_look_on_the_card_is_the_processors(report):
    from machine import Machine
    from machine.eyes import gaze, sight_eyes, squint, stereo
    from machine.rig.modes import DYNAMIC
    from machine.world import physics
    if stereo.card() is None:
        report.skip("a look on the card is the processor's", 'no card answers here (COAXIAL_GPU or no CUDA)')
        return
    was, physics.ROOM, physics.SIGHT = (physics.ROOM, physics.SIGHT), 1.0, 1.0
    body = Machine.discover('gynoid', execution_mode=DYNAMIC)
    solver = dict(stereo._SOLVER)     # pyright: ignore[reportPrivateUsage]
    try:
        world = next(node.world for node in body.others + [a.node for a in body.actuators.values()] if hasattr(node, 'world'))
        world.stand_at(heading=0.0)
        of = world.model.body('head').id
        head, looks = {'pos': np.array(world.data.xpos[of]), 'quat': np.array(world.data.xquat[of])}, []
        eyes, rest = sight_eyes.Eyes(world), {'left': (0.0, 0.0), 'right': (0.0, 0.0)}
        gazes, seen = [(*(math.radians(a) for a in deg), 0.0) for deg in GAZES], []
        for gz in gazes:
            gaze.aimed(world, gz)
            seen.append(eyes.see(world))
        for answers in (solver, {'solver': None}):
            stereo._SOLVER.clear()     # pyright: ignore[reportPrivateUsage]
            stereo._SOLVER.update(answers)     # pyright: ignore[reportPrivateUsage]
            eyes.squint, eyes.held, pictures = squint.Squint(), dict(rest), iter(seen)
            eyes.see = lambda _world, pictures=pictures: next(pictures)
            looks.append([part for gz in gazes for part in _looked(eyes, world, head, gz)])
        eyes.close()
    finally:
        stereo._SOLVER.clear()     # pyright: ignore[reportPrivateUsage]
        stereo._SOLVER.update(solver)     # pyright: ignore[reportPrivateUsage]
        body.close()
        physics.ROOM, physics.SIGHT = was
    apart = [k for k, (a, b) in enumerate(zip(*looks)) if not np.array_equal(a, b)]
    report.check("a look on the card is the processor's, bit for bit, at rest and turned", not apart and float(looks[0][3].mean()) > 0.01, 'apart: %s; %.1f %% kept' % (apart, 100.0 * looks[0][3].mean()))
