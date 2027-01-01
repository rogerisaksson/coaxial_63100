"""What a print is held to: its joint's six loads, each at its most alone, and all as they came.

    rows = met_loads.rows('hip', force, moment)          # (n, 6) N and N mm at the margin
    units = met_loads.units(patch, turn, about)          # `topo`'s loads: a newton along each way, a newton millimetre about each, on a patch

The elements are solved for a unit of each load alone; what a print bears of a row is that much of each, for its stress goes straight with its load
(`cut_cells.read`). A build whose joints' instants are not measured (`tools/sim/legload_met.py`) is held to all six at their most together, which no robot
has borne.
"""


def measured(kind):
    """The build's instants of the set `kind` (`legload_met.SETS`) at the margin, (n, 6 or more) N, N mm and deg; none where they are not measured."""
    import numpy as np
    from machine.body import mechatronics, structural
    told = mechatronics.met_table().get(kind)
    if not told:
        return np.zeros((0, 6))
    rows = np.array(told['rows'], float)
    rows[:, :6] *= structural.MARGIN * np.array([1.0, 1.0, 1.0, 1e3, 1e3, 1e3])
    return rows


def rows(kind, force, moment, lever=None):
    """(n, 6): the forces `force`, N, and the moments `moment`, N mm, at the margin, each alone, and the build's instants of the set `kind` - or, where there
    are none, all six together. A force alone acts at `lever` (3,) mm off the point the moments are about, where one is told: with no moment there."""
    import numpy as np
    force, moment = np.asarray(force, float), np.asarray(moment, float)
    alone = np.diag(np.concatenate([force, moment]))
    if lever is not None:
        alone[:3, 3:] = np.cross(np.asarray(lever, float), alone[:3, :3])
    met = measured(kind)[:, :6]
    told = np.concatenate([alone, met if len(met) else np.concatenate([force, moment])[None]])
    return told[np.any(told != 0.0, axis=1)]


def units(patch, turn, about):
    """Six `topo` loads on the voxels `patch`: a newton along each way of the drawing's frame, a newton millimetre about each, `turn` its turn to the
    bed's and `about` the point they act at there, mm."""
    import numpy as np
    none = np.zeros(3)
    return [[(patch, turn @ way, none, about)] for way in np.eye(3)] + [[(patch, none, turn @ way, about)] for way in np.eye(3)]
