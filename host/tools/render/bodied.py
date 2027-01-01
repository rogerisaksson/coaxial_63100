"""A print's own solid as closed faces: its strength is read on them, not on its drawn shells.

    faces = bodied.faces('trunk yoke')           # (n, 3, 3) m, the drawing's frame: its one solid's, refused where they close none
    faults = bodied.loose(names)                 # [(print, why)]: those that are no one closed solid, asked before anything is read

These faces are the empty print's, whose strength means nothing unless the drives sit clamped in it: whoever fills them for the elements mounts the
drives in the bores as well (`topo.housed`, `fe_rooms.housings`).

A print is drawn of shells laid in each other and goes to the printer as the one solid `softened.whole` fuses of them, its wells and holes
cut. The elements read the pile once: where one shell of it lacked a face, what fills it from outside ran in and left a crust a voxel thick,
passed on as sound. Now they read the solid, and only once its faces close one body (`mesh_checked.surface`), a honeycomb fused in it like the
rest: laid beside it, what stood in both was weighed twice, a tenth of a guard. The faces are the kernel's own triangles, none welded to
another, none turned, none let go: a solid whose faces do not close as they are told, or hold one of no area, has a fault in its form - an edge
of a few thousandths where two parts all but meet -, and is put right there or not read.
"""
import inspect


def faces(name):
    """(n, 3, 3) m: the print `name`'s solid's faces, its drawing's frame, closed, or refused by name; kept a build by what it is drawn of, what is cut
    from that - a hole goes with the hose that comes to it, and was found again where it had stood - and what fuses it."""
    import numpy as np
    from tools.render import bored, cad, mesh_checked, primitives, prints, roomed, softened
    primitives.remember()                                # before anything is drawn: each shell's solid is found by what it was told of

    def make():
        return {'tris': 1e-3 * mesh_checked.surface(1e3 * cad.told(softened.whole(name)), 'the ' + name)}
    drawn = np.array([tri for tri, _c in prints.piece(name)[0]], float)
    holes = [np.round(cad.told(tool), 6).tobytes() for tool in bored.tools(name)]
    key = roomed.digest(drawn.tobytes(), *holes, *(inspect.getsource(module) for module in (bored, softened)), inspect.getsource(make))
    return roomed.kept(name, key, make, folder='prints')['tris']


def loose(names):
    """[(print, why)] of `names`: those whose solid is not one closed body as the kernel tells it. No element is laid on any print while one of those
    asked for is among them: they are put right first, all of them, and then read."""
    from machine.errors import MachineError
    out = []
    for name in names:
        try:
            faces(name)
        except MachineError as why:
            out.append((name, str(why)))
    return out
