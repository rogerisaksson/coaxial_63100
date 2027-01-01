"""Every sharp edge of a print taken off on its CAD solid: hollow and upright ones round.

    edges = blunted.sharp(shape, up)             # {'hollow', 'upright', 'out': [edge]}: where one face turns off the other by more than SHARP
    shape = blunted.blunt(shape, up)             # the same solid with as many of them gone as the kernel takes soundly
    told = blunted.left(shape, up)               # {'hollow', 'upright', 'out': mm} still sharp

A hollow corner under 120 degrees is where a crack starts and where the nozzle leaves a scar, an outstanding one is where a layer curls and a hand is
cut. Where one face of an edge turns off the other by 60 degrees or less, the plastic there and the air by it are both 120 degrees wide or more: a
chamfer of 45 degrees makes two such edges of a square one, a round none. An outstanding edge that goes up through the layers is rounded, for the nozzle
turns there in every one of them, and first, so that the chamfer round a layer's rim runs on round the corner. The kernel is asked for all of a kind at once and, where it refuses, for each half
of them, down to the single edge; and an answer is taken only while it is one valid solid whose faces close (`mesh_checked.surface`) and whose room
went the right way. Nothing is mended: what the kernel does not take stays sharp and is told. The cells of a honeycomb are left (`chamfered`).
"""
import math
from typing import Any

#: How far one face may turn off the other at an edge that is not sharp, rad; along an edge, where that is asked, shares; the least edge asked, mm.
SHARP, ASKED, LEAST_MM = math.radians(60.5), (0.2, 0.5, 0.8), 0.05
#: What is done with each kind, in turn: a round or a chamfer, mm, the widest first - a drive's own edge, chamfered as much, seats in a hollow corner -; how
#: straight up the layers an edge goes to be upright, the cosine.
KINDS: dict[str, tuple[str, tuple[float, ...]]] = {'hollow': ('round', (1.0, 0.6)), 'upright': ('round', (1.5, 1.0, 0.6)), 'out': ('chamfer', (1.0, 0.6, 0.4))}
UPRIGHT = 0.95
#: How near a place along it an edge's middle lies to be the edge that was there before the last step, mm; the most of a solid's room a step may change.
SAME_MM, MOST = 0.05, 0.05


def _turned(edge, faces):
    """How far one of `faces` turns off the other along `edge`, rad, at the middling one of ASKED; None where the kernel tells no normal there."""
    import numpy as np
    out = []
    try:
        for t in ASKED:
            at = edge.positionAt(t)
            one, other = (np.array(face.normalAt(at).toTuple()) for face in faces)
            out.append(math.acos(max(-1.0, min(1.0, float(one @ other)))))
    except Exception:                                    # an edge of nought, or none of its own faces' there
        return None
    return float(np.median(out))


def _kind(within, edge, faces, up):
    """Which of KINDS `edge` is of the solid `within` tells of (`softened.asker`)."""
    import numpy as np
    from tools.render import softened
    if softened.way_in(within, edge, faces) > 0.0:
        return 'hollow'
    return 'upright' if abs(float(np.array(edge.tangentAt(0.5).toTuple()) @ up)) > UPRIGHT else 'out'


def sharp(shape, up, past=SHARP) -> dict[str, list[Any]]:
    """{a kind of KINDS: [edges]} of the CadQuery `shape`, printed along `up`: those the piece's two faces turn off each other at by more than `past`, rad."""
    from tools.render import chamfered, softened
    net, within, out = chamfered.netted(shape, up), softened.asker(shape), {kind: [] for kind in KINDS}
    for edge, faces in softened.faces_at(shape):
        turn = None if edge.hashCode() in net or edge.Length() < LEAST_MM else _turned(edge, faces)
        if turn is not None and turn > past:
            out[_kind(within, edge, faces, up)].append(edge)
    return out


def left(shape, up):
    """{a kind of KINDS: how many mm of it are still sharp}."""
    return {kind: sum(edge.Length() for edge in edges) for kind, edges in sharp(shape, up).items()}


def _taken(shape, edges, kind, size):
    """The solid the kernel makes of `shape` with `edges` rounded or chamfered `size` mm; None where it makes none, or no sound one."""
    import cadquery as cq
    from tools.render import cad, mesh_checked
    kernel = cad.kernel('BRepFilletAPI')
    maker = (kernel.BRepFilletAPI_MakeFillet if KINDS[kind][0] == 'round' else kernel.BRepFilletAPI_MakeChamfer)(shape.wrapped)
    try:
        for edge in edges:
            maker.Add(size, edge.wrapped)
        solids = cq.Shape.cast(maker.Shape()).Solids()
        more = (solids[0].Volume() - shape.Volume()) * (1.0 if kind == 'hollow' else -1.0)
        if len(solids) != 1 or not solids[0].isValid() or not 0.0 < more < MOST * shape.Volume():
            return None
        mesh_checked.surface(cad.told(solids[0]), 'the blunted print')
    except Exception:                                    # the kernel's faults share no class of their own; any of them is no sound solid
        return None
    return solids[0]


def _found(shape, places):
    """The edges of `shape` whose middles lie at `places` [(x, y, z)] mm: a step leaves those it does not touch where they were, under new names."""
    import numpy as np
    edges = shape.Edges()
    middles, out = np.array([edge.Center().toTuple() for edge in edges]), []
    for place in places:
        off = np.linalg.norm(middles - place, axis=1)
        if off.min() < SAME_MM:
            out.append(edges[int(np.argmin(off))])
    return out


def worked(shape, kind, up, only=None, sizes=None, *, past=SHARP):
    """`shape` with its edges of a `kind` taken off that are sharper than `past`, those of them that `only` holds: all at once, else by halves, each by the widest of its `sizes` the kernel takes."""
    places = [edge.Center().toTuple() for edge in sharp(shape, up, past)[kind] if only is None or only(edge)]
    for size in sizes or KINDS[kind][1]:
        runs, places = [places] if places else [], []
        while runs:                                      # each run is parted in two or is done with: no more turns than twice its edges
            run = runs.pop()
            edges = _found(shape, run)
            got = _taken(shape, edges, kind, size) if edges else shape
            if got is not None:
                shape = got
            elif len(run) > 1:
                runs += [run[:len(run) // 2], run[len(run) // 2:]]
            else:
                places += run
    return shape


def blunt(shape, up, only=None):
    """The one CadQuery solid `shape`, printed along `up`, with its hollow corners and its upright edges rounded and its others chamfered as far as the kernel
    does it: all of them, or those `only` holds, a part of a print before it is joined to the rest."""
    for kind in KINDS:
        shape = worked(shape, kind, up, only)
    return shape
