"""A shaped prism drawn smooth: its layers' outlines extruded up its bed as one CAD solid.

    tris = topo_outline.outlined(solid, h)          # as `topo.faced` draws a prism up its bed

Each run of like layers is its smoothed outlines' face - a hole in the ring round it - stood from the run's floor
to its roof, the runs fused in one boolean (CadQuery, kept as `primitives` keeps its own).
"""


def _rings(layer, h, fine, blur):
    """The outline of a `layer` of the bed as its rings, mm, its cells `h`: a field `fine` times finer, blurred, at half."""
    import contourpy
    import numpy as np
    from scipy import ndimage
    field = ndimage.gaussian_filter(np.kron(np.pad(layer, 2).astype(float), np.ones((fine, fine))), blur * fine)
    across, deep = ((np.arange(n) + 0.5) / fine - 2.0 for n in field.shape)
    rings = []
    for line in contourpy.contour_generator(x=deep, y=across, z=field).lines(0.5):
        pts = h * np.asarray(line, float)
        ring = pts[:-1] if len(pts) > 3 and np.linalg.norm(pts[0] - pts[-1]) < 1e-6 else pts
        if len(ring) >= 3:
            rings.append(ring)
    return rings


def runs(solid, h, fine=4, blur=0.6):
    """[(z0, z1, rings [(k, 2) (deep, across) mm, the solid on their left])]: each run of like layers up the bed with
    its outlines, a smoothed field's at half."""
    import numpy as np
    layers, out, k = solid.transpose(1, 0, 2), [], 0
    while k < len(layers):
        j = k + 1
        while j < len(layers) and np.array_equal(layers[j], layers[k]):
            j += 1
        if layers[k].any():
            out.append((k * h, j * h, _rings(layers[k], h, fine, blur)))
        k = j
    return out


def _inside(point, ring):
    """Whether `point` (2,) lies in the closed `ring` (k, 2), even-odd."""
    import numpy as np
    x, y = point
    a, b = ring, np.roll(ring, -1, axis=0)
    cross = (a[:, 1] > y) != (b[:, 1] > y)
    at = a[:, 0] + (y - a[:, 1]) * (b[:, 0] - a[:, 0]) / np.where(cross, b[:, 1] - a[:, 1], 1.0)
    return bool(np.count_nonzero(cross & (x < at)) % 2)


def _cad(runs):
    """(n, 3, 3) mm: the runs' faces - each outline that is no hole with the holes nested straight in it - stood up
    the bed and fused once."""
    import numpy as np
    from tools.render import primitives
    key = [(round(z0, 9), round(z1, 9), b''.join(np.round(r, 9).tobytes() for r in rings)) for z0, z1, rings in runs]

    def make():
        import cadquery as cq
        bodies = []
        for z0, z1, rings in runs:
            depth = [sum(_inside(r[0], q) for j, q in enumerate(rings) if j != i) for i, r in enumerate(rings)]

            def wire(ring, z0=z0):                       # (deep, across) mm laid at the run's floor: (across, up, deep)
                return cq.Wire.makePolygon([cq.Vector(a, z0, d) for d, a in ring], close=True)
            for i, ring in enumerate(rings):
                if depth[i] % 2:
                    continue
                holes = [q for j, q in enumerate(rings) if depth[j] == depth[i] + 1 and _inside(q[0], ring)]
                face = cq.Face.makeFromWires(wire(ring), [wire(q) for q in holes])
                bodies.append(cq.Solid.extrudeLinear(face, cq.Vector(0.0, z1 - z0, 0.0)))
        return bodies[0].fuse(*bodies[1:]).clean() if len(bodies) > 1 else bodies[0]
    tris = primitives.kept('outlined', make, *key)
    return 1e3 * tris


def outlined(solid, h, fine=4, blur=0.6):
    """(n, 3, 3) mm in the bed's frame: a `solid` [across, up, deep] of `h`-mm voxels drawn as the prisms it
    stacks, smooth and watertight: a CAD solid (`_cad`)."""
    import numpy as np
    found = runs(solid, h, fine, blur)
    return _cad(found) if found else np.zeros((0, 3, 3))
