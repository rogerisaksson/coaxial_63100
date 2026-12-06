"""A shaped prism drawn smooth: its layers' outlines stacked as watertight prisms on its bed.

    tris = topo_outline.outlined(solid, h)          # as `topo.faced` draws a prism up its bed
"""


def outlined(solid, h, fine=4, blur=0.6):
    """(n, 3, 3) mm in the bed's frame: a `solid` [across, up, deep] of `h`-mm voxels drawn as the prisms it
    stacks, smooth and watertight: outward-wound side walls, bottom bed cap (n_y = -1) and top cap (n_y = +1)."""
    import contourpy
    import numpy as np
    from scipy import ndimage
    from scipy.spatial import Delaunay
    layers, out, k = solid.transpose(1, 0, 2), [], 0
    while k < len(layers):
        j = k + 1
        while j < len(layers) and np.array_equal(layers[j], layers[k]):
            j += 1
        if layers[k].any():
            field = ndimage.gaussian_filter(np.kron(np.pad(layers[k], 2).astype(float), np.ones((fine, fine))),
                                            blur * fine)
            across, deep = ((np.arange(n) + 0.5) / fine - 2.0 for n in field.shape)
            rings = []
            for line in contourpy.contour_generator(x=deep, y=across, z=field).lines(0.5):
                pts = h * np.asarray(line, float)
                ring = pts[:-1] if len(pts) > 3 and np.linalg.norm(pts[0] - pts[-1]) < 1e-6 else pts
                if len(ring) >= 3:
                    rings.append(ring)
            z0, z1 = k * h, j * h
            for ring in rings:                           # (deep, across) mm, field > 0.5 on the left
                for i in range(len(ring)):
                    (d0, a0), (d1, a1) = ring[i], ring[(i + 1) % len(ring)]
                    out += [((a0, z0, d0), (a1, z0, d1), (a1, z1, d1)), ((a0, z0, d0), (a1, z1, d1), (a0, z1, d0))]
            points = np.concatenate(rings)
            simplices = Delaunay(points).simplices
            middle = points[simplices].mean(axis=1) / h * fine + 2.0 * fine - 0.5
            inside = ndimage.map_coordinates(field, [middle[:, 1], middle[:, 0]], order=1) > 0.5
            for s in simplices[inside]:
                d, a = points[s].T
                ccw = (d[1] - d[0]) * (a[2] - a[0]) - (a[1] - a[0]) * (d[2] - d[0]) > 0.0
                top_order = (0, 1, 2) if ccw else (0, 2, 1)
                out.append(tuple((a[i], z0, d[i]) for i in reversed(top_order)))
                out.append(tuple((a[i], z1, d[i]) for i in top_order))
        k = j
    return np.array(out, float).reshape(-1, 3, 3)
