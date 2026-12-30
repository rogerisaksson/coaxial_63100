"""Thin shells and beams by finite elements: plates, skins and tubes in one frame.

    frame = shells.Frame(points)                              # nodes (n, 3), m, six ways to move each
    frame.shell(triangles, thick, (E, G, nu))                 # flat triangles, a plate's bending and its own plane
    frame.beam(pairs, tubes.section, (E, G))                  # straight beams between nodes, (I, J, A)
    frame.weighs(nodes, kg)                                   # point masses, besides the shells' and the beams' own
    moved = frame.freely({node: six})                         # its nodes' moves under loads with nothing holding it
    hz, shapes = frame.modes(6)                               # its first bending and twisting modes, free
    mpa = frame.stress(moved)                                 # each triangle's von Mises stress on its worse face

A plate's triangle is Batoz's discrete Kirchhoff one - no shear, its slopes held along its sides, right for a thin plate where a
solid's brick locks -, its plane's a constant strain's, its turn about its own normal held by a small share of its stiffness.
A frame in the air is held by nothing: its loads are put against its own mass's being hurried on (inertia relief), so what
is left bends and twists it alone.
"""
from typing import Any

import numpy as np

from machine.errors import MachineError
from tools.dev import background
from tools.render import mesh_checked

#: The turn about a triangle's normal, that its own plane has no stiffness for, is held by this share of G t A.
DRILLED = 1e-3
#: A triangle's ways to move, six a corner: those in its own plane, those across it, its turns about its own normal.
IN_PLANE, ACROSS, ABOUT = [0, 1, 6, 7, 12, 13], [2, 3, 4, 8, 9, 10, 14, 15, 16], [5, 11, 17]
#: A beam that leans less off the upright than this cosine takes its own axes off x, not off y.
UPRIGHT = 0.9
#: The frame's own swings are sought from this rate under none, Hz: beside its six moves as one body, which have none.
SOUGHT_HZ = 5.0
#: The most nodes a frame may have, and the most memory a process that solves one may hold, GB: a craft's 5 300 nodes take 0.6.
MOST_NODES, MOST_GB = 20_000, 4.0


def _side(p, a, b):
    """(x, y, long squared) from corner `b` to corner `a` of flat triangles `p` (n, 3, 2)."""
    d = p[:, a] - p[:, b]
    return d[:, 0], d[:, 1], (d * d).sum(1)


def bent(p, stiff):
    """(k (n, 9, 9), B at the middles (n, 3, 9)): Batoz's triangles `p` (n, 3, 2) of the bending stiffness `stiff` (3, 3), their
    ways a corner its lift, its slope across y and its slope along x turned over. known(form: Batoz's shape functions)."""
    (x23, y23, l23), (x31, y31, l31), (x12, y12, l12) = _side(p, 1, 2), _side(p, 2, 0), _side(p, 0, 1)
    twice = x31 * y12 - x12 * y31
    (p4, p5, p6), (t4, t5, t6) = ([-6.0 * x / h for x, h in ((a, l23), (b, l31), (c, l12))] for a, b, c in ((x23, x31, x12), (y23, y31, y12)))
    q4, q5, q6 = (3.0 * x * y / h for x, y, h in ((x23, y23, l23), (x31, y31, l31), (x12, y12, l12)))
    r4, r5, r6 = (3.0 * y * y / h for y, h in ((y23, l23), (y31, l31), (y12, l12)))
    one = np.ones_like(twice)

    def slopes(s, t):
        """B at the shares (`s`, `t`) of the triangle."""
        u, v = 1.0 - 2.0 * s, 1.0 - 2.0 * t
        hxs = [p6 * u + (p5 - p6) * t, q6 * u - (q5 + q6) * t, (-4.0 + 6.0 * (s + t)) * one + r6 * u - t * (r5 + r6),
               -p6 * u + t * (p4 + p6), q6 * u - t * (q6 - q4), (-2.0 + 6.0 * s) * one + r6 * u + t * (r4 - r6), -t * (p5 + p4), t * (q4 - q5), -t * (r5 - r4)]
        hys = [t6 * u + t * (t5 - t6), one + r6 * u - t * (r5 + r6), -q6 * u + t * (q5 + q6), -t6 * u + t * (t4 + t6), -one + r6 * u + t * (r4 - r6),
               -q6 * u - t * (q4 - q6), -t * (t4 + t5), t * (r4 - r5), -t * (q4 - q5)]
        hxt = [-p5 * v - s * (p6 - p5), q5 * v - s * (q5 + q6), (-4.0 + 6.0 * (s + t)) * one + r5 * v - s * (r5 + r6), s * (p4 + p6), s * (q4 - q6),
               -s * (r6 - r4), p5 * v - s * (p4 + p5), q5 * v + s * (q4 - q5), (-2.0 + 6.0 * t) * one + r5 * v + s * (r4 - r5)]
        hyt = [-t5 * v - s * (t6 - t5), one + r5 * v - s * (r5 + r6), -q5 * v + s * (q5 + q6), s * (t4 + t6), s * (r4 - r6), -s * (q4 - q6),
               t5 * v - s * (t4 + t5), -one + r5 * v + s * (r4 - r5), -q5 * v - s * (q4 - q5)]
        hxs, hys, hxt, hyt = (np.stack(h, 1) for h in (hxs, hys, hxt, hyt))
        a, b, c, d = y31[:, None], y12[:, None], x31[:, None], x12[:, None]
        return np.stack([a * hxs + b * hxt, -c * hys - d * hyt, -c * hxs - d * hxt + a * hys + b * hyt], 1) / twice[:, None, None]
    k = sum(np.einsum('nji,jk,nkl->nil', b, stiff, b) for b in (slopes(0.5, 0.0), slopes(0.5, 0.5), slopes(0.0, 0.5)))
    return k * (twice / 6.0)[:, None, None], slopes(1.0 / 3.0, 1.0 / 3.0)


def drawn(p, stiff):
    """(k (n, 6, 6), B (n, 3, 6)): constant strain triangles `p` (n, 3, 2) of the plane stiffness `stiff` (3, 3)."""
    (x23, y23, _a), (x31, y31, _b), (x12, y12, _c) = _side(p, 1, 2), _side(p, 2, 0), _side(p, 0, 1)
    twice, none = x31 * y12 - x12 * y31, np.zeros(len(p))
    b = np.stack([np.stack([y23, none, y31, none, y12, none], 1), np.stack([none, -x23, none, -x31, none, -x12], 1),
                  np.stack([-x23, y23, -x31, y31, -x12, y12], 1)], 1) / twice[:, None, None]
    return np.einsum('nji,jk,nkl->nil', b, stiff, b) * (0.5 * twice)[:, None, None], b


def _axes(points, triangles):
    """Each triangle's own axes, a row each (n, 3, 3), its last its normal, and its corners in them (n, 3, 2)."""
    a, b, c = (points[triangles[:, k]] for k in range(3))
    x = b - a
    x = x / np.linalg.norm(x, axis=1)[:, None]
    z = np.cross(b - a, c - a)
    z = z / np.linalg.norm(z, axis=1)[:, None]
    turn = np.stack([x, np.cross(z, x), z], 1)
    return turn, np.stack([np.einsum('nij,nj->ni', turn, q - a)[:, :2] for q in (a, b, c)], 1)


def _beamed(long, section, made):
    """The stiffness (n, 12, 12) of straight beams `long` m, `section` (I, J, A), `made` of (E, G)."""
    (i, j, a), (e, g), n = section, made, len(long)
    k, x = np.zeros((n, 12, 12)), long
    for (p, q, sign) in ((0, 6, 1.0), (3, 9, 1.0)):
        v = (e * a if p == 0 else g * j) / x * sign
        k[:, p, p], k[:, q, q], k[:, p, q], k[:, q, p] = v, v, -v, -v
    for w, t, way in ((1, 5, 1.0), (2, 4, -1.0)):
        rows = (w, t, w + 6, t + 6)
        c = e * i / x ** 3
        own = np.array([[12.0 * c, 6.0 * way * c * x, -12.0 * c, 6.0 * way * c * x], [6.0 * way * c * x, 4.0 * c * x * x, -6.0 * way * c * x, 2.0 * c * x * x],
                        [-12.0 * c, -6.0 * way * c * x, 12.0 * c, -6.0 * way * c * x], [6.0 * way * c * x, 2.0 * c * x * x, -6.0 * way * c * x, 4.0 * c * x * x]])
        for r, p in enumerate(rows):
            for s, q in enumerate(rows):
                k[:, p, q] = own[r, s]
    return k
#: Of critical, what each mode loses: a bolted carbon frame's, two parts in a hundred.
DAMPED = 0.02


class Frame:

    """Nodes at `points` (n, 3), m, what ties them and what they weigh."""

    def __init__(self, points):
        self.points = np.asarray(points, float)
        self.mass, self.ties, self.skins, self.rods = np.zeros((len(self.points), 2)), [], [], []

    def _tied(self, ways, k):
        rows, cols = np.repeat(ways, ways.shape[1], 1).ravel(), np.tile(ways, (1, ways.shape[1])).ravel()
        self.ties.append((rows, cols, k.ravel()))

    def shell(self, triangles, thick, made, kg_m3=1550.0):
        """Flat triangles (n, 3) of a skin `thick` m of `made` (E, G, nu), Pa."""
        triangles, (e, g, nu) = np.asarray(triangles, int), made
        plane = np.array([[e, nu * e, 0.0], [nu * e, e, 0.0], [0.0, 0.0, g * (1.0 - nu * nu)]]) / (1.0 - nu * nu)
        turn, flat = _axes(self.points, triangles)
        kb, bb = bent(flat, plane * thick ** 3 / 12.0)
        km, bm = drawn(flat, plane * thick)
        (a, b), (c, d) = (flat[:, 1] - flat[:, 0]).T, (flat[:, 2] - flat[:, 0]).T
        area = 0.5 * np.abs(a * d - b * c)
        k = np.zeros((len(triangles), 3 * 6, 3 * 6))
        k[np.ix_(range(len(k)), IN_PLANE, IN_PLANE)] = km
        k[np.ix_(range(len(k)), ACROSS, ACROSS)] = kb
        slack = np.zeros((len(triangles), 3, k.shape[1]))                                     # a corner's turn about the normal, less what its triangle turns
        slack[:, range(3), ABOUT] = 1.0
        slack[:, :, IN_PLANE[1::2]] -= 0.5 * bm[:, None, 0, 0::2]                      # half of how its move up grows along, less its move along up
        slack[:, :, IN_PLANE[0::2]] += 0.5 * bm[:, None, 1, 1::2]
        k += np.einsum('n,nij,nik->njk', DRILLED * g * thick * area, slack, slack)
        whole = np.zeros_like(k)
        for q in range(6):
            whole[:, 3 * q:3 * q + 3, 3 * q:3 * q + 3] = turn
        self._tied((6 * triangles[:, :, None] + np.arange(6)).reshape(len(k), -1), np.einsum('nji,njk,nkl->nil', whole, k, whole))
        np.add.at(self.mass, triangles.ravel(), np.repeat(np.stack([kg_m3 * thick * area / 3.0, 0.1 * kg_m3 * thick * area * area / 3.0], 1), 3, 0))
        self.skins.append((triangles, whole, bm, bb, plane, thick))

    def beam(self, pairs, section, made, kg_m3=1550.0):
        """Straight beams between the nodes of `pairs` (n, 2), `section` (I, J, A), `made` of (E, G), Pa."""
        pairs = np.asarray(pairs, int)
        d = self.points[pairs[:, 1]] - self.points[pairs[:, 0]]
        long = np.linalg.norm(d, axis=1)
        x = d / long[:, None]
        up = np.where((np.abs(x[:, 1]) < UPRIGHT)[:, None], np.array([0.0, 1.0, 0.0]), np.array([1.0, 0.0, 0.0]))
        z = np.cross(x, up)
        z = z / np.linalg.norm(z, axis=1)[:, None]
        turn, whole = np.stack([x, np.cross(z, x), z], 1), np.zeros((len(pairs), 12, 12))
        for q in range(4):
            whole[:, 3 * q:3 * q + 3, 3 * q:3 * q + 3] = turn
        self._tied((6 * pairs[:, :, None] + np.arange(6)).reshape(len(pairs), 12), np.einsum('nji,njk,nkl->nil', whole, _beamed(long, section, made), whole))
        own = 0.5 * kg_m3 * section[2] * long
        np.add.at(self.mass, pairs.ravel(), np.repeat(np.stack([own, own * long * long / 12.0], 1), 2, 0))
        self.rods.append((pairs, 2.0 * (section[2] / np.pi) ** 0.5))

    def weighs(self, nodes, kg, about=0.0):
        """`kg` more at each of `nodes`, `about` kg m^2 of it about each axis."""
        np.add.at(self.mass, np.asarray(nodes, int), (kg, about))

    def laid(self):
        """(its stiffness, its lumped masses a way), once its mesh is one sound frame (`mesh_checked.frame`)."""
        from scipy.sparse import coo_matrix
        mesh_checked.frame(self.points, [skin[0] for skin in self.skins], [pairs for pairs, _across in self.rods])
        rows, cols, values = (np.concatenate([t[k] for t in self.ties]) for k in range(3))
        n = 6 * len(self.points)
        return coo_matrix((values, (rows, cols)), shape=(n, n)).tocsc(), np.repeat(self.mass, 3, 1).reshape(-1) + 1e-12

    def _factored(self, matrix):
        """The factors of a `matrix` of its unknowns, symmetric and none of its own moves free: ordered as one, a fourth of the numbers and a third of the time its columns' own
        order takes. No more than MOST_GB is asked for it, and a frame of more nodes than MOST_NODES is refused: what one takes grows faster than its nodes."""
        from scipy.sparse.linalg import splu
        if len(self.points) > MOST_NODES:
            raise MachineError('refused: a frame of %d nodes, %d at the most: is its mesh as coarse as meant?' % (len(self.points), MOST_NODES))
        background.capped(MOST_GB)
        return splu(matrix.tocsc(), permc_spec='MMD_AT_PLUS_A', diag_pivot_thresh=0.0, options={'SymmetricMode': True})

    def six_moves(self):
        """The six moves of the frame as one stiff body (6n, 6): three along, three about its middle."""
        kg = self.mass[:, 0]
        x, y, z = (self.points - kg @ self.points / kg.sum()).T
        out, none = np.tile(np.eye(6), (len(kg), 1, 1)), np.zeros(len(kg))
        out[:, :3, 3:] = np.stack([none, z, -y, -z, none, x, y, -x, none], 1).reshape(-1, 3, 3)
        return out.reshape(-1, 6)

    def freely(self, loads):
        """The moves (n, 6) of its nodes under `loads` {node: six forces and moments}, hurried on by what of them is left over:
        what bends it and twists it alone, its own moves as one body taken out; (n, 6, k) of k loads at once, (6, k) a node."""
        from scipy.sparse import diags
        stiff, mass = self.laid()
        many = np.shape(next(iter(loads.values())))[1:]
        f, whole = np.zeros((len(mass), *(many or (1,)))), self.six_moves()
        for node, six in loads.items():
            f[6 * node:6 * node + 6] += np.reshape(six, (6, -1))
        heavy = mass[:, None] * whole
        own = whole.T @ heavy
        f -= heavy @ np.linalg.solve(own, whole.T @ f)
        held, one = np.zeros(len(mass)), 6 * int(self.mass[:, 0].argmax())
        held[one:one + 6] = stiff.diagonal()[one:one + 6]                          # one node held: its loads in balance, it holds nothing
        moved = self._factored(stiff + diags(held)).solve(f)
        return (moved - whole @ np.linalg.solve(own, heavy.T @ moved)).reshape(-1, 6, *many)

    def modes(self, many):
        """(hertz, shapes (n, 6, many)): its first `many` own swings, free, its six moves as one body left out."""
        from scipy.sparse import diags
        from scipy.sparse.linalg import LinearOperator, eigsh
        stiff, mass = self.laid()
        heavy, about = diags(mass).tocsc(), -(2.0 * np.pi * SOUGHT_HZ) ** 2
        solver: Any = LinearOperator
        back = solver(stiff.shape, matvec=self._factored(stiff - about * heavy).solve, dtype=float)
        squares, shapes = eigsh(stiff, k=many + 6, M=heavy, sigma=about, which='LM', OPinv=back)
        order = np.argsort(squares)[6:]
        return np.sqrt(np.maximum(squares[order], 0.0)) / (2.0 * np.pi), shapes[:, order].reshape(-1, 6, many)

    def skinned(self, shapes):
        """How much each mode of `shapes` (n, 6, many) moves the skins along their own normals, squared and over their faces: a beam's
        by what it shows to the side it swings to. m^2 a kg of a mass-normalised shape: what a skin radiates by."""
        out = np.zeros(shapes.shape[2])
        for triangles, whole, *_rest in self.skins:
            normal = whole[:, 2, :3]
            a, b, c = (self.points[triangles[:, k]] for k in range(3))
            area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
            u = np.einsum('nj,nqjm->nqm', normal, shapes[triangles][:, :, :3])                    # its corners' own normal moves
            out += np.einsum('n,nm->m', area / 12.0, (u * u).sum(1) + u.sum(1) ** 2)              # squared, over its face
        for pairs, across in self.rods:
            a, b = self.points[pairs[:, 0]], self.points[pairs[:, 1]]
            long = np.linalg.norm(b - a, axis=1)
            way = ((b - a) / long[:, None])[:, None, :, None]
            u = shapes[pairs][:, :, :3]
            u = u - (u * way).sum(2, keepdims=True) * way                                       # what goes across it
            out += np.einsum('n,nm->m', across * long / 6.0, (u * u).sum((1, 2)) + (u.sum(1) ** 2).sum(1))
        return out

    def stress(self, moved):
        """[each skin's triangles' von Mises stress on its worse face, Pa] under the moves `moved` (`freely`)."""
        out = []
        for triangles, whole, bm, bb, plane, thick in self.skins:
            u = np.einsum('nij,nj->ni', whole, moved[triangles].reshape(len(triangles), -1))
            flat = np.einsum('ij,njk,nk->ni', plane, bm, u[:, IN_PLANE])
            curl = np.einsum('ij,njk,nk->ni', plane, bb, u[:, ACROSS]) * 0.5 * thick
            faces = [(s[:, 0] ** 2 - s[:, 0] * s[:, 1] + s[:, 1] ** 2 + 3.0 * s[:, 2] ** 2) ** 0.5 for s in (flat + curl, flat - curl)]
            out.append(np.maximum(*faces))
        return out


def reduced(frame, hubs, many=24, damping=DAMPED):
    """The rows a craft keeps of its `frame` (`Frame`) at its `hubs` (node numbers): {'hz' and 'damping' a mode,
    'shapes' (6 n, many) a mode's move and turn at each hub, mass-normalised, 'skin' the shells' normal move squared over their
    faces a mode, m^2/kg, 'give' (6 n, 6 n) each hub's whole move and turn a unit of each hub's load}."""
    hz, shapes = frame.modes(many)
    at = np.concatenate([shapes[h] for h in hubs])
    give = frame.freely(dict(zip(hubs, np.eye(len(at)).reshape(len(hubs), 6, -1))))[list(hubs)].reshape(len(at), -1)
    return {'hz': hz, 'damping': np.full(len(hz), damping), 'shapes': at, 'skin': frame.skinned(shapes), 'give': 0.5 * (give + give.T)}
