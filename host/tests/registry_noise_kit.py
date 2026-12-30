"""A look's depth noise told on its map's level tops, its covers less it (test_registry's)."""
import numpy as np

#: The table's top seen: its height, its footprint (x, z) low and high, m; the eye's place; its eyes' fv B, px m; the
#: disparity noise laid on its looks, px; its looks; a look's points across the top each way.
TOP_Y, TOP_LO, TOP_HI, EYE = 0.75, (1.0, 1.0), (2.0, 2.0), (0.0, 1.45, 0.0)
FVB, NOISE_PX, LOOKS, ACROSS = 26.6, 0.12, 4, 60


def _look(rng):
    """(points (n, 3), colours (n, 3)) of one look at the table's top, each point's range off by the disparity noise."""
    gx, gz = np.meshgrid(np.linspace(TOP_LO[0], TOP_HI[0], ACROSS), np.linspace(TOP_LO[1], TOP_HI[1], ACROSS))
    true = np.column_stack([gx.ravel(), np.full(gx.size, TOP_Y), gz.ravel()])
    eye = np.asarray(EYE)
    away = true - eye
    r = np.linalg.norm(away, axis=1)
    off = rng.normal(0.0, 1.0, len(r)) * NOISE_PX * r * r / FVB
    pts = eye + away * ((r + off) / r)[:, None]
    return pts, np.tile(np.array([180, 140, 90], np.uint8), (len(pts), 1))


def test_a_looks_depth_noise_told_on_its_tops(report, _c=None):
    """Looks of a table's top whose points' ranges are off by a disparity noise: the first look tells none (no top yet,
    none taken out of its points), the last the noise laid within a tenth, told in C as in numpy (`noise.told`,
    `noise.told_twin`) to the bit; a top's cover less its noise no wider than its points'; the points' noise summed in C
    as in numpy (`vision.voxel_add`, `voxels_twin.add_twin`) to the bit."""
    from machine.eyes import ground, noise, voxels, voxels_twin
    from tools.cores import vision_noise
    rng = np.random.default_rng(63100)
    pal = {'wood': (180, 140, 90), 'wall': (210, 210, 210)}
    chart, bare = voxels.Map(pal), voxels.Map(pal)
    told, twins = [], []
    for _ in range(LOOKS):
        pts, rgb = _look(rng)
        sd = noise.told(chart, pts, np.asarray(EYE), FVB)
        told.append(sd)
        top, at = chart.tops(), (voxels.X_M[0], voxels.FLOOR_M, voxels.Z_M[0])
        twins.append((vision_noise.told(chart, pts, np.asarray(EYE), FVB, top, hits_min=voxels.HITS, mad=ground.MAD,
                                        origin=at), noise.told_twin(chart, pts, np.asarray(EYE), FVB, top)))
        chart.add(pts, rgb, np.asarray(EYE), (sd, FVB))
        bare.add(pts, rgb, np.asarray(EYE), (0.0, FVB))
    report.check("a look of a table's top before its map holds one tells no noise, none taken out of its points",
                 told[0] == 0.0 and not bare.noise.any(), 'told %s' % [round(t, 4) for t in told])
    report.check("its later looks tell the disparity noise laid on them within a tenth",
                 all(abs(t - NOISE_PX) <= 0.1 * NOISE_PX for t in told[2:]), 'told %s px, laid %.2f' % (
                     [round(t, 4) for t in told], NOISE_PX))
    report.check("its noise told in C as in numpy, bit for bit",
                 all(c is not None and c.hex() == t.hex() == s.hex() for (c, t), s in zip(twins, told)) and any(told),
                 'C %s, numpy %s' % ([c and c.hex() for c, _t in twins[1:]], [t.hex() for _c, t in twins[1:]]))
    tops_c, tops_b = [t for t in chart.things()[0] if t[5] == 1.0], [t for t in bare.things()[0] if t[5] == 1.0]
    wide = lambda ts: max((float(np.prod(np.asarray(t[2])[[0, 2]])) for t in ts), default=0.0)
    report.check("the top's cover less its points' noise no wider than its points' own, the top told",
                 bool(tops_c) and wide(tops_c) <= wide(tops_b), 'half areas %.4f against %.4f m^2' % (
                     wide(tops_c), wide(tops_b)))
    m_c, m_py, flats = voxels.Map(pal), voxels.Map(pal), []
    for _ in range(LOOKS):
        pts, rgb = _look(rng)
        flats.append((m_c.add(pts, rgb, np.asarray(EYE), (NOISE_PX, FVB)),
                      voxels_twin.add_twin(m_py, pts, rgb, np.asarray(EYE), (NOISE_PX, FVB))))
    report.check("its points' noise summed in C as in numpy, bit for bit",
                 all(np.array_equal(f_c, f_py) for f_c, f_py in flats)
                 and np.array_equal(m_c.noise.view(np.uint64), m_py.noise.view(np.uint64))
                 and np.array_equal(m_c.moments.view(np.uint64), m_py.moments.view(np.uint64)) and bool(m_c.noise.any()),
                 'noise summed %.3e m^2' % float(m_c.noise.sum()))


#: A block seen: its low and high corners (x, y, z), m; its faces' points each way.
BLOCK_LO, BLOCK_HI, FACE = (1.6, 0.0, 0.6), (2.4, 0.7, 1.4), 36


def _block(rng):
    """(points (n, 3), colours (n, 3)) of one look at the block's near faces and its top, each point's range off by the
    disparity noise."""
    lo, hi = np.asarray(BLOCK_LO), np.asarray(BLOCK_HI)
    u, v = np.meshgrid(np.linspace(0.0, 1.0, FACE), np.linspace(0.0, 1.0, FACE))
    u, v = u.ravel(), v.ravel()
    faces = [np.column_stack([np.full(u.size, lo[0]), lo[1] + u * (hi[1] - lo[1]), lo[2] + v * (hi[2] - lo[2])]),
             np.column_stack([lo[0] + u * (hi[0] - lo[0]), lo[1] + v * (hi[1] - lo[1]), np.full(u.size, lo[2])]),
             np.column_stack([lo[0] + u * (hi[0] - lo[0]), np.full(u.size, hi[1]), lo[2] + v * (hi[2] - lo[2])])]
    true, eye = np.concatenate(faces), np.asarray(EYE)
    away = true - eye
    r = np.linalg.norm(away, axis=1)
    pts = eye + away * ((r + rng.normal(0.0, 1.0, len(r)) * NOISE_PX * r * r / FVB) / r)[:, None]
    return pts, np.tile(np.array([180, 140, 90], np.uint8), (len(pts), 1))


def test_covers_joined_and_reached_in_c_as_in_numpy(report, _c=None):
    """Looks at a block's faces and its top: its voxels' covers joined where they meet (`covers.met`, a structure's
    voxels and random parts of them) and each layer's tops' reach a cell round (`covers.reach`, the tops and random
    cells) in C as in numpy (`met_twin`, `reach_twin`), to the bit."""
    from machine.eyes import covers, voxels
    from tools.cores import vision_covers
    rng = np.random.default_rng(63102)
    chart = voxels.Map({'wood': (180, 140, 90), 'wall': (210, 210, 210)})
    for _ in range(LOOKS):
        pts, rgb = _block(rng)
        chart.add(pts, rgb, np.asarray(EYE), (NOISE_PX, FVB))
    at, occ = (voxels.X_M[0], voxels.FLOOR_M, voxels.Z_M[0]), chart.occupied()
    top = chart.tops()
    met, groups = [], 0
    for share in (1.0, 0.8, 0.5):
        on = occ & ~top & (rng.random(occ.shape) < share)
        c = vision_covers.met(on, chart.moments, chart.noise, at, chart.voxel, voxels._AROUND, covers.MEETS)
        t = covers.met_twin(on, chart.moments, chart.noise, at, chart.voxel, voxels._AROUND)
        met.append(c is not None and len(c) == len(t) and all(
            len(a) == len(b) and all(np.array_equal(x, y) and x.dtype == y.dtype for x, y in zip(a, b))
            for a, b in zip(c, t)))
        groups += len(t)
    reached, cells_n = [], 0
    for j in range(chart.ny):
        for cells in (top[:, j, :], rng.random(top[:, j, :].shape) < 0.05):
            c = vision_covers.reach(cells, j, chart.moments, chart.noise, at, chart.voxel, covers.MEETS)
            t = covers.reach_twin(cells, j, chart.moments, chart.noise, at, chart.voxel)
            reached.append(c is not None and np.array_equal(c, t))
            cells_n += int(t.sum())
    report.check("a block's voxels' covers joined in C as in numpy, bit for bit", all(met) and groups > 0,
                 '%d groups over %d sets, %s' % (groups, len(met), met))
    report.check("each layer's tops' reach in C as in numpy, bit for bit", all(reached) and cells_n > 0,
                 '%d cells over %d layers, %d apart' % (cells_n, len(reached), reached.count(False)))


ROSTER = (test_a_looks_depth_noise_told_on_its_tops, test_covers_joined_and_reached_in_c_as_in_numpy)
