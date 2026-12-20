"""The face round's readers on pictures and rays laid here: diffs, rules, camera, cells, frames."""


def test_the_face_round_reads_what_it_is_shown(report):
    """face_diffs, face_eyes, face_gaps' midline and face_rules on pictures and footprints laid here."""
    import numpy as np
    from tools.render import face_diffs, face_eyes, face_gaps, face_rules
    ref = np.full((60, 80, 3), 230.0)
    ours = ref.copy()
    ref[20:40, 20:50], ours[20:40, 23:53] = 30.0, 30.0
    _overlaid, seen = face_diffs.overlay(ref, ours)
    report.check('a dark block moved 3 px: edges only in each picture, and edges in both',
                 seen['edges_only_ref'] > 0 and seen['edges_only_ours'] > 0 and seen['edges_both'] > 0, seen)
    yy, xx = np.mgrid[:150, :200]
    lum = np.full((150, 200), 220.0)
    lum[((xx - 100) / 70.0) ** 2 + ((yy - 75) / 30.0) ** 2 < 1.0] = 30.0
    lum[5:75, 96:104] = 30.0
    ys, xs = np.nonzero(face_eyes.opening(lum, (0, 200, 0, 150)))
    w, h = (np.ptp(xs) + 1) / face_eyes.UP, (np.ptp(ys) + 1) / face_eyes.UP
    report.check('an eye opening traced, the seam groove reaching into it from above cut off: 140 x 60 px',
                 abs(w - 140.0) < 3.0 and abs(h - 60.0) < 3.0, (w, h))
    a, b = np.zeros((80, 120), bool), np.zeros((80, 120), bool)
    a[10:70, 10:50], b[10:70, 70:110] = True, True
    _q, width, *_normals = face_gaps.midline(face_gaps.sdf(a), face_gaps.sdf(b))
    report.check('two footprints 10 px apart: the gap 10 px wide along the line midway, wider only past their ends',
                 len(width) > 5 and abs(float(np.median(width)) - 10.0) < 0.6 and abs(float(width.min()) - 10.0) < 0.6,
                 (len(width), np.round(np.sort(width), 2)))
    verdicts = {r[0]: r[-1] for r in face_rules.evaluate({'gaps': {'seams': {'icheek_L|mouth': {'offset_mm': [-1.6, -1.1, 0.1]}}},
                                                           'seams': {'front_worst': 0.1}, 'eyes': {'min_iou': 0.5}})}
    report.check('the rules judge what a round measured (a seam\'s median by its index) and leave the rest unjudged',
                 verdicts['seam_black'] == 'PASS' and verdicts['eyes_overlap'] == 'FAIL' and verdicts['mouth_inset'] == 'PASS'
                 and verdicts['seam_black_persp'] == 'n/a' and verdicts['no_crossings'] == 'n/a', verdicts)
    from tools.render import face_camera as fcam
    pts = {'pair0R': (-12.4, 157.9, 66.1), 'pair0L': (12.4, 157.9, 66.1), 'pair1R': (-15.3, 198.7, 55.1),
           'pair1L': (15.3, 198.7, 55.1), 'lensR': (-24.9, 139.5, 40.3), 'lensL': (24.9, 139.5, 40.3), 'keystone': (0.2, 168.7, 66.4)}
    pts.update({f'down{k}': (x, y, z) for k, (x, y, z) in enumerate(((-45.8, 182.9, 30.6), (-47.6, 166.2, 29.9), (-49.9, 153.8, 23.3),
               (-50.8, 124.7, 10.4), (-37.6, 99.7, 26.4), (-24.7, 110.6, 53.7), (-6.7, 115.1, 70.1), (-21.0, 66.1, 39.3), (-7.7, 64.3, 49.0)))})
    pts = {k: np.array(v) for k, v in pts.items()}
    known, eye = fcam.preset(), np.array([0.0, 125.0, 1180.0])
    turn = fcam.rot(np.array([0.06, 0.17, 0.02])) @ np.c_[known['right'], known['up'], known['fwd']]
    known.update(pos=known['pos'] + np.array([160.0, -60.0, 140.0]), right=turn[:, 0], up=turn[:, 1], fwd=turn[:, 2])
    got = fcam.fit({k: ((eye, (p - eye) / np.linalg.norm(p - eye)), fcam.project(known, p)[0]) for k, p in pts.items()}, 40.3)
    miss = max(float(np.abs(fcam.project(got, p) - fcam.project(known, p)).max()) for p in pts.values())
    report.check("a known 3/4 camera solved back from front rays and their 3/4 px alone, no depth given but the lenses': every "
                 'point within 0.05 px',
                 miss < 0.05 and float(np.dot(got['fwd'], known['fwd'])) > np.cos(np.radians(0.05)), (miss, got['turn_deg']))
    from tools.render import face_cells as fcl, face_frames as ffr
    ys, xs = np.mgrid[:44, :66]
    facet = np.where(ys > 30, 2, np.where(xs + 0.4 * ys > 38, 1, 0))
    tone = np.array([150.0, 190.0, 120.0])[facet] + 0.25 * xs * (facet == 0) - 0.3 * ys * (facet == 1) + 0.15 * xs * (facet == 2)
    plate = np.ones(facet.shape, bool)
    xy, tn, centre = fcl.samples(tone + np.random.default_rng(0).normal(0.0, 0.5, tone.shape), plate)
    fits = fcl.fit(xy, tn, ks=(2, 3, 4), starts=4)
    k = fcl.likeliest(fits)
    lab = fcl.cells(facet.shape, centre, fits[k][2])
    own = [float(np.bincount(lab[facet == i]).max()) / float((facet == i).sum()) for i in range(3)]
    seen = fcl.borders(plate, centre, fits[k][2], fits[k][3])
    report.check('three flat facets of a plate, each tilting its own tone, are found as three cells of a power diagram, their borders '
                 'parting the tones as creases',
                 k == 3 and min(own) > 0.97 and fits[3][1] < 0.5 * fits[2][1] and float((seen[:, 2] >= fcl.JUMP).mean()) > 0.9,
                 (k, own, {i: round(f[1], 2) for i, f in fits.items()}))
    lid = np.array([(700.0, 326.0), (700.0, 300.0), (720.0, 400.0)])
    report.check('a border under a stroke the user drew for a soft round or a plain face is no crease, one off it stays, and '
                 'a picture the user drew nothing on keeps all',
                 fcl.soft('persp', lid).tolist() == [True, False, True] and not fcl.soft('front', lid).any()
                 and float(fcl.off(np.array([(3.0, 4.0)]), ((0.0, 0.0), (10.0, 0.0)))[0]) == 4.0, fcl.soft('persp', lid).tolist())
    from scipy.spatial import KDTree

    from tools.render import face_rim as frim
    seam = np.c_[np.linspace(0.0, 40.0, 81), np.zeros(81)]
    over = np.where(seam[:, 0] < 20.0, -2.0, 3.0)        # the neighbour 2 mm under the plate, then 3 mm over it
    band = lambda x, y: frim._band(seam, KDTree(seam), over, x, y)
    report.check('a rim only falls: all of the way down on the seam where the plate stands over its neighbour, none of it '
                 'RIM_MM in, and never a rise where the neighbour stands over the plate',
                 abs(band(5.0, 0.0) + 2.0) < 1e-3 and abs(band(5.0, 0.5 * frim.RIM_MM) + 1.0) < 1e-3 and band(5.0, frim.RIM_MM) == 0.0
                 and band(35.0, 0.0) == 0.0 and max(band(x, 1.0) for x in np.linspace(0.0, 40.0, 41)) <= 0.0, band(5.0, 0.0))
    ring = (np.hypot(xs - 30, ys - 20) < 12) & (np.hypot(xs - 30, ys - 20) > 7)
    slid = ffr.lay(ring, np.roll(np.roll(ring, -5, 0), 7, 1))
    wanted_mm, jac = np.array([1.5, -2.0, 4.0]), {v: ffr.axes(v) for v in ffr.VIEWS}
    wanted = {v: (*(jac[v] @ wanted_mm), 0.0, 1.0) for v in ffr.VIEWS}
    back, left = ffr.move(wanted, jac)
    torn = dict(wanted, persp=(wanted['persp'][0] + 12.0, wanted['persp'][1], 0.0, 1.0))
    report.check('a frame slid 7 px right and 5 up is read so, one move of a frame answering three pictures is solved back, and a '
                 'picture wanting 12 px more leaves the pictures apart',
                 slid[:2] == (7, -5) and slid[3] == 1.0 and slid[2] < 0.3 and float(np.abs(back - wanted_mm).max()) < 1e-6
                 and max(float(np.hypot(*r)) for r in left.values()) < 1e-6
                 and max(float(np.hypot(*r)) for r in ffr.move(torn, jac)[1].values()) > 3.0, (slid, back))

    from tools.render import face_cut as fcut
    run = np.array([(0.0, 0.0), (10.0, 0.4), (20.0, -0.3), (30.0, 0.0), (36.0, 9.0), (42.0, 18.0), (48.0, 27.0)])
    lines = [(0.0, 0.0, 30.0, 0.0), (30.0, 0.0, 48.0, 27.0)]
    first, second = fcut.line(lines, run[0], run[3]), fcut.line(lines, run[3], run[-1])
    report.check('a free edge stepped off its lines parts at its corner into two sides, each side is matched to its own '
                 'line, and the two lines meet at the corner',
                 fcut.sides(run) == [(0, 3), (3, 6)] and first is not None and second is not None
                 and float(np.abs(fcut.meet(first, second) - (30.0, 0.0)).max()) < 1e-9
                 and abs(float(first[1] @ (1.0, 0.0))) > 0.99, (fcut.sides(run), first, second))

    from PIL import Image, ImageDraw

    from tools.render import face_amber as fam
    hexagon = np.array([(40.0, 20.0), (120.0, 30.0), (150.0, 90.0), (110.0, 140.0), (50.0, 130.0), (25.0, 75.0)])
    im = Image.new('1', (180, 170), 0)
    ImageDraw.Draw(im).polygon([tuple(c) for c in hexagon], fill=1)
    found = fam.outline(np.asarray(im, bool))
    near = max(float(np.hypot(*(found - c).T).min()) for c in hexagon)
    a, b = fam.affine(hexagon, hexagon + (5.0, -3.0))
    report.check("a frame's amber filled is read as its polygon, a corner where two straight sides meet, and its bolts go "
                 'with it: an outline moved is mapped by the move', len(found) == 6 and near < 1.5
                 and float(np.abs(a - np.eye(2)).max()) < 1e-6 and float(np.abs(b - (5.0, -3.0)).max()) < 1e-6, (len(found), near, b))
    from tools.render import face_cast as fcs, face_points as fpt, face_sweep as fsw
    cams = {'FRONT': fpt.camera('front'), 'PERSP': fpt.camera('threeQuarter')}

    def laid(z):
        q = np.array([[-30.0, 100.0, z], [30.0, 100.0, z], [30.0, 160.0, z], [-30.0, 160.0, z]])
        return fpt.sampled(np.array([[q[0], q[1], q[2]], [q[0], q[2], q[3]]]), [0, 0], ['plate'], 40.0)
    shown = laid(65.0)
    x, y = shown['pts'][:, 0], shown['pts'][:, 1]
    dark = (np.abs(x) > 26.0) | (np.abs(y - 130.0) > 26.0) | ((x + 12.0) ** 2 + (y - 118.0) ** 2 < 9.0) | ((x - 9.0) ** 2 + (y - 146.0) ** 2 < 9.0)
    shots = {v: (c, fcs.shot(c, shown['pts'], np.where(dark[:, None], 20, 230).astype(np.uint8) * np.ones((1, 3), np.uint8))) for v, c in cams.items()}
    depths = {}
    for z in (60.0, 65.0, 68.0):
        ours = laid(z)
        depths[z] = fsw.sweep(ours, fpt.cast(ours, shots), cams, 'FRONT', 'PERSP')['plate']
    report.check('a plate pictured 65 mm deep in front and in 3/4: laid 5 mm behind, on, and 3 mm before, the sweep of its lifted front '
                 'pixels finds the pictures\' plate +5, 0 and -3 mm off, the two pictures there wholly alike',
                 [depths[z]['dz_mm'] for z in (60.0, 65.0, 68.0)] == [5.0, 0.0, -3.0] and min(d['best'] for d in depths.values()) > 0.99
                 and depths[65.0]['agree'] > 0.99 and max(depths[60.0]['agree'], depths[68.0]['agree']) < 0.8, depths)
    ours = laid(65.0)
    casts = fpt.cast(ours, shots)
    back = fcs.shot(cams['PERSP'], ours['pts'], *fcs.paint(casts))
    on = shots['PERSP'][1][..., 3] > 0
    off = float((np.abs(back[..., :3].astype(int) - shots['PERSP'][1][..., :3]).max(2)[on] > 60).mean())
    report.check('the plate painted with its two pictures shows the 3/4 picture again through the 3/4 camera (pixels off under 3 %), '
                 'and the two pictures class no point of it differently',
                 off < 0.03 and fsw.apart(casts, 'FRONT', 'PERSP') < 0.01, (off, fsw.apart(casts, 'FRONT', 'PERSP')))
    behind, (cam, pic) = laid(60.0), shots['PERSP']
    behind = fcs.carved(behind, cam, pic)
    casts = fpt.cast(behind, shots)
    col, drawn = fcs.paint(casts, ('PERSP',))
    more, more_col = fcs.filled(behind, casts['PERSP']['vis'], cam, pic)
    pts = np.concatenate([behind['pts'], more.astype(np.float32)])
    own = np.arange(len(pts)) >= len(behind['pts'])
    back = fcs.shot(cam, pts, np.concatenate([col, more_col]), np.concatenate([drawn, np.ones(len(more), bool)]), sure=own)
    exact, blent = fcs.off(pic, back, slice(None)), fcs.off(pic, fcs.shot(cam, behind['pts'], *fcs.paint(casts)), slice(None))
    report.check('the plate laid 5 mm behind, carved to the 3/4 picture, painted by it first and its bare pixels lifted, shows that '
                 'picture again pixel for pixel through the 3/4 camera; painted by both pictures alike it does not',
                 exact['off_pct'] == 0.0 and exact['bare_pct'] == 0.0 and exact['spill_pct'] < 0.5 and len(more) > 0 and blent['off_pct'] > 2.0,
                 (exact, blent, len(more)))
    tone = fcs.tones(pic[..., :3][pic[..., 3] > 0])
    blue = fcs.tinted(pic[..., :3], {'dark': (0, 0, 255)}, tone)
    was_dark, was_light = (pic[..., :3].max(2) < 40) & (pic[..., 3] > 0), pic[..., :3].min(2) > 200
    report.check('the dark shade set to blue: the picture\'s dark pixels turn blue, its light ones stay as painted',
                 bool((blue[was_dark][:, 2] > blue[was_dark][:, 0]).all()) and bool((blue[was_light] == pic[..., :3][was_light]).all()), tone)
    from tools.render import face_warp as fwp
    four = {v: fpt.camera(c) for v, c in (('FRONT', 'front'), ('SIDE', 'profile90'), ('PERSP', 'threeQuarter'), ('BACK', 'rear'))}

    def ball(sx, sy, sz):
        th, ph = np.meshgrid(np.linspace(0.0, np.pi, 25), np.linspace(0.0, 2.0 * np.pi, 49), indexing='ij')
        g = np.stack([30.0 * sx * np.sin(th) * np.cos(ph), 130.0 + 35.0 * sy * np.cos(th), 30.0 * sz * np.sin(th) * np.sin(ph)], -1)
        a, b, c, d = g[:-1, :-1], g[1:, :-1], g[1:, 1:], g[:-1, 1:]
        tris = np.concatenate([np.stack([a, b, c], -2).reshape(-1, 3, 3), np.stack([a, c, d], -2).reshape(-1, 3, 3)])
        return fpt.sampled(tris, np.zeros(len(tris), int), ['ball'], 15.0)
    true, round_ball = ball(1.08, 0.94, 1.06), ball(1.0, 1.0, 1.0)
    seen4 = {v: (c, np.dstack([np.zeros((c['h'], c['w'], 3), np.uint8), np.where(fwp.outline(c, true['pts'])[0], 255, 0).astype(np.uint8)])) for v, c in four.items()}
    got, told, grids = fwp.fitted(round_ball, seen4, mirror=True)

    def astray(s):
        q = (s['pts'].astype(float) - [0.0, 130.0, 0.0]) / [30.0 * 1.08, 35.0 * 0.94, 30.0 * 1.06]
        return float(np.median(np.abs(np.linalg.norm(q, axis=1) - 1.0))) * 32.0
    report.check('a ball pictured as an ellipsoid from four sides: its points pulled by the outlines alone come to lie on the ellipsoid '
                 '(median miss a fifth of what it was) and every outline closes to under a tenth of its misfit',
                 astray(got) < 0.2 * astray(round_ball) and all(b < 0.1 * a for a, b in told['misfit'].values()), (astray(round_ball), astray(got), told))

    def sheet(x0, x1, z):
        q = np.array([[x0, 110.0, z], [x1, 110.0, z], [x1, 150.0, z], [x0, 150.0, z]])
        return np.array([[q[0], q[1], q[2]], [q[0], q[2], q[3]]])
    step = fpt.sampled(np.concatenate([sheet(-20.0, 0.0, 60.0), sheet(-20.0, 20.0, 55.0)]), [0, 0, 1, 1], ['near', 'far'], 60.0)
    front = fpt.camera('front')
    px_mm = front['reach'] / front['focal_px']
    sx, sees = step['pts'][:, 0], fpt.visible(front, step['pts'])[2]
    far = step['label'] == 1
    past, under = far & (sx > 1.2 * px_mm) & (sx < 3.0 * px_mm), far & (sx < -2.0 * px_mm)
    report.check('a sheet standing 5 mm before another: the far sheet is seen from a pixel past the near one\'s edge on (no rim of it '
                 'hidden beside the step), and under the near sheet not (under 0.5 % of its points through gaps of the strewing)',
                 int(past.sum()) > 100 and bool(sees[past].all()) and float(sees[under].mean()) < 0.005 and bool(sees[~far].all()),
                 (int(past.sum()), float(sees[past].mean()), float(sees[under].mean())))
    flip = np.array([-1.0, 1.0, 1.0])
    probe = round_ball['pts'][::97].astype(float)
    again = fwp.shifted(round_ball['pts'].astype(float), grids)
    report.check('the fit kept as fields lays the same move on any point again (the strewn points to a hundredth of a mm), and the same '
                 'on both sides of the midplane',
                 float(np.abs(again - got['pts']).max()) < 0.01 and float(np.abs(fwp.shifted(probe * flip, grids) * flip - fwp.shifted(probe, grids)).max()) < 1e-3,
                 (float(np.abs(again - got['pts']).max()), len(grids)))
    from tools.render import cad, face_rebuilt as frb

    def box(lo, hi):
        c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
        quads = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
        return np.array([c[[q[i], q[j], q[k]]] for q in quads for i, j, k in ((0, 1, 2), (0, 2, 3))])
    one, two = cad.sewn(box((0, 0, 0), (10, 20, 30))), cad.sewn(np.concatenate([box((0, 0, 0), (10, 20, 30)), box((50, 0, 0), (55, 5, 5))]))
    try:
        cad.sewn(box((0, 0, 0), (10, 20, 30))[:-1])
        opened = False
    except ValueError:
        opened = True
    report.check('a closed mesh is sewn to a valid solid of its own volume, two bodies to two solids, and a mesh left open is refused',
                 abs(one.Volume() - 6000.0) < 1e-6 and abs(two.Volume() - 6125.0) < 1e-6 and len(two.Solids()) == 2 and opened,
                 (one.Volume(), two.Volume(), opened))
    off, scale = frb._frame()
    to_m = lambda t: [(tri * scale + off, (200, 200, 200)) for tri in t]  # noqa: E731
    parts = {'plate': (to_m(box((-10, 120, 64), (10, 140, 66))), 'porcelain_white'), 'cranial_chassis': (to_m(box((-20, 110, 50), (20, 150, 60))), 'carbon_structural'),
             'neck_shroud': (to_m(box((-20, 60, 50), (20, 80, 52))), 'graphite_dark'), 'upper_eyelid_L': (to_m(box((0, 0, 0), (1, 1, 1))), 'graphite_dark')}
    sorts = frb.sorted_panels(parts, ['neck_shroud'])
    sink = lambda q: np.asarray(q, float).reshape(-1, 3) - np.array([0.0, 0.0, 8.0]) * scale  # noqa: E731
    half = lambda q: np.asarray(q, float).reshape(-1, 3) - np.array([0.0, 0.0, 5.0]) * scale  # noqa: E731
    low, share, cell = frb.yielding(parts, sorts['head'], sorts['frame'], sink)
    under = share[tuple(np.rint((np.array([10.0, 140.0, 64.0]) - low) / cell).astype(int))]
    sunk = frb.moved(parts, [], half, keep=sorts['frame'])[0]
    turned = dict(parts, plate=([(t[[0, 2, 1]], c) for t, c in parts['plate'][0]], 'porcelain_white'))
    seen_ok, seen_bad = frb.checked(parts, parts, sorts), frb.checked(parts, turned, sorts)
    crossing = frb.checked(parts, sunk, sorts)
    report.check('panels are sorted into shell and frame by material and mechanism; a plate 4 mm over the frame, asked 8 mm down, is left '
                 'between 2 and 3 of them (a mm at the least kept to the frame); the plate sunk 5 mm crosses the frame and one turned over is seen, and neither passes',
                 sorts == {'head': ['plate'], 'neck': ['neck_shroud'], 'frame': ['cranial_chassis', 'upper_eyelid_L']} and 2.0 < 8.0 * float(under) <= 3.0
                 and seen_ok['ok']['head'] and not seen_bad['ok']['head'] and not crossing['ok']['head'] and crossing['crossing']['head|frame'][1] > 0,
                 (sorts, float(under), seen_bad['turned'], crossing['crossing']))
    from tools.render import face_bosses as fbs
    grey = (200, 200, 200)
    real = lambda t: [(tri * 1e-3, grey) for tri in t]  # noqa: E731
    up = (0.0, 0.0, 1.0)
    head = {'plate': (real(box((-40, -40, 20), (40, 40, 22))), 'porcelain_white'), 'lapped': (real(box((10, -40, 17), (40, 40, 20))), 'porcelain_white'),
            'cranial_liner': (real(box((-40, -40, 0), (0, 40, 2)) + 0.0), 'carbon_structural'), 'cranial_chassis': (real(box((50, -40, -30), (52, 40, 30))), 'carbon_structural'),
            'eye_oled_display': (real(box((-30, 20, 14), (-23, 40, 15.5))), 'electronic_oled')}
    screws = [((-0.020, -0.020, 0.022), up, 'M2'), ((-0.020, -0.020, 0.022), up, 'M2'), ((0.025, 0.0, 0.034), up, 'M3'), ((-0.020, 0.030, 0.022), up, 'M2')]
    grown, bodies, stood = fbs.laid(head, screws, {'head': ['plate', 'lapped'], 'neck': [], 'frame': ['cranial_liner', 'cranial_chassis', 'eye_oled_display']})
    post = bodies[0].Volume() if bodies else 0.0
    report.check('under a plate 18 mm over a liner: a screw over the liner gets a post on its axis (told twice, stood once), an M3 screw told 12 mm off its seat over a '
                 'lapped neighbour and no frame a wider strut from under the whole stack to the frame, a screw 4.5 mm over the edge of a bought display a sleeve with the '
                 'short insert on a strut; every boss a valid CAD solid crossing nothing',
                 stood['stood'] == 3 and stood['posts'] == 1 and stood['struts'] == 1 and stood['short'] == 1 and not stood['left'] and len(bodies) == 3
                 and all(b.isValid() for b in bodies) and 18.0 * np.pi * 3.2 ** 2 * 0.8 < post < 18.0 * np.pi * 3.2 ** 2 * 1.5 and set(grown) <= {'cranial_liner', 'cranial_chassis'},
                 (stood, post, sorted(grown)))
    from tools.render import face_honeycomb as fhc, face_solids as fso
    xs, ys = np.meshgrid(np.linspace(-20.0, 20.0, 41), np.linspace(-15.0, 15.0, 31), indexing='ij')
    high = 0.01 * xs ** 2 + 0.02 * ys ** 2
    skin = lambda z: np.stack([xs, ys, z], axis=2)  # noqa: E731
    quads = lambda g: [t for i in range(g.shape[0] - 1) for j in range(g.shape[1] - 1)  # noqa: E731
                       for t in ((g[i, j], g[i + 1, j], g[i + 1, j + 1]), (g[i, j], g[i + 1, j + 1], g[i, j + 1]))]
    rim = lambda a, b: quads(np.stack([a, b], axis=1))  # noqa: E731
    over, below = skin(high), skin(high - 2.5)
    walls = [w for a, b in ((over[0], below[0]), (over[-1], below[-1]), (over[:, 0], below[:, 0]), (over[:, -1], below[:, -1])) for w in rim(a, b)]
    logged = len(fhc.FASTENER_LOG)
    sunk = fhc._counterbore(np.array([0.005, 0.003, 1e-3 * (0.01 * 25.0 + 0.02 * 9.0)]), (np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])), 0.002, grey)
    del fhc.FASTENER_LOG[logged:]
    bent = np.array(quads(over) + quads(below) + walls + [1e3 * t for t, _c in sunk], float)
    made, said, faces = fso.panel(bent)
    edges = np.sort(np.round(faces, 4).reshape(-1, 3)[np.arange(len(faces) * 3).reshape(-1, 3)[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)].reshape(-1, 6), axis=0)
    twice = np.unique(np.array([sorted((tuple(e[:3]), tuple(e[3:]))) for e in np.round(faces, 4)[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 6)]).reshape(-1, 6), axis=0, return_counts=True)[1]
    room = fso.volume(made[0]) if made else 0.0
    cube, cubed, _t = fso.panel(box((0, 0, 0), (10, 10, 10)))
    report.check('a bent plate 40 by 30 by 2.5 mm with a screw seat on it is drawn as one CAD solid: two fitted faces, a ruled rim, the seat a counterbore and a bore '
                 'of true cylinders; its mesh within 0.2 mm of the solid (the points of the measure lie 0.1 mm apart), the volume the plate less the seat, the faces told closed; a cube is no plate and is told by flat faces',
                 said['plates'] == 1 and said['bores'] == 1 and said['faceted'] == 0 and said['left'] == 0 and said['off_mm'][1] < 0.2 and len(made) == 1 and made[0].isValid()
                 and sum(f.geomType() == 'CYLINDER' for f in made[0].Faces()) == 2 and abs(room - (3000.0 - np.pi * (1.1 ** 2 * 1.6 + 2.1 ** 2 * 0.9))) < 15.0
                 and len(edges) > 0 and bool((twice == 2).all()) and cubed['plates'] == 0 and cubed['faceted'] == 1 and len(cube) == 1,
                 (said, room, int((twice != 2).sum()), cubed))
