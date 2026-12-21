"""The head's solids and its found camera on shapes and pictures laid here."""


def test_the_head_is_drawn_and_its_camera_found(report):
    """face_solids on a bent plate and a cube, face_found on spots and screws laid here."""
    import numpy as np
    def box(lo, hi):
        c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
        quads = ((0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3))
        return np.array([c[[q[i], q[j], q[k]]] for q in quads for i, j, k in ((0, 1, 2), (0, 2, 3))])
    grey = (200, 200, 200)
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
    from tools.render import face_camera as fcm, face_found as ffd, face_ray as fry
    dark = np.full((120, 160, 4), 200, np.uint8)
    yy, xx = np.mgrid[0:120, 0:160]
    for cx, cy in ((40.3, 30.6), (100.7, 80.2)):
        dark[:, :, :3] = np.minimum(dark[:, :, :3], (200.0 - 150.0 * np.exp(-((xx - cx) ** 2 + (yy - cy) ** 2) / (2.0 * 2.0 ** 2)))[:, :, None]).astype(np.uint8)
    seen_spots = ffd.spots(dark)
    near_spot = [float(np.hypot(*(seen_spots - np.array(c)).T).min()) for c in ((40.3, 30.6), (100.7, 80.2))]
    grid_xy = [(x, y) for x in (-40.0, -20.0, 20.0, 40.0) for y in (60.0, 100.0, 140.0, 180.0)] + [(-30.0, 120.0), (30.0, 120.0), (-10.0, 80.0), (10.0, 80.0)]
    own = np.array([(x, y, 70.0 - 0.01 * x * x - 0.002 * (y - 120.0) ** 2) for x, y in grid_xy])
    true_cam = fcm.preset()
    true_cam = dict(true_cam, pos=true_cam['pos'] + np.array([6.0, -4.0, 3.0]), **dict(zip(('right', 'up', 'fwd'), (fcm.rot(np.array([0.004, 0.01, -0.006])) @ np.c_[true_cam['right'], true_cam['up'], true_cam['fwd']]).T)))
    in_front = np.c_[fry.project_uv_batch(own, 'front')[:2]]
    shown = fcm.project(true_cam, own * np.array([fry.HEAD_SX, 1.0, 1.0]))
    pairs = {k: (tuple(np.asarray(a, float) for a in fry.pixel_ray(float(in_front[k, 0]), float(in_front[k, 1]), 'front')), shown[k]) for k in range(len(own))}
    solved = ffd.fit(pairs, own)
    off_way = float(np.degrees(np.arccos(np.clip(np.asarray(solved['fwd'], float) @ np.asarray(true_cam['fwd'], float), -1.0, 1.0))))
    report.check('two dark spots of a picture are found within 0.3 px of their middles; twenty screws shown through a camera moved 8 mm and turned 0.7 deg off the preset, '
                 'laid in the front picture and through that camera, give the camera back: its way within 0.05 deg, the screws laid within 0.1 px, ten mirrored pairs',
                 max(near_spot) < 0.3 and off_way < 0.05 and solved['rms_px'] < 0.1 and solved['pairs'] == 20 and solved['twins'] == 10,
                 (near_spot, off_way, solved['rms_px'], solved['pairs'], solved['twins']))
    from tools.render import face_bosses as fbs
    real = lambda t: [(tri * 1e-3, grey) for tri in t]  # noqa: E731
    tight = {'plate': (real(box((-20, -20, 20), (20, 20, 22))), 'porcelain_white'), 'cranial_liner': (real(box((-20, -20, 0), (20, 20, 2))), 'carbon_structural'),
             'eye_oled_display': (real(box((2.8, -20, 8), (20, 20, 19))), 'electronic_oled')}
    _grown, tapped, said_t = fbs.laid(tight, [((0.0, 0.0, 0.022), (0.0, 0.0, 1.0), 'M2')], {'head': ['plate'], 'neck': [], 'frame': ['cranial_liner', 'eye_oled_display']})
    report.check("a screw 2.8 mm from a bought display's edge, where an insert's boss (3.2 mm about its axis) finds no room, is cut into a narrower boss of its own on the liner",
                 said_t['stood'] == 1 and said_t['tapped'] == 1 and not said_t['left'] and len(tapped) == 1 and tapped[0].isValid(), said_t)
    edge = {'plate': (real(box((-20, -20, 20), (20, 20, 22))), 'porcelain_white'), 'cranial_liner': (real(box((-20, -20, 0), (20, 20, 2))), 'carbon_structural'),
            'eye_oled_display': (real(box((1.9, -20, 15), (20, 20, 19))), 'electronic_oled')}
    spot = [((0.0, 0.0, 0.022), (0.0, 0.0, 1.0), 'M2')]
    _grown_e, _bodies_e, said_e = fbs.laid(edge, spot, {'head': ['plate'], 'neck': [], 'frame': ['cranial_liner', 'eye_oled_display']})
    shift = np.asarray(said_e['moved'].get(0, (0.0, 0.0, 0.0)), float)
    logged = len(fhc.FASTENER_LOG)
    seat_tris = fhc._counterbore(np.array([0.0, 0.0, 0.022]), (np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])), 0.002, grey)
    del fhc.FASTENER_LOG[logged:]
    plate_tris = real(box((-20, -20, 20), (20, 20, 22)))
    re_panels, re_spots = fbs.reseated({'plate': (plate_tris + seat_tris, 'porcelain_white')}, spot, said_e['moved'])
    after = re_panels['plate'][0]
    seat_moved = np.array([t for t, _c in after[len(plate_tris):]]) - np.array([t for t, _c in seat_tris])
    report.check("a screw 1.9 mm from a bought display's edge, where no boss stands, is moved half a mm along its plate away from it and stood there; its spot "
                 "and its seat in the plate move with it, the plate itself stays",
                 said_e['stood'] == 1 and not said_e['left'] and abs(float(np.linalg.norm(shift)) - 0.5) < 1e-6 and shift[0] < -0.4
                 and np.allclose(seat_moved, 1e-3 * shift) and all(np.array_equal(a[0], b[0]) for a, b in zip(after[:len(plate_tris)], plate_tris))
                 and np.allclose(np.asarray(re_spots[0][0]) - np.asarray(spot[0][0]), 1e-3 * shift), (said_e, shift.tolist()))
    from tools.render import face_pockets as fpk
    neck = {'neck_vertebra_1_L': (real(box((-20, -20, 10), (20, 20, 12))), 'carbon_structural'),
            'neck_vertebra_1_clevis': (real(box((-20, -20, 6), (20, 20, 10))), 'carbon_structural')}
    _held, pocket, _nuts, framed = fpk.laid(neck, [((0.0, 0.0, 0.012), (0.0, 0.0, 1.0), 'M2')], {'head': [], 'neck': [], 'frame': list(neck)})
    clevis, said_c, _m = fso.panel(1e3 * np.array([t for t, _c in neck['neck_vertebra_1_clevis'][0]]), False, framed['into'].get('neck_vertebra_1_clevis', []))
    logged = len(fhc.FASTENER_LOG)
    seated_tris = fhc._counterbore(np.array([0.0, 0.0, 0.012]), (np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])), 0.002, grey)
    del fhc.FASTENER_LOG[logged:]
    flat, said_f, _m2 = fso.panel(1e3 * np.array([t for t, _c in neck['neck_vertebra_1_L'][0] + seated_tris]), False)
    report.check("a vertebra's half screwed onto its clevis: the insert goes into the clevis, a pocket cut where the shank enters; the clevis is bored "
                 "for it and the half for the screw's head and shank, true cylinders cut into their flat faces",
                 framed['stood'] == 1 and framed['pockets'] == 1 and not framed['left'] and len(pocket) == 1 and pocket[0].isValid()
                 and said_c['into'] == 1 and abs(fso.volume(clevis[0]) - (6400.0 - np.pi * 1.6 ** 2 * 4.0)) < 1.0
                 and said_f['bores'] == 1 and len(flat) == 1 and fso.volume(flat[0]) < 3200.0 - 15.0,
                 (framed, said_c, said_f, fso.volume(clevis[0]) if clevis else None, fso.volume(flat[0]) if flat else None))
    alone = {'neck_sleeve_L': (real(box((-20, -20, 0), (20, 20, 7))), 'carbon_structural'), 'neck_clavicle_L': (real(box((30, -20, 5), (70, 20, 7))), 'carbon_structural')}
    _h, _p, held_nuts, held = fpk.laid(alone, [((0.0, 0.0, 0.007), (0.0, 0.0, 1.0), 'M2'), ((0.05, 0.0, 0.007), (0.0, 0.0, 1.0), 'M2')],
                                      {'head': [], 'neck': [], 'frame': list(alone)})
    report.check('a screw with no part under it is held where it sits: in an insert of its own part where that is 7 mm deep, by a nut on its tail '
                 'behind a part 2 mm thin; each told in the kit\'s hardware',
                 held['blind'] == 1 and held['nuts'] == 1 and not held['left'] and len(held_nuts) == 1 and held_nuts[0].isValid()
                 and held['hardware'] == {'heat-set insert M2, 4.0 mm': 1, 'hex nut M2': 1} and len(held['into'].get('neck_sleeve_L', [])) == 1, held)
