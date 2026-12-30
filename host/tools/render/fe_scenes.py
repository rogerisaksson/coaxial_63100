"""Where a printed piece stands for the FE and what stands round it: its sketch's or region's parts.

    tris, way, others, joints = fe_scenes.scene(name)   # its faces, its bed's way, {part: tris} round it, its drives

A leg's piece is read in its sketch's frame amid the sketch's named parts (`prints.drawn_parts`); a piece above the legs
amid its region's sketch (REGIONS: the elbow's parts by their inks - its drawing names none -, the shoulder's and
the neck's by name, the trunk's links posed, the chest and the arm's first stage in the pelvis's frame as the whole
stands them), less its own faces. A part named a drive (DRIVE, its last word) brings the loads of its joint
(JOINTS by the sketch and the part's first word; REGIONS' own maps above the legs).
"""
import functools

#: A part's last word that makes it a drive: a unit's still side, its output ring, the unit drawn whole.
DRIVE = ('still', 'ring', 'drive')


def drive_parts(others, joints):
    """The parts round a piece that are drives: its joints' and those named so (DRIVE, their last word)."""
    return {p for p in others if p in joints or p.split()[-1] in DRIVE}


#: {sketch: {a drive part's first word: the joint whose loads it brings (`knee_loads.loads`)}}: the leg's
#: sketches (`prints.drawn_parts`) - the hip's four links, the knee's two sides, the shank's ankle drives.
JOINTS = {'pelvis': {'yaw': 'hip_yaw'}, 'yaw': {'yaw': 'hip_yaw', 'roll': 'hip_roll'},
          'roll': {'roll': 'hip_roll', 'pitch': 'hip'}, 'thigh': {'pitch': 'hip', 'knee': 'knee'},
          'still': {'knee': 'knee axes'}, 'turning': {'output': 'knee axes', 'pitch': 'ankle', 'roll': 'ankle_roll'},
          'shank': {'pitch': 'ankle', 'roll': 'ankle_roll', 'output': 'knee axes'}}


def scene(name):
    """(the faces (n, 3, 3) m of the piece's one solid (`bodied.faces`), the way it grows off its bed (3,), {part: tris} of all else drawn
    round it, {a drive part: the joint whose loads it brings}): a leg's piece in its sketch's frame (`prints`), a piece above
    the legs amid its region's sketch (`_scene_above`)."""
    import numpy as np
    from tools.render import bodied, prints
    row = next((p for p in prints.PIECES if p[0] == name), None)
    if row is None:
        return _scene_above(name)
    _name, sketch, parts, _way, _count = row
    solid, way = bodied.faces(name), prints.piece(name)[1]
    drawn = prints.drawn_parts()[sketch]
    inks = prints.INKS.get(name, prints.PRINTED)
    others = {part: np.array([t for t, c in got if part not in parts or tuple(c) not in inks])
              for part, got in drawn.items()}
    others = {k: v for k, v in others.items() if len(v)}
    words = JOINTS.get(sketch, {})
    joints = {p: words[p.split()[0]] for p in others if p.split()[-1] in DRIVE and p.split()[0] in words}
    return solid, way, others, joints


#: {region: (its pieces above the legs, {a drive part: the joint whose loads it brings})}: each read amid its own
#: sketch's parts, in that sketch's frame (`_region`); the trunk's pelvis frame its own case's (`trunk_plates`).
REGIONS = {
    'elbow': (('elbow stator band', 'elbow stator saddle', 'elbow rotor clamp', 'elbow cover', 'elbow lid',
               'elbow foot', 'elbow shim', 'forearm head', 'forearm shim'), {'elbow drive': 'elbow'}),
    'shoulder': (('crossbar foot', 'shoulder block', 'shoulder housing', 'arm saddle', 'arm head', 'arm shim', 'shoulder guard',
                  'shoulder lid'),
                 {'drive': 'shoulder', 'output ring': 'shoulder'}),
    'neck': (('torso block', 'neck band', 'spine foot', 'spine shim', 'bay puck', 'bay clamp', 'bay guard', 'bay lid', 'neck cheek',
              'neck crown', 'neck shoe'),
             {'neck drive': 'neck', 'neck ring': 'neck', 'head drive': 'head', 'left shoulder': 'shoulder',
              'right shoulder': 'shoulder'}),
    'trunk': (('clamp', 'collar', 'seat', 'tube foot', 'tube shim', 'lever'),
              {'chest pair still': 'spine', 'left crank ring': 'spine', 'right crank ring': 'spine',
               'hips left yaw still': 'hip_yaw', 'hips right yaw still': 'hip_yaw'}),
    'chest': (('chest plate', 'pectoral cover', 'pectoral crank'), {'chest drive': 'shoulder'}),
    'arm': (('clevis socket', 'gimbal bridge'), {'shoulder drive': 'shoulder', 'shoulder output ring': 'shoulder'})}


#: The regions drawn in the pelvis's frame at rest, as the whole stands them (their pieces from `weighed.stood`).
STOOD = ('chest', 'arm')


#: The inks a drive is drawn in: a bought unit's body, stator, gearbox and output ring, a sketch's drive.
DRIVE_INKS = ((154, 154, 154), (236, 240, 246), (190, 194, 202), (150, 154, 164), (255, 48, 200), (196, 36, 152))


def _by_ink(tris, kinds, rest):
    """{part: [tri]} of `tris` [(tri, ink)] by what `kinds` {ink: part} calls each, `rest` any other."""
    out: dict = {}
    for tri, ink in tris:
        out.setdefault(kinds.get(tuple(ink), rest), []).append(tri)
    return out


def _at_rest(region):
    """{part: (n, 3, 3) m} of a region of STOOD, the pelvis's frame at rest, as `weighed.whole` lays them: the chest's
    by their inks, the arm's by name."""
    import numpy as np
    from tools.render import arm_worn as aw, elbow_mount as em, shoulder_rolled as sr, weighed
    at = weighed.frames()
    if region == 'chest':
        kinds = {em.FRAME: 'chest prints', em.CARBON: 'chest carbon', **{ink: 'chest drive' for ink in DRIVE_INKS}}
        stood = [(tri @ at['torso'][0].T + at['torso'][1], ink) for tri, ink in sr.chest(0.0, False)['pectoral']]
        return {k: np.array(v) for k, v in _by_ink(stood, kinds, 'chest bolts').items()}
    return {k: np.array([t for t, _c in v]) @ at['left_upper_arm'][0].T + at['left_forearm'][1]
            for k, v in aw.arm().items() if v and k not in ('elbow', 'hose')}


@functools.lru_cache(maxsize=None)
def _region(region):
    """{part: (n, 3, 3) m}: a region's sketch's parts, its own frame - the elbow's by their inks (its drive, its
    carbon, its prints, its bolts: its drawing names none), the shoulder's and the neck's by name, the trunk's links
    posed."""
    import numpy as np
    from tools.render import elbow_mount as em, neck_mount as nm, shoulder_mount as sm, trunk_clamped as tc
    if region == 'elbow':
        _all, _cables, still, turned = em.bodies(flex=0.0, hosed=False)
        kinds = {em.SERVO: 'elbow drive', em.GEAR: 'elbow drive', em.CARBON: 'elbow carbon', em.FRAME: 'elbow prints'}
        return {k: np.array(v) for k, v in _by_ink(still + turned, kinds, 'elbow bolts').items()}
    if region == 'trunk':
        return {'%s %s' % key: np.array([t for t, _c in v]) for key, v in tc.posed().items() if v}
    if region in STOOD:
        return _at_rest(region)
    drawn = dict(sm.still(), **sm.turning()) if region == 'shoulder' else dict(nm.still(), **nm.nodding())
    return {k: np.array([t for t, _c in v]) for k, v in drawn.items() if v}


def region_of(name):
    """The region (`REGIONS`) a piece above the legs is read in, None where none reads it yet."""
    short = name.split(' ', 1)[-1]
    return next((r for r, (pieces, _j) in REGIONS.items() if short in pieces), None)


def _stood(region, short, name, tris):
    """(R, t): the turn and the shift that lay the drawing `tris` (n, 3, 3) of the print `name` where its region stands it, by its corners."""
    import numpy as np
    from tools.render import prints, trunk_clamped as tc, weighed
    inks = prints.INKS.get(name, prints.PRINTED)
    posed = (next(np.array([t for t, c in v if tuple(c) in inks]) for key, v in tc.posed().items() if key[1] == short) if region == 'trunk'
             else next(t for n, _on, _sides, t in weighed.stood() if n == name))
    a, b = tris.reshape(-1, 3), posed.reshape(-1, 3)
    u, _s, vt = np.linalg.svd((a - a.mean(axis=0)).T @ (b - b.mean(axis=0)))
    turn = vt.T @ np.diag((1.0, 1.0, float(np.sign(np.linalg.det(vt.T @ u.T))))) @ u.T
    return turn, b.mean(axis=0) - turn @ a.mean(axis=0)


def _scene_above(name):
    """`scene` of a piece above the legs: amid its region's sketch's parts, less its own faces, in that sketch's
    frame - a trunk's piece turned there from its link's (the turn its corners make, Kabsch)."""
    import numpy as np
    from scipy.spatial import KDTree
    from machine.errors import MachineError
    from tools.render import bodied, prints
    short, region = name.split(' ', 1)[-1], region_of(name)
    if region is None:
        raise MachineError('%s has no region read yet (`REGIONS`)' % name)
    drawn, way = prints.piece(name)
    tris, solid = np.array([t for t, _c in drawn]), bodied.faces(name)
    if region in ('trunk',) + STOOD:                     # its sketch's frame to the region's (the turn its corners make)
        turn, shift = _stood(region, short, name, tris)
        tris, solid, way = tris @ turn.T + shift, solid @ turn.T + shift, turn @ np.asarray(way, float)
    own = KDTree(tris.reshape(-1, 3))
    others = {}
    for part, got in _region(region).items():
        far = own.query(got.reshape(-1, 3), distance_upper_bound=1e-6)[0].reshape(-1, 3)
        rest = got[~np.all(np.isfinite(far), axis=1)]  # its own faces, where its sketch draws it, are not round it
        if len(rest):
            others[part] = rest
    joints = {p: j for p, j in REGIONS[region][1].items() if p in others}
    return solid, np.asarray(way, float), others, joints
