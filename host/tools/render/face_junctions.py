"""Where the crown meets the tiara: the gap across the join and the step between their surfaces.

The crown's front plates end on seam row 0; the tiara's top edge is its loop cast onto the tiara surface. At each
coronal angle the crown edge point (dome plus plate offset) is paired with the highest tiara point within 5.5 mm
sideways. The gap is their distance in the sagittal plane; the step is the crown edge's height over the tiara top
along the crown's normal: robot_face_1's plates run flush with the tiara (step 0), a positive step stands proud.
"""
import functools

import numpy as np

from tools.render import face_contours as fcon, face_cranium as fc, face_laid as fl, face_ray as fr

#: Coronal angles of the join samples (the audit's own).
JOIN_C = (0.0, 0.18, 0.36, 0.54, 0.72, 0.86)


#: The crown's gap to the tiara, least and most (mm): robot_face_1's, front 26, side 21, 3/4 23 px.
TIARA_GAP = (5.6, 7.2)


@functools.lru_cache(maxsize=4)
def _tiara_top(key):
    cam = fr.CANONICAL_CAMERAS['front']
    return np.array([fr.project_ray_z(px, py, cam, fl.eval_wing_z)[0] for px, py in fcon.active_loop('TIARA_LOOP')])


#: How far sideways of a crown edge's point the tiara's is sought (mm).
SIDEWAYS_MM = 5.5


def tiara_crown_join(cs=JOIN_C):
    """Per coronal angle `c`: `(c, gap mm, step mm, crown normal)` across the crown-tiara join."""
    t_pts, off, out = _tiara_top(fc.cache_key()[:5]), fc.cfg()['crown_off'] + fc.PLATE_TOP_MM, []
    for c in cs:
        cp, cn = fc.sample_crown_dome_mm(fc.s_seam(0, c), c)
        cb = cp + off * cn
        near = t_pts[np.abs(t_pts[:, 0] - cb[0]) <= SIDEWAYS_MM]
        if len(near):
            top = near[int(np.argmax(near[:, 1]))]
            out.append((float(c), float(np.hypot(cb[1] - top[1], cb[2] - top[2])), float(np.dot(cn, cb - top)), cn))
    return out


def tiara_crown_gap_mm():
    """Widest gap (mm) across the crown-tiara join."""
    return max((g for _c, g, _s, _n in tiara_crown_join()), default=0.0)
