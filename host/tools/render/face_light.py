"""The light the face round's comparison pictures are drawn in: robot_face_1's own, fixed to the head."""
import numpy as np

#: robot_face_1's light as its white plates show it, fitted on their mean brightness per plate and side of the robot
#: in its front, 3/4 and side pictures (over the plates' own normals), in the white plate's albedo: a global AMBIENT
#: floor and SKY from above (0.5 + 0.5 n.up), and a SPOT from SPOT_FROM (head frame) pooled about SPOT_AT (canonical
#: mm: robot_face_1's brightest spot in front, the robot's left brow by the nose's bridge) over SPOT_SIGMA_M.
AMBIENT, SKY, SPOT = 0.410, 0.808, 0.070
SPOT_FROM, SPOT_AT, SPOT_SIGMA_M = (0.0, 0.412, 0.911), (13.4, 158.85, 54.86), 0.03


def lights(m, centre, head_torso):
    """LitRaster's key, fill and rig drawing robot_face_1's light for view matrix `m` (rows: the camera's right, up
    and back in the head's frame) about `centre` (m), the head at `head_torso`: the directions and the spot's point
    turned into the camera's frame, which the raster lights in; the key the spot's, for its gloss."""
    from tools.render import face_ray as fr
    rows = np.asarray(m, np.float64).reshape(3, 3)
    sky, spot = rows @ np.array([0.0, 1.0, 0.0]), rows @ (np.asarray(SPOT_FROM, float) / np.linalg.norm(SPOT_FROM))
    at = rows @ (fr.canon_to_head(SPOT_AT) + np.asarray(head_torso, float) - np.asarray(centre, float))
    rig = (AMBIENT, SKY, 0.0, 1.0, *sky, SPOT, *spot, 0.5 / SPOT_SIGMA_M ** 2, *at, 1.0)
    return {'key': tuple(float(v) for v in spot), 'fill': tuple(float(v) for v in sky), 'rig': tuple(float(v) for v in rig)}
