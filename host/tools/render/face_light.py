"""The light the face round's comparison pictures are drawn in, soft and from the front."""
import numpy as np


def soft_lights(m):
    """(key, fill) unit vectors for view matrix `m`: the key from the camera, the fill from straight above it. No side
    light, so no hard shading on one side that a pixel or edge diff against robot_face_1's soft studio light would read
    as shape; a key tilted up darkens the faces under the eyes, a fill toward the camera washes the plates facing it out
    white."""
    rot = np.asarray(m, np.float64).reshape(3, 3).T
    eye, up = rot @ np.array([0.0, 0.0, 1.0]), rot @ np.array([0.0, 1.0, 0.0])
    return tuple(float(v) for v in eye / np.linalg.norm(eye)), tuple(float(v) for v in up / np.linalg.norm(up))
