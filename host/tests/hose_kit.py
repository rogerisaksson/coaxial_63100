"""The room round the robot's hoses as it moves, told by MuJoCo's own rays (test_views_hoses).

    room = hose_kit.Room(body)                  # the drawn body's parts (`gynoid.body`) as MuJoCo's meshes, each on a body of its own
    room.put(frames)                            # as the robot's frames carry them
    told = room.round(line, radius)             # what stands in the hose along `line`, what it goes through, what it is pinched between
"""
import collections

import numpy as np

#: The rays of a fan square to a hose, even in number, so each has one straight across; how far apart the fans stand along it, m; and how
#: much of either end lies in its fitting, m.
RAYS, STEP_M, FITTED_M = 12, 0.002, 0.010

#: What a hose is told of: how deep a part stands in its wall at the most, m, and which; the parts its centre goes through; how narrow the
#: narrowest gap it lies in is, m, and between which two.
Told = collections.namedtuple('Told', 'deep by through gap between')


class Room:

    """The parts of the drawn `body` - those `near` told by a word in their names, all where none is - as MuJoCo's meshes, a body each: a ray meets
    their own faces, no hull of them."""

    def __init__(self, body, near=('',)):
        from machine import libm_bound
        mj = self._mj = libm_bound.mujoco()
        self.of = [i for i, part in enumerate(body.parts) if len(part[5][1]) and any(word in part[0] for word in near)]
        self.names = [body.parts[i][0] for i in self.of]
        meshes = [(name, *body.parts[i][5][:2]) for i, name in zip(self.of, self.names)]
        # Told as text: MuJoCo 3.14's compiler ends the process on arm64 Linux on any mesh a spec is handed as arrays.
        self.model = mj.MjModel.from_xml_string('<mujoco><asset>%s</asset><worldbody>%s</worldbody></mujoco>' % (
            ''.join('<mesh name="%s" inertia="shell" vertex="%s" face="%s"/>' % (
                name, ' '.join('%.9g' % v for v in np.asarray(corners, float).ravel()), ' '.join(str(int(k)) for k in np.asarray(triangles).ravel()))
                    for name, corners, triangles in meshes),
            ''.join('<body name="%s" mocap="true"><geom type="mesh" mesh="%s" contype="0" conaffinity="0"/></body>' % (name, name) for name in self.names)))
        self.data = mj.MjData(self.model)

    def put(self, frames):
        """Every part where the body's `frames` (`gynoid.Body.frames_at`) carry it."""
        for k, i in enumerate(self.of):
            turn, spot = frames[i]
            self.data.mocap_pos[k] = spot
            self._mj.mju_mat2Quat(self.data.mocap_quat[k], np.asarray(turn, float).ravel())
        self._mj.mj_kinematics(self.model, self.data)

    def _fan(self, at, ways):
        """(how far each of the rays from `at` along `ways` (n, 3) goes to the first face, m, a metre where none, and whose that is)."""
        whose, far = np.zeros(len(ways), np.int32), np.zeros(len(ways))
        self._mj.mj_multiRay(self.model, self.data, at, ways.ravel(), None, 1, -1, whose, far, None, len(ways), 1.0)
        return np.where(whose < 0, 1.0, far), whose

    def round(self, line, radius):
        """`Told` of a hose `radius` round along `line` (n, 3), its ends in their fittings left out."""
        along = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(line, axis=0), axis=1))]
        at = np.arange(FITTED_M, along[-1] - FITTED_M, STEP_M)
        points = np.stack([np.interp(at, along, line[:, k]) for k in range(3)], 1)
        turns = 2.0 * np.pi * np.arange(RAYS) / RAYS
        deep, gap, through = (0.0, ''), (1.0, ('', '')), set()
        for a, b in zip(points, points[1:]):
            way = (b - a) / np.linalg.norm(b - a)
            aside = np.cross(way, np.eye(3)[np.abs(way).argmin()])
            aside /= np.linalg.norm(aside)
            far, whose = self._fan(a, np.outer(np.cos(turns), aside) + np.outer(np.sin(turns), np.cross(way, aside)))
            across = far + np.roll(far, RAYS // 2)
            k, j = int(far.argmin()), int(across.argmin())
            deep = max(deep, (radius - float(far[k]), self.names[whose[k]] if far[k] < 1.0 else ''))
            gap = min(gap, (float(across[j]), tuple(self.names[w] if w >= 0 else '' for w in (whose[j], whose[j - RAYS // 2]))))
            ahead, whose = self._fan(a, way[None])
            through |= {self.names[whose[0]]} if ahead[0] < np.linalg.norm(b - a) else set()
        return Told(deep[0], deep[1], sorted(through), gap[0], gap[1])
