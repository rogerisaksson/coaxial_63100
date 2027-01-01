"""The robot's two eyes: their pose, the picture each takes, and the points a pair of pictures tells."""
import atexit
import math
import weakref

from machine import blas, libm, libm_bound
from machine.eyes.stereo import BASELINE_M, EY, FOVY_DEG, H, W, numpy_once
from machine.eyes.voxels import X_M, Z_M
from machine.eyes import epipolar, gimbal, ground, instances, opengl, squint, surfaces

#: A look's points every EVERY'th pixel each way: at 640 x 480 the robot's map's 19 200 points a look as at
#: 320 x 240 every second - its cost theirs, 45 ms a look against 161 every second -, each point's depth twice
#: as fine.
EVERY = int(EY['every'])

#: A look LOOK_S apart. What the robot has not seen is open: its way is planned through it and again
#: as it sees - held shut, a target unseen had no way and every first word a look round first, 14 s on
#: 23 steps.
LOOK_S = float(EY['look_s'])

#: How far a look's pixels are kept (`Eyes.shot`), across the robot's map's floor (X_M, Z_M), m: its map takes
#: those within FAR_M (`voxels.Map.add`), its picture tells the rest by their look (`Keep.hulls`).
REACH_M = math.hypot(X_M[1] - X_M[0], Z_M[1] - Z_M[0])


#: How far apart two pictures of noise are laid to match (`matched_once`), px.
NOISE_PX = 12


def focal():
    """The focal length, px."""
    return (H / 2.0) / libm.tan(math.radians(FOVY_DEG) / 2.0)


def eye_pose(head, turn=None, at=gimbal.EYES):
    """(the left eye's place `at`, the frame `turn` (3, 3) - the robot's eye's at rest by default -, both in its
    head's) in its `head`'s {pos, quat} frame."""
    np = numpy_once()
    w, x, y, z = head['quat']
    R = np.array([[1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
                  [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
                  [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)]])
    turn = gimbal.mounted() if turn is None else turn
    return np.asarray(head['pos'], float) + blas.mm(R, np.asarray(at, float)), blas.mm(R, turn)


def matched_once():
    """A look's match whole, of two pictures of noise a few pixels apart as the robot's gimbals hold its eyes at rest: where a card answers each kernel of it is built, and kept by CuPy for
    every process after. Begun as the robot's eyes opened it was 13 s of its first look."""
    np, fine = numpy_once(), epipolar.FINE
    noise = np.random.default_rng(1).integers(0, 255, (H, W + NOISE_PX, 3), dtype='uint8').repeat(fine, 0).repeat(fine, 1)
    left, right = noise[:, :fine * W], noise[:, fine * NOISE_PX:]
    (lr, lc), (rr, rc) = [(gimbal.eye(side, (0.0, 0.0), True), gimbal.place(side, (0.0, 0.0), True)) for side in ('left', 'right')]
    *look, laid = epipolar.matched(left, right, lr, rr, rc - lc)
    squint.Squint().told(laid, look, (lr, rr, rc - lc), (0.0, 0.0))


class Seen:

    """One look: both eyes' images (H, W, 3) uint8 and the left eye's pose - the renderer's, till
    `Keep.look` lays the robot's own -, its pictures' lay (`epipolar.Laid`'s beta, fv, baseline)."""

    def __init__(self, left, right, at, turn, lay=None):
        self.left, self.right, self.at, self.turn = left, right, at, turn
        self.lay = (0.0, focal(), BASELINE_M) if lay is None else lay


def _closed(eyes):
    """At the process's exit, eyes still alive closed (`Eyes.close`), before EGL's own end: registered after it, a
    weak reference - one closed as it went held nothing."""
    alive = eyes()
    if alive is not None:
        alive.close()


class Eyes:

    """The renderer on a world's model, both cameras; closed at its process's exit (`close`)."""

    def __init__(self, world):
        mujoco = libm_bound.mujoco()
        # the robot's eyes' frames drawn without the card's multisampling, the model's own kept for what else draws
        # it: multisampled, a frame's pixels told by the frames drawn before it and the wall's time between them
        # (`camera.main`), the robot's camera apart and its map here took 101 to 107 things of the same looks
        quality = world.model.vis.quality
        samples, quality.offsamples = quality.offsamples, 0
        opengl.laid()        # a software OpenGL where one is named: a Windows with no driver
        try:
            self.renderer = mujoco.Renderer(world.model, epipolar.FINE * H, epipolar.FINE * W)
        finally:
            quality.offsamples = samples
        try:
            ground.speckled(world.model)
            self.ids = {side: world.model.camera('eye_%s' % side).id for side in ('left', 'right')}
            self.squint, self.laid, self.held = squint.Squint(), None, {'left': (0.0, 0.0), 'right': (0.0, 0.0)}
        except BaseException:
            self.renderer.close()
            raise
        self._end = lambda r=weakref.ref(self): _closed(r)
        atexit.register(self._end)

    def close(self):
        """The eyes' renderer's GL context let go while GL is there: left to its deallocator, it was freed after
        EGL had ended and raised an EGLError at the interpreter's end (CI's runner, MUJOCO_GL=egl, Python 3.14).
        The renderer's own close frees what is there once, so its deallocator after it frees nothing."""
        if self._end is not None:
            atexit.unregister(self._end)
            self._end = None
        self.renderer.close()

    def see(self, world):
        d = world.data
        shots = {}
        for side in ('left', 'right'):
            self.renderer.update_scene(d, camera=self.ids[side])
            shots[side] = self.renderer.render().copy()
        i = self.ids['left']
        return Seen(shots['left'], shots['right'], d.cam_xpos[i].copy(),
                    d.cam_xmat[i].reshape(3, 3).copy())

    def warmed(self):
        """The robot's stereo's card started - two blank pictures laid where its gimbals are held and matched
        (`epipolar.matched`) -, nothing of its own moved (`held`, `squint`, `laid`) and no frame drawn: a camera's
        first match took 683 ms of the card's start, one after it 28."""
        blank = numpy_once().zeros((epipolar.FINE * H, epipolar.FINE * W, 3), 'uint8')
        (lr, lc), (told, rc) = [(gimbal.eye(s, a, True), gimbal.place(s, a, True)) for s, a in self.held.items()]
        epipolar.matched(blank, blank, lr, blas.mm(told, self.squint.turn()), rc - lc)

    def stereo(self, world, head, gz=(0.0, 0.0), held=None):
        """A look's frame (seen, disparity, kept) at the robot's servos' gaze `gz`: both eyes' pictures laid by
        their turns and places as its calibration told it them - each gimbal where its pushrods' play leaves it by
        how it turned them (`held`: its own, each command's, `gaze.held`; else played from the last look's) -, its
        right eye's as its pictures told it past it (`squint.Squint`), and matched (`epipolar.matched`), a step's
        smear let go (`surfaces.kept`), told on by the look; at its `head` {pos, quat} as its estimate has it - on
        the CPU too: CI's runner (Mesa's frames) told no chair from the renderer's own depth (`shot`), 4.13 m off,
        and one from its match."""
        seen, start = self.see(world), None
        self.held = dict(held) if held is not None else {
            s: gimbal.played(self.held[s], gimbal.angles(s, gz, True), s, True) for s in ('left', 'right')}
        (lr, lc), (told, rc) = [(gimbal.eye(s, a, True), gimbal.place(s, a, True)) for s, a in self.held.items()]
        for _ in range(int(EY['squint_iters'])):
            rr = blas.mm(told, self.squint.turn())
            left, right, disp, kept, laid = epipolar.matched(seen.left, seen.right, lr, rr, rc - lc)
            start, again = self.squint.told(laid, (left, right, disp, kept), (lr, rr, rc - lc), gz, start)
            if not again:
                break
        self.laid = laid
        return (Seen(left, right, *eye_pose(head, laid.planes, lc), lay=(laid.beta, laid.fv, laid.baseline_m)), disp,
                surfaces.kept(disp, kept, EVERY))

    def shot(self, world, head):
        """A look's frame (seen, disparity, kept) as the robot's fake camera gives it (`machine.eyes.camera`): the
        left eye's colour and the parallax its stereo would match from the renderer's own depth (`truth`), every
        pixel within REACH_M kept, laid at its `head` {pos, quat} as its estimate has it."""
        np = numpy_once()
        self.renderer.update_scene(world.data, camera=self.ids['left'])
        left, z = np.rint(_area(self.renderer.render())).astype(np.uint8), self.truth(world)
        kept = z < REACH_M
        at = gimbal.place('left', (0.0, 0.0), True)
        return (Seen(left, None, *eye_pose(head, gimbal.mounted('left', True), at)),
                np.where(kept, focal() * BASELINE_M / np.maximum(z, EY['depth_eps']), 0.0), kept)

    def truth(self, world):
        """The left eye's depth from the renderer's own buffer, m, each pixel its area's mean (`_area`): the
        measure to hold the stereo to, never the robot's own."""
        self.renderer.enable_depth_rendering()
        try:
            self.renderer.update_scene(world.data, camera=self.ids['left'])
            return _area(self.renderer.render())
        finally:
            self.renderer.disable_depth_rendering()


def _area(a):
    """(H, W, ..) float: a finer picture's (`epipolar.FINE`) pixels' means, each of the robot's own its
    area's."""
    f = epipolar.FINE
    return numpy_once().asarray(a, float).reshape((H, f, W, f) + a.shape[2:]).mean(axis=(1, 3))


def depth(disp):
    """Depth along the eye's axis, m, from a disparity."""
    return focal() * BASELINE_M / numpy_once().maximum(disp, EY['disp_eps'])


def points(seen, disp, kept, every=EVERY):
    """World (x, y, z), colours (r, g, b) and pixels (row, col) of the kept pixels, every
    `every`th row and column (`epipolar.points`)."""
    np = numpy_once()
    from tools.cores import vision_regions
    got = vision_regions.lattice(kept, disp, seen.left, every)
    rows, cols, far, rgb = _lattice_twin(kept, disp, seen.left, every) if got is None else got
    cam = epipolar.points(rows, cols, far, *seen.lay)
    return blas.mm(cam, seen.turn.T) + seen.at, rgb.astype(np.float32) / EY['rgb_max'], rows, cols


def _lattice_twin(kept, disp, rgb, every):
    """((n,) rows, (n,) columns, (n,) disparities, (n, 3) colours) of the pixels `kept` on every `every`th row and
    column, in row order: the bit-exact oracle of `vision_voxel.c`'s `vs_lattice`."""
    rows, cols = (at * every for at in numpy_once().nonzero(kept[::every, ::every]))
    return rows, cols, disp[rows, cols], rgb[rows, cols]


def told(keep):
    """[(kind, centre, half sizes, turn, id, clear)] of what the robot's map tells (`voxels.Map.things`) as
    `world.props()` gives the room's boxes, each thing's id and whether the space over it is seen clear with it:
    its registry's looks (`machine.eyes.registry`) from its eyes - the last look's objects (`instances`) in place
    of those of its map's they are, where its segmenter is."""
    things = keep.map.things()[0]
    return instances.merged(things, keep.objects, keep.map) if keep.objects else things
