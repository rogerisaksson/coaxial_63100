"""The robot's fake camera: its eye's frames shot and its map kept in a process of its own.

A look's frame (`sight_eyes.Eyes.stereo`) the robot's two eyes drawn and matched on the card - its stereo's
disparity, not the renderer's depth (`sight_eyes.Eyes.shot`'s) -; its map and its things (`sight.Keep`);
both off the robot's loop, in `python -m machine.eyes.camera` - a process beside its own
(`machine.process.aside`) -, on its model as its world holds it (MuJoCo's binary, sent as the
robot's camera starts: its renderer laid beside the robot's laying) posed as its world's last step
left it (POSES) and laid as the robot's scene lays it (PLACED): the same pixels, its renderer drawing the same
looks in turn. Shot in the robot's loop, a look's two renders were 17 ms of it and its frame 615 KB down the
pipe. A look's things reach the robot a look later, LOOK_S, whatever the wall's pace: its loop waits
on the camera only when it is slower than that.

    cam = Camera(world)                  # the robot's eyes and its map apart, its model sent them as they boot
    cam.ready()                          # its renderer laid: waited for once, before the robot's first pass (`worker.readied`)
    cam.look(world, t, head)             # LOOK_S apart: the last look's things taken, this one's world sent
    things = cam.told()                  # [(kind, centre, half, turn, id, clear)] as `sight_eyes.told`'s
    t, head, gz = cam.shown              # the time, its head and its gaze they were shot at, a look before
    view = cam.view()                    # (thumbnail, hulls) of the last look told (`sight.Keep.view`)
    cam.close()
"""
from contextlib import suppress
import queue
import threading
from typing import NoReturn

from machine import libm_bound
from machine.process import aside
from machine.eyes import sight, sight_eyes
from machine.errors import MachineError

#: What MuJoCo's scene reads of the robot's world's data as its eyes draw it (`sight_eyes.Eyes`): the robot's
#: bodies', geoms', sites', cameras', lights' and tendons' poses as its world's last step left them -
#: copied into a data of their own, the same pixels.
POSES = ('xpos', 'xquat', 'xmat', 'geom_xpos', 'geom_xmat', 'site_xpos', 'site_xmat', 'cam_xpos', 'cam_xmat',
         'light_xpos', 'light_xdir', 'ten_wrapadr', 'ten_wrapnum', 'wrap_obj', 'wrap_xpos', 'ten_length')
#: What the robot's scene's laying writes into its model as it runs (`floor.lay`): its geoms'
#: sizes and places.
PLACED = ('geom_size', 'geom_pos')
#: What the robot's map apart says once warm (`main`): no things, no view, no looks, no floor, no treads - its own till
#: its first look's reach it.
READY = ([], None, 0, None, None)


class _Posed:

    """The robot's model as its world sent it (MuJoCo's binary) and a data of its own, posed as each look says;
    the robot's eyes on it."""

    def __init__(self, binary):
        mujoco = libm_bound.mujoco()
        self.model = mujoco.MjModel.from_binary_path('robot.mjb', {'robot.mjb': binary})
        self.data = mujoco.MjData(self.model)
        self.eyes = sight_eyes.Eyes(self)

    def shot(self, poses, placed, head, gz=(0.0, 0.0), held=None):
        """A look's frame of the robot's world posed and laid so: its two eyes drawn and matched on the
        card, laid by its servos' gaze `gz` as it holds its eyes at it (`held`,
        `sight_eyes.Eyes.stereo`) - the robot's stereo's own disparity, the renderer's depth never its own
        (`truth`)."""
        for name, a in poses.items():
            getattr(self.data, name)[...] = a
        for name, a in placed.items():
            getattr(self.model, name)[...] = a
        return self.eyes.stereo(self, head, gz, held)


def main():
    """The robot's eyes and its map apart (`aside.serve`): its model first - its renderer laid and the
    robot's stereo's card started on blank pictures (`sight_eyes.Eyes.warmed`), no frame drawn - and READY said, then each
    look's world - its poses and its laying - shot (`_Posed.shot`) and taken into the robot's map (`sight.Keep.took`),
    its things, its view and its looks said back. No frame before the robot's first look: the card's multisampling
    tells a frame's pixels by the frames drawn before it and the wall's time between them - 6 to 17 of a frame's a
    least bit off, the same scene; none without it -, so one drawn here moved the robot's door errand's end. The
    robot's card's start moves no frame and no match - the same to the bit over 40 frames - but its second look is its
    own 0.5 s sooner, and by the wall's time, as by its loop's pace, its eyes' frames tell its errands' ends."""
    # placed on the shared `Aside` helper core (`aside.serve`), off active loop caches and Renode buses
    keep, kept = sight.Keep(), {}

    def took(ask):
        binary, poses, placed, head, gz, held, unfloor, lane = ask
        if binary is not None and 'world' in kept:
            kept['world'].eyes.close()
        if binary is not None:
            kept['world'] = _Posed(binary)
        if poses is None:
            kept['world'].eyes.warmed()
            return READY
        if unfloor:
            keep.forget()
        keep.took(*kept['world'].shot(poses, placed, head, gz, held), drift=head.get('drift'))
        seen = None if lane is None else (lane,) + keep.relief.told(lane)
        return sight_eyes.told(keep), keep.view(), keep.map.looks, keep.fix, seen
    try:
        aside.serve(took)
    finally:
        if 'world' in kept:
            kept['world'].eyes.close()


class Camera:

    """The robot's fake camera on a world: its eyes and its map apart (`main`, this tree's own), its world's poses
    sent each look; `looks` the looks its map has taken, as the last told says."""

    def __init__(self, world):
        self._told_q = queue.Queue()
        self._aside = aside.Aside('machine.eyes.camera', "the robot's camera's map apart").start()
        try:
            self._aside.heard(self._told_q)
            # no look in flight, the robot's map apart's READY owed: its things the robot's own till its
            # first look's reach it; a look laid onto its floor (`sight.Keep.took`) its own
            # to take once (`fixed`)
            self.looked_at, self.sent, self.things, self.seen, self.looks, self.fix = None, False, [], None, 0, None
            self.floor, self.lane = None, None
            self.shot, self.shown, self._ready = None, None, True
            # the robot's model sent by a thread of its own, its write the first down the pipe (`_said`): the robot's map
            # apart booting, its 3 MB written here held the robot's laying till it read them
            warm = (_binary(world.model), None, None, None, None, None, False, None)

            def _send_warm():
                with suppress(MachineError):
                    self._aside.send(warm)

            self._warming = threading.Thread(target=_send_warm, daemon=True)
            self._warming.start()
        except BaseException:
            self._aside.close()
            raise

    def ready(self):
        """The robot's map apart booted and its model's renderer laid there (`main`), its READY taken: waited
        for once, before the robot's first pass (`worker.readied`) or at its second look; itself."""
        if self._ready:
            self._told()
            self._ready = False
        return self

    def due(self, now):
        """Whether a look is due at `now`: the robot's first, or LOOK_S after its last."""
        return self.looked_at is None or not now - self.looked_at < sight_eyes.LOOK_S

    def look(self, world, now, head, gz=(0.0, 0.0), held=None, waited=True, unfloor=False):
        """A look LOOK_S after the last at `now`: the last one's things taken - waited for while the robot's
        map takes it, its READY first after the robot's first look, which waits on none: waited on there, the
        robot's map apart's boot, its renderer's laying and its first shot held the robot's first world second
        3 s and more -, `shown` the (time, head, gaze) they were shot at, none before a look's; this one's
        world sent to be shot from its `head` {pos, quat} as its estimate has it - and `drift`, how far the robot may
        stand off that (`sight.Keep.took`) - at the robot's gaze `gz`, its gimbals as it holds them (`held`,
        `gaze.held`), its floor's treads to be read along `self.lane` (`relief.asked`; None not); whether one was.
        Not `waited` - the robot's eyes not its own (SIGHT 0: its registry on the world's boxes, its camera
        its page's view alone) -, nothing is waited for: what its map apart has said is taken, and a look
        still in flight leaves this one's world unsent, its looks due as ever (`_drained`)."""
        if not self.due(now):
            return False
        if not waited and self._drained():
            self.looked_at = now
            return True
        if self.sent:
            self.ready()
            self.things, self.seen, self.looks, self.fix, self.floor = self._told()
            self.sent = False               # its answer taken: a send cut after it leaves no look in flight to wait on
        self._said((None, {k: getattr(world.data, k) for k in POSES}, {k: getattr(world.model, k) for k in PLACED},
                    head, tuple(map(float, gz)), None if held is None else {s: tuple(map(float, a)) for s, a in held.items()},
                    bool(unfloor), self.lane))
        self.shown, self.shot = self.shot, (now, head, tuple(map(float, gz)))
        self.looked_at, self.sent = now, True
        return True

    def _drained(self):
        """Whether a look is still in flight, what the robot's map apart has said taken without a wait - its
        READY first, then a look's things, view and looks."""
        while True:
            try:
                told = self._told_q.get_nowait()
            except queue.Empty:
                return self.sent
            if told is None:
                self._gone()
            if self._ready:
                self._ready = False
                continue
            self.things, self.seen, self.looks, self.fix, self.floor = told
            self.sent = False

    def _told(self):
        """The look in flight's things, view and looks - the robot's map apart's READY first -; raises if it
        ended without them."""
        told = self._told_q.get()
        if told is None:
            self._gone()
        return told

    def _gone(self) -> NoReturn:
        """The robot's map apart ended without its answer: nothing is in flight any more, all of it closed, why raised."""
        self._ready, self.sent = False, False
        why = self._aside.ended()
        self.close()
        raise MachineError(why)

    def _said(self, frame):
        self._warmed()
        self._aside.send(frame)

    def _warmed(self):
        """The robot's warm ask written whole (`__init__`): a write after it its own, not amid it."""
        if self._warming is not None:
            self._warming.join()
            self._warming = None

    def told(self):
        return self.things

    def fixed(self):
        """The last look laid onto the robot's floor (`sight.Keep.took`: fix, information, eye, its grey's fit), once:
        None after it is taken."""
        fix, self.fix = self.fix, None
        return fix

    def floored(self):
        """The last look's treads along the lane it was asked (`relief.Relief.seen`: the lane, its profile), once: None
        after it is taken."""
        floor, self.floor = self.floor, None
        return floor

    def view(self):
        return self.seen

    #: How long the camera's process may take to end, s.
    CLOSE_WAIT_S = 5.0

    def close(self, wait=CLOSE_WAIT_S):
        """The robot's map apart ended (`aside.Aside.close`), its warm ask written first."""
        try:
            if self._warming is not None:
                self._warming.join(timeout=min(1.0, wait))
        finally:
            self._aside.close(wait)
            if self._warming is not None:
                self._warming.join(timeout=0.5)
                self._warming = None
            self._ready, self.sent = False, False


def _binary(model):
    """`model` as MuJoCo's binary (mj_saveModel): the robot's model whole, its textures too, as the robot's world
    holds it now."""
    import numpy as np
    mujoco = libm_bound.mujoco()
    buf = np.empty(mujoco.mj_sizeModel(model), np.uint8)
    mujoco.mj_saveModel(model, None, buf)
    return buf.tobytes()


if __name__ == '__main__':
    main()
