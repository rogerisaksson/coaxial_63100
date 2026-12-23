"""Per-limb native C world and board shared-library wrappers (`tools.cores.native`)."""
import ctypes

from coaxial.model.thermal_app import APPLICATIONS
from tools.cores import fakeboard, thermal
from tools.emu import world as worlds

#: A board's seed, its unit beside: tools.emu seeds each node's front end from its UID.
SEED = 0x63100000


class World:
    """A limb's world (board/emu/worlds): the world core's library, a copy a limb, its nodes
    the limb's motors."""

    def __init__(self, name, lib):
        self.spec = worlds.load(name)
        self.lib = lib
        worlds.typed(lib)
        for call in ('emu_world_motor', 'emu_world_drag', 'emu_world_model', 'emu_plant_reset'):
            getattr(lib, call).restype = None
        lib.emu_world_drag.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float]
        lib.emu_world_model.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float]
        lib.emu_plant_reset.argtypes = [ctypes.c_int]
        nodes = self.spec['nodes']
        body = self.spec.get('body', {})
        lib.emu_world_reset(len(nodes))
        lib.emu_world_body(worlds.BodyRow(worlds.BODIES[body.get('kind', 'ground')], *worlds.values(body, worlds.BODY)))
        for node, spec in enumerate(nodes):
            load = spec.get('load', {})
            lib.emu_world_load(node, worlds.LoadRow(worlds.LOADS[load.get('kind', 'free')], *worlds.values(load, worlds.LOAD)))
            lib.emu_plant_attach(node, worlds.MotorRow(*worlds.motor(spec['motor'], self.spec.get('link'))))
        self.step = ctypes.cast(lib.emu_plant_step, ctypes.c_void_p).value
        self.shaft = ctypes.cast(lib.emu_plant_state, ctypes.c_void_p).value

    def pole_pairs(self, node):
        return worlds.motor(self.spec['nodes'][node]['motor'])[4]


class Board:
    """One board powered on: a copy of the library, on its world's `node` if it has one."""

    def __init__(self, lib, afe, unit, world=None, node=0, hand=None, lock=None):
        """`hand`: (position, flags) as a bootloader leaves them, else none left."""
        self.lib = lib
        self._lock = lock
        lib.fake_hear.argtypes = [ctypes.c_uint8, ctypes.c_uint8]
        lib.fake_said.restype = ctypes.c_uint16
        lib.fake_said.argtypes = [ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint8), ctypes.c_uint16]
        lib.native_run.argtypes = [ctypes.c_uint32]
        lib.native_stall.argtypes = [ctypes.c_uint32]
        lib.native_run_to.argtypes = [ctypes.c_uint64]
        lib.native_lockstep.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_int,
                                        ctypes.c_uint64, ctypes.c_uint64, ctypes.c_uint64]
        lib.native_lockstep.restype = None
        lib.native_seconds.restype = ctypes.c_double
        lib.native_shaft_degrees.restype = ctypes.c_double
        lib.native_afe.argtypes = [ctypes.c_double] * 5 + [ctypes.c_uint32]
        lib.native_world.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int,
                                     ctypes.c_double]
        lib.native_hand.argtypes = [ctypes.c_uint8] * 3
        lib.native_angle.argtypes = [ctypes.c_double]
        lib.native_imu.argtypes = [ctypes.POINTER(ctypes.c_double)]
        lib.native_pilot.argtypes = [ctypes.c_double] * 3
        lib.native_link.argtypes = [ctypes.c_double]
        lib.native_room.argtypes = [ctypes.c_double] * 3
        lib.native_airspeed.argtypes = [ctypes.c_double]
        if hand is not None:
            lib.native_hand(unit, *hand)
        lib.native_open()
        lib.native_afe(*afe, SEED | unit)
        lib.native_link((world.spec if world else {}).get('link', worlds.LINK_VOLTS))
        if world is not None:
            lib.native_application(APPLICATIONS.index(worlds.mounted(world.spec)))
        if world is not None and node < len(world.spec['nodes']):
            lib.native_world(world.step, world.shaft, node, world.pole_pairs(node))
        self.unit = unit
        self.run_to = ctypes.cast(lib.native_run_to, ctypes.c_void_p).value
        self._out = (ctypes.c_uint8 * fakeboard.ANSWER)()

    def _with_lock(self, call):
        if self._lock is not None:
            with self._lock:
                return call()
        return call()

    def said(self, port):
        """What the board sent on `port` since the last call."""
        def _take():
            n = self.lib.fake_said(port, self._out, fakeboard.ANSWER)
            return bytes(self._out[:n])
        return self._with_lock(_take)

    def seconds(self):
        return self._with_lock(self.lib.native_seconds)

    def stall(self, us):
        """main() held `us` of the board's clock from now, the limb's pace running it on: a loop that stalls - time,
        the interrupts and the STO keepalive's burst running, no pass to renew the burst. A fault injected."""
        self._with_lock(lambda: self.lib.native_stall(int(us)))

    def temperatures(self):
        """The world's NTC element, MCU die and A1335 die under this board, C."""
        out = (ctypes.c_double * 3)()
        self._with_lock(lambda: self.lib.native_temperatures(out))
        return tuple(out)

    def nodes(self):
        """The world's thermal nodes under this board, C, thermal.h's order."""
        out = (ctypes.c_double * len(thermal.NODES))()
        self._with_lock(lambda: self.lib.native_nodes(out))
        return tuple(out)

    def squares(self):
        """Each leg's mean square in the world since the last call, A^2."""
        out = (ctypes.c_double * 4)()
        self._with_lock(lambda: self.lib.native_squares(out))
        return tuple(sq / out[3] for sq in out[:3]) if out[3] > 0.0 else (0.0, 0.0, 0.0)
