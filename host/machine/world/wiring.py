"""Board bus and native SIL wiring lifecycle for `machine.world.physics.World`."""
import atexit
from typing import Any

from machine.body.figure import JOINTS
from machine.rig.buses import Block, Buses


def wire_buses(world, limbs, mj_cfg, envelope, reflected, rotor_ff):
    """Attach `world` to per-limb Modbus bus processes over shared memory, closing any prior bus wiring."""
    if world.buses is not None:
        world.buses.close()
        world.block.close()
        world.buses, world.block, world.bus_of = None, None, {}
    block: Any = Block(len(JOINTS), len(limbs))
    try:
        block.gains[:] = world.gains.ravel()
        block.limit[:] = world.limit
        block.air[:] = block.rds[:] = world._np.ones(len(JOINTS))
        block.envelope[0] = envelope
        block.drive[:] = world._np.array(mj_cfg['heat']).ravel()
        block.rotor[:] = reflected * rotor_ff * world._np.array(mj_cfg['armature'])
        block.scale[:] = world._np.ones(len(JOINTS))
        block.emf[:] = world._np.array(mj_cfg['emf'])
        block.ohm[:] = world._np.array(mj_cfg['phase_ohm'])
        block.volts[0] = float(mj_cfg['pack_phase_v'])
        for i, r in world.pairs:
            block.pair[i], block.pair[r] = r + 1, -(i + 1)
        world.buses = Buses(block, limbs)
    except BaseException:
        block.close()
        raise
    world.block, world.bus_of = block, world.buses.of
    atexit.unregister(world.close)
    atexit.register(world.close)


def wire_native(world):
    """Attach `world` to a `native://` STM32H753 board a drive across five extremity buses, closing any prior wiring."""
    from tools.cores.native_body import NativeBody
    if world.native_body is not None:
        world.native_body.close()
        world.native_body = None
    world.native_body = NativeBody(world)
    atexit.unregister(world.close)
    atexit.register(world.close)


def close(world):
    """Release bus processes, native SIL boards, shared memory block, and exit hooks for `world`."""
    atexit.unregister(world.close)
    native_body, world.native_body = world.native_body, None
    buses, block = world.buses, world.block
    world.buses, world.block, world.bus_of = None, None, {}
    if native_body is not None:
        native_body.close()
    if buses is not None:
        buses.close()
    if block is not None:
        block.close()
