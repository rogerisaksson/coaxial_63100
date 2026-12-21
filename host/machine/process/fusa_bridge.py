"""Hard-RT FuSa supervisor bridge connecting FuSta commands to Coaxial 63100 (STM32H753) buses."""
import math
from contextlib import suppress
from typing import Any

from machine.errors import MachineError
from tools.cores import fusa

#: Exceptions raised by a Coaxial 63100 rig link write or disarm call.
_RIG_FAULTS = (OSError, TimeoutError, RuntimeError, MachineError)

#: Default FuSta link watchdog timeout (s) and max consecutive stale RS-485 frames before STO.
DEFAULT_WATCHDOG_S: float = 0.25
DEFAULT_MAX_STALE: int = 8
#: Default envelope bounds when caller omits explicit per-node limits (rad, rad/s, N m/rad, N m).
DEFAULT_POS_BOUND_RAD: float = math.pi
DEFAULT_SLEW_MAX_RAD_S: float = 20.0
DEFAULT_KP_MAX: float = 2000.0
DEFAULT_LIM_MAX: float = 200.0
#: Default watchdog (s) and rotor speed/slew ceilings (rad/s, rad/s^2) for live node bridges.
DEFAULT_NODE_WATCHDOG_S: float = 5.0
DEFAULT_ROTOR_MAX_RAD_S: float = 3000.0
DEFAULT_ROTOR_SLEW_RAD_S2: float = 50000.0


class FuSaBridge:
    """Supervises cyclic FuSta setpoints via C11 `wbc_fusa_t` before driving STM32H753 nodes."""

    def __init__(self, n_nodes: int, *, watchdog_s: float = DEFAULT_WATCHDOG_S,
                 max_stale: int = DEFAULT_MAX_STALE, pos_lo: Any = None, pos_hi: Any = None,
                 slew_max: Any = None, kp_max: Any = None, lim_max: Any = None):
        """Initialize the 64-byte aligned C11 FuSa supervisor for `n_nodes` Coaxial 63100 boards."""
        self.sup = fusa.FuSaSupervisor(n_nodes, watchdog_s=watchdog_s, max_stale=max_stale)
        self.n_nodes = self.sup.n_nodes
        self.rtu_frames = 0
        self._load_bounds(pos_lo, pos_hi, slew_max, kp_max, lim_max)

    def _load_bounds(self, pos_lo: Any, pos_hi: Any, slew_max: Any, kp_max: Any, lim_max: Any) -> None:
        raw = self.sup.raw
        for i in range(self.n_nodes):
            raw.pos_lo[i] = float(pos_lo[i]) if pos_lo is not None else -DEFAULT_POS_BOUND_RAD
            raw.pos_hi[i] = float(pos_hi[i]) if pos_hi is not None else DEFAULT_POS_BOUND_RAD
            raw.slew_max[i] = float(slew_max[i]) if slew_max is not None else DEFAULT_SLEW_MAX_RAD_S
            raw.kp_max[i] = float(kp_max[i]) if kp_max is not None else DEFAULT_KP_MAX
            raw.lim_max[i] = float(lim_max[i]) if lim_max is not None else DEFAULT_LIM_MAX

    def heartbeat(self) -> None:
        """Reset link watchdog age upon receiving a verified FuSta frame or heartbeat."""
        self.sup.heartbeat()

    def ingest_seq(self, seq: int) -> bool:
        """Validate modular uint32 sequence freshness; return True when accepted."""
        return self.sup.ingest_seq(seq)

    def step(self, dt: float, pos: Any, *, feed: Any = None, kp: Any = None, lim: Any = None,
             bus_stale: int = 0, estop: int = 0) -> int:
        """Run one branchless C11 FuSa pass and return 1 if ISO 13849 STO is active."""
        raw = self.sup.raw
        for i in range(self.n_nodes):
            raw.cmd_pos[i] = float(pos[i])
            raw.cmd_feed[i] = float(feed[i]) if feed is not None else 0.0
            raw.cmd_kp[i] = float(kp[i]) if kp is not None else 0.0
            raw.cmd_lim[i] = float(lim[i]) if lim is not None else raw.lim_max[i]
        sto = self.sup.step(dt, bus_stale=bus_stale, estop=estop)
        self.rtu_frames += 1
        return sto

    def rtu_registers(self) -> tuple[list[int], list[int], list[int], list[int]]:
        """Return quantized `(pos_urad, kp_mnm_rad, feed_mnm, lim_mnm)` matching `wbc_sil.c`."""
        r, n = self.sup.raw, self.n_nodes
        return ([int(r.rtu_pos[i]) for i in range(n)], [int(r.rtu_kp[i]) for i in range(n)],
                [int(r.rtu_feed[i]) for i in range(n)], [int(r.rtu_lim[i]) for i in range(n)])

    def apply_rigs(self, rigs: Any, sto_active: int) -> int:
        """Apply supervised targets to connected Coaxial 63100 rigs; disarm immediately on STO."""
        faults = 0
        for i, rig in enumerate(rigs):
            if i >= self.n_nodes:
                break
            try:
                if sto_active:
                    rig.board.drive.off()
                    rig.gates.off()
                else:
                    rig.board.drive.write(theta=float(self.sup.raw.out_pos[i]))
            except _RIG_FAULTS:
                faults += 1
        return faults

    def disarm_rigs(self, rigs: Any) -> None:
        """Force drives and gates off across all connected Coaxial 63100 rigs."""
        for rig in rigs:
            with suppress(*_RIG_FAULTS):
                rig.board.drive.off()
                rig.gates.off()

    def snapshot(self) -> dict[str, object]:
        """Telemetry dictionary embedded in FuSta state updates."""
        snap = self.sup.snapshot()
        snap['rtu_frames'] = self.rtu_frames
        return snap

    def supervise_state(self, state: Any, dt: float) -> tuple[dict[str, object], dict[str, Any]]:
        """Step C11 FuSa supervision on `state` and return `(snapshot, supervised_state)` with clamped/STO targets."""
        estop = int(bool(state.get('estop'))) if isinstance(state, dict) else 0
        sto = self.step(dt, extract_targets(state, self.n_nodes), estop=estop)
        snap = self.snapshot()
        if not isinstance(state, dict):
            return snap, {'estop': bool(sto), 'fusa_sto': bool(sto)}
        supervised: dict[str, Any] = dict(state)
        raw = self.sup.raw
        angles = state.get('angles')
        if isinstance(angles, dict) and angles:
            clamped = {}
            for i, (name, val) in enumerate(angles.items()):
                clamped[name] = math.degrees(float(raw.out_pos[i])) if i < self.n_nodes else float(val)
            supervised['angles'] = clamped
        rotors = state.get('rotors')
        if isinstance(rotors, (list, tuple)) and rotors:
            clamped_r = []
            for i, row in enumerate(rotors):
                if isinstance(row, dict) and i < self.n_nodes:
                    clamped_r.append(dict(row, ask=0.0 if sto else float(raw.out_pos[i])))
                else:
                    clamped_r.append(row)
            supervised['rotors'] = type(rotors)(clamped_r)
        supervised['estop'] = bool(sto) or bool(state.get('estop'))
        supervised['fusa_sto'] = bool(sto)
        return snap, supervised

    def step_state(self, state: Any, dt: float) -> dict[str, object]:
        """Extract joint/rotor targets from `state`, step C11 FuSa supervision, return snapshot."""
        return self.supervise_state(state, dt)[0]


def extract_targets(state: Any, n_nodes: int) -> list[float]:
    """Extract up to `n_nodes` target values (rad or rad/s) from a FuSta world state dict."""
    out = [0.0] * max(0, int(n_nodes))
    if not isinstance(state, dict) or not out:
        return out
    angles = state.get('angles')
    if isinstance(angles, dict) and angles:
        for i, val in enumerate(list(angles.values())[:len(out)]):
            out[i] = math.radians(float(val))
        return out
    rotors = state.get('rotors')
    if isinstance(rotors, (list, tuple)) and rotors:
        for i, row in enumerate(rotors[:len(out)]):
            if isinstance(row, dict):
                out[i] = float(row.get('ask', row.get('w', 0.0)))
    return out


def for_rotors(n_rotors: int, *, watchdog_s: float = DEFAULT_NODE_WATCHDOG_S,
               max_rad_s: float = DEFAULT_ROTOR_MAX_RAD_S) -> FuSaBridge:
    """Build a `FuSaBridge` supervising `n_rotors` nonnegative rotor speed targets (rad/s)."""
    n = max(0, int(n_rotors))
    bridge = FuSaBridge(n, watchdog_s=watchdog_s, pos_lo=[0.0] * n, pos_hi=[float(max_rad_s)] * n,
                        slew_max=[DEFAULT_ROTOR_SLEW_RAD_S2] * n)
    bridge.heartbeat()
    return bridge
