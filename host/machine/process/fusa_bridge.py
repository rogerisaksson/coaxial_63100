"""Hard-RT FuSa supervisor bridge connecting FuSta commands to Coaxial 63100 (STM32H753) buses."""
import math
import threading
import time
from contextlib import suppress
from typing import Any

from machine.errors import MachineError
from tools.cores import fusa

#: Exceptions raised by a Coaxial 63100 rig link write or disarm call.
_RIG_FAULTS = (OSError, TimeoutError, RuntimeError, MachineError)
#: Default RS-485 bus order (LA, LL, RL, RA, AX) matching `terminal.boards.ORDER` (20 physical boards).
BUS_ORDER: tuple[str, ...] = ('LA', 'LL', 'RL', 'RA', 'AX')
#: Physical RS-485 bus board joint names (`SIMULATED_BUSES` order, 'pelvis' -> 'spine'), 5 buses x 4 boards.
BUS_JOINTS: dict[str, tuple[str, ...]] = {
    'LA': ('left_shoulder', 'left_elbow', 'left_wrist', 'left_gripper'),
    'LL': ('left_hip', 'left_knee', 'left_ankle', 'left_foot'),
    'RL': ('right_hip', 'right_knee', 'right_ankle', 'right_foot'),
    'RA': ('right_shoulder', 'right_elbow', 'right_wrist', 'right_gripper'),
    'AX': ('spine', 'waist', 'neck', 'head'),
}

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
#: Wall-clock step dt floor (s), post-heartbeat idle slew cap (s), and watchdog fraction cap.
MIN_STEP_DT_S: float = 1e-4
IDLE_SLEW_DT_S: float = 0.05
IDLE_WD_SHARE: float = 0.5


class FuSaBridge:
    """Supervises cyclic FuSta setpoints via C11 `wbc_fusa_t` before driving STM32H753 nodes."""

    def __init__(self, n_nodes: int, *, watchdog_s: float = DEFAULT_WATCHDOG_S,
                 max_stale: int = DEFAULT_MAX_STALE, pos_lo: Any = None, pos_hi: Any = None,
                 slew_max: Any = None, kp_max: Any = None, lim_max: Any = None,
                 joint_names: Any = None):
        """Initialize the 64-byte aligned C11 FuSa supervisor for `n_nodes` Coaxial 63100 boards."""
        self.sup = fusa.FuSaSupervisor(n_nodes, watchdog_s=watchdog_s, max_stale=max_stale)
        self.n_nodes = self.sup.n_nodes
        self.joint_names: tuple[str, ...] | None = (
            tuple(str(j) for j in joint_names)[:self.n_nodes] if joint_names is not None else None)
        self.rtu_frames = 0
        now = time.perf_counter()
        self._lock = threading.RLock()
        self._step_t: float = now
        self._hb_t: float = now
        self._hb_fresh: bool = True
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
        with self._lock:
            self._hb_t = time.perf_counter()
            self._hb_fresh = True
            self.sup.heartbeat()

    def wall_dt(self, now_t: float | None = None) -> float:
        """Elapsed wall-clock step `dt` (s), bounding post-heartbeat idle wait so fresh links never false-trip STO.
        Read by time.perf_counter, `now_t` a reading of it: time.monotonic steps 15.6 ms on Windows before Python
        3.13, and the pass after a wait of `left_s` read the link's age on its watchdog, not past it."""
        with self._lock:
            now = time.perf_counter() if now_t is None else float(now_t)
            raw_dt = max(MIN_STEP_DT_S, now - self._step_t)
            had_hb = self._hb_fresh or (self._hb_t > self._step_t)
            self._hb_fresh = False
            self._step_t = now
            if not had_hb:
                return raw_dt
            hb_age = max(MIN_STEP_DT_S, now - self._hb_t)
            idle_cap = min(IDLE_SLEW_DT_S, IDLE_WD_SHARE * float(self.sup.raw.watchdog_s))
            return min(raw_dt, max(idle_cap, hb_age))

    def left_s(self) -> float:
        """Seconds the link watchdog has left from its age at the last pass: how long a supervising loop may wait
        for its next frame before it steps the watchdog without one, so silence trips STO on time."""
        with self._lock:
            raw = self.sup.raw
            return max(MIN_STEP_DT_S, float(raw.watchdog_s) - float(raw.link_age_s))

    def why(self) -> str:
        """The STO's causes in words, off the last pass: the E-stop, the bus's writes lost past their bound, the
        link silent past its watchdog."""
        with self._lock:
            raw = self.sup.raw
            causes = (['E-stop'] * bool(raw.estop_flag)
                      + ['%d writes lost in a row' % raw.bus_stale] * (raw.bus_stale > raw.max_stale)
                      + ['link silent %.1f s past its %.1f s watchdog' % (raw.link_age_s, raw.watchdog_s)]
                      * (raw.link_age_s > raw.watchdog_s))
            return ', '.join(causes) or 'no cause on its last pass'

    def ingest_seq(self, seq: int) -> bool:
        """Validate modular uint32 sequence freshness; return True when accepted."""
        with self._lock:
            return self.sup.ingest_seq(seq)

    def step(self, dt: float, pos: Any, *, feed: Any = None, kp: Any = None, lim: Any = None,
             bus_stale: int = 0, estop: int = 0) -> int:
        """Run one branchless C11 FuSa pass and return 1 if ISO 13849 STO is active."""
        with self._lock:
            raw = self.sup.raw
            for i in range(self.n_nodes):
                raw.cmd_pos[i] = float(pos[i])
                raw.cmd_feed[i] = float(feed[i]) if feed is not None else 0.0
                raw.cmd_kp[i] = float(kp[i]) if kp is not None else 0.0
                raw.cmd_lim[i] = float(lim[i]) if lim is not None else raw.lim_max[i]
            sto = self.sup.step(dt, bus_stale=bus_stale, estop=estop)
            self.rtu_frames += 1
            return sto

    def step_hold(self) -> int:
        """Step the watchdog while holding current supervised outputs; return 1 if STO is active."""
        with self._lock:
            raw = self.sup.raw
            return self.step(self.wall_dt(), [float(raw.out_pos[i]) for i in range(self.n_nodes)])

    def rtu_registers(self) -> tuple[list[int], list[int], list[int], list[int]]:
        """Return quantized `(pos_urad, kp_mnm_rad, feed_mnm, lim_mnm)` matching `wbc_sil.c`."""
        with self._lock:
            r, n = self.sup.raw, self.n_nodes
            return ([int(r.rtu_pos[i]) for i in range(n)], [int(r.rtu_kp[i]) for i in range(n)],
                    [int(r.rtu_feed[i]) for i in range(n)], [int(r.rtu_lim[i]) for i in range(n)])

    def apply_rigs(self, rigs: Any, sto_active: int) -> int:
        """Apply supervised targets to connected Coaxial 63100 rigs; disarm immediately on STO, the drive's off and
        the gates' each tried whatever the other raised. The calls refused, counted."""
        with self._lock:
            targets = [float(self.sup.raw.out_pos[i]) for i in range(self.n_nodes)]
        faults = 0
        for i, rig in enumerate(rigs):
            if i >= self.n_nodes:
                break
            calls = ((rig.board.drive.off, rig.gates.off) if sto_active
                     else (lambda r=rig, theta=targets[i]: r.board.drive.write(theta=theta),))
            for call in calls:
                try:
                    call()
                except _RIG_FAULTS:
                    faults += 1
        return faults

    def disarm_rigs(self, rigs: Any) -> None:
        """Force drives and gates off across all connected Coaxial 63100 rigs, each tried whatever the one before
        it raised."""
        for rig in rigs:
            for off in (rig.board.drive.off, rig.gates.off):
                with suppress(*_RIG_FAULTS):
                    off()

    def snapshot(self) -> dict[str, object]:
        """Telemetry dictionary embedded in FuSta state updates."""
        with self._lock:
            snap = self.sup.snapshot()
            snap['rtu_frames'] = self.rtu_frames
            return snap

    def _clamp_angles(self, angles: dict[str, Any]) -> dict[str, float]:
        """Return a copy of `angles` with supervised board slots replaced by FuSa `out_pos` (deg)."""
        raw = self.sup.raw
        if self.joint_names is None:
            return {name: (math.degrees(float(raw.out_pos[i])) if i < self.n_nodes else float(val))
                    for i, (name, val) in enumerate(angles.items())}
        clamped = dict(angles)
        for i, name in enumerate(self.joint_names):
            if name in clamped:
                clamped[name] = math.degrees(float(raw.out_pos[i]))
        return clamped

    def _clamp_rotors(self, rotors: Any, sto: int) -> Any:
        """Return a copy of `rotors` with supervised rotor `ask`s replaced by FuSa `out_pos` (0 on STO)."""
        raw = self.sup.raw
        clamped_r = [dict(row, ask=0.0 if sto else float(raw.out_pos[i]))
                     if (isinstance(row, dict) and i < self.n_nodes) else row
                     for i, row in enumerate(rotors)]
        return type(rotors)(clamped_r)

    def supervise_state(self, state: Any, dt: float) -> tuple[dict[str, object], dict[str, Any]]:
        """Step C11 FuSa supervision on `state` and return `(snapshot, supervised_state)` with clamped/STO targets."""
        with self._lock:
            estop = int(bool(state.get('estop'))) if isinstance(state, dict) else 0
            sto = self.step(dt, extract_targets(state, self.n_nodes, self.joint_names), estop=estop)
            snap = self.snapshot()
            if not isinstance(state, dict):
                return snap, {'estop': bool(sto), 'fusa_sto': bool(sto)}
            supervised: dict[str, Any] = dict(state)
            angles = state.get('angles')
            if isinstance(angles, dict) and angles:
                supervised['angles'] = self._clamp_angles(angles)
            rotors = state.get('rotors')
            if isinstance(rotors, (list, tuple)) and rotors:
                supervised['rotors'] = self._clamp_rotors(rotors, sto)
            supervised['estop'] = bool(sto) or bool(state.get('estop'))
            supervised['fusa_sto'] = bool(sto)
            return snap, supervised

    def step_state(self, state: Any, dt: float) -> dict[str, object]:
        """Extract joint/rotor targets from `state`, step C11 FuSa supervision, return snapshot."""
        return self.supervise_state(state, dt)[0]


def bus_joint_names(buses: Any = BUS_ORDER) -> tuple[str, ...]:
    """Ordered joint names for the physical RS-485 bus boards across `buses` (`BUS_JOINTS`)."""
    return tuple(joint for bus in buses for joint in BUS_JOINTS.get(bus, ()))


def anatomical_bounds(joints: Any) -> tuple[list[float], list[float], list[float], list[float]]:
    """Return `(pos_lo, pos_hi, slew_max, safe_pos)` (rad, rad/s) from `drives.travel` and `figure.stand`."""
    from machine.body import drives, figure
    bound, slew_floor = DEFAULT_POS_BOUND_RAD, DEFAULT_SLEW_MAX_RAD_S
    pos_lo, pos_hi, slew_max, safe_pos = [], [], [], []
    stand = figure.stand()
    for joint in joints:
        span = drives.travel(joint)
        lo = math.radians(float(span[0])) if span is not None else -bound
        hi = math.radians(float(span[1])) if span is not None else bound
        pos_lo.append(lo)
        pos_hi.append(hi)
        spd = slew_floor if drives.passive(joint) is not None else math.radians(drives.speed(joint))
        slew_max.append(max(slew_floor, spd))
        safe_pos.append(max(lo, min(hi, math.radians(float(stand.get(joint, 0.0))))))
    return pos_lo, pos_hi, slew_max, safe_pos


def for_joints(joints: Any, *, watchdog_s: float = DEFAULT_WATCHDOG_S,
               max_stale: int = DEFAULT_MAX_STALE, pos_lo: Any = None, pos_hi: Any = None,
               slew_max: Any = None, kp_max: Any = None, lim_max: Any = None) -> FuSaBridge:
    """Build a `FuSaBridge` bounded to each joint's `drives.travel` limits and `figure.stand` safe pose."""
    names = tuple(str(j) for j in joints)
    lo, hi, slew, home = anatomical_bounds(names)
    bridge = FuSaBridge(len(names), watchdog_s=watchdog_s, max_stale=max_stale,
                        pos_lo=lo if pos_lo is None else pos_lo,
                        pos_hi=hi if pos_hi is None else pos_hi,
                        slew_max=slew if slew_max is None else slew_max,
                        kp_max=kp_max, lim_max=lim_max, joint_names=names)
    raw = bridge.sup.raw
    for i in range(bridge.n_nodes):
        raw.safe_pos[i] = home[i]
        raw.out_pos[i] = home[i]
    bridge.heartbeat()
    return bridge


def for_buses(buses: Any = BUS_ORDER, *, watchdog_s: float = DEFAULT_WATCHDOG_S,
              max_stale: int = DEFAULT_MAX_STALE, pos_lo: Any = None, pos_hi: Any = None,
              slew_max: Any = None, kp_max: Any = None, lim_max: Any = None) -> FuSaBridge:
    """Build a `FuSaBridge` with `n_nodes` slots mapped to `SIMULATED_BUSES` joints and anatomical bounds."""
    return for_joints(bus_joint_names(buses), watchdog_s=watchdog_s, max_stale=max_stale,
                      pos_lo=pos_lo, pos_hi=pos_hi, slew_max=slew_max, kp_max=kp_max, lim_max=lim_max)


def _targets_by_name(joint_names, out, angles):
    """The targets of the joints the angles name, in the joints' own order."""
    for i, name in enumerate(tuple(joint_names)[:len(out)]):
        if name in angles:
            out[i] = math.radians(float(angles[name]))
    return out


def _targets_told(joint_names, out, angles):
    """The joints' targets off a dict of angles, by the joints' names or in its own order, rad."""
    if joint_names is not None:
        return _targets_by_name(joint_names, out, angles)
    for i, val in enumerate(list(angles.values())[:len(out)]):
        out[i] = math.radians(float(val))
    return out


def extract_targets(state: Any, n_nodes: int, joint_names: Any = None) -> list[float]:
    """Extract up to `n_nodes` target values (rad or rad/s) from a FuSta world state dict."""
    out = [0.0] * max(0, int(n_nodes))
    if not isinstance(state, dict) or not out:
        return out
    angles = state.get('angles')
    if isinstance(angles, dict) and angles:
        return _targets_told(joint_names, out, angles)
    rotors = state.get('rotors')
    if not isinstance(rotors, (list, tuple)) or not rotors:
        return out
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
