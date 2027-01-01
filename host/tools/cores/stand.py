"""The stand-in's heat and drive through ctypes: world/src's slots, their rows and views named.

The board's own observer (thermal/src/thermal_run.c) beside the truth the emulated worlds run
(world/src/world_heat.c), and its own law (drive/src) on the motor it models
(world/src/world_drive.c), a slot a stand-in board: what coaxial.simulated steps and reads. One
library a process, built once for its sources' bytes (tools.cores.build.cached).
"""
import ctypes
import functools
import math
import os
import sys
import threading

from tools import REPO
from tools.cores import drive
from tools.cores.build import FAST, cached, is_built

SOURCES = ([os.path.join(REPO, 'world', 'src', name)
            for name in ('world_heat.c', 'world_stand.c', 'world_stand_daq.c', 'world_drive.c', 'world_sto.c',
                         'world_sto_circuit.c')]
           + [os.path.join(REPO, 'thermal', 'src', name)
              for name in ('thermal.c', 'thermal_power.c', 'thermal_ident.c',
                           'thermal_ident_shadow.c', 'thermal_app.c', 'thermal_run.c')]
           + [os.path.join(REPO, 'ctrl', 'src', name) for name in ('ctrl.c', 'ctrl_loop.c')]
           + [os.path.join(REPO, 'daq', 'src', 'daq.c'), os.path.join(REPO, 'daq', 'src', 'daq_tone.c'),
              os.path.join(REPO, 'filter', 'src', 'filter.c')]
           + drive.SOURCES)
INCLUDES = [os.path.join(REPO, part)
            for part in ('world/inc', 'thermal/inc', 'drive/inc', 'ctrl/inc',
                         'daq/inc', 'filter/inc', 'comms/inc')]

#: Built `FAST` for the stand-in host library; the harness marks its own for export, so a PE
#: linker needs --export-all-symbols.
EXPORT = FAST + (['-Wl,--export-all-symbols'] if os.name == 'nt' else [])

#: The slots a process holds (WORLD_STANDS).
SLOTS = 64

#: The fields a task carries at most (daq.h's DAQ_MAX_CHANNELS); a window's sensor words, DAQ_MAX_SENSORS fields of
#: DAQ_SENSOR_WORDS, and a live read's: ten fields of four.
DAQ_FIELDS, DAQ_SENSORS, DAQ_SLOTS = 10, 20, 40

#: world_stand_run's row (WORLD_STAND_IN), in order.
ROW = ('afe_on', 'switching', 'duty_u', 'duty_v', 'duty_w', 'amps_u', 'amps_v', 'amps_w',
       'link_volts', 'link_amps', 'speed_rpm', 't_dead_s', 'meter_locked', 'acting',
       'clamp_amps', 'sq_u', 'sq_v', 'sq_w')

#: The views (world_stand.h's enum) and how many floats the longest fills.
STATE, BUDGET, IDENT, NETWORK, TRUTH = range(5)
VIEW_FLOATS = 256

#: world_drive_read's row (WORLD_DRIVE_ROW), in order.
DRIVE_ROW = ('periods', 'trips', 'injecting', 'driven', 'duty_u', 'duty_v', 'duty_w',
             'amps_u', 'amps_v', 'amps_w', 'shaft')

#: world_drive_window's row (WORLD_DRIVE_WINDOW_ROW), in order.
WINDOW_ROW = ('sq_u', 'sq_v', 'sq_w', 'link_amps', 'periods')

#: world_drive_loop_read's row (WORLD_DRIVE_LOOP_ROW), in order: ctrl_loop_state_t's.
LOOP_ROW = ('running', 'playing', 'measured', 'command', 'hz', 'rows', 'free', 'queued_s',
            'played', 'idle', 'blind', 'setpoint', 'ref', 'value', 'estimate', 'out')


def current() -> bool:
    """Whether the stand-in board C11 shared library is already loaded or compiled on disk."""
    return library.cache_info().currsize > 0 or is_built(SOURCES, INCLUDES, 'stand', EXPORT)


def ensure():
    """Compile and load the stand-in board C11 shared library."""
    return library()


#: C's types as the library's calls are typed by.
_I, _F, _U, _P, _U8, _U16 = ctypes.c_int, ctypes.c_float, ctypes.c_uint32, ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint16
_FP = ctypes.POINTER(ctypes.c_float)


class Start(ctypes.Structure):

    """world_stand_start_t: what a slot starts from."""

    _fields_ = [(name, _F) for name in ('winding_k_per_w', 'winding_j_per_k', 'r_phase', 'start_c', 'noise_k')] + [('seed', _U)]


class Task(ctypes.Structure):

    """daq_task_t."""

    _fields_ = [('fields', _U8), ('order', _U8 * DAQ_FIELDS), ('accumulate', _U16), ('decimate', _U16), ('interval_cycles', _U),
                ('pins', _U8), ('sensors', _U16), ('records', _U), ('adapt', ctypes.c_bool)]


class ToneAsk(ctypes.Structure):

    """daq_tone_ask_t."""

    _fields_ = [('hz', _U), ('rate_hz', _U), ('amplitude', ctypes.c_int32), ('offset', ctypes.c_int32), ('kind', _U8),
                ('spare', _U8 * 3)]


class Drives(ctypes.Structure):

    """world_drives_t: a parallel pass's rows, its arrays kept by it."""

    _fields_ = [('slots', ctypes.POINTER(_I)), ('moe', ctypes.POINTER(_U8)), ('supplied', ctypes.POINTER(_U8)), ('speeds', _FP),
                ('out', ctypes.POINTER(ctypes.c_double)), ('tripped', ctypes.POINTER(_U)), ('shafts', _FP)]


#: The structs the C is handed, in stand_mirror_bytes' order (`library`).
MIRRORS = (Start, Task, ToneAsk, Drives)


def _typed_stand(lib):
    """The stand-in's heat's calls typed."""
    i, f, u, fp = _I, _F, _U, _FP
    lib.world_stand_init.argtypes = [i, i, ctypes.POINTER(Start)]
    lib.world_stand_envelope.argtypes = [i, fp, u, f, f, f]
    lib.world_stand_room.argtypes = [i, f, f, f]
    lib.world_stand_application.argtypes = [i, i]
    lib.world_stand_network.argtypes = [i, i, i, f, f]
    lib.world_stand_network.restype = ctypes.c_bool
    lib.world_stand_identify.argtypes = [i]
    lib.world_stand_every.argtypes = [i, u]
    lib.world_stand_wep.argtypes = [i, u]
    lib.world_stand_wep_left.argtypes = [i]
    lib.world_stand_wep_left.restype = u
    lib.world_stand_drive.argtypes = [i, fp, fp]
    lib.world_stand_airspeed.argtypes = [i, f, u, f]
    lib.world_stand_cycle.argtypes = [i, f, f, f]
    lib.world_stand_run.argtypes = [i, fp, f, fp]
    lib.world_stand_place.argtypes = [i, i, f]
    lib.world_stand_phase_r.argtypes = [i, f]
    lib.world_stand_settle.argtypes = [i, fp, f]
    lib.world_stand_read.argtypes = [i, i, fp]
    lib.world_stand_read.restype = i


def _typed_drives(lib):
    """The stand-in's drive's calls and its loop's (ctrl_loop.c) typed."""
    i, f, u, p, u8, u16, fp, dp = _I, _F, _U, _P, _U8, _U16, _FP, ctypes.POINTER(ctypes.c_double)
    lib.world_drive_init.argtypes = [i, f]
    lib.world_drive_law.argtypes = [i]
    lib.world_drive_law.restype = ctypes.c_void_p
    lib.world_drive_rest.argtypes = [i]
    lib.world_drive_samples.argtypes = [i, ctypes.c_bool]
    lib.world_drive_run.argtypes = [i, u, ctypes.c_bool, ctypes.c_bool]
    lib.world_drive_run.restype = u
    lib.world_drive_pass.argtypes = [i, u, ctypes.c_bool, ctypes.c_bool, f,
                                    dp]
    lib.world_drive_pass.restype = u
    lib.world_drives_pass.argtypes = [ctypes.POINTER(Drives), i, u]
    lib.world_drives_pass.restype = None
    lib.world_drive_read.argtypes = [i, dp]
    lib.world_drive_read.restype = i
    lib.world_drive_window.argtypes = [i, dp]
    lib.world_drive_window.restype = i
    lib.world_drive_loop.argtypes = [i]
    lib.world_drive_loop.restype = ctypes.c_void_p
    lib.world_drive_loop_read.argtypes = [i, dp]
    lib.world_drive_loop_read.restype = i
    lib.ctrl_loop_slot.argtypes = [p, u8, u8, fp, u8]
    lib.ctrl_loop_wire.argtypes = [p, f, u8, u8, u16]
    lib.ctrl_loop_rows.argtypes = [p, ctypes.POINTER(u16), fp, u8]
    lib.ctrl_loop_run.argtypes = [p, p, ctypes.c_bool]
    for call in (lib.ctrl_loop_slot, lib.ctrl_loop_wire, lib.ctrl_loop_rows, lib.ctrl_loop_run):
        call.restype = ctypes.c_char_p
    lib.ctrl_rows_clear.argtypes = [p]


def _typed_daq(lib):
    """The stand-in's STO chain's and its acquisition's calls typed."""
    i, f, u, p, u8, u16, i32, fp = _I, _F, _U, _P, _U8, _U16, ctypes.c_int32, _FP
    lib.stand_sto_bytes.restype = u
    lib.stand_sto_init.argtypes = [p]
    lib.stand_sto_step.argtypes = [p, f, fp, i, fp]
    lib.stand_daq_bytes.restype = u
    lib.stand_daq_init.argtypes = [p, ctypes.POINTER(u8), u]
    lib.stand_daq_begin.argtypes = [p, ctypes.POINTER(Task)]
    lib.stand_daq_start.argtypes = [p, u]
    lib.stand_daq_start.restype = i
    lib.stand_daq_stop.argtypes = [p]
    lib.stand_daq_set_filter.argtypes = [p, fp, u8, u16]
    lib.stand_daq_set_filter.restype = ctypes.c_char_p
    lib.stand_daq_set_rung.argtypes = [p, u8, u16, fp, u8, u16]
    lib.stand_daq_set_rung.restype = ctypes.c_char_p
    lib.stand_daq_set_tone.argtypes = [p, ctypes.POINTER(ToneAsk), u, u]
    lib.stand_daq_set_tone.restype = ctypes.c_char_p
    lib.stand_daq_tone_on.argtypes = [p]
    lib.stand_daq_tone_on.restype = i
    lib.stand_daq_tone_cycles.argtypes = [p]
    lib.stand_daq_tone_cycles.restype = u
    lib.stand_daq_tone_poll.argtypes = [p, u, u]
    lib.stand_daq_triggers_per_record.argtypes = [p]
    lib.stand_daq_triggers_per_record.restype = u
    lib.stand_daq_window.argtypes = [p, ctypes.POINTER(i32), u16, u,
                                     ctypes.POINTER(u8), ctypes.POINTER(ctypes.c_int16)]
    lib.stand_daq_take.argtypes = [p, ctypes.POINTER(u8), u16]
    lib.stand_daq_take.restype = u16
    lib.stand_daq_live_insert.argtypes = [p, u8, i32, u, u]
    lib.stand_daq_take_live.argtypes = [p, ctypes.POINTER(u), ctypes.POINTER(i32)]
    lib.stand_daq_take_live.restype = i
    lib.stand_daq_state.argtypes = [p, ctypes.POINTER(u)]


@functools.lru_cache(maxsize=None)
def library():
    """The stand-in's C, built and typed once a process, its structs' sizes held to MIRRORS'."""
    lib = ctypes.CDLL(cached(SOURCES, INCLUDES, 'stand', EXPORT)[0])
    lib.stand_mirror_bytes.argtypes, lib.stand_mirror_bytes.restype = [_U], _U
    for which, mirror in enumerate(MIRRORS):
        if ctypes.sizeof(mirror) != lib.stand_mirror_bytes(which):
            raise RuntimeError('%s is %d bytes here and %d in C' % (
                mirror.__name__, ctypes.sizeof(mirror), lib.stand_mirror_bytes(which)))
    for typed in (_typed_stand, _typed_drives, _typed_daq):
        typed(lib)
    return lib


def _biquad_floats(sections):
    """Flat (b0, b1, b2, a1, a2) c_float array for `sections`, or None."""
    flat = [float(c) for s in sections
            for c in ((s['b0'], s['b1'], s['b2'], s['a1'], s['a2'])
                      if isinstance(s, dict) else s)]
    return (ctypes.c_float * len(flat))(*flat) if flat else None


#: Guards world_drive.c's workers, a process's one set. The order: each rotor's own lock (its drive's `_lock`, which
#: guards its slot against its second thread) by ascending slot, then this one; nothing is taken under it, and the
#: workers the pass waits on are C's, taking no lock of Python's. Free in a forked child, as the workers are there
#: (`drive_forked`): a pass its parent ran at the fork held it there for good, its holder not in the child.
DRIVES_LOCK = threading.Lock()
if sys.platform != 'win32':
    os.register_at_fork(after_in_child=DRIVES_LOCK._at_fork_reinit)  # pyright: ignore[reportAttributeAccessIssue]


#: What a pass says of each drive, in order (world_drive.h's WORLD_DRIVE_TOLD): its motor's rad/s electrical, as it turns and as the law has it, its id and iq, A, its fault, and its shaft, rad:
#: where that stands, on through its turns; as its board's position sensor reads it within one, as its observer counts it on ('placed').
PASS_ROW = ('omega', 'omega_hat', 'id', 'iq', 'fault', 'shaft', 'sensed', 'counted')
#: What a pass is told of each rotor's shaft (`drives_pass`), WORLD_DRIVE_SHAFT of them, by the names of its motor's model:
#: its drag's slope, N m s, what else turns against it, N m, and its bus, V.
SHAFT = ('b', 'load', 'vdc')
#: Rotor angle wrap period (rad): exact multiple of 2*pi and geared ornithopter crank ratios (6:1).
ANGLE_WRAP = 60.0 * math.tau


def _batch(rotors, ids, slots):
    """What a pass over `rotors` is told and answered in, laid once for them, their `ids` and `slots`: the C's call, its
    rows (`Drives`) without shafts and with them, and those the pass reads and writes, the drives' locks in the slots' order."""
    n = len(rotors)
    speeds, out, tripped, on = (_F * n)(), (ctypes.c_double * (len(PASS_ROW) * n))(), (_U * n)(), (_U8 * n)(*([1] * n))
    shafts, rows = (_F * (len(SHAFT) * n))(), ((_I * n)(*slots), on, on, speeds, out, tripped)
    return (ids, slots, library().world_drives_pass, (ctypes.byref(Drives(*rows)), ctypes.byref(Drives(*rows, shafts))), speeds, out,
            tripped, shafts, tuple(r['rig'].board.drive._lock for r in sorted(rotors, key=lambda r: r['slot'])))


def drives_pass(rotors, periods, faults, told=None):
    """Advance `rotors` across `periods` 50 kHz ticks in parallel (`world_drives_pass`), each one's shaft `told` its SHAFT from
    here on, one after the other, or as its motor's model stands."""
    n = len(rotors)
    if n == 0:
        return
    batch, ids, slots_py = rotors[0].get('_batch'), tuple(map(id, rotors)), tuple([r['slot'] for r in rotors])
    if batch is None or batch[0] != ids or batch[1] != slots_py:
        batch = rotors[0]['_batch'] = _batch(rotors, ids, slots_py)
    _ids, _slots, fn, drives, speeds, out, tripped, shafts, locks = batch
    for k, r in enumerate(rotors):
        speeds[k] = r['ask']
    held = 0
    try:
        # each rotor's slot is its own thread's or this pass's, never both (`DRIVES_LOCK`'s order)
        for lock in locks:
            lock.acquire()
            held += 1
        if told is not None:
            shafts[:] = told
            for k, r in enumerate(rotors):      # a model's own row is laid whole at its next word (`DrivePlant._set_model`)
                r['rig'].board.drive._model.update(zip(SHAFT, told[len(SHAFT) * k:]))
        with DRIVES_LOCK:
            fn(drives[told is not None], n, periods)
    finally:
        for lock in locks[:held]:
            lock.release()
    wrap, hypot = ANGLE_WRAP, math.hypot
    no_zero = 0 not in faults
    for k in range(n):
        r = rotors[k]
        if tripped[k]:
            r['rig'].gates.off()
        base = len(PASS_ROW) * k
        w = out[base] / r['pairs']
        r['w'] = w
        r['w_hat'] = out[base + 1] / r['pairs']
        r['angle'] = (out[base + 5] - r['zero']) % wrap
        iq_val = out[base + 3]
        r['iq'] = iq_val
        r['amps'] = hypot(out[base + 2], iq_val)
        r['placed'] = out[base + 6], out[base + 7]
        fc = out[base + 4]
        r['fault'] = None if (fc == 0.0 and no_zero) else faults.get(int(fc))


class StoCore:
    """One stand-in board's STO chain (world/src/world_sto.c)."""

    def __init__(self):
        lib = self._lib = library()
        self._mem = (ctypes.c_uint8 * lib.stand_sto_bytes())()
        self._in = (ctypes.c_float * 5)()
        self._out = (ctypes.c_float * 4)()
        lib.stand_sto_init(self._mem)

    def step(self, dt, pilot, link_volts, rail5, pumping):
        """(cinj, clevel, faultout, vgate) after `dt` s."""
        self._in[0], self._in[1], self._in[2] = pilot
        self._in[3] = link_volts
        self._in[4] = 1.0 if rail5 else 0.0
        self._lib.stand_sto_step(self._mem, dt, self._in, 1 if pumping else 0, self._out)
        return self._out[0], self._out[1], bool(self._out[2]), self._out[3]


class DaqCore:
    """One stand-in board's acquisition engine (daq/src/daq.c, filter/src/filter.c)."""

    def __init__(self, ring_bytes):
        lib = self._lib = library()
        self._mem = (ctypes.c_uint8 * lib.stand_daq_bytes())()
        self._ring = (ctypes.c_uint8 * ring_bytes)()
        self._sums = (ctypes.c_int32 * 10)()
        self._duties = (ctypes.c_uint8 * 16)()
        self._sensors = (ctypes.c_int16 * DAQ_SENSORS)()
        self._state = (ctypes.c_uint32 * 15)()
        self._meta = (ctypes.c_uint32 * 3)()
        self._slots = (ctypes.c_int32 * DAQ_SLOTS)()
        self._taken = (ctypes.c_uint8 * 0)()
        lib.stand_daq_init(self._mem, self._ring, ring_bytes)

    def begin(self, order, accumulate, decimate, interval_cycles, pins, sensors, records, *, adapt):
        self._lib.stand_daq_begin(self._mem, Task(
            fields=len(order), order=(_U8 * DAQ_FIELDS)(*order[:DAQ_FIELDS]), accumulate=int(accumulate), decimate=int(decimate),
            interval_cycles=int(interval_cycles), pins=int(pins), sensors=int(sensors), records=int(records), adapt=bool(adapt)))

    def start(self, now):
        return bool(self._lib.stand_daq_start(self._mem, int(now)))

    def stop(self):
        self._lib.stand_daq_stop(self._mem)

    def set_filter(self, sections, decimate):
        why = self._lib.stand_daq_set_filter(self._mem, _biquad_floats(sections),
                                             len(sections), int(decimate))
        return why.decode() if why else None

    def set_rung(self, rung, boxcar, sections, decimate):
        why = self._lib.stand_daq_set_rung(self._mem, int(rung), int(boxcar),
                                           _biquad_floats(sections), len(sections), int(decimate))
        return why.decode() if why else None

    def set_tone(self, hz, rate_hz, amplitude, offset, kind, cycles_per_second, now):
        ask = ToneAsk(hz=int(hz), rate_hz=int(rate_hz), amplitude=int(amplitude), offset=int(offset), kind=int(kind))
        why = self._lib.stand_daq_set_tone(self._mem, ask, int(cycles_per_second), int(now))
        return why.decode() if why else None

    def tone_on(self):
        return bool(self._lib.stand_daq_tone_on(self._mem))

    def tone_cycles(self):
        return int(self._lib.stand_daq_tone_cycles(self._mem))

    def tone_poll(self, now, burst):
        self._lib.stand_daq_tone_poll(self._mem, int(now), int(burst))

    def triggers_per_record(self):
        return int(self._lib.stand_daq_triggers_per_record(self._mem))

    def push_window(self, sums, count, at, duties=None, sensors=None):
        for i, v in enumerate(sums):
            self._sums[i] = int(v)
        if duties is not None:
            for i, v in enumerate(duties):
                self._duties[i] = int(v)
        if sensors is not None:
            for b, words in sensors.items():
                for w, val in enumerate(words):
                    self._sensors[b * 4 + w] = int(val)
        self._lib.stand_daq_window(self._mem, self._sums, int(count), int(at),
                                   self._duties if duties is not None else None,
                                   self._sensors if sensors is not None else None)

    def take(self, max_records, stride):
        # one buffer, grown to the largest take asked: an array type made a take was a cycle a take (`ctypes`)
        if len(self._taken) < max_records * stride:
            self._taken = (ctypes.c_uint8 * (max_records * stride))()
        got = self._lib.stand_daq_take(self._mem, self._taken, int(max_records))
        return bytes(memoryview(self._taken)[:got * stride])

    def live_insert(self, field, value, at, digital):
        self._lib.stand_daq_live_insert(self._mem, int(field), int(value), int(at), int(digital))

    def take_live(self):
        fresh = bool(self._lib.stand_daq_take_live(self._mem, self._meta, self._slots))
        slots = [(self._slots[f * 4], self._slots[f * 4 + 1],
                  self._slots[f * 4 + 2], self._slots[f * 4 + 3]) for f in range(10)]
        return fresh, self._meta[0], self._meta[1], self._meta[2], slots

    def state(self):
        self._lib.stand_daq_state(self._mem, self._state)
        s = self._state
        return {'running': bool(s[0]), 'done': bool(s[1]), 'stride': int(s[2]),
                'fields': int(s[3]), 'available': int(s[4]), 'produced': int(s[5]),
                'dropped': int(s[6]), 'capacity': int(s[7]), 'worst': int(s[8]),
                'rung': int(s[9]), 'rungs': int(s[10]), 'rung_changes': int(s[11]),
                'accumulate': int(s[12]), 'sections': int(s[13]), 'chain_decimate': int(s[14])}


_TLS = threading.local()


def _bufs():
    bufs = getattr(_TLS, 'bufs', None)
    if bufs is None:
        bufs = _TLS.bufs = ((ctypes.c_float * VIEW_FLOATS)(),
                            (ctypes.c_double * len(DRIVE_ROW))(),
                            (ctypes.c_double * len(WINDOW_ROW))(),
                            (ctypes.c_double * len(LOOP_ROW))())
    return bufs


def floats(values):
    """A C float array of `values`."""
    return (ctypes.c_float * len(values))(*values)


def view(slot, what):
    """View `what` of `slot`, its floats."""
    buf = _bufs()[0]
    n = library().world_stand_read(slot, what, buf)
    return buf[:n]


def law(slot, ts):
    """Slot `slot`'s drive fresh at a period of `ts` s, its law named (tools.cores.drive)."""
    lib = library()
    lib.world_drive_init(slot, ts)
    return drive.Drive(lib, ts, at=lib.world_drive_law(slot))


def row_raw(slot):
    """Slot `slot`'s raw C double buffer (`DRIVE_ROW`), without dict allocation."""
    buf = _bufs()[1]
    library().world_drive_read(slot, buf)
    return buf


def row(slot):
    """Slot `slot`'s drive row, named (DRIVE_ROW)."""
    return dict(zip(DRIVE_ROW, row_raw(slot)))


def window_raw(slot):
    """Slot `slot`'s raw C window buffer (`WINDOW_ROW`), taken without dict allocation."""
    buf = _bufs()[2]
    library().world_drive_window(slot, buf)
    return buf


def window(slot):
    """Slot `slot`'s drive's window, named (WINDOW_ROW), taken."""
    return dict(zip(WINDOW_ROW, window_raw(slot)))


def loop(slot):
    """Slot `slot`'s loop as it stands, named (LOOP_ROW)."""
    buf = _bufs()[3]
    library().world_drive_loop_read(slot, buf)
    return dict(zip(LOOP_ROW, buf))

