"""Stand-in drives' passes for test_world_core: rotors side by side, their shafts' loads told."""
import ctypes


def test_world_drives_pass_matches_serial(report, _lib):
    """Batched `world_drives_pass` across four disjoint slots and duplicate slots matches
    `world_drive_pass` bit for bit."""
    from tools.cores import stand
    slib = stand.library()
    ts, periods = 20e-6, 100
    speeds = (120.0, 240.0, 360.0, 480.0)
    par_slots, ser_slots = (40, 41, 42, 43), (44, 45, 46, 47)
    for slot in par_slots + ser_slots:
        slib.world_drive_init(slot, ts)
    c_slots = (ctypes.c_int * 4)(*par_slots)
    c_moe = (ctypes.c_uint8 * 4)(1, 1, 0, 1)
    c_sup = (ctypes.c_uint8 * 4)(1, 1, 1, 1)
    c_spd = (ctypes.c_float * 4)(*speeds)
    row = len(stand.PASS_ROW)
    c_out = (ctypes.c_double * (row * 4))()
    c_tr = (ctypes.c_uint32 * 4)()
    told = stand.Drives(c_slots, c_moe, c_sup, c_spd, c_out, c_tr)
    ser_out = (ctypes.c_double * row)()
    apart = 0
    for _ in range(8):
        slib.world_drives_pass(told, 4, periods)
        for k, slot in enumerate(ser_slots):
            tr = slib.world_drive_pass(slot, periods, bool(c_moe[k]), bool(c_sup[k]), speeds[k], ser_out)
            apart += (tr != c_tr[k]) or any(ser_out[j] != c_out[row * k + j] for j in range(row))
    dup_slots = (ctypes.c_int * 2)(48, 48)
    slib.world_drive_init(48, ts)
    slib.world_drive_init(49, ts)
    d_moe, d_sup, d_spd = (ctypes.c_uint8 * 2)(1, 1), (ctypes.c_uint8 * 2)(1, 1), (ctypes.c_float * 2)(200.0, 200.0)
    d_out, d_tr = (ctypes.c_double * (row * 2))(), (ctypes.c_uint32 * 2)()
    slib.world_drives_pass(stand.Drives(dup_slots, d_moe, d_sup, d_spd, d_out, d_tr), 2, periods)
    for k in range(2):
        tr = slib.world_drive_pass(49, periods, True, True, 200.0, ser_out)
        apart += (tr != d_tr[k]) or any(ser_out[j] != d_out[row * k + j] for j in range(row))
    report.check('world_drives_pass matches serial world_drive_pass bit for bit', apart == 0, '%d apart' % apart)


def test_a_pass_told_its_shafts_is_one_of_motors_laid_so(report, _lib):
    """What a pass is told turns against each shaft, and its bus, is in that motor alone from that pass on, as if its model were
    laid so before it; a pass told nothing leaves it."""
    from tools.cores import stand
    from tools.cores.drive import HOLD
    slib = stand.library()
    ts, periods, count = 20e-6, 100, 4
    ours, theirs = tuple(range(50, 54)), tuple(range(54, 58))
    held, laid = ([stand.law(slot, ts) for slot in slots] for slots in (ours, theirs))
    for law in held + laid:                                                       # each turned up open loop, for its bus is in that as its drag is
        law.setpoints(id_ref=20.0, omega_target=900.0, accel=1e5)
        law.mode(HOLD)
    ones, speeds = (ctypes.c_uint8 * count)(*([1] * count)), (ctypes.c_float * count)(*([-1.0] * count))
    row = len(stand.PASS_ROW)
    out, tripped, one = (ctypes.c_double * (row * count))(), (ctypes.c_uint32 * count)(), (ctypes.c_double * row)()
    shafts = (ctypes.c_float * (len(stand.SHAFT) * count))()
    rows = (ctypes.c_int * count)(*ours), ones, ones, speeds, out, tripped
    apart, turned = 0, []
    for k in range(12):
        told = k % 3 != 2
        if told:
            shafts[:] = [x for n in range(count) for x in (1e-5 * (n + 1), 1e-3 * k * (n - 1), 40.0 + n + k)]
            for n, law in enumerate(laid):
                law.model_params(**dict(zip(stand.SHAFT, shafts[3 * n:3 * n + 3])))
        slib.world_drives_pass(stand.Drives(*rows, shafts) if told else stand.Drives(*rows), count, periods)
        for n, slot in enumerate(theirs):
            trips = slib.world_drive_pass(slot, periods, True, True, speeds[n], one)
            apart += trips != tripped[n] or list(one) != out[row * n:row * n + row]
        turned.append(tuple(out[::row]))
    report.check('a pass told its shafts turns its rotors as motors laid so turn, bit for bit',
                 apart == 0 and len(set(turned)) == len(turned) and len(set(turned[-1])) == count, '%d apart, at the last %s rad/s' % (
                     apart, ', '.join('%.1f' % w for w in turned[-1])))
