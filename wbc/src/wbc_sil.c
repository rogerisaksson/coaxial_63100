/** wbc_sil.c - the robot's 5 extremity 10 Mbit/s RS485 Modbus RTU buses and 27 SIL coaxial_63100 boards
    (machine.senses.edge.LIMBS, machine.senses.edge.drive), executing firmware modbus_rtu + modbus_slave state
    machines and CRC-16/MODBUS on every frame, through a line that flips bits (`wbc_sil_noise`,
    `wbc_sil_burst`): a setpoint frame a board refuses rides its setpoint on at its last step a frame (a span), so
    the next clean frame lands on it with no freeze and no catch-up. Portable C11. */
#include "wbc_pass.h"
#include "modbus_crc.h"
#include "modbus_rtu.h"
#include "modbus_slave.h"
#include "wbc_libm.h"
#include "board_units.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define SIL_REG_SETPOINT  0x0100U
#define SIL_REG_KP        0x0140U
#define SIL_REG_FEED      0x0180U
#define SIL_REG_LIMIT     0x01C0U
#define SIL_BUS_MAX_NODES 8

typedef struct
{
  mb_data_model_t model;
  mb_slave_t      slave;
  mb_rtu_t        rtu;
  int             joint_idx;
  uint8_t         bus_id;
  uint8_t         unit_id;
  uint16_t        hi_word;
  double          target;
  double          step;
  double          feed;
  double          kp;
  double          limit;
} wbc_sil_board_t;

typedef struct
{
  int                count;
  int                joints[8];
  int                board_at[8];
  uint32_t           sent_mask;
  unsigned long long tx_bytes;
  unsigned long long frames;
  unsigned long long refused;
  int                stale;
  int                burst;
  int                hit_len;
  double             hit_ber;
  double             hit;
  double             wire_s;
  uint32_t           ticks;
  int                line_set;
  double             length_m;
  double             z0_ohm;
  double             z_eff_ohm;
  double             prop_s;
  double             r_ac_ohm_m;
  double             l_h_m;
  double             c_f_m;
  double             node_c_f;
  double             term_ohm;
  double             gamma;
  double             atten;
  double             v_launch;
  double             v_eye_nom;
  double             v_eye;
  double             cm_v;
  double             cm_min_v;
  double             cm_max_v;
  double             v_th;
  double             m_xtalk_h;
  double             gamma_stub;
  double             i_prev;
} wbc_sil_bus_t;

static struct
{
  wbc_world_t    *w;
  double          ber;
  uint32_t        draw;
  int             nbuses;
  int             nboards;
  wbc_sil_bus_t   buses[WBC_SIL_BUSES];
  wbc_sil_board_t boards[WBC_PASS_MAX];
} sil_state;

static mb_exception_t sil_validate_range(void *ctx, mb_table_t table, uint16_t addr, uint16_t qty, bool for_write)
{
  const uint16_t bank = (uint16_t)(addr & 0xFFC0U);
  mb_exception_t told = MB_EX_ILLEGAL_DATA_ADDRESS;

  (void)ctx;
  if ((table == MB_TABLE_HOLDING_REG) && for_write && ((qty & 1U) == 0U)
      && ((bank == SIL_REG_SETPOINT) || (bank == SIL_REG_KP) || (bank == SIL_REG_FEED) || (bank == SIL_REG_LIMIT)))
  {
    told = MB_EX_NONE;
  }
  return told;
}

static mb_exception_t sil_write_reg(void *ctx, uint16_t addr, uint16_t value)
{
  /* misra-deviation(11.5): the board's slave context, handed back as modbus laid in it */
  wbc_sil_board_t *bd = (wbc_sil_board_t *)ctx;
  const uint16_t   bank = (uint16_t)(addr & 0xFFC0U);
  const uint16_t   unit_base = (uint16_t)(bank + (uint16_t)(2U * (uint16_t)(bd->unit_id - 1U)));

  if (addr == unit_base)
  {
    bd->hi_word = value;
  }
  else if (addr == (uint16_t)(unit_base + 1U))
  {
    const uint32_t raw_u = ((uint32_t)bd->hi_word << 16) | (uint32_t)value;
    const int32_t  raw = (int32_t)raw_u;
    wbc_world_t   *w = sil_state.w;
    const int      j = bd->joint_idx;

    if (bank == SIL_REG_SETPOINT)
    {
      bd->target = (double)raw * 1e-6;
      if (w != NULL)
      {
        w->target[j] = bd->target;
      }
    }
    else if (bank == SIL_REG_FEED)
    {
      bd->feed = (double)raw * 1e-3;
      if (w != NULL)
      {
        w->feed[j] = bd->feed;
      }
    }
    else if (bank == SIL_REG_LIMIT)
    {
      bd->limit = (double)raw * 1e-3;
      if (w != NULL)
      {
        w->limit[j] = bd->limit;
      }
    }
    else if (bank == SIL_REG_KP)
    {
      bd->kp = (double)raw * 1e-3;
      if (w != NULL)
      {
        w->gains[2 * j] = bd->kp;
      }
    }
    else
    {
      /* a bank sil_validate_range refuses: none written */
    }
  }
  else
  {
    /* a unit's word not its own: another board's */
  }
  return MB_EX_NONE;
}

/* xorshift32: the line's draw. */
static uint32_t sil_draw(void)
{
  uint32_t x = sil_state.draw;

  x ^= x << 13;
  x ^= x >> 17;
  x ^= x << 5;
  sil_state.draw = x;
  return x;
}

/* Recompute reflection coefficient, attenuation, and nominal differential eye height from termination. */
static void sil_recompute_eye(wbc_sil_bus_t *bus)
{
  const double z = bus->z_eff_ohm;
  const double rt = (bus->term_ohm > 0.0) ? bus->term_ohm : 0.0;
  const double denom = rt + z;
  const double gamma = (denom > 0.0) ? ((rt - z) / denom) : -1.0;
  const double alpha = (z > 0.0) ? (bus->r_ac_ohm_m / (2.0 * z)) : 0.0;
  const double atten = wbc_exp(-alpha * bus->length_m);
  const double ag = fabs(gamma);
  const double div = (denom > 0.0) ? ((2.0 * rt) / denom) : 0.0;

  bus->gamma = gamma;
  bus->atten = atten;
  bus->v_eye_nom = bus->v_launch * atten * div * ((1.0 - ag) / (1.0 + ag)) * (1.0 - bus->gamma_stub);
  bus->v_eye = bus->v_eye_nom;
}

/* `frame` as the wire carries it into `wire`: a bit flipped by a burst, physical line fault, or line noise. */
static void sil_line(wbc_sil_bus_t *bus, const unsigned char *frame, int len, uint8_t *wire)
{
  const int physical_fault = ((bus->line_set != 0)
                              && ((bus->v_eye <= bus->v_th) || (bus->cm_v < bus->cm_min_v)
                                  || (bus->cm_v > bus->cm_max_v))) ? 1 : 0;
  double    hit = 0.0;

  if (sil_state.ber != 0.0)
  {
    double eff_ber = sil_state.ber;

    if ((bus->line_set != 0) && (bus->v_eye > bus->v_th) && (bus->v_eye < bus->v_eye_nom))
    {
      eff_ber = sil_state.ber * (bus->v_eye_nom / bus->v_eye);
      if (eff_ber > 0.5)
      {
        eff_ber = 0.5;
      }
    }
    if ((bus->hit_len != len) || (bus->hit_ber != eff_ber))
    {
      bus->hit_len = len;
      bus->hit_ber = eff_ber;
      bus->hit = 1.0 - wbc_power(1.0 - eff_ber, 10.0 * (double)len);
    }
    hit = bus->hit;
  }
  const int flip = ((bus->burst > 0) || physical_fault
                    || ((hit > 0.0) && ((double)sil_draw() < (hit * 4294967296.0)))) ? 1 : 0;

  (void)memcpy(wire, frame, (size_t)len);
  bus->burst -= (bus->burst > 0) ? 1 : 0;
  if (flip != 0)
  {
    const int      bits = 8 * len;
    const uint32_t bit = (sil_state.draw != 0U) ? (sil_draw() % (uint32_t)bits)
                                                : (uint32_t)((bus->frames * 7ULL) % (unsigned long long)bits);

    wire[bit >> 3] ^= (uint8_t)(1U << (bit & 7U));
  }
}

void wbc_sil_init(wbc_world_t *w, int nbuses, const int *counts, const int *joints)
{
  int at = 0;

  (void)memset(&sil_state, 0, sizeof(sil_state));
  sil_state.w = w;
  sil_state.nbuses = (nbuses < 0) ? 0 : ((nbuses < WBC_SIL_BUSES) ? nbuses : WBC_SIL_BUSES);
  for (int b = 0; b < sil_state.nbuses; b++)
  {
    wbc_sil_bus_t *bus = &sil_state.buses[b];
    const int      raw_cnt = (counts != NULL) ? counts[b] : 0;
    const int      cnt = (raw_cnt < 0) ? 0 : ((raw_cnt < SIL_BUS_MAX_NODES) ? raw_cnt : SIL_BUS_MAX_NODES);

    bus->count = cnt;
    for (int u = 0; u < cnt; u++)
    {
      if (at >= WBC_PASS_MAX)
      {
        bus->count = u;
        break;
      }
      const int        raw_j = (joints != NULL) ? joints[at] : 0;
      const int        j_cap = ((w != NULL) && (w->n < WBC_PASS_MAX)) ? w->n : WBC_PASS_MAX;
      const int        j = ((raw_j >= 0) && (raw_j < j_cap)) ? raw_j : 0;
      wbc_sil_board_t *bd = &sil_state.boards[at];

      bus->joints[u] = j;
      bus->board_at[u] = at;
      bd->joint_idx = j;
      bd->bus_id = (uint8_t)b;
      bd->unit_id = (uint8_t)((uint32_t)u + 1U);
      if (w != NULL)
      {
        bd->target = w->target[j];
        bd->feed = w->feed[j];
        bd->kp = w->gains[2 * j];
        bd->limit = w->limit[j];
      }
      bd->model.validate_range = sil_validate_range;
      bd->model.write_reg = sil_write_reg;
      bd->model.ctx = bd;
      mb_slave_init(&bd->slave, &bd->model);
      mb_rtu_init(&bd->rtu, &bd->slave, bd->unit_id, WBC_SIL_BAUD, 10U, 1U);
      at++;
    }
  }
  sil_state.nboards = at;
}

/** Whether `frame` of `len` bytes is a broadcast write of registers on a bus the stand-in holds. */
static bool sil_broadcast(int bus_id, const unsigned char *frame, int len)
{
  return (bus_id >= 0) && (bus_id < sil_state.nbuses) && (len >= 9) && (len <= 64) && (frame[0] == MB_RTU_BROADCAST)
         && (frame[1] == MB_FC_WRITE_MULTIPLE_REGS);
}

int wbc_sil_transceive(wbc_world_t *w, int bus_id, const unsigned char *frame, int len)
{
  int told = -1;

  if (sil_broadcast(bus_id, frame, len))
  {
    wbc_sil_bus_t *bus = &sil_state.buses[bus_id];
    const uint16_t addr = (uint16_t)(((uint16_t)frame[2] << 8) | (uint16_t)frame[3]);
    const uint16_t qty = (uint16_t)(((uint16_t)frame[4] << 8) | (uint16_t)frame[5]);
    const uint16_t bank = (uint16_t)(addr & 0xFFC0U);
    const uint16_t first_unit = (uint16_t)(((uint16_t)(addr - bank) / 2U) + 1U);
    const int      pairs = (int)qty / 2;

    told = -2;
    if ((first_unit == 1U) && (pairs == bus->count) && ((int)frame[6] == (4 * bus->count))
        && (len == (9 + (4 * bus->count))))
    {
      uint8_t wire[64];
      int     refused = 0;

      sil_state.w = w;
      sil_line(bus, frame, len, wire);
      for (int u = 0; u < bus->count; u++)
      {
        wbc_sil_board_t *bd = &sil_state.boards[bus->board_at[u]];
        const uint32_t   err_before = bd->rtu.counters.bus_comm_error;
        const uint32_t   ex_before = bd->rtu.counters.server_exception;
        const double     was = bd->target;
        const uint8_t   *rsp = NULL;

        mb_rtu_on_bytes(&bd->rtu, wire, (size_t)len, bus->ticks);
        bus->ticks += bd->rtu.t35_ticks + 1U;
        (void)mb_rtu_service(&bd->rtu, bus->ticks, &rsp);
        const int lost = ((bd->rtu.counters.bus_comm_error != err_before)
                          || (bd->rtu.counters.server_exception != ex_before)) ? 1 : 0;
        refused |= lost;
        if ((bank == SIL_REG_SETPOINT) && (w != NULL))
        {
          /* the board's span: a lost setpoint goes on at its last step, a landed one sets the step */
          bd->target = lost ? (was + bd->step) : bd->target;
          bd->step = lost ? bd->step : (bd->target - was);
          w->target[bd->joint_idx] = bd->target;
        }
      }
      bus->tx_bytes += (unsigned long long)len;
      bus->frames += 1ULL;
      bus->refused += (unsigned long long)refused;
      bus->wire_s += (double)len * 10.0 / (double)WBC_SIL_BAUD + bus->prop_s;
      if (bank == SIL_REG_SETPOINT)
      {
        bus->stale = refused ? (bus->stale + 1) : 0;
      }
      told = refused ? -3 : 0;
    }
  }
  return told;
}

static int32_t sil_round_i32(double x)
{
  return (isfinite(x) == 0)            ? 0
         : (x >= (double)INT32_MAX) ? INT32_MAX
         : (x <= (double)INT32_MIN) ? INT32_MIN
                                    : (int32_t)llround(x);
}

/** What of drive `j`'s torque asked its board is told (`by`, a world's trim): 1 where none is laid. */
static double told_of(const double *by, int j)
{
  return (by != NULL) ? by[j] : 1.0;
}

static int bus_need_send(const wbc_sil_bus_t *bus, int r, const int pos[WBC_PASS_MAX],
                         const double *arr, const double *cur, int st, const double *by, int *changed)
{
  const int cnt = bus->count;
  int       any = 0;
  int       diff = 0;

  *changed = ((r < 2) || ((bus->sent_mask & (1U << (uint32_t)r)) == 0U)) ? 1 : 0;
  for (int u = 0; (u < cnt) && (any == 0); u++)
  {
    if (pos[bus->joints[u]] >= 0)
    {
      any = 1;
    }
  }
  if ((any != 0) && (*changed == 0))
  {
    for (int u = 0; (u < cnt) && (diff == 0); u++)
    {
      const int j = bus->joints[u];
      const int s = pos[j];

      if ((s >= 0) && ((arr[s] * told_of(by, j)) != cur[st * j]))
      {
        diff = 1;
      }
    }
  }
  return (any != 0) && ((*changed != 0) || (diff != 0));
}

static void drive_bus(wbc_world_t *w, int b, int r, uint16_t reg, const int pos[WBC_PASS_MAX],
                      const double *arr, const double *cur, int st, double sc, const double *by)
{
  wbc_sil_bus_t *bus = &sil_state.buses[b];
  const int      cnt = bus->count;
  int            changed = 0;

  if (bus_need_send(bus, r, pos, arr, cur, st, by, &changed) != 0)
  {
    uint8_t adu[64];

    adu[0] = MB_RTU_BROADCAST;
    adu[1] = MB_FC_WRITE_MULTIPLE_REGS;
    adu[2] = (uint8_t)(reg >> 8);
    adu[3] = (uint8_t)(reg & 0xFFU);
    adu[4] = 0U;
    adu[5] = (uint8_t)(2U * (uint32_t)cnt);
    adu[6] = (uint8_t)(4U * (uint32_t)cnt);
    for (int u = 0; u < cnt; u++)
    {
      const int      j = bus->joints[u];
      const int      s = pos[j];
      const double   cv_d = cur[st * j];
      const double   v = (s >= 0) ? (arr[s] * told_of(by, j)) : cv_d;
      const int32_t  iv = sil_round_i32(v * sc);
      const uint32_t uv = (uint32_t)iv;

      if ((changed == 0) && (s >= 0) && (v != cv_d) && (iv != sil_round_i32(cv_d * sc)))
      {
        changed = 1;
      }
      adu[7 + (4 * u)]     = (uint8_t)(uv >> 24);
      adu[7 + (4 * u) + 1] = (uint8_t)((uv >> 16) & 0xFFU);
      adu[7 + (4 * u) + 2] = (uint8_t)((uv >> 8) & 0xFFU);
      adu[7 + (4 * u) + 3] = (uint8_t)(uv & 0xFFU);
    }
    if (changed != 0)
    {
      const int    laid = 7 + (4 * cnt);
      const size_t flen = modbus_crc_append(adu, (size_t)laid);

      bus->sent_mask |= (1U << (uint32_t)r);
      (void)wbc_sil_transceive(w, b, adu, (int)flen);
    }
  }
}

void wbc_sil_drive(wbc_world_t *w, int n_idx, const int *idx, const double *target,
                   const double *feed, const double *kp, const double *limit)
{
  if ((w != NULL) && (n_idx > 0) && (idx != NULL))
  {
    const uint16_t regs[4] = {SIL_REG_SETPOINT, SIL_REG_FEED, SIL_REG_LIMIT, SIL_REG_KP};
    const double   scales[4] = {1e6, 1e3, 1e3, 1e3};
    const double  *inputs[4] = {target, feed, limit, kp};
    const double  *curs[4] = {w->target, w->feed, w->limit, w->gains};
    const int      strides[4] = {1, 1, 1, 2};
    /* a drive's torque drifted is made up where the robot's boards are told: its feed and its stiffness */
    const double  *trims[4] = {NULL, w->trim, NULL, w->trim};
    int            pos[WBC_PASS_MAX];

    for (int i = 0; i < WBC_PASS_MAX; i++)
    {
      pos[i] = -1;
    }
    for (int k = 0; k < n_idx; k++)
    {
      const int j = idx[k];
      if ((j >= 0) && (j < WBC_PASS_MAX))
      {
        pos[j] = k;
      }
    }
    for (int r = 0; r < 4; r++)
    {
      if (inputs[r] != NULL)
      {
        for (int b = 0; b < sil_state.nbuses; b++)
        {
          drive_bus(w, b, r, regs[r], pos, inputs[r], curs[r], strides[r], scales[r], trims[r]);
        }
      }
    }
  }
}

double wbc_played_step(wbc_played_t *p, double t, double dt, const double *senses)
{
  const int nq = (p->nq < 0) ? 0 : ((p->nq < WBC_PASS_MAX) ? p->nq : WBC_PASS_MAX);
  const int n = (p->n < 0) ? 0 : ((p->n < WBC_PASS_MAX) ? p->n : WBC_PASS_MAX);
  double    done;

  /* numpy's degrees and radians: x times 180 / pi, x times pi / 180, pi the double numpy's NPY_PI is */
  for (int i = 0; i < nq; i++)
  {
    p->q_deg[i] = p->y[p->q_at + i] * RAD_TO_DEG_D;
  }
  if (p->exit != NULL)
  {
    done = wbc_bedexit_step(p->exit, p->state, p->cmd, p->q_deg, t, dt, senses[0], senses[1], senses[2]);
  }
  else if (p->scoot != NULL)
  {
    done = wbc_scoot_step(p->scoot, p->state, p->cmd, dt, senses[0], senses[1], senses[2], senses[3], senses[4],
                          senses[5], senses[6]);
  }
  else if (p->sensed != NULL)
  {
    done = wbc_sensed_step(p->sensed, p->state, p->cmd, dt, senses[0], senses[1], senses[2], senses[3], senses[4],
                           senses[5]);
  }
  else
  {
    done = 1.0;
  }
  if (done == 0.0)
  {
    for (int i = 0; i < n; i++)
    {
      const int ji = p->idx[i];
      if ((ji >= 0) && (ji < WBC_PASS_MAX))
      {
        p->target[i] = p->cmd[ji] * DEG_TO_RAD_D;
        p->limit[i] = p->clamp[ji];
      }
    }
  }
  return done;
}

double wbc_sil_played(wbc_played_t *p, double t, double dt, const double *senses)
{
  const double done = wbc_played_step(p, t, dt, senses);

  if (done == 0.0)
  {
    wbc_sil_drive(p->world, p->n, p->idx, p->target, p->feed, p->kp, p->limit);
  }
  return done;
}

int wbc_sil_wire(int bus_id, const unsigned char *frame, int len, unsigned char *wire)
{
  int told = -1;

  if ((bus_id >= 0) && (bus_id < sil_state.nbuses) && (len >= 1) && (len <= 64) && (frame != NULL)
      && (wire != NULL))
  {
    wbc_sil_bus_t *bus = &sil_state.buses[bus_id];

    sil_line(bus, frame, len, wire);
    bus->tx_bytes += (unsigned long long)len;
    bus->frames += 1ULL;
    bus->wire_s += (double)len * 10.0 / (double)WBC_SIL_BAUD + bus->prop_s;
    told = (memcmp(frame, wire, (size_t)len) != 0) ? 1 : 0;
  }
  return told;
}

void wbc_sil_stats(int bus_id, unsigned long long *counts, double *wire_s)
{
  if ((bus_id >= 0) && (bus_id < sil_state.nbuses))
  {
    const wbc_sil_bus_t *bus = &sil_state.buses[bus_id];
    unsigned long long   msgs = 0ULL;

    for (int u = 0; u < bus->count; u++)
    {
      const wbc_sil_board_t *bd = &sil_state.boards[bus->board_at[u]];
      msgs += (unsigned long long)bd->rtu.counters.server_message;
    }
    counts[0] = bus->tx_bytes;
    counts[1] = bus->frames;
    counts[2] = bus->refused;
    counts[3] = msgs;
    counts[4] = (unsigned long long)bus->stale;
    *wire_s = bus->wire_s;
  }
}

void wbc_sil_noise(double ber, uint32_t seed)
{
  sil_state.ber = ber;
  sil_state.draw = seed | 1U;
}

void wbc_sil_burst(int bus_id, int frames)
{
  if ((bus_id >= 0) && (bus_id < sil_state.nbuses))
  {
    sil_state.buses[bus_id].burst = frames;
  }
}

int wbc_sil_stalest(int *bus_id)
{ /* measured(FN_AOS): a bus is one device's record, five of them, asked now and then */
  int most = 0;

  *bus_id = -1;
  for (int b = 0; b < sil_state.nbuses; b++)
  {
    if (sil_state.buses[b].stale > most)
    {
      most = sil_state.buses[b].stale;
      *bus_id = b;
    }
  }
  return most;
}

void wbc_sil_off(wbc_world_t *w)
{
  for (int k = 0; k < sil_state.nboards; k++)
  {
    wbc_sil_board_t *bd = &sil_state.boards[k];

    bd->limit = 0.0;
    if ((w != NULL) && (w->limit != NULL))
    {
      w->limit[bd->joint_idx] = 0.0;
    }
  }
}

void wbc_sil_line(int bus_id, double length_m, double z0_ohm, double z_eff_ohm, double prop_s,
                  double r_ac_ohm_m, double l_h_m, double c_f_m, double node_c_f, double term_ohm,
                  double v_launch, double cm_min_v, double cm_max_v, double v_th, double m_xtalk_h,
                  double gamma_stub)
{
  if ((bus_id >= 0) && (bus_id < sil_state.nbuses))
  {
    wbc_sil_bus_t *bus = &sil_state.buses[bus_id];

    bus->length_m = length_m;
    bus->z0_ohm = z0_ohm;
    bus->z_eff_ohm = z_eff_ohm;
    bus->prop_s = prop_s;
    bus->r_ac_ohm_m = r_ac_ohm_m;
    bus->l_h_m = l_h_m;
    bus->c_f_m = c_f_m;
    bus->node_c_f = node_c_f;
    bus->term_ohm = term_ohm;
    bus->v_launch = v_launch;
    bus->cm_v = 0.0;
    bus->cm_min_v = cm_min_v;
    bus->cm_max_v = cm_max_v;
    bus->v_th = v_th;
    bus->m_xtalk_h = m_xtalk_h;
    bus->gamma_stub = gamma_stub;
    bus->i_prev = 0.0;
    bus->line_set = 1;
    sil_recompute_eye(bus);
  }
}

void wbc_sil_couple(const wbc_world_t *w, int bus_id, double cm_v, double i_limb, double dt)
{
  if (((w == NULL) || (sil_state.w == w)) && (bus_id >= 0) && (bus_id < sil_state.nbuses))
  {
    wbc_sil_bus_t *bus = &sil_state.buses[bus_id];

    bus->cm_v = cm_v;
    if ((bus->line_set != 0) && (dt > 0.0))
    {
      const double v_noise = bus->m_xtalk_h * fabs(i_limb - bus->i_prev) / dt;

      bus->v_eye = (bus->v_eye_nom > v_noise) ? (bus->v_eye_nom - v_noise) : 0.0;
    }
    bus->i_prev = i_limb;
  }
}

void wbc_sil_terminate(int bus_id, double term_ohm)
{
  if ((bus_id >= 0) && (bus_id < sil_state.nbuses))
  {
    wbc_sil_bus_t *bus = &sil_state.buses[bus_id];

    bus->term_ohm = term_ohm;
    if (bus->line_set != 0)
    {
      sil_recompute_eye(bus);
    }
  }
}

void wbc_sil_health(int bus_id, double *out)
{
  if ((bus_id >= 0) && (bus_id < sil_state.nbuses) && (out != NULL))
  {
    const wbc_sil_bus_t *bus = &sil_state.buses[bus_id];

    out[0] = bus->length_m;
    out[1] = bus->z_eff_ohm;
    out[2] = bus->prop_s;
    out[3] = bus->gamma;
    out[4] = bus->v_eye_nom;
    out[5] = bus->v_eye;
    out[6] = bus->cm_v;
  }
}
