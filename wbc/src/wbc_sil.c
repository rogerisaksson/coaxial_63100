/** wbc_sil.c - the robot's 5 extremity 10 Mbit/s RS485 Modbus RTU buses and 27 SIL coaxial_63100 boards
    (machine.senses.edge.LIMBS, machine.senses.edge.drive), executing firmware modbus_rtu + modbus_slave state
    machines and CRC-16/MODBUS on every frame, through a line that flips bits (`wbc_sil_noise`,
    `wbc_sil_burst`): a setpoint frame a board refuses rides its setpoint on at its last step a frame (a span), so
    the next clean frame lands on it with no freeze and no catch-up. Portable C11. */
#include "wbc_sil_internal.h"
#include "wbc_libm.h"
#include "board_units.h"

#include <stdbool.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

/** What a count of a register is: a millionth of a radian, a thousandth of the rest's units. */
#define SIL_MICRO         1e-6
#define SIL_MILLI         1e-3
/** A bank of registers is 64 of them; which one an address lies in, and its first. */
#define SIL_BANK_MASK     0xFFC0U
/** Every value sil_draw can give, and one. */
#define SIL_DRAWS         4294967296.0
/** What a bus made of a frame (wbc_sil_transceive): taken by each board; no broadcast write, or no bus of that number;
    none that writes each of its boards one register pair; lost to a board, or refused by it. */
#define SIL_TAKEN         0
#define SIL_NO_FRAME      (-1)
#define SIL_NOT_WHOLE     (-2)
#define SIL_LOST          (-3)
/** The most a line's bits err: a coin's toss a bit, nothing told. */
#define SIL_BER_MOST      0.5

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

wbc_sil_bus_t *wbc_sil_bus_of(int bus_id)
{
  return ((bus_id >= 0) && (bus_id < sil_state.nbuses)) ? &sil_state.buses[bus_id] : NULL;
}

int wbc_sil_buses(void)
{
  return sil_state.nbuses;
}

bool wbc_sil_of(const wbc_world_t *w)
{
  return sil_state.w == w;
}

static mb_exception_t sil_validate_range(void *ctx, mb_table_t table, uint16_t addr, uint16_t qty, bool for_write)
{
  const uint16_t bank = (uint16_t)(addr & SIL_BANK_MASK);
  mb_exception_t told = MB_EX_ILLEGAL_DATA_ADDRESS;

  (void)ctx;
  if ((table == MB_TABLE_HOLDING_REG) && for_write && ((qty & 1U) == 0U)
      && ((bank == SIL_REG_SETPOINT) || (bank == SIL_REG_KP) || (bank == SIL_REG_FEED) || (bank == SIL_REG_LIMIT)))
  {
    told = MB_EX_NONE;
  }
  return told;
}

/** The word `raw` of `bank` laid in board `bd` and in the world, if there is one: what it counts, where the board keeps it
    and where its world takes it, by its bank. */
static void sil_word(wbc_sil_board_t *bd, uint16_t bank, int32_t raw)
{
  wbc_world_t *w = sil_state.w;
  const int    j = bd->joint_idx;
  const bool   there = w != NULL;
  double       nowhere = 0.0;
  double      *board = &nowhere;
  double      *world = &nowhere;
  double       unit = SIL_MILLI;

  switch (bank)
  {
    case SIL_REG_SETPOINT:
      unit = SIL_MICRO;
      board = &bd->target;
      world = there ? &w->target[j] : &nowhere;
      break;
    case SIL_REG_FEED:
      board = &bd->feed;
      world = there ? &w->feed[j] : &nowhere;
      break;
    case SIL_REG_LIMIT:
      board = &bd->limit;
      world = there ? &w->limit[j] : &nowhere;
      break;
    case SIL_REG_KP:
      board = &bd->kp;
      world = there ? &w->gains[2 * j] : &nowhere;
      break;
    default:
      break;                    /* sil_validate_range refuses the rest */
  }
  *board = (double)raw * unit;
  *world = *board;
}

static mb_exception_t sil_write_reg(void *ctx, uint16_t addr, uint16_t value)
{
  /* misra-deviation(11.5): the board's slave context, handed back as modbus laid in it */
  wbc_sil_board_t *bd = (wbc_sil_board_t *)ctx;
  const uint16_t   bank = (uint16_t)(addr & SIL_BANK_MASK);
  const uint16_t   unit_base = (uint16_t)(bank + (uint16_t)(2U * (uint16_t)(bd->unit_id - 1U)));

  if (addr == unit_base)
  {
    bd->hi_word = value;
  }
  else if (addr == (uint16_t)(unit_base + 1U))
  {
    const uint32_t word = ((uint32_t)bd->hi_word << 16) | (uint32_t)value;

    sil_word(bd, bank, (int32_t)word);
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

/** The chance the line's noise turns a bit on `bus`: the world's, more as its eye is part shut. */
static double sil_worn(const wbc_sil_bus_t *bus)
{
  const bool   shut = (bus->line_set != 0) && (bus->v_eye > bus->v_th) && (bus->v_eye < bus->v_eye_nom);
  const double worn = shut ? (sil_state.ber * (bus->v_eye_nom / bus->v_eye)) : sil_state.ber;

  return (shut && (worn > SIL_BER_MOST)) ? SIL_BER_MOST : worn;
}

/* `frame` as the wire carries it into `wire`: a bit flipped by a burst, physical line fault, or line noise. */
static void sil_line(wbc_sil_bus_t *bus, const unsigned char *frame, int len, uint8_t *wire)
{
  const int physical_fault = ((bus->line_set != 0)
                              && ((bus->v_eye <= bus->v_th) || (bus->cm_v < bus->cm_min_v)
                                  || (bus->cm_v > bus->cm_max_v))) ? 1 : 0;
  /* a frame's chance of a bit lost, reckoned anew as its length or a bit's chance moves */
  const bool   noisy = sil_state.ber != 0.0;
  const double eff_ber = sil_worn(bus);

  if (noisy && ((bus->hit_len != len) || (bus->hit_ber != eff_ber)))
  {
    bus->hit_len = len;
    bus->hit_ber = eff_ber;
    bus->hit = 1.0 - wbc_power(1.0 - eff_ber, SIL_LINE_BITS * (double)len);
  }
  const double hit = noisy ? bus->hit : 0.0;
  const int    flip = ((bus->burst > 0) || physical_fault
                       || ((hit > 0.0) && ((double)sil_draw() < (hit * SIL_DRAWS)))) ? 1 : 0;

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

/** Whether `frame` of `len` bytes is a broadcast write of registers. */
static bool sil_broadcast(const unsigned char *frame, int len)
{
  return (len >= SIL_ADU_ROUND) && (len <= SIL_ADU_BYTES) && (frame[0] == MB_RTU_BROADCAST)
         && (frame[1] == MB_FC_WRITE_MULTIPLE_REGS);
}

/** A broadcast write's first register. */
static uint16_t sil_first(const unsigned char *frame)
{
  return (uint16_t)(((uint16_t)frame[2] << 8) | (uint16_t)frame[3]);
}

/** Whether broadcast write `frame` gives each of `bus`'s boards, from its first on, one register pair. */
static bool sil_whole(const wbc_sil_bus_t *bus, const unsigned char *frame, int len)
{
  const uint16_t addr = sil_first(frame);
  const uint16_t qty = (uint16_t)(((uint16_t)frame[4] << 8) | (uint16_t)frame[5]);
  const uint16_t bank = (uint16_t)(addr & SIL_BANK_MASK);
  const uint16_t first_unit = (uint16_t)(((uint16_t)(addr - bank) / 2U) + 1U);
  const int      pairs = (int)qty / 2;

  return (first_unit == 1U) && (pairs == bus->count) && ((int)frame[6] == (4 * bus->count))
         && (len == (SIL_ADU_ROUND + (4 * bus->count)));
}

/** Board `bd` given `wire`, a write to `bank` as the line brought it: 1 where the board lost or refused it. A lost
    setpoint goes on at its last step, a landed one sets the step: the board's span. */
static int sil_board_took(wbc_world_t *w, wbc_sil_bus_t *bus, wbc_sil_board_t *bd, const uint8_t *wire, int len,
                          uint16_t bank)
{
  const uint32_t err_before = bd->rtu.counters.bus_comm_error;
  const uint32_t ex_before = bd->rtu.counters.server_exception;
  const double   was = bd->target;
  const uint8_t *rsp = NULL;

  mb_rtu_on_bytes(&bd->rtu, wire, (size_t)len, bus->ticks);
  bus->ticks += bd->rtu.t35_ticks + 1U;
  (void)mb_rtu_service(&bd->rtu, bus->ticks, &rsp);

  const int lost = ((bd->rtu.counters.bus_comm_error != err_before)
                    || (bd->rtu.counters.server_exception != ex_before)) ? 1 : 0;

  if ((bank == SIL_REG_SETPOINT) && (w != NULL))
  {
    bd->target = (lost != 0) ? (was + bd->step) : bd->target;
    bd->step = (lost != 0) ? bd->step : (bd->target - was);
    w->target[bd->joint_idx] = bd->target;
  }
  return lost;
}

int wbc_sil_transceive(wbc_world_t *w, int bus_id, const unsigned char *frame, int len)
{
  wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);
  int            told = SIL_NO_FRAME;

  if ((bus == NULL) || !sil_broadcast(frame, len))
  {
    /* nothing for a board here */
  }
  else if (!sil_whole(bus, frame, len))
  {
    told = SIL_NOT_WHOLE;
  }
  else
  {
    const uint16_t bank = (uint16_t)(sil_first(frame) & SIL_BANK_MASK);
    uint8_t        wire[SIL_ADU_BYTES];
    int            lost = 0;

    sil_state.w = w;
    sil_line(bus, frame, len, wire);
    for (int u = 0; u < bus->count; u++)
    {
      lost |= sil_board_took(w, bus, &sil_state.boards[bus->board_at[u]], wire, len, bank);
    }
    bus->tx_bytes += (unsigned long long)len;
    bus->frames += 1ULL;
    bus->refused += (unsigned long long)lost;
    bus->wire_s += (double)len * SIL_LINE_BITS / (double)WBC_SIL_BAUD + bus->prop_s;
    bus->stale = (bank == SIL_REG_SETPOINT) ? ((lost != 0) ? (bus->stale + 1) : 0) : bus->stale;
    told = (lost != 0) ? SIL_LOST : SIL_TAKEN;
  }
  return told;
}

int wbc_sil_wire(int bus_id, const unsigned char *frame, int len, unsigned char *wire)
{
  wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);
  int            told = -1;

  if ((bus != NULL) && (len >= 1) && (len <= SIL_ADU_BYTES) && (frame != NULL) && (wire != NULL))
  {
    sil_line(bus, frame, len, wire);
    bus->tx_bytes += (unsigned long long)len;
    bus->frames += 1ULL;
    bus->wire_s += (double)len * SIL_LINE_BITS / (double)WBC_SIL_BAUD + bus->prop_s;
    told = (memcmp(frame, wire, (size_t)len) != 0) ? 1 : 0;
  }
  return told;
}

void wbc_sil_stats(int bus_id, unsigned long long *counts, double *wire_s)
{
  const wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);

  if (bus != NULL)
  {
    unsigned long long msgs = 0ULL;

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
  wbc_sil_bus_t *bus = wbc_sil_bus_of(bus_id);

  if (bus != NULL)
  {
    bus->burst = frames;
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
