/** wbc_sil_sent.c - what the robot's drives are told, sent on its buses (wbc_sil.c): each bank of registers of each bus one
    broadcast write of a pair a board, where a count of it is new. Portable C11. */
#include "wbc_sil_internal.h"

#include "modbus_crc.h"
#include "modbus_slave.h"

#include <stdbool.h>
#include <limits.h>
#include <math.h>
#include <stddef.h>

/** The registers' counts a radian and a unit: a millionth of a radian, a thousandth of the rest's units. */
#define SIL_A_RADIAN 1e6
#define SIL_A_UNIT   1e3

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

      diff = ((s >= 0) && ((arr[s] * told_of(by, j)) != cur[st * j])) ? 1 : diff;
    }
  }
  return (any != 0) && ((*changed != 0) || (diff != 0));
}

/** `reg` of each of `bus`'s boards into `adu`, one broadcast write but for its CRC, its bytes returned: each joint's value
    of `arr` at its place `pos`, trimmed `by`, at `sc` counts a unit - a joint not told its last, of `cur` -; `changed` set
    where a count is new. */
static int bus_adu(const wbc_sil_bus_t *bus, uint16_t reg, const int pos[WBC_PASS_MAX], const double *arr, const double *cur,
                   int st, double sc, const double *by, uint8_t adu[SIL_ADU_BYTES], int *changed)
{
  const int cnt = bus->count;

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
    uint8_t       *at = &adu[SIL_ADU_AT + (4 * u)];

    *changed = (iv != sil_round_i32(cv_d * sc)) ? 1 : *changed;   /* a joint not told counts what it did */
    at[0] = (uint8_t)(uv >> 24);
    at[1] = (uint8_t)((uv >> 16) & 0xFFU);
    at[2] = (uint8_t)((uv >> 8) & 0xFFU);
    at[3] = (uint8_t)(uv & 0xFFU);
  }
  return SIL_ADU_AT + (4 * cnt);
}

static void drive_bus(wbc_world_t *w, int b, int r, uint16_t reg, const int pos[WBC_PASS_MAX],
                      const double *arr, const double *cur, int st, double sc, const double *by)
{
  wbc_sil_bus_t *bus = wbc_sil_bus_of(b);
  uint8_t        adu[SIL_ADU_BYTES];
  int            changed = 0;
  int            laid = 0;
  const bool     asked = bus_need_send(bus, r, pos, arr, cur, st, by, &changed) != 0;

  if (asked)
  {
    laid = bus_adu(bus, reg, pos, arr, cur, st, sc, by, adu, &changed);
  }
  if (asked && (changed != 0))
  {
    const size_t flen = modbus_crc_append(adu, (size_t)laid);

    bus->sent_mask |= (1U << (uint32_t)r);
    (void)wbc_sil_transceive(w, b, adu, (int)flen);
  }
}

/** Each joint's place among the `n_idx` of `idx` into `pos`, -1 where it is none of them; what is no joint passed by. */
static void sil_places(int n_idx, const int *restrict idx, int *restrict pos)
{ /* measured(FN_LOOP): laid with no branch, in a place past them all, gcc 15 took arm64's lanes one at a time */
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
}

void wbc_sil_drive(wbc_world_t *w, int n_idx, const int *idx, const double *target,
                   const double *feed, const double *kp, const double *limit)
{
  if ((w != NULL) && (n_idx > 0) && (idx != NULL))
  {
    const uint16_t regs[4] = {SIL_REG_SETPOINT, SIL_REG_FEED, SIL_REG_LIMIT, SIL_REG_KP};
    const double   scales[4] = {SIL_A_RADIAN, SIL_A_UNIT, SIL_A_UNIT, SIL_A_UNIT};
    const double  *inputs[4] = {target, feed, limit, kp};
    const double  *curs[4] = {w->target, w->feed, w->limit, w->gains};
    const int      strides[4] = {1, 1, 1, 2};
    /* a drive's torque drifted is made up where the robot's boards are told: its feed and its stiffness */
    const double  *trims[4] = {NULL, w->trim, NULL, w->trim};
    int            pos[WBC_PASS_MAX];

    sil_places(n_idx, idx, pos);
    for (int r = 0; r < 4; r++)
    {
      const int buses = (inputs[r] != NULL) ? wbc_sil_buses() : 0;

      for (int b = 0; b < buses; b++)
      {
        drive_bus(w, b, r, regs[r], pos, inputs[r], curs[r], strides[r], scales[r], trims[r]);
      }
    }
  }
}
