/** wbc_sil_internal.h - what the files of the robot's simulated buses share (wbc_sil.c): the boards' registers, a frame's
    bytes, a board and a bus as they stand. */
#ifndef WBC_SIL_INTERNAL_H
#define WBC_SIL_INTERNAL_H

#include "wbc_pass.h"
#include "modbus_rtu.h"
#include "modbus_slave.h"

#include <stdbool.h>
#include <stdint.h>

#define SIL_REG_SETPOINT  0x0100U
#define SIL_REG_KP        0x0140U
#define SIL_REG_FEED      0x0180U
#define SIL_REG_LIMIT     0x01C0U
/** A frame's bytes at most; those of a broadcast write round its registers - address, function, start (2), quantity (2),
    their bytes' count, CRC (2) - and before them; a byte's bits on the line, its start and stop among them. */
#define SIL_ADU_BYTES     64
#define SIL_ADU_ROUND     9
#define SIL_ADU_AT        7
#define SIL_LINE_BITS     10.0
/** The boards a bus holds at most. */
#define SIL_BUS_MAX_NODES 8

/** A board as it stands: its slave, the joint it drives, what it was told last. */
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

/** A bus as it stands: its boards, what it has carried, and its line. */
typedef struct
{
  int                count;
  int                joints[SIL_BUS_MAX_NODES];
  int                board_at[SIL_BUS_MAX_NODES];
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

/** Bus `bus_id`, NULL where there is none of that number. */
wbc_sil_bus_t *wbc_sil_bus_of(int bus_id);

/** How many buses there are. */
int wbc_sil_buses(void);

/** Whether the buses are `w`'s. */
bool wbc_sil_of(const wbc_world_t *w);

#endif
