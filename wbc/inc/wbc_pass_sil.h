/** wbc_pass_sil.h - 5-bus 10 Mbit/s RS-485 SIL bus, line health, and played-move declarations.
    Portable C11, included by wbc_pass.h. */
#ifndef WBC_PASS_SIL_H
#define WBC_PASS_SIL_H

#include "wbc_move.h"

/** A pass of the robot's world on the host (wbc_pass.c): the most joints a world has. */
#define WBC_PASS_MAX 64

struct wbc_world_s;
typedef struct wbc_world_s wbc_world_t;

/** The robot's 5 extremity 10 Mbit/s RS485 Modbus RTU buses and 27 SIL coaxial_63100 boards. */
#define WBC_SIL_BUSES 5
#define WBC_SIL_BAUD  10000000U

void wbc_sil_init(wbc_world_t *w, int nbuses, const int *counts, const int *joints);
int  wbc_sil_transceive(wbc_world_t *w, int bus_id, const unsigned char *frame, int len);
void wbc_sil_drive(wbc_world_t *w, int n_idx, const int *idx, const double *target,
                   const double *feed, const double *kp, const double *limit);

/** A move of the robot's own playing on its boards (machine.process.joints.played): its bed's exit,
    the robot's scoot or a move whose phases end by what it senses (wbc_sensed.c) - the one whose tables are
    given -, its state and command (deg, every joint), the robot's edge's angles read in degrees, and its joints
    told - in radians, the robot's clamps, its feed and stiffness - through wbc_sil_drive. */
typedef struct
{
  const wbc_bedexit_t  *exit;              /**< the move's tables: one of the three, the others NULL */
  const wbc_scoot_t    *scoot;
  const wbc_sensed_t   *sensed;
  double               *state;             /**< the move's state and command */
  double               *cmd;
  const double         *y;                 /**< the robot's edge's array: every joint's angle from `q_at`, `nq` of them */
  int                   q_at;
  int                   nq;
  int                   n;                 /**< the move's joints, each one's index among the robot's own */
  int                   spare;             /**< explicit: its ints a whole number of doubles */
  const int            *idx;
  const double         *clamp;             /**< the robot's clamps, every joint's; its feed and stiffness, its joints' */
  const double         *feed;
  const double         *kp;
  double               *target;            /**< out: its joints' setpoints (rad) and clamps */
  double               *limit;
  wbc_world_t          *world;
  double                q_deg[WBC_PASS_MAX]; /**< the robot's angles in degrees, as its step reads them */
} wbc_played_t;

/** The move `dt` s on at `t` on the robot's senses (its SENSED's, in order): its done; where it is not, its
    joints' setpoints and clamps laid (wbc_played_step) and, in wbc_sil_played, told. */
double wbc_played_step(wbc_played_t *p, double t, double dt, const double *senses);
double wbc_sil_played(wbc_played_t *p, double t, double dt, const double *senses);
void wbc_sil_stats(int bus_id, unsigned long long *counts, double *wire_s);
/** The line's noise: each frame on the wire a bit flipped with the chance `ber` gives its 10
    bits a character; `seed` the draw's. */
void wbc_sil_noise(double ber, uint32_t seed);
/** The next `frames` frames on bus `bus_id` corrupted, a bit each. */
void wbc_sil_burst(int bus_id, int frames);
/** The longest run of setpoint frames refused in a row on any bus, its bus in `bus_id`. */
int  wbc_sil_stalest(int *bus_id);
/** Every board's clamp at zero: the robot's drives off. */
void wbc_sil_off(wbc_world_t *w);
/** Configure RS-485 transmission-line impedance parameters on bus `bus_id` (`machine.body.cables`). */
void wbc_sil_line(int bus_id, double length_m, double z0_ohm, double z_eff_ohm, double prop_s,
                  double r_ac_ohm_m, double l_h_m, double c_f_m, double node_c_f, double term_ohm,
                  double v_launch, double cm_min_v, double cm_max_v, double v_th, double m_xtalk_h,
                  double gamma_stub);
/** Couple DC-bus return-path common-mode voltage and limb trunk current onto bus `bus_id` for `dt` s. */
void wbc_sil_couple(const wbc_world_t *w, int bus_id, double cm_v, double i_limb, double dt);
/** Set bus `bus_id` termination resistance (ohm; 120 nominal, 1e9 open, 0 short) and update eye height. */
void wbc_sil_terminate(int bus_id, double term_ohm);
/** Read bus `bus_id` line health into `out[7]`: length_m, z_eff_ohm, prop_s, gamma, v_eye_nom, v_eye, cm_v. */
void wbc_sil_health(int bus_id, double *out);
/** `frame` (`len` <= 64 bytes) across bus `bus_id`'s line into `wire` as one receiver hears it - a burst, the
    line's eye or common mode out of bounds, its noise -, the wire's bytes and time tallied: 1 if a bit flipped,
    0 if not, -1 for no such bus (a process's own bus, `tools.cores.sil_bus`). */
int  wbc_sil_wire(int bus_id, const unsigned char *frame, int len, unsigned char *wire);

#endif
