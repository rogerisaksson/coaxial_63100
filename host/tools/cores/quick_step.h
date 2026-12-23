/** quick_step.h - the robot's step's struct as quick_step.c lays it: its fields, the keys it reads, its stepper. The
 * host's alone. */
#ifndef QUICK_STEP_H
#define QUICK_STEP_H

#include "quick.h"

#include <stdbool.h>

/* The struct's fields, their offsets laid in this order (step.py's FIELDS). */
enum
{
  F_N, F_ND, F_NC, F_M, F_CJ, F_CP, F_CDJV, F_CF, F_CPATCH, F_CBODY, F_CGIVE, F_STANCE, F_LET_GO, F_COM_ACC, F_NTURNS,
  F_TURN, F_KDOT_GIVEN, F_KDOT, F_SETTLE, F_EDGE, F_MUS, F_RESTS, F_SLIDE, F_FZ_CAP, F_SLID_CAP, F_HAND_CAP, F_LET_CAP,
  F_LET_HOLD, F_OPEN_KP, F_OPEN_KD, F_FREED, F_STRIDES, F_BORNE, F_HOLD, F_SAT, F_CHAIN_VX, F_CHAIN_WZ, F_CHAIN_FREE, F_SWING,
  F_SWING_AT, F_SWING_SPEED, F_SWING_ACC, F_SWING_QUAT, F_FOLD, F_FOLD_KNEE, F_FOLD_RATE, F_FOLD_ACC, F_KNEE_RATE, F_WEP,
  F_POSTURE, F_DERATE, F_CLAMP, F_WEP_NM, F_MASS, F_LO, F_HI, F_TAU, F_QACC, F_BEARS, F_COP, F_COP_N, F_COP_NONE,
  F_OVER, F_FORCES, F_LOAD, F_SCALE, F_RESIDUAL, F_HANG, F_HANG_RATE, F_CN, F_ROWS_FREE, F_SOLES_FREE, F_SOLES, F_LEAN,
  F_NHANDS, F_HSIDE, F_HAT, F_HSPEED, F_HACC, FIELDS
};

/* The keys and attributes the step reads and its answer's keys, interned once: QUICK_STEP_NAMES, in this order. */
enum
{
  K_M, K_CONTACTS, K_J, K_P, K_DJV, K_F, K_PATCH, K_BODY, K_GIVE, K_STANCE, K_LET_GO, K_COM_ACC, K_TURNS, K_KDOT,
  K_SETTLE, K_EDGE, K_MU, K_RESTS, K_SLIDE, K_FZ_CAP, K_SLID_CAP, K_HAND_CAP, K_LET_CAP, K_LET_HOLD, K_OPEN, K_STRIDES,
  K_BORNE, K_HOLD, K_SAT, K_TWIST, K_FREE, K_SWING, K_FOLD, K_KNEE_RATE, K_WEP, K_POSTURE, K_DERATE, K_LO, K_HI,
  K_CLAMP, K_MASS, K_LOAD, K_SENSED, K_LAST, K_C, K_PLACED, K_TAU, K_QACC, K_BEARS, K_COP, K_OVER, K_SLACK, K_HELD,
  K_SCALE, K_RESIDUAL, K_HANG, K_HANG_RATE, K_N, K_SOLES_FREE, K_SOLES, K_ROWS_FREE, K_LEAN, K_HANDS, K_SPIN, KEYS
};
#define QUICK_STEP_NAMES                                                                                               \
  "M", "contacts", "J", "p", "dJv", "f", "patch", "body", "give", "stance", "let_go", "com_acc", "turns", "kdot",       \
  "settle", "edge", "mu", "rests", "slide", "fz_cap", "slid_cap", "hand_cap", "let_cap", "let_hold", "open", "strides", \
  "borne", "hold", "sat", "twist", "free", "swing", "fold", "knee_rate", "wep", "posture", "derate", "lo", "hi",       \
  "clamp", "mass", "load", "sensed", "last", "c", "placed", "tau", "qacc", "bears", "cop", "over", "slack", "held",    \
  "scale", "residual", "hang", "hang_rate", "n", "soles_free", "soles", "rows_free", "lean", "hands", "spin"

/* A stepper: the struct's memory and its step's C, each field's offset, and what the ask and the answer take. */
typedef struct quick_step_s
{
  char      *k;                           /* the struct's memory, its step's C */
  int      (*step)(void *);
  int        busy;
  Py_ssize_t off[FIELDS];
  Py_ssize_t most;
  Py_ssize_t pointed;
  Py_ssize_t npointed;
  Py_ssize_t nd;
  double     mu;                          /* the ask's friction where none is given (machine.stack.wbc.MU) */
  double    *spread;                      /* a derate, lo or hi given as a number, broadcast: three of nd each */
  PyObject  *keys;                        /* the robot's sensing's keys pointed at (step.SENSED) */
  PyObject  *miss;                        /* MISS */
  PyObject  *singular;                    /* LinAlgError */
} step_t;

int      *quick_step_fi(const step_t *t, int f);
double   *quick_step_fd(const step_t *t, int f);
bool      quick_step_real(PyObject *o, double *x);
bool      quick_step_fill(PyObject *o, double *d, Py_ssize_t n, Py_ssize_t cols);
PyObject *quick_step_got(PyObject *d, int k, bool *bad);
bool      quick_step_sides(step_t *t, PyObject *ask);
bool      quick_step_handed(step_t *t, PyObject *ask);
bool      quick_step_asked(step_t *t, PyObject *ask);

#endif
