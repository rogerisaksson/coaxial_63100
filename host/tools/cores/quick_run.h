/** quick_run.h - a compiled part's runner as quick_run.c lays it: its arguments, the kinds of its checks, leaves and
 * result nodes, its leaves and its state. The host's alone. */
#ifndef QUICK_RUN_H
#define QUICK_RUN_H

#include "quick.h"

#include <stdbool.h>

/* A check's kind (glue.head): a dict's key there or not, its keys in order, a list's length. */
enum
{
  HAS,
  KEYS,
  LENGTH
};

/* A result's leaf (glue.maker): a view of the block, a numpy float, a bool array, a numpy bool, an argument's own. */
enum
{
  VIEW,
  NUMBER,
  BOOLS,
  BOOL,
  GIVEN
};

/* A result's node: a leaf, a dict, a list, a tuple, a constant. */
enum
{
  LEAF,
  DICT,
  LIST,
  TUPLE,
  CONST
};

/* What a walk comes to: an error not its try's, the miss, all of it as traced, the slow; or on, past a leaf Python laid. */
enum
{
  BROKE = -1,
  MISSES,
  FITS,
  SLOWS,
  WALKING
};

/* The runner's arguments (quick.runner's), in order. */
enum
{
  BOUND, BODY, BODY_AT, CONSTS, PINS, CHECKS, ARRAY_EQUAL, WALK, SEEN, LEAF_FN, PLACES, FN, RETURNS, FIXED, BLOCKS,
  TURNS, TOTAL, LEAVES, SHAPE, SINGULAR, MISS, SLOW, ARGS
};

/* The count of a runner's object fields (`fields`). */
#define FIELDS 18

typedef struct quick_leaf_s
{
  int        kind;
  Py_ssize_t a;
  Py_ssize_t k;
  int        nd;
  npy_intp   dims[MAXD];
  PyObject  *path;
} leaf_t;

typedef struct quick_frame_s
{
  PyObject  *container;
  PyObject  *body;
  Py_ssize_t idx;
  Py_ssize_t n;
  int        kind;
} frame_t;

typedef struct quick_run_s
{
  PyObject  *bound;
  PyObject  *body;
  PyObject  *consts;
  PyObject  *pins;
  PyObject  *checks;
  PyObject  *array_equal;
  PyObject  *walk;
  PyObject  *seen;
  PyObject  *leaf;
  PyObject  *places;
  PyObject  *shape;
  PyObject  *turns;
  PyObject  *blocks[2];
  PyObject  *singular;
  PyObject  *miss;
  PyObject  *slow;
  PyObject  *last_name;
  PyObject **made;                                  /* a call's leaves, each made once (glue.maker's l<k>) */
  leaf_t    *leaves;
  frame_t   *frames;
  void      *fn;
  void      *fixed[6];
  void      *block_at[2];
  int64_t   *turn;
  Py_ssize_t body_at;
  Py_ssize_t total;
  Py_ssize_t nleaves;
  Py_ssize_t nframes;
  Py_ssize_t cap_frames;
  int        returns;
  int        busy;
} run_t;

/* A runner (`quick_runner`): a part's call laid once, on an object the collector walks. A Bound holds its runner and
 * the runner holds that Bound, its body and its leaf: as a capsule, that cycle was hidden from the collector, and each
 * Bound laid outlived its world - with the robot's body it bound and that body's MuJoCo data, 34 MB a world laid
 * anew. */
typedef struct quick_runner_s
{
  PyObject_HEAD
  run_t *r;
} runner_t;

#endif
