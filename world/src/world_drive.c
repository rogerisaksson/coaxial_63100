/** world_drive.c - A stand-in board's drive: the board's law and loop on the motor it models. */
#ifndef _WIN32
#define _GNU_SOURCE
#endif

#include "world_drive.h"
#include "world_worker.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

#ifndef _WIN32
#include <unistd.h>
#endif

#define TURN_DEG 360.0
#define COUNTS   4096.0     /* a turn as the A1335 counts it */

static world_drive_t *at(int i)
{
  static world_drive_t s[WORLD_DRIVES];

  return ((i >= 0) && (i < WORLD_DRIVES)) ? &s[i] : NULL;
}

void world_drive_init(int i, float ts)
{
  world_drive_t *b = at(i);

  if (b != NULL)
  {
    (void)memset(b, 0, sizeof(*b));
    b->speed_ask = -1.0f;
    drive_init(&b->law, ts);
    b->law.vdc = b->law.model.p.vdc;
  }
}

drive_t *world_drive_law(int i)
{
  world_drive_t *b = at(i);

  return (b != NULL) ? &b->law : NULL;
}

ctrl_loop_t *world_drive_loop(int i)
{
  world_drive_t *b = at(i);

  return (b != NULL) ? &b->loop : NULL;
}

/** The shaft as the A1335 reads it: a turn in twelve bits, deg. */
static float shaft_deg(const world_drive_t *b)
{
  const double turns = b->shaft / TAU_D;

  return (float)(floor((turns - floor(turns)) * COUNTS) * (TURN_DEG / COUNTS));
}

void world_drive_rest(int i)
{
  world_drive_t *b = at(i);

  if (b != NULL)
  {
    drive_model_init(&b->law.model);
    b->theta_was = b->law.model.theta;
  }
}

void world_drive_samples(int i, bool on)
{
  world_drive_t *b = at(i);

  if (b != NULL)
  {
    b->unsampled = !on;
  }
}

/** A period with the converters' bridge open: the law told its MOE, the rotor coasting. */
static bool open_period(drive_t *d, bool moe, drive_out_t *out)
{
  drive_sample_t in;

  drive_model_sample(&d->model, &in);
  const bool trip = drive_step(d, &in, moe, out);

  drive_model_coast(&d->model, d->ts);
  (void)memset(d->model.duty_prev, 0, sizeof(d->model.duty_prev));
  d->model.driven_prev = false;
  return trip;
}

#define TURN_OF_A_GAP 3.0f   /* rad: past what a period turns the rotor, a gap's or a wrap's */

/** One period of drive `b`, its loop, its law and its model, and what its shaft turned: whether it tripped. */
static bool one_period(world_drive_t *b, bool moe, bool closed, drive_out_t *out)
{
  drive_t *d = &b->law;

  if (!b->unsampled && ctrl_loop_due(&b->loop))
  {
    ctrl_loop_step(&b->loop, d, shaft_deg(b));
  }
  const bool  trip = closed ? drive_step_virtual(d, out) : open_period(d, moe, out);
  const float went = d->model.theta - b->theta_was;
  /* A period turns the rotor a fraction of a turn: the rest of a gap is its wrap. */
  const float turned = (fabsf(went) > TURN_OF_A_GAP) ? (went - (TWO_PI_F * nearbyintf(went / TWO_PI_F))) : went;
  const float shaft_turned = turned / d->model.p.pole_pairs;

  b->shaft += (double)shaft_turned;
  b->theta_was = d->model.theta;
  if (out->driven)
  {
    for (int p = 0; p < (int)DRIVE_PHASES; p++)
    {
      const double amps = (double)d->model.i_abc[p];

      b->squares[p] += amps * amps;
      b->linked += (double)out->duty[p] * amps;
    }
    b->counted++;
  }
  return trip;
}

/** `periods` periods of drive `b`: how many of them tripped. */
static uint32_t periods_run(world_drive_t *b, uint32_t periods, bool moe, bool supplied)
{
  const bool  closed = (moe && supplied) || (b->law.source == DRIVE_SOURCE_MODEL);
  drive_out_t out = { { 0.0f, 0.0f, 0.0f }, false };
  uint32_t    tripped = 0U;

  for (uint32_t k = 0U; k < periods; k++)
  {
    tripped += one_period(b, moe, closed, &out) ? 1U : 0U;
  }
  if (periods > 0U)
  {
    (void)memcpy(b->duty, out.duty, sizeof(b->duty));
    b->driven = out.driven;
  }
  b->trips += tripped;
  return tripped;
}

uint32_t world_drive_run(int i, uint32_t periods, bool moe, bool supplied)
{
  world_drive_t *b = at(i);

  return (b != NULL) ? periods_run(b, periods, moe, supplied) : 0U;
}

int world_drive_read(int i, double *out)
{
  const world_drive_t *b = at(i);
  int n = 0;

  if ((b != NULL) && (out != NULL))
  {
    out[0] = (double)b->law.periods;
    out[1] = (double)b->trips;
    out[2] = b->law.inj_valid ? 1.0 : 0.0;
    out[3] = b->driven ? 1.0 : 0.0;
    n = 4;
    for (int k = 0; k < (int)DRIVE_PHASES; k++)
    {
      out[n] = (double)b->duty[k];
      n++;
    }
    for (int k = 0; k < (int)DRIVE_PHASES; k++)
    {
      out[n] = (double)b->law.model.i_abc[k];
      n++;
    }
    out[n] = b->shaft;
    n++;
  }
  return n;
}

int world_drive_window(int i, double *out)
{
  world_drive_t *b = at(i);
  int n = 0;

  if ((b != NULL) && (out != NULL))
  {
    const double periods = (b->counted > 0U) ? (double)b->counted : 1.0;

    for (int p = 0; p < (int)DRIVE_PHASES; p++)
    {
      out[n] = b->squares[p] / periods;
      n++;
      b->squares[p] = 0.0;
    }
    out[n] = b->linked / periods;
    n++;
    out[n] = (double)b->counted;
    n++;
    b->linked = 0.0;
    b->counted = 0U;
  }
  return n;
}

int world_drive_loop_read(int i, double *out)
{
  const world_drive_t *b = at(i);
  ctrl_loop_state_t st;
  int n = 0;

  if ((b != NULL) && (out != NULL))
  {
    ctrl_loop_state(&b->loop, &st);
    out[0] = st.running ? 1.0 : 0.0;
    out[1] = (st.playing && !b->unsampled) ? 1.0 : 0.0;
    out[2] = (double)st.measured;
    out[3] = (double)st.command;
    out[4] = (double)st.hz;
    out[5] = (double)st.rows;
    out[6] = (double)st.free;
    out[7] = (double)st.queued_s;
    out[8] = (double)st.played;
    out[9] = (double)st.idle;
    out[10] = (double)st.blind;
    out[11] = (double)st.setpoint;
    out[12] = (double)st.ref;
    out[13] = (double)st.value;
    out[14] = (double)st.estimate;
    out[15] = (double)st.out;
    n = 16;
  }
  return n;
}

/** The loop asked for `speed`, where another than it holds or waits for: half of the way, then the whole, a row each. */
static void speed_asked(world_drive_t *b, float speed)
{
  const bool waits = !b->loop.r.playing && (b->loop.r.tail != b->loop.r.head);

  b->speed_ask = waits ? b->loop.r.row_setpoint[(b->loop.r.head + CTRL_ROWS - 1U) % CTRL_ROWS] : b->speed_ask;
  if ((speed >= 0.0f) && (speed != b->speed_ask))
  {
    const float was = (b->speed_ask >= 0.0f) ? b->speed_ask : speed;
    const float sp[2] = { was + (0.5f * (speed - was)), speed };
    const uint16_t ms[2] = { 1U, 1U };

    const bool queued = ctrl_loop_rows(&b->loop, ms, sp, 2U) == NULL;

    b->speed_ask = queued ? speed : b->speed_ask;
  }
}

uint32_t world_drive_pass(int i, uint32_t periods, bool moe, bool supplied, float speed, double *out)
{
  world_drive_t *b = at(i);
  uint32_t tripped = 0U;

  if (b != NULL)
  {
    speed_asked(b, speed);
    tripped = periods_run(b, periods, moe, supplied);
  }
  if ((b != NULL) && (out != NULL))
  {
    out[0] = (double)b->law.model.omega;
    out[1] = (double)b->law.omega_hat;
    out[2] = (double)b->law.model.id;
    out[3] = (double)b->law.model.iq;
    out[4] = (double)b->law.fault;
    out[5] = b->shaft;
    out[6] = (double)shaft_deg(b) * (TAU_D / TURN_DEG);
    out[7] = ((TAU_D * (double)(int32_t)b->law.turns) + (double)b->law.theta_hat) / (double)b->law.model.p.pole_pairs;
  }
  return tripped;
}

#define WORLD_DRIVE_WORKERS 3

/* How long each side of a hand-over stays awake before it sleeps: spinning on Windows, where a wake is dearer than a pass;
   elsewhere the asking side alone, its core yielded. */
#ifdef _WIN32
#define DRIVE_SPIN_AWAKE 16384
#define DRIVE_SPIN_JOIN  8192
#else
#define DRIVE_SPIN_AWAKE 0
#define DRIVE_SPIN_JOIN  WORKER_YIELDS
#endif

typedef struct
{
  _Alignas(WORLD_DRIVE_LINE) int slot; /* a worker's words on lines of their own */
  uint32_t periods;
  bool     moe;
  bool     supplied;
  float    speed;
  double  *out;
  uint32_t tripped;
  worker_t worker;
} drive_worker_t;

static drive_worker_t workers[WORLD_DRIVE_WORKERS];

static worker_end_t WORKER_CALL drive_worker_loop(void *arg)
{
  /* misra-deviation(11.5): the thread's start handed back the worker it was handed */
  drive_worker_t *w = (drive_worker_t *)arg;

  while (__atomic_load_n(&w->worker.started, __ATOMIC_ACQUIRE) != WORKER_UNTRIED)
  {
    if (!worker_woken(&w->worker, DRIVE_SPIN_AWAKE))
    {
      continue;
    }
    w->tripped = world_drive_pass(w->slot, w->periods, w->moe, w->supplied, w->speed, w->out);
    worker_answered(&w->worker);
  }
  return (worker_end_t)0;
}

#ifdef _WIN32
/* A core's processors, beside each other in a mask: two on x86-64, one on Arm. */
#if defined(__aarch64__) || defined(_M_ARM64)
#define CORE_WIDE 1U
#else
#define CORE_WIDE 2U
#endif
#define CORE_MASK (((DWORD_PTR)1U << CORE_WIDE) - 1U)

static int count_cores(DWORD_PTR mask)
{
  int cores = 0;

  for (unsigned int cpu = 0U; cpu < (8U * (unsigned int)sizeof(DWORD_PTR)); cpu += CORE_WIDE)
  {
    if ((mask & (CORE_MASK << cpu)) != (DWORD_PTR)0U)
    {
      cores++;
    }
  }
  return cores;
}

/* This process' processors but the asking thread's core: any of them is a worker's. One core each, picked by its place
   in the mask, put the workers of every process that shares a mask on the same two cores. */
static DWORD_PTR neighbour_mask(void)
{
  DWORD_PTR proc_mask = 0U;
  DWORD_PTR sys_mask = 0U;
  DWORD_PTR rest = 0U;

  if (GetProcessAffinityMask(GetCurrentProcess(), &proc_mask, &sys_mask) != 0)
  {
    const DWORD     cpu = GetCurrentProcessorNumber();
    const DWORD_PTR own = (cpu < (DWORD)(8U * sizeof(DWORD_PTR)))
                              ? (CORE_MASK << (cpu - (cpu % CORE_WIDE)))
                              : (DWORD_PTR)0U;

    rest = proc_mask & ~own;
  }
  return rest;
}

/* Worker `idx` begun on the processors beside the asking thread's core, where those are cores enough: whether it was. */
static bool drive_worker_begun(drive_worker_t *w, int idx)
{
  const DWORD_PTR rest = neighbour_mask();
  const bool      begun = (count_cores(rest) > idx) && worker_begun(&w->worker);

  if (begun)
  {
    (void)SetThreadAffinityMask(w->worker.thread, rest);
    worker_loosed(&w->worker);
  }
  return begun;
}
#else
static int posix_extra_cpus(void)
{
  int  extra = 0;
  bool counted = false;
#if defined(__linux__)
  cpu_set_t set;

  if (sched_getaffinity(0, sizeof(set), &set) == 0)
  {
    const int n = CPU_COUNT(&set);

    extra = (n > 1) ? (n - 1) : 0;
    counted = true;
  }
#endif
  if (!counted)
  {
    const long n = sysconf(_SC_NPROCESSORS_ONLN);

    extra = (n > 1L) ? (int)(n - 1L) : 0;
  }
  return extra;
}

static int drive_fork; /* the host's fork told of the workers (worker_fork_told) */

/* In a forked child, the forking thread its only one: the workers as never started. */
static void drive_forked(void)
{
  for (int idx = 0; idx < WORLD_DRIVE_WORKERS; idx++)
  {
    worker_forgotten(&workers[idx].worker);
  }
  drive_fork = WORKER_FORK_TOLD;
}

/* Worker `idx` begun where the host has a processor to spare for it and its fork is told of it: whether it was. */
static bool drive_worker_begun(drive_worker_t *w, int idx)
{
  return (idx < posix_extra_cpus()) && worker_fork_told(&drive_fork, drive_forked)
         && worker_begun(&w->worker);
}
#endif

/* Whether worker `idx` runs: begun at its first asking, never tried again where that fails. */
static bool drive_worker_ready(int idx)
{
  drive_worker_t *w = &workers[idx];
  const int       state = __atomic_load_n(&w->worker.started, __ATOMIC_ACQUIRE);

  if (state == WORKER_UNTRIED)
  {
    w->worker.loop = drive_worker_loop;
    w->worker.arg = w;
  }
  if ((state == WORKER_UNTRIED) && !drive_worker_begun(w, idx))
  {
    __atomic_store_n(&w->worker.started, WORKER_REFUSED, __ATOMIC_RELEASE);
  }
  return __atomic_load_n(&w->worker.started, __ATOMIC_ACQUIRE) == WORKER_RUNS;
}

static void wake_drive_worker(drive_worker_t *w, int slot, uint32_t periods, bool moe,
                              bool supplied, float speed, double *out)
{
  w->slot = slot;
  w->periods = periods;
  w->moe = moe;
  w->supplied = supplied;
  w->speed = speed;
  w->out = out;
  worker_ask(&w->worker);
}

/** Whether `count` slots are a parallel pass's: two or more, a worker each past the first, none twice. */
static bool slots_apart(const int *slots, int count)
{
  bool distinct = (count > 1) && (count <= (WORLD_DRIVE_WORKERS + 1));

  for (int a = 0; distinct && (a < count); a++)
  {
    for (int b = a + 1; b < count; b++)
    {
      if (slots[a] == slots[b])
      {
        distinct = false;
      }
    }
  }
  return distinct;
}

/* Where drive `r` of `drives` tells its words: NULL where nobody asked for them. */
static double *told_at(const world_drives_t *drives, int r)
{
  return (drives->out != NULL) ? &drives->out[WORLD_DRIVE_TOLD * r] : NULL;
}

/* Drive `r` of `drives` tripped `n` times this pass. */
static void trips_told(const world_drives_t *drives, int r, uint32_t n)
{
  if (drives->tripped != NULL)
  {
    drives->tripped[r] = n;
  }
}

/* Drive `r` of `drives` passed here, by the thread that asks. */
static void passed_here(const world_drives_t *drives, int r, uint32_t periods)
{
  trips_told(drives, r, world_drive_pass(drives->slots[r], periods, drives->moe[r] != 0U, drives->supplied[r] != 0U,
                                         drives->speeds[r], told_at(drives, r)));
}

/* What turns against each of `count` shafts from here, and its bus, laid in its motor before a worker is asked. */
static void shafts_laid(const world_drives_t *drives, int count)
{
  const float *shaft = drives->shafts;
  const int    n = (shaft != NULL) ? count : 0;

  for (int r = 0; r < n; r++)
  {
    world_drive_t *b = at(drives->slots[r]);

    if (b != NULL)
    {
      b->law.model.p.b = shaft[0];
      b->law.model.p.load = shaft[1];
      b->law.model.p.vdc = shaft[2];
    }
    shaft = &shaft[WORLD_DRIVE_SHAFT];
  }
}

void world_drives_pass(const world_drives_t *drives, int count, uint32_t periods)
{
  static int drive_pool_busy;
  /* Apart slots: each past the first on a worker of its own while one starts; the rest here, in turn. */
  const int  apart = slots_apart(drives->slots, count) ? (count - 1) : 0;
  const bool owns = (apart > 0) && (__atomic_exchange_n(&drive_pool_busy, 1, __ATOMIC_ACQUIRE) == 0);
  const int  use = owns ? apart : 0;
  int        launched = 0;

  shafts_laid(drives, count);
  while ((launched < use) && drive_worker_ready(launched))
  {
    const int r = launched + 1;

    wake_drive_worker(&workers[launched], drives->slots[r], periods, drives->moe[r] != 0U, drives->supplied[r] != 0U,
                      drives->speeds[r], told_at(drives, r));
    launched++;
  }
  if (count > 0)
  {
    passed_here(drives, 0, periods);
  }
  for (int r = 1 + launched; r < count; r++)
  {
    passed_here(drives, r, periods);
  }
  for (int idx = 0; idx < launched; idx++)
  {
    worker_join(&workers[idx].worker, DRIVE_SPIN_JOIN);
    trips_told(drives, idx + 1, workers[idx].tripped);
  }
  if (owns)
  {
    __atomic_store_n(&drive_pool_busy, 0, __ATOMIC_RELEASE);
  }
}
