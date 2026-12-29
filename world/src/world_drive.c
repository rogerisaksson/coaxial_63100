/** world_drive.c - A stand-in board's drive: the board's law and loop on the motor it models. */
#ifndef _WIN32
#define _GNU_SOURCE
#endif

#include "world_drive.h"
#include "board_units.h"

#include <math.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <pthread.h>
#include <sched.h>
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

uint32_t world_drive_run(int i, uint32_t periods, bool moe, bool supplied)
{
  world_drive_t *b = at(i);
  uint32_t tripped = 0U;

  if (b != NULL)
  {
    drive_t *d = &b->law;
    const bool closed = (moe && supplied) || (d->source == DRIVE_SOURCE_MODEL);
    drive_out_t out = { { 0.0f, 0.0f, 0.0f }, false };

    for (uint32_t k = 0U; k < periods; k++)
    {
      if (!b->unsampled && ctrl_loop_due(&b->loop))
      {
        ctrl_loop_step(&b->loop, d, shaft_deg(b));
      }
      const bool trip = closed ? drive_step_virtual(d, &out) : open_period(d, moe, &out);
      float turned = d->model.theta - b->theta_was;

      /* A period turns the rotor a fraction of a turn: the rest of a gap is its wrap. */
      if (fabsf(turned) > 3.0f)
      {
        turned -= TWO_PI_F * nearbyintf(turned / TWO_PI_F);
      }
      const float shaft_turned = turned / d->model.p.pole_pairs;

      b->shaft += (double)shaft_turned;
      b->theta_was = d->model.theta;
      tripped += trip ? 1U : 0U;
      if (out.driven)
      {
        for (int p = 0; p < (int)DRIVE_PHASES; p++)
        {
          const double amps = (double)d->model.i_abc[p];

          b->squares[p] += amps * amps;
          b->linked += (double)out.duty[p] * amps;
        }
        b->counted++;
      }
    }
    if (periods > 0U)
    {
      (void)memcpy(b->duty, out.duty, sizeof(b->duty));
      b->driven = out.driven;
    }
    b->trips += tripped;
  }
  return tripped;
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

uint32_t world_drive_pass(int i, uint32_t periods, bool moe, bool supplied, float speed, double *out)
{
  world_drive_t *b = at(i);
  uint32_t tripped = 0U;

  if (b != NULL)
  {
    if (!b->loop.r.playing && (b->loop.r.tail != b->loop.r.head))
    {
      b->speed_ask = b->loop.r.row_setpoint[(b->loop.r.head + CTRL_ROWS - 1U) % CTRL_ROWS];
    }
    if ((speed >= 0.0f) && (speed != b->speed_ask))
    {
      const float was = (b->speed_ask >= 0.0f) ? b->speed_ask : speed;
      const float sp[2] = { was + (0.5f * (speed - was)), speed };
      const uint16_t ms[2] = { 1U, 1U };

      (void)ctrl_loop_rows(&b->loop, ms, sp, 2U);
      b->speed_ask = speed;
    }
    tripped = world_drive_run(i, periods, moe, supplied);
    if (out != NULL)
    {
      out[0] = (double)b->law.model.omega;
      out[1] = (double)b->law.omega_hat;
      out[2] = (double)b->law.model.id;
      out[3] = (double)b->law.model.iq;
      out[4] = (double)b->law.fault;
    }
  }
  return tripped;
}

#define WORLD_DRIVE_WORKERS 3
#define DRIVE_SPIN_AWAKE    16384
#define DRIVE_SPIN_JOIN     8192

typedef struct
{
  _Alignas(WORLD_DRIVE_LINE) int slot; /* a worker's words on lines of their own */
  uint32_t periods;
  bool     moe;
  bool     supplied;
  float    speed;
  double  *out;
  uint32_t tripped;
  int      started;
  int      multi;
  int      parked;
  int      state;
#ifdef _WIN32
  HANDLE asked;
  HANDLE done;
#else
  pthread_mutex_t lock;
  pthread_cond_t  turn;
  pthread_cond_t  done;
#endif
} drive_worker_t;

static drive_worker_t workers[WORLD_DRIVE_WORKERS];

#ifdef _WIN32
static DWORD WINAPI drive_worker_loop(LPVOID arg)
{
  /* misra-deviation(11.5): the thread's start handed back the worker it was handed */
  drive_worker_t *w = (drive_worker_t *)arg;

  while (w->started != 0)
  {
    int st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);

    if ((w->multi != 0) && (st != 1) && (st != 3))
    {
      for (int spin = 0; spin < DRIVE_SPIN_AWAKE; spin++)
      {
        YieldProcessor();
        st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);
        if ((st == 1) || (st == 3))
        {
          break;
        }
      }
    }
    if ((st != 1) && (st != 3))
    {
      __atomic_store_n(&w->parked, 1, __ATOMIC_SEQ_CST);
      st = __atomic_load_n(&w->state, __ATOMIC_SEQ_CST);
      if ((st != 1) && (st != 3))
      {
        (void)WaitForSingleObject(w->asked, INFINITE);
      }
      __atomic_store_n(&w->parked, 0, __ATOMIC_RELEASE);
      st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);
      if ((st != 1) && (st != 3))
      {
        continue;
      }
    }
    w->tripped = world_drive_pass(w->slot, w->periods, w->moe, w->supplied, w->speed, w->out);
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&w->state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        __atomic_store_n(&w->state, 2, __ATOMIC_RELEASE);
        (void)SetEvent(w->done);
      }
    }
  }
  return 0;
}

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

static int drive_fork; /* the host's fork told of the workers: 0 not asked, 2 asking, 1 told, -1 refused */

/* In a forked child, the forking thread its only one: the workers as never started. Words of this file stored - no
   lock taken, nothing waited on. */
static void drive_forked(void)
{
  for (int idx = 0; idx < WORLD_DRIVE_WORKERS; idx++)
  {
    workers[idx].started = 0;
    workers[idx].state = 0;
  }
  drive_fork = 1;
}

/* Whether a fork leaves its child the workers never started (`drive_forked`): asked of the host once and never
   waited on. */
static int drive_fork_told(void)
{
  int was = __atomic_load_n(&drive_fork, __ATOMIC_ACQUIRE);

  if ((was == 0) && __atomic_compare_exchange_n(&drive_fork, &was, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    was = (pthread_atfork(NULL, NULL, drive_forked) == 0) ? 1 : -1;
    __atomic_store_n(&drive_fork, was, __ATOMIC_RELEASE);
  }
  return was == 1;
}

/* A worker's lock, its two conditions and its thread made: 1, or 0 where the host refused one - those made before
   it unmade, none of them used yet. */
static int thread_made(pthread_mutex_t *lock, pthread_cond_t *turn, pthread_cond_t *done, void *(*loop)(void *),
                       void *arg)
{
  pthread_t thread;
  int       made = 0;

  if (pthread_mutex_init(lock, NULL) == 0)
  {
    if (pthread_cond_init(turn, NULL) == 0)
    {
      if (pthread_cond_init(done, NULL) == 0)
      {
        if (pthread_create(&thread, NULL, loop, arg) == 0)
        {
          (void)pthread_detach(thread);
          made = 1;
        }
        else
        {
          (void)pthread_cond_destroy(done);
        }
      }
      if (made == 0)
      {
        (void)pthread_cond_destroy(turn);
      }
    }
    if (made == 0)
    {
      (void)pthread_mutex_destroy(lock);
    }
  }
  return made;
}

static void *drive_worker_loop(void *arg)
{
  /* misra-deviation(11.5): the thread's start handed back the worker it was handed */
  drive_worker_t *w = (drive_worker_t *)arg;

  while (w->started != 0)
  {
    (void)pthread_mutex_lock(&w->lock);
    while ((__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 1)
           && (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 3))
    {
      (void)pthread_cond_wait(&w->turn, &w->lock);
    }
    (void)pthread_mutex_unlock(&w->lock);
    w->tripped = world_drive_pass(w->slot, w->periods, w->moe, w->supplied, w->speed, w->out);
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&w->state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        (void)pthread_mutex_lock(&w->lock);
        __atomic_store_n(&w->state, 2, __ATOMIC_RELEASE);
        (void)pthread_cond_signal(&w->done);
        (void)pthread_mutex_unlock(&w->lock);
      }
    }
  }
  return NULL;
}
#endif

static void start_drive_worker(drive_worker_t *w, int idx)
{
#ifdef _WIN32
  const DWORD_PTR rest = neighbour_mask();

  if (count_cores(rest) <= idx)
  {
    w->started = -1;
  }
  else
  {
    HANDLE thread = NULL;

    w->multi = 1;
    w->parked = 1;
    w->state = 0;
    w->asked = CreateEventA(NULL, FALSE, FALSE, NULL);
    w->done = CreateEventA(NULL, FALSE, FALSE, NULL);
    w->started = 1;
    if ((w->asked != NULL) && (w->done != NULL))
    {
      thread = CreateThread(NULL, 0U, drive_worker_loop, w, 0U, NULL);
    }
    if (thread == NULL)
    {
      if (w->asked != NULL)
      {
        (void)CloseHandle(w->asked);
        w->asked = NULL;
      }
      if (w->done != NULL)
      {
        (void)CloseHandle(w->done);
        w->done = NULL;
      }
      w->started = -1;
    }
    else
    {
      (void)SetThreadAffinityMask(thread, rest);
      (void)CloseHandle(thread);
    }
  }
#else
  if ((idx >= posix_extra_cpus()) || !drive_fork_told())
  {
    w->started = -1;
  }
  else
  {
    w->multi = 1;
    w->started = 1;
    if (!thread_made(&w->lock, &w->turn, &w->done, drive_worker_loop, w))
    {
      w->started = -1;
    }
  }
#endif
}

static int ensure_drive_worker(int idx)
{
  drive_worker_t *w = &workers[idx];

  if (w->started == 0)
  {
    start_drive_worker(w, idx);
  }
  return w->started == 1;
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
#ifdef _WIN32
  __atomic_store_n(&w->state, 1, __ATOMIC_SEQ_CST);
  if (__atomic_load_n(&w->parked, __ATOMIC_SEQ_CST) != 0)
  {
    (void)SetEvent(w->asked);
  }
#else
  (void)pthread_mutex_lock(&w->lock);
  __atomic_store_n(&w->state, 1, __ATOMIC_RELEASE);
  (void)pthread_cond_signal(&w->turn);
  (void)pthread_mutex_unlock(&w->lock);
#endif
}

static void join_drive_worker(drive_worker_t *w)
{
#ifdef _WIN32
  if (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2)
  {
    int expected = 1;

    if (w->multi != 0)
    {
      for (int spin = 0; (spin < DRIVE_SPIN_JOIN) && (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2); spin++)
      {
        YieldProcessor();
      }
    }
    if ((__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2)
        && __atomic_compare_exchange_n(&w->state, &expected, 3, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
    {
      (void)WaitForSingleObject(w->done, INFINITE);
    }
  }
#else
  if (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2)
  {
    for (int spin = 0; (spin < 256) && (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2); spin++)
    {
      (void)sched_yield();
    }
    if (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2)
    {
      int expected = 1;

      (void)pthread_mutex_lock(&w->lock);
      if (__atomic_compare_exchange_n(&w->state, &expected, 3, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
      {
        while (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2)
        {
          (void)pthread_cond_wait(&w->done, &w->lock);
        }
      }
      (void)pthread_mutex_unlock(&w->lock);
    }
  }
#endif
  __atomic_store_n(&w->state, 0, __ATOMIC_RELEASE);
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

void world_drives_pass(const world_drives_t *drives, int count, uint32_t periods)
{
  const int *const     slots = drives->slots;
  const uint8_t *const moe = drives->moe;
  const uint8_t *const supplied = drives->supplied;
  const float *const   speeds = drives->speeds;
  double *const        out = drives->out;
  uint32_t *const      tripped = drives->tripped;
  const bool           distinct = slots_apart(slots, count);

  int launched = 0;

  if (count > 0)
  {
    /* Apart slots: each past the first on a worker of its own while one starts; the rest here, in turn. */
    for (int r = 1; distinct && (r < count); r++)
    {
      if (ensure_drive_worker(r - 1) == 0)
      {
        break;
      }
      wake_drive_worker(&workers[r - 1], slots[r], periods, moe[r] != 0U, supplied[r] != 0U, speeds[r],
                        (out != NULL) ? &out[5 * r] : NULL);
      launched++;
    }
    const uint32_t tr0 = world_drive_pass(slots[0], periods, moe[0] != 0U, supplied[0] != 0U,
                                          speeds[0], out);

    if (tripped != NULL)
    {
      tripped[0] = tr0;
    }
    for (int r = 1 + launched; r < count; r++)
    {
      const uint32_t tr = world_drive_pass(slots[r], periods, moe[r] != 0U, supplied[r] != 0U,
                                           speeds[r], (out != NULL) ? &out[5 * r] : NULL);

      if (tripped != NULL)
      {
        tripped[r] = tr;
      }
    }
    for (int idx = 0; idx < launched; idx++)
    {
      drive_worker_t *w = &workers[idx];

      join_drive_worker(w);
      if (tripped != NULL)
      {
        tripped[idx + 1] = w->tripped;
      }
    }
  }
}

