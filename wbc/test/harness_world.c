/** harness_world.c - the robot's world's steps (wbc_world.c) through ctypes beside harness.c: tools.cores.world's
    calls; a stage of MuJoCo's step on a thread of the host's beside its law (machine.world.steps.ahead). */
#ifndef _WIN32
#define _GNU_SOURCE
#endif

#include "harness_world.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#endif

#define SPIN_AWAKE 16384
#define SPIN_JOIN  32768
/* A look of the clock comes after this many spins, a wait's two hundredth part of a second. */
#define SPINS_A_LOOK 64
#define WAITS_A_S    200

/* How a stage stands: none, asked, done, asked with its caller asleep on it. */
#define STAGE_NONE   0
#define STAGE_ASKED  1
#define STAGE_DONE   2
#define STAGE_SLEPT  3
/* What a stage's thread and its lock and conditions come to, counted as each is made. */
#define STAGE_PARTS  4
/* A pass of the world that did not move its clock. */
#define WORLD_STUCK  (-1)

/* Whether `state` asks the stage's thread for a pass. */
static int asks(int state)
{
  return ((state == STAGE_ASKED) || (state == STAGE_SLEPT)) ? 1 : 0;
}

#ifdef _WIN32
/* A core's processors, beside each other in a mask: two on x86-64, one on Arm. */
#if defined(__aarch64__) || defined(_M_ARM64)
#define CORE_WIDE 1U
#else
#define CORE_WIDE 2U
#endif
#define CORE_MASK (((DWORD_PTR)1U << CORE_WIDE) - 1U)

static DWORD_PTR neighbour_mask(int *narrowed)
{
  DWORD_PTR proc_mask = 0U;
  DWORD_PTR sys_mask = 0U;
  DWORD_PTR rest = 0U;

  *narrowed = 0;
  if (GetProcessAffinityMask(GetCurrentProcess(), &proc_mask, &sys_mask) != 0)
  {
    *narrowed = (proc_mask != sys_mask);
    const DWORD     cpu = GetCurrentProcessorNumber();
    const DWORD_PTR own = (cpu < (DWORD)(8U * sizeof(DWORD_PTR)))
                              ? (CORE_MASK << (cpu - (cpu % CORE_WIDE)))
                              : (DWORD_PTR)0U;

    rest = proc_mask & ~own;
  }
  return rest;
}

static LONGLONG counted(void)
{
  LARGE_INTEGER now;

  (void)QueryPerformanceCounter(&now);
  return now.QuadPart;
}

/* `state` once it asks, looked at for `spins` spins at the most, or, where `most` is told, that much of the clock. */
static int spun(const int *state, int spins, LONGLONG most)
{
  const LONGLONG start = (most > 0) ? counted() : 0;
  int            st = __atomic_load_n(state, __ATOMIC_ACQUIRE);
  int            left = spins;

  while ((asks(st) == 0) && (left > 0))
  {
    YieldProcessor();
    st = __atomic_load_n(state, __ATOMIC_ACQUIRE);
    left--;
    left = ((left == 0) && (most > 0) && ((counted() - start) < most)) ? spins : left;
  }
  return st;
}

static int spin_awake(const int *state, int narrowed)
{
  LARGE_INTEGER freq;
  const int     timed = ((narrowed != 0) && (QueryPerformanceFrequency(&freq) != 0)) ? 1 : 0;

  return spun(state, (timed != 0) ? SPINS_A_LOOK : SPIN_AWAKE, (timed != 0) ? (freq.QuadPart / WAITS_A_S) : 0);
}
#else
static int posix_multi_core(void)
{
#if defined(__linux__)
  cpu_set_t set;
  const int got = sched_getaffinity(0, sizeof(set), &set);

  return ((got == 0) ? CPU_COUNT(&set) : sysconf(_SC_NPROCESSORS_ONLN)) > 1;
#else
  return sysconf(_SC_NPROCESSORS_ONLN) > 1;
#endif
}
#endif

typedef struct
{
  int pending;
  int gate; /* 1 while a caller asks or joins: one at a time, another waits its turn */
  int started;
  int multi;
  int narrowed;
  int parked;
  int state;
#ifdef _WIN32
  HANDLE asked;
  HANDLE done;
#else
  pthread_mutex_t lock;
  pthread_cond_t  turn;
  pthread_cond_t  done;
#endif
} stage_sync_t;

/* the stage asked of the thread beside, what it is asked on, whether one is asked and not yet joined */
static struct
{
  wbh_stage_t  stage;
  const void  *model;
  void        *data;
  stage_sync_t sy;
} beside;

#ifndef _WIN32
static void forked(void);
static int  fork_word; /* the host's fork told of the stages: 0 not asked, 2 asking, 1 told, -1 refused */

/* A stage's lock, conditions and thread made: 1, or -1 where the host refused one, those made unmade. */
static int thread_made(pthread_mutex_t *lock, pthread_cond_t *turn, pthread_cond_t *done, void *(*loop)(void *))
{
  pthread_t thread;
  int       made = (pthread_mutex_init(lock, NULL) == 0) ? 1 : 0;      /* of STAGE_PARTS, one after another */

  made += (made == 1) ? ((pthread_cond_init(turn, NULL) == 0) ? 1 : 0) : 0;
  made += (made == 2) ? ((pthread_cond_init(done, NULL) == 0) ? 1 : 0) : 0;
  made += (made == 3) ? ((pthread_create(&thread, NULL, loop, NULL) == 0) ? 1 : 0) : 0;
  if (made == STAGE_PARTS)
  {
    (void)pthread_detach(thread);
  }
  if (made == 3)
  {
    (void)pthread_cond_destroy(done);
  }
  if ((made == 2) || (made == 3))
  {
    (void)pthread_cond_destroy(turn);
  }
  if ((made > 0) && (made < STAGE_PARTS))
  {
    (void)pthread_mutex_destroy(lock);
  }
  return (made == STAGE_PARTS) ? 1 : -1;
}
#endif

/* A stage's gate taken, its ask and join one caller's at a time: 1, or 0 where a fork cannot be told (`forked`). */
static int gated(int *gate)
{
  int open = 1;
#ifndef _WIN32
  int was = __atomic_load_n(&fork_word, __ATOMIC_ACQUIRE);

  if ((was == 0) && __atomic_compare_exchange_n(&fork_word, &was, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    was = (pthread_atfork(NULL, NULL, forked) == 0) ? 1 : -1;
    __atomic_store_n(&fork_word, was, __ATOMIC_RELEASE);
  }
  open = (was == 1) ? 1 : 0;
#endif
  if (open != 0)
  {
    while (__atomic_exchange_n(gate, 1, __ATOMIC_ACQUIRE) != 0)
    {
#ifdef _WIN32
      (void)SwitchToThread();
#else
      (void)sched_yield();
#endif
    }
  }
  return open;
}

#ifdef _WIN32
static void closed(HANDLE *held)
{
  if (*held != NULL)
  {
    (void)CloseHandle(*held);
    *held = NULL;
  }
}

/* The stage's events and its thread made, off the asking thread's core, on any other of the process': one core, picked by its
   place in the mask, put the stages of every process that shares a mask on the same two cores. 1, or 0 with none of it left. */
static int stage_laid(stage_sync_t *sy, DWORD_PTR rest, LPTHREAD_START_ROUTINE worker)
{
  HANDLE thread = NULL;

  sy->asked = CreateEventA(NULL, FALSE, FALSE, NULL);
  sy->done = CreateEventA(NULL, FALSE, FALSE, NULL);
  if ((sy->asked != NULL) && (sy->done != NULL))
  {
    thread = CreateThread(NULL, 0U, worker, NULL, 0U, NULL);
  }
  const int laid = (thread != NULL) ? 1 : 0;

  if (laid == 0)
  {
    closed(&sy->asked);
    closed(&sy->done);
  }
  if ((laid != 0) && (rest != 0U))
  {
    (void)SetThreadAffinityMask(thread, rest);
  }
  closed(&thread);
  return laid;
}

static void stage_start(stage_sync_t *sy, int need_multi, LPTHREAD_START_ROUTINE worker)
{
  int             narrowed = 0;
  int             laid = 0;
  const DWORD_PTR rest = neighbour_mask(&narrowed);

  if ((need_multi == 0) || (rest != 0U))
  {
    sy->multi = (rest != 0U);
    sy->narrowed = narrowed;
    sy->parked = 1;
    sy->state = STAGE_NONE;
    laid = stage_laid(sy, rest, worker);
  }
  __atomic_store_n(&sy->started, (laid != 0) ? 1 : -1, __ATOMIC_RELEASE);
}
#else
static void stage_start(stage_sync_t *sy, int need_multi, void *(*worker)(void *))
{
  sy->multi = posix_multi_core();
  if ((need_multi != 0) && (sy->multi == 0))
  {
    __atomic_store_n(&sy->started, -1, __ATOMIC_RELEASE);
  }
  else
  {
    __atomic_store_n(&sy->started, thread_made(&sy->lock, &sy->turn, &sy->done, worker), __ATOMIC_RELEASE);
  }
}
#endif

static void stage_wake(stage_sync_t *sy)
{
  sy->pending = 1;
#ifdef _WIN32
  __atomic_store_n(&sy->state, STAGE_ASKED, __ATOMIC_SEQ_CST);
  if (__atomic_load_n(&sy->parked, __ATOMIC_SEQ_CST) != 0)
  {
    (void)SetEvent(sy->asked);
  }
#else
  (void)pthread_mutex_lock(&sy->lock);
  __atomic_store_n(&sy->state, STAGE_ASKED, __ATOMIC_RELEASE);
  (void)pthread_cond_signal(&sy->turn);
  (void)pthread_mutex_unlock(&sy->lock);
#endif
}

#ifdef _WIN32
/* Whether the stage's thread is asked: looked for a while, then slept on till it is woken. */
static int stage_waited(stage_sync_t *sy)
{
  const int st = (sy->multi != 0) ? spin_awake(&sy->state, sy->narrowed) : __atomic_load_n(&sy->state, __ATOMIC_ACQUIRE);
  int       asked = asks(st);

  if (asked == 0)
  {
    __atomic_store_n(&sy->parked, 1, __ATOMIC_SEQ_CST);
    /* an ask as it parked is heard by the look, one after it by the event */
    (void)WaitForSingleObject(sy->asked, (asks(__atomic_load_n(&sy->state, __ATOMIC_SEQ_CST)) != 0) ? 0U : INFINITE);
    __atomic_store_n(&sy->parked, 0, __ATOMIC_RELEASE);
    asked = asks(__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE));
  }
  return asked;
}

/* The stage told done, its caller woken where it sleeps on it. */
static void stage_told(stage_sync_t *sy)
{
  int expected = STAGE_ASKED;

  if (!__atomic_compare_exchange_n(&sy->state, &expected, STAGE_DONE, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
  {
    __atomic_store_n(&sy->state, STAGE_DONE, __ATOMIC_RELEASE);
    (void)SetEvent(sy->done);
  }
}

static DWORD WINAPI besides(LPVOID none)
{
  (void)none;
  while (__atomic_load_n(&beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    if (stage_waited(&beside.sy) != 0)
    {
      beside.stage(beside.model, beside.data);
      stage_told(&beside.sy);
    }
  }
  return 0;
}
#else
/* The stage's thread asleep till it is asked. */
static int stage_waited(stage_sync_t *sy)
{
  (void)pthread_mutex_lock(&sy->lock);
  while (asks(__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE)) == 0)
  {
    (void)pthread_cond_wait(&sy->turn, &sy->lock);
  }
  (void)pthread_mutex_unlock(&sy->lock);
  return 1;
}

/* The stage told done, its caller woken where it sleeps on it. */
static void stage_told(stage_sync_t *sy)
{
  int expected = STAGE_ASKED;

  if (!__atomic_compare_exchange_n(&sy->state, &expected, STAGE_DONE, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
  {
    (void)pthread_mutex_lock(&sy->lock);
    __atomic_store_n(&sy->state, STAGE_DONE, __ATOMIC_RELEASE);
    (void)pthread_cond_signal(&sy->done);
    (void)pthread_mutex_unlock(&sy->lock);
  }
}

static void *besides(void *none)
{
  while (__atomic_load_n(&beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    (void)stage_waited(&beside.sy);
    beside.stage(beside.model, beside.data);
    stage_told(&beside.sy);
  }
  return none;
}
#endif

#ifdef _WIN32
/* The stage waited for: looked for a while where another core runs it, then slept on till its thread wakes the caller. */
static void stage_awaited(stage_sync_t *sy, int posix_spins)
{
  const int spins = (sy->multi != 0) ? SPIN_JOIN : 0;
  int       expected = STAGE_ASKED;

  (void)posix_spins;
  for (int spin = 0; (spin < spins) && (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != STAGE_DONE); spin++)
  {
    YieldProcessor();
  }
  if ((__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != STAGE_DONE)
      && __atomic_compare_exchange_n(&sy->state, &expected, STAGE_SLEPT, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    (void)WaitForSingleObject(sy->done, INFINITE);
  }
}
#else
static void stage_awaited(stage_sync_t *sy, int posix_spins)
{
  int expected = STAGE_ASKED;

  for (int spin = 0; (spin < posix_spins) && (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != STAGE_DONE); spin++)
  {
    (void)sched_yield();
  }
  if (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != STAGE_DONE)
  {
    (void)pthread_mutex_lock(&sy->lock);
    const bool slept = __atomic_compare_exchange_n(&sy->state, &expected, STAGE_SLEPT, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);

    while (slept && (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != STAGE_DONE))
    {
      (void)pthread_cond_wait(&sy->done, &sy->lock);
    }
    (void)pthread_mutex_unlock(&sy->lock);
  }
}
#endif

static int stage_joined(stage_sync_t *sy, int posix_spins)
{
  const int was = sy->pending;

  if (was != 0)
  {
    stage_awaited(sy, posix_spins);
    __atomic_store_n(&sy->state, STAGE_NONE, __ATOMIC_RELEASE);
    sy->pending = 0;
  }
  return was;
}

API int wbh_world_behind(void)
{
  int was = 0;

  if (gated(&beside.sy.gate) != 0)
  {
    was = stage_joined(&beside.sy, 128);
    __atomic_store_n(&beside.sy.gate, 0, __ATOMIC_RELEASE);
  }
  return was;
}

static int beside_begun(wbh_stage_t stage, const void *model, void *data)
{
  int init_expected = 0;

  (void)stage_joined(&beside.sy, 128);
  if (__atomic_compare_exchange_n(&beside.sy.started, &init_expected, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    stage_start(&beside.sy, 0, besides);
  }
  if (__atomic_load_n(&beside.sy.started, __ATOMIC_ACQUIRE) == 1)
  {
    beside.stage = stage;
    beside.model = model;
    beside.data = data;
    stage_wake(&beside.sy);
  }
  return beside.sy.pending;
}

API int wbh_world_ahead(wbh_stage_t stage, const void *model, void *data)
{
  int begun = 0;

  if (gated(&beside.sy.gate) != 0)
  {
    begun = beside_begun(stage, model, data);
    __atomic_store_n(&beside.sy.gate, 0, __ATOMIC_RELEASE);
  }
  return begun;
}

API int wbh_steps_size(void)
{
  return (int)sizeof(wbc_steps_t);
}

API int wbh_link_knots(void)
{
  return WBC_LINK_KNOTS;
}

API int wbh_boxes_size(void)
{
  return (int)sizeof(wbc_boxes_t);
}

API void wbh_world_rated(wbc_steps_t *s, double span)
{
  wbc_world_rated(s, span);
}

API void wbh_world_drives(wbc_steps_t *s, double since)
{
  wbc_world_drives(s, since);
}

API void wbh_world_stuck_step(wbc_steps_t *s)
{
  wbc_world_stuck_step(s);
}

API void wbh_world_before(wbc_steps_t *s, double since)
{
  wbc_world_before(s, since);
}

API void wbh_world_contacts_after(wbc_steps_t *s)
{
  wbc_world_contacts_after(s);
}

API void wbh_world_rest_after(wbc_steps_t *s)
{
  wbc_world_rest_after(s);
}

API void wbh_world_after(wbc_steps_t *s)
{
  wbc_world_after(s);
}

API int wbh_world_ahead_pelvis(wbc_steps_t *s, wbh_stage_t stage, const void *model, void *data)
{
  wbc_world_t *w = s->pass;
  int          begun;

  (void)memcpy(w->pelvis_xmat, &w->xmat[9 * w->pelvis], 9U * sizeof(double));
  w->pelvis_saved = 1;
  begun = (wbh_world_ahead(stage, model, data) == 0) ? 0 : 1;
  if (begun == 0)
  {
    w->pelvis_saved = 0;
  }
  return begun;
}

API void wbh_world_join_before(wbc_steps_t *s, double since)
{
  wbc_world_drives(s, since);
  (void)wbh_world_behind();
  s->pass->pelvis_saved = 0;
  wbc_world_stuck_step(s);
}

API int wbh_world_split_after(wbc_steps_t *s, wbh_stage_t stage, const void *model, void *data)
{
  int pending;

  wbc_world_contacts_after(s);
  pending = wbh_world_ahead_pelvis(s, stage, model, data);
  wbc_world_rest_after(s);
  return pending;
}

/* A pass of the world, the stage ahead joined or its first half run here: whether the next stage runs ahead, one more pass
   to come before `until`, or WORLD_STUCK where the clock stood. */
static int world_passed(wbc_steps_t *s, wbh_stage_t step1, wbh_stage_t step2, const void *model, double start, double until, int on)
{
  const double was = wbc_world_time(s);
  int          next = 0;

  if (on != 0)
  {
    wbh_world_join_before(s, was - start);
  }
  else
  {
    step1(model, s->d);
    wbc_world_before(s, was - start);
  }
  step2(model, s->d);
  const bool moved = wbc_world_time(s) > was;

  if (moved && (wbc_world_time(s) < until))
  {
    next = wbh_world_split_after(s, step1, model, s->d);
  }
  else
  {
    wbc_world_after(s);
  }
  return moved ? next : WORLD_STUCK;
}

API int wbh_world_advance(wbc_steps_t *s, wbh_stage_t step1, wbh_stage_t step2, const void *model,
                          double span, double now, int ahead)
{
  const double start = wbc_world_time(s);
  const double until = now - 1e-9;
  int          on = ahead;
  bool         going = isfinite(now) != 0;

  if (going)
  {
    wbc_world_rated(s, span);
  }
  while (going && (wbc_world_time(s) < until))
  {
    const int next = world_passed(s, step1, step2, model, start, until, on);

    going = next != WORLD_STUCK;
    on = going ? next : 0;
  }
  return on;
}

API void wbh_world_posed(wbc_kinematics_t kin, const struct mjModel_ *m, struct mjData_ *d, int n, int nq,
                         const double *qpos, int nb, const int *bodies, int nj, const int *jnt,
                         double *xpos, double *xmat, double *axis, double *anchor)
{
  wbc_world_posed(kin, m, d, n, nq, qpos, nb, bodies, nj, jnt, xpos, xmat, axis, anchor);
}

API int wbh_world_paired(const wbc_steps_t *s, const unsigned char *a, const unsigned char *b, double below)
{
  return wbc_world_paired(s, a, b, below);
}

API int wbh_world_contacted(const struct mjData_ *d, wbc_contacts_t *c)
{
  return wbc_world_contacted(d, c);
}

API int wbh_held_size(void)
{
  return (int)sizeof(wbc_held_t);
}

API int wbh_world_held(struct mjData_ *d, const wbc_held_t *h)
{
  return wbc_world_held(d, h);
}

API int wbh_stuck_size(void)
{
  return (int)sizeof(wbc_stuck_t);
}

API void wbh_world_stuck(struct mjData_ *d, wbc_stuck_t *k)
{
  wbc_world_stuck(d, k);
}

API void wbh_world_slipped(const struct mjData_ *d, wbc_stuck_t *k)
{
  wbc_world_slipped(d, k);
}

static struct
{
  wbc_gmo_t   *o;
  wbc_frame_t  f;
  double       q[WBC_N - 6];
  double       u[WBC_N];
  double       dt;
  stage_sync_t sy;
} gmo_beside;

#ifndef _WIN32
/* In a forked child: both stages never started, their gates free - words stored, nothing locked or waited on. */
static void forked(void)
{
  beside.sy.gate = 0;
  beside.sy.pending = 0;
  beside.sy.state = 0;
  beside.sy.started = 0;
  gmo_beside.sy.gate = 0;
  gmo_beside.sy.pending = 0;
  gmo_beside.sy.state = 0;
  gmo_beside.sy.started = 0;
  fork_word = 1;
}
#endif

#ifdef _WIN32
static DWORD WINAPI gmo_besides(LPVOID none)
{
  (void)none;
  while (__atomic_load_n(&gmo_beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    if (stage_waited(&gmo_beside.sy) != 0)
    {
      wbc_gmo_step(gmo_beside.o, &gmo_beside.f, gmo_beside.q, gmo_beside.u, gmo_beside.dt);
      stage_told(&gmo_beside.sy);
    }
  }
  return 0;
}
#else
static void *gmo_besides(void *none)
{
  while (__atomic_load_n(&gmo_beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    (void)stage_waited(&gmo_beside.sy);
    wbc_gmo_step(gmo_beside.o, &gmo_beside.f, gmo_beside.q, gmo_beside.u, gmo_beside.dt);
    stage_told(&gmo_beside.sy);
  }
  return none;
}
#endif

API int wbh_gmo_behind(void)
{
  int was = 0;

  if (gated(&gmo_beside.sy.gate) != 0)
  {
    was = stage_joined(&gmo_beside.sy, 256);
    __atomic_store_n(&gmo_beside.sy.gate, 0, __ATOMIC_RELEASE);
  }
  return was;
}

static int gmo_begun(wbc_gmo_t *o, const double *base, const double *q, const double *u, double dt)
{
  int gmo_expected = 0;

  (void)stage_joined(&gmo_beside.sy, 256);
  if (__atomic_compare_exchange_n(&gmo_beside.sy.started, &gmo_expected, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    stage_start(&gmo_beside.sy, 1, gmo_besides);
  }
  if (__atomic_load_n(&gmo_beside.sy.started, __ATOMIC_ACQUIRE) == 1)
  {
    gmo_beside.o = o;
    (void)memcpy(gmo_beside.f.r, base, 9U * sizeof(double));
    (void)memcpy(gmo_beside.f.p, &base[9], 3U * sizeof(double));
    (void)memcpy(gmo_beside.q, q, sizeof(gmo_beside.q));
    (void)memcpy(gmo_beside.u, u, sizeof(gmo_beside.u));
    gmo_beside.dt = dt;
    stage_wake(&gmo_beside.sy);
  }
  return gmo_beside.sy.pending;
}

API int wbh_gmo_ahead(wbc_gmo_t *o, const double *base, const double *q, const double *u, double dt)
{
  int begun = 0;

  if (gated(&gmo_beside.sy.gate) != 0)
  {
    begun = gmo_begun(o, base, q, u, dt);
    __atomic_store_n(&gmo_beside.sy.gate, 0, __ATOMIC_RELEASE);
  }
  return begun;
}

API void wbh_gmo_prepare(double *base, double *q, double *u, int nu, const double *qpos, const double *v)
{
  const double qw = qpos[3];
  const double qx = qpos[4];
  const double qy = qpos[5];
  const double qz = qpos[6];
  const double xx = qx * qx;
  const double yy = qy * qy;
  const double zz = qz * qz;
  const double xy = qx * qy;
  const double xz = qx * qz;
  const double yz = qy * qz;
  const double wx = qw * qx;
  const double wy = qw * qy;
  const double wz = qw * qz;
  const double r[9] = {1.0 - (2.0 * (yy + zz)), 2.0 * (xy - wz), 2.0 * (xz + wy),
                       2.0 * (xy + wz), 1.0 - (2.0 * (xx + zz)), 2.0 * (yz - wx),
                       2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - (2.0 * (xx + yy))};
  const double vx = v[0];
  const double vy = v[1];
  const double vz = v[2];
  const int    n_cap = (nu > WBC_N) ? WBC_N : nu;

  (void)memcpy(base, r, sizeof r);
  base[9] = qpos[0]; base[10] = qpos[1]; base[11] = qpos[2];
  u[0] = v[3]; u[1] = v[4]; u[2] = v[5];
  u[3] = ((r[0] * vx) + (r[3] * vy)) + (r[6] * vz);
  u[4] = ((r[1] * vx) + (r[4] * vy)) + (r[7] * vz);
  u[5] = ((r[2] * vx) + (r[5] * vy)) + (r[8] * vz);
  if (n_cap > 6)
  {
    (void)memcpy(&u[6], &v[6], ((size_t)n_cap - 6U) * sizeof(double));
    (void)memcpy(q, &qpos[7], ((size_t)n_cap - 6U) * sizeof(double));
  }
}
