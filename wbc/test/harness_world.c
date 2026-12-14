/** harness_world.c - the robot's world's steps (wbc_world.c) through ctypes beside harness.c: tools.cores.world's
    calls; a stage of MuJoCo's step on a thread of the host's beside its law (machine.world.steps.ahead). */
#ifndef _WIN32
#define _GNU_SOURCE
#endif

#include "harness_world.h"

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

#define SPIN_AWAKE 16384
#define SPIN_JOIN  32768

#ifdef _WIN32
static DWORD_PTR nth_core_mask(DWORD_PTR rest, int idx)
{
  DWORD_PTR rem = rest;
  DWORD_PTR got = 0U;
  int       left = idx;

  for (int c = 0; (c < ((int)sizeof(DWORD_PTR) * 4)) && (got == 0U); c++)
  {
    const DWORD_PTR pair = (DWORD_PTR)3U << (2U * (unsigned int)c);
    const DWORD_PTR hit = rem & pair;

    if (hit != (DWORD_PTR)0U)
    {
      got = (left == 0) ? hit : (DWORD_PTR)0U;
      left--;
      rem &= ~hit;
    }
  }
  return (got != 0U) ? got : rest;
}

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
    const DWORD_PTR pair = (cpu < (DWORD)(8U * sizeof(DWORD_PTR)))
                               ? ((DWORD_PTR)3U << (cpu & ~(DWORD)1U))
                               : (DWORD_PTR)0U;

    rest = proc_mask & ~pair;
  }
  return rest;
}

static int spin_awake(const int *state, int narrowed)
{
  int           st = __atomic_load_n(state, __ATOMIC_ACQUIRE);
  int           spins = ((st == 1) || (st == 3)) ? 0 : SPIN_AWAKE;
  LARGE_INTEGER freq;

  if ((spins != 0) && (narrowed != 0))
  {
    if (QueryPerformanceFrequency(&freq) != 0)
    {
      const LONGLONG limit = freq.QuadPart / 200;
      LARGE_INTEGER  start;
      LARGE_INTEGER  now;
      int            on = 1;

      spins = 0;
      (void)QueryPerformanceCounter(&start);
      while (on != 0)
      {
        for (int spin = 0; (spin < 64) && (on != 0); spin++)
        {
          YieldProcessor();
          st = __atomic_load_n(state, __ATOMIC_ACQUIRE);
          on = ((st == 1) || (st == 3)) ? 0 : 1;
        }
        if (on != 0)
        {
          (void)QueryPerformanceCounter(&now);
          on = ((now.QuadPart - start.QuadPart) >= limit) ? 0 : 1;
        }
      }
    }
  }
  for (int spin = 0; spin < spins; spin++)
  {
    YieldProcessor();
    st = __atomic_load_n(state, __ATOMIC_ACQUIRE);
    if ((st == 1) || (st == 3))
    {
      break;
    }
  }
  return st;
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
  int       made = -1;

  if (pthread_mutex_init(lock, NULL) == 0)
  {
    if (pthread_cond_init(turn, NULL) == 0)
    {
      if (pthread_cond_init(done, NULL) == 0)
      {
        if (pthread_create(&thread, NULL, loop, NULL) == 0)
        {
          (void)pthread_detach(thread);
          made = 1;
        }
        else
        {
          (void)pthread_cond_destroy(done);
        }
      }
      if (made < 0)
      {
        (void)pthread_cond_destroy(turn);
      }
    }
    if (made < 0)
    {
      (void)pthread_mutex_destroy(lock);
    }
  }
  return made;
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
static void stage_start(stage_sync_t *sy, int need_multi, int core_idx, LPTHREAD_START_ROUTINE worker)
{
  int             narrowed = 0;
  const DWORD_PTR rest = neighbour_mask(&narrowed);

  if ((need_multi != 0) && (rest == 0U))
  {
    __atomic_store_n(&sy->started, -1, __ATOMIC_RELEASE);
  }
  else
  {
    HANDLE thread = NULL;

    sy->multi = (rest != 0U);
    sy->narrowed = narrowed;
    sy->parked = 1;
    sy->state = 0;
    sy->asked = CreateEventA(NULL, FALSE, FALSE, NULL);
    sy->done = CreateEventA(NULL, FALSE, FALSE, NULL);
    if ((sy->asked != NULL) && (sy->done != NULL))
    {
      thread = CreateThread(NULL, 0U, worker, NULL, 0U, NULL);
    }
    if (thread == NULL)
    {
      if (sy->asked != NULL)
      {
        (void)CloseHandle(sy->asked);
        sy->asked = NULL;
      }
      if (sy->done != NULL)
      {
        (void)CloseHandle(sy->done);
        sy->done = NULL;
      }
      __atomic_store_n(&sy->started, -1, __ATOMIC_RELEASE);
    }
    else
    {
      /* Where `placed` narrowed this process to a cache complex, hold the stage to a neighbour core. */
      if (rest != 0U)
      {
        (void)SetThreadAffinityMask(thread, narrowed ? nth_core_mask(rest, core_idx) : rest);
      }
      (void)CloseHandle(thread);
      __atomic_store_n(&sy->started, 1, __ATOMIC_RELEASE);
    }
  }
}
#else
static void stage_start(stage_sync_t *sy, int need_multi, int core_idx, void *(*worker)(void *))
{
  (void)core_idx;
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
  __atomic_store_n(&sy->state, 1, __ATOMIC_SEQ_CST);
  if (__atomic_load_n(&sy->parked, __ATOMIC_SEQ_CST) != 0)
  {
    (void)SetEvent(sy->asked);
  }
#else
  (void)pthread_mutex_lock(&sy->lock);
  __atomic_store_n(&sy->state, 1, __ATOMIC_RELEASE);
  (void)pthread_cond_signal(&sy->turn);
  (void)pthread_mutex_unlock(&sy->lock);
#endif
}

#ifdef _WIN32
static DWORD WINAPI besides(LPVOID none)
{
  (void)none;
  while (__atomic_load_n(&beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    int st = (beside.sy.multi != 0) ? spin_awake(&beside.sy.state, beside.sy.narrowed)
                                    : __atomic_load_n(&beside.sy.state, __ATOMIC_ACQUIRE);

    if ((st != 1) && (st != 3))
    {
      __atomic_store_n(&beside.sy.parked, 1, __ATOMIC_SEQ_CST);
      st = __atomic_load_n(&beside.sy.state, __ATOMIC_SEQ_CST);
      if ((st != 1) && (st != 3))
      {
        (void)WaitForSingleObject(beside.sy.asked, INFINITE);
      }
      __atomic_store_n(&beside.sy.parked, 0, __ATOMIC_RELEASE);
      st = __atomic_load_n(&beside.sy.state, __ATOMIC_ACQUIRE);
      if ((st != 1) && (st != 3))
      {
        continue;
      }
    }
    beside.stage(beside.model, beside.data);
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&beside.sy.state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        __atomic_store_n(&beside.sy.state, 2, __ATOMIC_RELEASE);
        (void)SetEvent(beside.sy.done);
      }
    }
  }
  return 0;
}
#else
static void *besides(void *none)
{
  while (__atomic_load_n(&beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    (void)pthread_mutex_lock(&beside.sy.lock);
    while ((__atomic_load_n(&beside.sy.state, __ATOMIC_ACQUIRE) != 1)
           && (__atomic_load_n(&beside.sy.state, __ATOMIC_ACQUIRE) != 3))
    {
      (void)pthread_cond_wait(&beside.sy.turn, &beside.sy.lock);
    }
    (void)pthread_mutex_unlock(&beside.sy.lock);
    beside.stage(beside.model, beside.data);
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&beside.sy.state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        (void)pthread_mutex_lock(&beside.sy.lock);
        __atomic_store_n(&beside.sy.state, 2, __ATOMIC_RELEASE);
        (void)pthread_cond_signal(&beside.sy.done);
        (void)pthread_mutex_unlock(&beside.sy.lock);
      }
    }
  }
  return none;
}
#endif

static int stage_joined(stage_sync_t *sy, int posix_spins)
{
  const int was = sy->pending;

  if (was != 0)
  {
#ifdef _WIN32
    (void)posix_spins;
    if (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2)
    {
      int expected = 1;

      if (sy->multi != 0)
      {
        for (int spin = 0; (spin < SPIN_JOIN) && (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2); spin++)
        {
          YieldProcessor();
        }
      }
      if ((__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2)
          && __atomic_compare_exchange_n(&sy->state, &expected, 3, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
      {
        (void)WaitForSingleObject(sy->done, INFINITE);
      }
    }
#else
    if (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2)
    {
      for (int spin = 0; (spin < posix_spins) && (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2); spin++)
      {
        (void)sched_yield();
      }
      if (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2)
      {
        int expected = 1;

        (void)pthread_mutex_lock(&sy->lock);
        if (__atomic_compare_exchange_n(&sy->state, &expected, 3, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        {
          while (__atomic_load_n(&sy->state, __ATOMIC_ACQUIRE) != 2)
          {
            (void)pthread_cond_wait(&sy->done, &sy->lock);
          }
        }
        (void)pthread_mutex_unlock(&sy->lock);
      }
    }
#endif
    __atomic_store_n(&sy->state, 0, __ATOMIC_RELEASE);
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
    stage_start(&beside.sy, 0, 0, besides);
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

API int wbh_world_advance(wbc_steps_t *s, wbh_stage_t step1, wbh_stage_t step2, const void *model,
                          double span, double now, int ahead)
{
  const double start = wbc_world_time(s);
  int          on = ahead;

  if (isfinite(now) != 0)
  {
    wbc_world_rated(s, span);
    while (wbc_world_time(s) < (now - 1e-9))
    {
      const double prev_t = wbc_world_time(s);
      const double since = prev_t - start;

      if (on != 0)
      {
        on = 0;
        wbh_world_join_before(s, since);
      }
      else
      {
        step1(model, s->d);
        wbc_world_before(s, since);
      }
      step2(model, s->d);
      if (!(wbc_world_time(s) > prev_t))
      {
        wbc_world_after(s);
        break;
      }
      if (wbc_world_time(s) < (now - 1e-9))
      {
        on = wbh_world_split_after(s, step1, model, s->d);
      }
      else
      {
        wbc_world_after(s);
      }
    }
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
    int st = (gmo_beside.sy.multi != 0) ? spin_awake(&gmo_beside.sy.state, gmo_beside.sy.narrowed)
                                        : __atomic_load_n(&gmo_beside.sy.state, __ATOMIC_ACQUIRE);

    if ((st != 1) && (st != 3))
    {
      __atomic_store_n(&gmo_beside.sy.parked, 1, __ATOMIC_SEQ_CST);
      st = __atomic_load_n(&gmo_beside.sy.state, __ATOMIC_SEQ_CST);
      if ((st != 1) && (st != 3))
      {
        (void)WaitForSingleObject(gmo_beside.sy.asked, INFINITE);
      }
      __atomic_store_n(&gmo_beside.sy.parked, 0, __ATOMIC_RELEASE);
      st = __atomic_load_n(&gmo_beside.sy.state, __ATOMIC_ACQUIRE);
      if ((st != 1) && (st != 3))
      {
        continue;
      }
    }
    wbc_gmo_step(gmo_beside.o, &gmo_beside.f, gmo_beside.q, gmo_beside.u, gmo_beside.dt);
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&gmo_beside.sy.state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        __atomic_store_n(&gmo_beside.sy.state, 2, __ATOMIC_RELEASE);
        (void)SetEvent(gmo_beside.sy.done);
      }
    }
  }
  return 0;
}
#else
static void *gmo_besides(void *none)
{
  while (__atomic_load_n(&gmo_beside.sy.started, __ATOMIC_ACQUIRE) > 0)
  {
    (void)pthread_mutex_lock(&gmo_beside.sy.lock);
    while ((__atomic_load_n(&gmo_beside.sy.state, __ATOMIC_ACQUIRE) != 1)
           && (__atomic_load_n(&gmo_beside.sy.state, __ATOMIC_ACQUIRE) != 3))
    {
      (void)pthread_cond_wait(&gmo_beside.sy.turn, &gmo_beside.sy.lock);
    }
    (void)pthread_mutex_unlock(&gmo_beside.sy.lock);
    wbc_gmo_step(gmo_beside.o, &gmo_beside.f, gmo_beside.q, gmo_beside.u, gmo_beside.dt);
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&gmo_beside.sy.state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        (void)pthread_mutex_lock(&gmo_beside.sy.lock);
        __atomic_store_n(&gmo_beside.sy.state, 2, __ATOMIC_RELEASE);
        (void)pthread_cond_signal(&gmo_beside.sy.done);
        (void)pthread_mutex_unlock(&gmo_beside.sy.lock);
      }
    }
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
    stage_start(&gmo_beside.sy, 1, 1, gmo_besides);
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
