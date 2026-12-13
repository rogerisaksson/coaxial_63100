/** mppi_pool.c - worker threads across a plane's rollouts on the host (mppi_plane_costs) */
#ifndef _WIN32
#define _GNU_SOURCE
#endif

#include "mppi.h"
#include "mppi_host.h"

#include <stddef.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#endif

enum { MPPI_WORKERS = 7, MPPI_CHUNK = 8, MPPI_MIN_BATCH = 64, MPPI_SPIN = 4096 };

/* A cache line, bytes: each worker's words on lines of their own, the chunk cursor on another. */
#define MPPI_LINE 64

typedef struct
{
  const double *x0;
  const double *u;
  const double *ref;
  const double *k;
  const double *c;
  const double *r;
  const double *weight;
  const double *u0;
  const double *wind;
  const double *white;
  const double *nom;
  const double *sigma;
  const double *lo;
  const double *hi;
  const double *prior;
  double       *u_mut;
  double       *noise;
  double       *cost;
  double        dt;
  double        w_p;
  double        ar;
  double        ar_scale;
  int           nc;
  int           ns;
  int           nr;
  int           n;
  int           h;
} mppi_job_t;

typedef struct
{
  _Alignas(MPPI_LINE) int started;
  int                     state;
#ifdef _WIN32
  int       parked;
  HANDLE    thread;
  HANDLE    asked;
  HANDLE    done;
  DWORD_PTR pinned;
#else
  pthread_mutex_t lock;
  pthread_cond_t  turn;
  pthread_cond_t  done;
#endif
} mppi_worker_t;

static mppi_worker_t pool_workers[MPPI_WORKERS];
static mppi_job_t    pool_job;

/* the batch's chunk cursor, added to by every thread at each chunk: alone on its line */
static struct
{
  _Alignas(MPPI_LINE) int at;
} pool_next;

#ifdef _WIN32
static CRITICAL_SECTION pool_gate;

static BOOL CALLBACK init_gate(PINIT_ONCE once, PVOID param, PVOID *ctx)
{
  (void)once;
  (void)param;
  (void)ctx;
  InitializeCriticalSection(&pool_gate);
  return TRUE;
}
#else
static pthread_mutex_t pool_gate = PTHREAD_MUTEX_INITIALIZER;
static int             pool_fork; /* the host's fork told of the pool: 0 not asked, 2 asking, 1 told, -1 refused */

/* In a forked child, the forking thread its only one: the pool as never started, its gate free. Words of this file
   stored and the gate made anew in place - no lock taken, nothing waited on. */
static void pool_forked(void)
{
  for (int idx = 0; idx < MPPI_WORKERS; idx++)
  {
    pool_workers[idx].started = 0;
    pool_workers[idx].state = 0;
  }
  pool_fork = (pthread_mutex_init(&pool_gate, NULL) == 0) ? 1 : -1;
}

/* Whether a fork leaves its child the pool never started (`pool_forked`): asked of the host once and never waited
   on - a batch meanwhile, or on a host that refuses, is its caller's alone. */
static int pool_fork_told(void)
{
  int was = __atomic_load_n(&pool_fork, __ATOMIC_ACQUIRE);

  if ((was == 0) && __atomic_compare_exchange_n(&pool_fork, &was, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    was = (pthread_atfork(NULL, NULL, pool_forked) == 0) ? 1 : -1;
    __atomic_store_n(&pool_fork, was, __ATOMIC_RELEASE);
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
        made = (pthread_create(&thread, NULL, loop, arg) == 0) ? 1 : 0;
        if (made != 0)
        {
          (void)pthread_detach(thread);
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
#endif

static inline double clamp_d(double v, double lo, double hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

/* Rollout 0's controls held at the prior the whole horizon, each clamped to its bounds, their noise off the
   nominal. */
static void prior_held(const mppi_job_t *j, double *u_out, double *ns_out)
{
  const double *nom = j->nom;
  const double  p0 = clamp_d(j->prior[0], j->lo[0], j->hi[0]);
  const double  p1 = clamp_d(j->prior[1], j->lo[1], j->hi[1]);
  const double  p2 = clamp_d(j->prior[2], j->lo[2], j->hi[2]);
  const double  p3 = clamp_d(j->prior[3], j->lo[3], j->hi[3]);

  for (int step = 0; step < j->h; step++)
  {
    const size_t o = (size_t)step * 4U;

    u_out[o + 0U] = p0;
    u_out[o + 1U] = p1;
    u_out[o + 2U] = p2;
    u_out[o + 3U] = p3;
    ns_out[o + 0U] = p0 - nom[o + 0U];
    ns_out[o + 1U] = p1 - nom[o + 1U];
    ns_out[o + 2U] = p2 - nom[o + 2U];
    ns_out[o + 3U] = p3 - nom[o + 3U];
  }
}

static void prepare_chunk(const mppi_job_t *j, int base, int stop)
{
  if ((j->h > 0) && (base < stop))
  {
    const size_t  stride = (size_t)j->h * 4U;
    const double  ar = j->ar;
    const double  ar_s = j->ar_scale;
    const double  s0 = j->sigma[0];
    const double  s1 = j->sigma[1];
    const double  s2 = j->sigma[2];
    const double  s3 = j->sigma[3];
    const double  lo0 = j->lo[0];
    const double  lo1 = j->lo[1];
    const double  lo2 = j->lo[2];
    const double  lo3 = j->lo[3];
    const double  hi0 = j->hi[0];
    const double  hi1 = j->hi[1];
    const double  hi2 = j->hi[2];
    const double  hi3 = j->hi[3];
    const double *nom = j->nom;

    for (int i = base; i < stop; i++)
    {
      const size_t  off = (size_t)i * stride;
      const double *wh = &j->white[off];
      double       *u_out = &j->u_mut[off];
      double       *ns_out = &j->noise[off];

      if ((i == 0) && (j->prior != NULL))
      {
        prior_held(j, u_out, ns_out);
        continue;
      }
      double w0 = wh[0];
      double w1 = wh[1];
      double w2 = wh[2];
      double w3 = wh[3];
      double u0 = clamp_d(nom[0] + (w0 * s0), lo0, hi0);
      double u1 = clamp_d(nom[1] + (w1 * s1), lo1, hi1);
      double u2 = clamp_d(nom[2] + (w2 * s2), lo2, hi2);
      double u3 = clamp_d(nom[3] + (w3 * s3), lo3, hi3);

      u_out[0] = u0;
      u_out[1] = u1;
      u_out[2] = u2;
      u_out[3] = u3;
      ns_out[0] = u0 - nom[0];
      ns_out[1] = u1 - nom[1];
      ns_out[2] = u2 - nom[2];
      ns_out[3] = u3 - nom[3];
      for (int step = 1; step < j->h; step++)
      {
        const size_t o = (size_t)step * 4U;

        w0 = (ar * w0) + (ar_s * wh[o + 0U]);
        w1 = (ar * w1) + (ar_s * wh[o + 1U]);
        w2 = (ar * w2) + (ar_s * wh[o + 2U]);
        w3 = (ar * w3) + (ar_s * wh[o + 3U]);
        u0 = clamp_d(nom[o + 0U] + (w0 * s0), lo0, hi0);
        u1 = clamp_d(nom[o + 1U] + (w1 * s1), lo1, hi1);
        u2 = clamp_d(nom[o + 2U] + (w2 * s2), lo2, hi2);
        u3 = clamp_d(nom[o + 3U] + (w3 * s3), lo3, hi3);
        u_out[o + 0U] = u0;
        u_out[o + 1U] = u1;
        u_out[o + 2U] = u2;
        u_out[o + 3U] = u3;
        ns_out[o + 0U] = u0 - nom[o + 0U];
        ns_out[o + 1U] = u1 - nom[o + 1U];
        ns_out[o + 2U] = u2 - nom[o + 2U];
        ns_out[o + 3U] = u3 - nom[o + 3U];
      }
    }
  }
}

static void run_chunks(void)
{
  const mppi_job_t j = pool_job;

  for (;;)
  {
    const int base = __atomic_fetch_add(&pool_next.at, MPPI_CHUNK, __ATOMIC_RELAXED);
    const int stop = ((base + MPPI_CHUNK) < j.n) ? (base + MPPI_CHUNK) : j.n;

    if (base >= j.n)
    {
      break;
    }
    if (j.white != NULL)
    {
      prepare_chunk(&j, base, stop);
    }
    mppi_plane_costs_lanes(j.x0, &j.u[(size_t)base * (size_t)j.h * 4U], j.ref, j.k, j.c, j.nc, j.ns,
                           j.r, j.nr, j.weight, j.u0, stop - base, j.h, j.dt, j.w_p, j.wind,
                           &j.cost[base]);
  }
}

#ifdef _WIN32
static DWORD WINAPI worker_loop(LPVOID arg)
{
  mppi_worker_t *w = (mppi_worker_t *)arg;

  while (w->started != 0)
  {
    int st = __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);

    if ((st != 1) && (st != 3))
    {
      for (int spin = 0; spin < MPPI_SPIN; spin++)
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
    run_chunks();
    {
      int expected = 1;

      if (!__atomic_compare_exchange_n(&w->state, &expected, 2, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
      {
        __atomic_store_n(&w->state, 2, __ATOMIC_RELEASE);
        (void)SetEvent(w->done);
      }
    }
  }
  return 0U;
}

static int count_cores(DWORD_PTR mask)
{
  int cores = 0;

  for (int c = 0; c < ((int)sizeof(DWORD_PTR) * 4); c++)
  {
    const DWORD_PTR pair = (DWORD_PTR)3U << (2U * (unsigned int)c);

    if ((mask & pair) != (DWORD_PTR)0U)
    {
      cores++;
    }
  }
  return cores;
}

/* The `idx`-th core's pair of threads in `mask`, none where it holds fewer. */
static DWORD_PTR nth_core_mask(DWORD_PTR mask, int idx)
{
  DWORD_PTR found = (DWORD_PTR)0U;
  int       left = idx;

  for (int c = 0; (c < ((int)sizeof(DWORD_PTR) * 4)) && (found == (DWORD_PTR)0U); c++)
  {
    const DWORD_PTR hit = mask & ((DWORD_PTR)3U << (2U * (unsigned int)c));

    if (hit != (DWORD_PTR)0U)
    {
      if (left == 0)
      {
        found = hit;
      }
      left--;
    }
  }
  return found;
}

static int available_threads(DWORD_PTR *rest_out)
{
  DWORD_PTR proc_mask = 0U;
  DWORD_PTR sys_mask = 0U;
  int       threads = 1;

  *rest_out = (DWORD_PTR)0U;
  if (GetProcessAffinityMask(GetCurrentProcess(), &proc_mask, &sys_mask) != 0)
  {
    const int cores = count_cores(proc_mask);

    if (cores > 1)
    {
      const DWORD     cpu = GetCurrentProcessorNumber();
      const DWORD_PTR own = (cpu < (DWORD)(8U * sizeof(DWORD_PTR)))
                                ? ((DWORD_PTR)3U << (cpu & ~(DWORD)1U))
                                : (DWORD_PTR)0U;

      *rest_out = proc_mask & ~own;
      threads = (cores > (MPPI_WORKERS + 1)) ? (MPPI_WORKERS + 1) : cores;
    }
  }
  return threads;
}
#else
static void *worker_loop(void *arg)
{
  /* misra-deviation(11.5): pthread_create hands a worker its record as the interface's void pointer */
  mppi_worker_t *w = (mppi_worker_t *)arg;

  while (w->started != 0)
  {
    (void)pthread_mutex_lock(&w->lock);
    while ((__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 1)
           && (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 3))
    {
      (void)pthread_cond_wait(&w->turn, &w->lock);
    }
    (void)pthread_mutex_unlock(&w->lock);
    run_chunks();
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

static int available_threads(void)
{
  int bits = 0;
  int threads = 1;

#if defined(__linux__)
  cpu_set_t set;

  if (sched_getaffinity(0, sizeof(set), &set) == 0)
  {
    bits = CPU_COUNT(&set);
  }
#endif
  if (bits <= 0)
  {
    const long onln = sysconf(_SC_NPROCESSORS_ONLN);

    bits = (onln > 1L) ? (int)onln : 1;
  }
  if (bits > 1)
  {
#if defined(__aarch64__) || defined(__arm__)
    const int cores = bits;
#else
    const int cores = (bits >= 2) ? (bits / 2) : 1;
#endif
    threads = (cores > (MPPI_WORKERS + 1)) ? (MPPI_WORKERS + 1) : cores;
  }
  return threads;
}
#endif

static int ensure_worker(int idx
#ifdef _WIN32
                         , DWORD_PTR rest
#endif
)
{
  mppi_worker_t *w = &pool_workers[idx];

  if (w->started == 0)
  {
#ifdef _WIN32
    w->parked = 1;
    w->state = 0;
    w->pinned = (DWORD_PTR)0U;
    w->asked = CreateEventA(NULL, FALSE, FALSE, NULL);
    w->done = CreateEventA(NULL, FALSE, FALSE, NULL);
    w->started = 1;
    w->thread = ((w->asked != NULL) && (w->done != NULL))
                    ? CreateThread(NULL, 0U, worker_loop, w, 0U, NULL)
                    : NULL;
    if (w->thread == NULL)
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
#else
    w->state = 0;
    w->started = 1;
    if (!thread_made(&w->lock, &w->turn, &w->done, worker_loop, w))
    {
      w->started = -1;
    }
#endif
  }
#ifdef _WIN32
  if (w->started == 1)
  {
    const DWORD_PTR target = nth_core_mask(rest, idx);

    if ((target != (DWORD_PTR)0U) && (target != w->pinned))
    {
      (void)SetThreadAffinityMask(w->thread, target);
      w->pinned = target;
    }
  }
#endif
  return w->started == 1;
}

/* The batch `job` on this thread alone: its controls sampled where asked, then its costs. */
static void run_alone(const mppi_job_t *job)
{
  if (job->white != NULL)
  {
    prepare_chunk(job, 0, job->n);
  }
  mppi_plane_costs_lanes(job->x0, job->u, job->ref, job->k, job->c, job->nc, job->ns, job->r,
                         job->nr, job->weight, job->u0, job->n, job->h, job->dt, job->w_p,
                         job->wind, job->cost);
}

/* The first `total` - 1 workers asked to run the pool's job beside this thread: how many were. */
static int workers_asked(int total
#ifdef _WIN32
                         , DWORD_PTR rest
#endif
)
{
  int launched = 0;

  for (int idx = 0; idx < (total - 1); idx++)
  {
    mppi_worker_t *w = &pool_workers[idx];

#ifdef _WIN32
    if (!ensure_worker(idx, rest))
#else
    if (!ensure_worker(idx))
#endif
    {
      break;
    }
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
    launched++;
  }
  return launched;
}

/* The first `launched` workers waited for, each to its chunks' end, then laid idle. */
static void workers_joined(int launched)
{
  for (int idx = 0; idx < launched; idx++)
  {
    mppi_worker_t *w = &pool_workers[idx];

#ifdef _WIN32
    if (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2)
    {
      int expected = 1;

      for (int spin = 0; (spin < MPPI_SPIN) && (__atomic_load_n(&w->state, __ATOMIC_ACQUIRE) != 2); spin++)
      {
        YieldProcessor();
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
}

/* The batch `job` across `total` threads, this one among them, behind the pool's gate. */
static void run_pooled(const mppi_job_t *job, int total
#ifdef _WIN32
                       , DWORD_PTR rest
#endif
)
{
#ifdef _WIN32
  static INIT_ONCE pool_once = INIT_ONCE_STATIC_INIT;

  (void)InitOnceExecuteOnce(&pool_once, init_gate, NULL, NULL);
  EnterCriticalSection(&pool_gate);
#else
  (void)pthread_mutex_lock(&pool_gate);
#endif
  pool_job = *job;
  __atomic_store_n(&pool_next.at, 0, __ATOMIC_RELEASE);
#ifdef _WIN32
  const int launched = workers_asked(total, rest);
#else
  const int launched = workers_asked(total);
#endif

  run_chunks();
  workers_joined(launched);
#ifdef _WIN32
  LeaveCriticalSection(&pool_gate);
#else
  (void)pthread_mutex_unlock(&pool_gate);
#endif
}

static void dispatch_job(const mppi_job_t *job)
{
  /* the skimmed points are the first `ns` of the `nc` contacts: more of them would read past `c` */
  if ((job->n > 0) && (job->h > 0) && (job->ns <= job->nc))
  {
    int avail = 1;
#ifdef _WIN32
    DWORD_PTR rest = (DWORD_PTR)0U;

    if (job->n >= MPPI_MIN_BATCH)
    {
      avail = available_threads(&rest);
    }
#else
    if (job->n >= MPPI_MIN_BATCH)
    {
      avail = pool_fork_told() ? available_threads() : 1;
    }
#endif
    const int by_n = job->n / 32;
    const int total = (avail < by_n) ? avail : by_n;

    if (total <= 1)
    {
      run_alone(job);
    }
    else
    {
#ifdef _WIN32
      run_pooled(job, total, rest);
#else
      run_pooled(job, total);
#endif
    }
  }
}

void mppi_plane_costs_parallel(const double *x0, const double *u, const double *ref,
                               const double *k, const double *c, int nc, int ns, const double *r,
                               int nr, const double *weight, const double *u0, int n, int h,
                               double dt, double w_p, const double *wind, double *cost)
{
  const mppi_job_t job = {
    .x0 = x0, .u = u, .ref = ref, .k = k, .c = c, .r = r, .weight = weight, .u0 = u0, .wind = wind,
    .cost = cost, .dt = dt, .w_p = w_p, .nc = nc, .ns = ns, .nr = nr, .n = n, .h = h,
  };
  dispatch_job(&job);
}

void mppi_sample_and_costs(const double *x0, const double *white, const double *nom,
                           const double *sigma, const double *lo, const double *hi,
                           const double *prior, double ar, double ar_scale, double *u_out,
                           double *noise_out, const double *ref, const double *k, const double *c,
                           int nc, int ns, const double *r, int nr, const double *weight,
                           const double *u0, int n, int h, double dt, double w_p,
                           const double *wind, double *cost)
{
  const mppi_job_t job = {
    .x0 = x0, .u = u_out, .ref = ref, .k = k, .c = c, .r = r, .weight = weight, .u0 = u0,
    .wind = wind, .white = white, .nom = nom, .sigma = sigma, .lo = lo, .hi = hi, .prior = prior,
    .u_mut = u_out, .noise = noise_out, .cost = cost, .dt = dt, .w_p = w_p,
    .ar = ar, .ar_scale = ar_scale, .nc = nc, .ns = ns, .nr = nr, .n = n, .h = h,
  };
  dispatch_job(&job);
}
