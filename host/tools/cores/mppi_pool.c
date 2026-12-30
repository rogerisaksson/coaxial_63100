/** mppi_pool.c - worker threads across a plane's rollouts on the host (mppi_plane_costs) */
#ifndef _WIN32
#define _GNU_SOURCE
#endif

#include "mppi.h"
#include "mppi_host.h"
#include "world_worker.h"

#include <stddef.h>

#ifndef _WIN32
#include <unistd.h>
#endif

/* The rollouts a chunk, the least of them a thread is asked for; the least batch a pool is. */
enum { MPPI_WORKERS = 7, MPPI_CHUNK = 8, MPPI_A_THREAD = 32, MPPI_MIN_BATCH = 64 };

/* How long each side of a hand-over stays awake before it sleeps - spinning on Windows, where a wake is dearer than a chunk;
   elsewhere the asking side alone, its core yielded -; and the processors a worker may run on, a mask there and none told
   elsewhere. */
#ifdef _WIN32
#define MPPI_SPIN 4096
#define MPPI_JOIN MPPI_SPIN
typedef DWORD_PTR pool_mask_t;
#else
#define MPPI_SPIN 0
#define MPPI_JOIN WORKER_YIELDS
typedef unsigned int pool_mask_t;
#endif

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
  _Alignas(MPPI_LINE) worker_t worker;
  pool_mask_t pinned;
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
static int             pool_fork; /* the host's fork told of the pool (worker_fork_told) */

/* In a forked child, the forking thread its only one: the pool as never started, its gate free, made anew in place. */
static void pool_forked(void)
{ /* measured(FN_AOS): a worker keeps a cache line of its own (MPPI_LINE), none shared between threads; once a fork */
  for (int idx = 0; idx < MPPI_WORKERS; idx++)
  {
    worker_forgotten(&pool_workers[idx].worker);
  }
  pool_fork = (pthread_mutex_init(&pool_gate, NULL) == 0) ? WORKER_FORK_TOLD : WORKER_FORK_REFUSED;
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

/* Draw one AR(1) rollout sample from white noise `wh` around `j->nom`, clamped into `u_out` and `ns_out`. */
static void prepare_sample(const mppi_job_t *j, const double *wh, double *u_out, double *ns_out)
{
  const double  ar = j->ar;
  const double  ar_s = j->ar_scale;
  const double *nom = j->nom;
  double        w[4] = {wh[0], wh[1], wh[2], wh[3]};

  for (int k = 0; k < 4; k++)
  {
    const double uk = clamp_d(nom[k] + (w[k] * j->sigma[k]), j->lo[k], j->hi[k]);

    u_out[k] = uk;
    ns_out[k] = uk - nom[k];
  }
  for (int step = 1; step < j->h; step++)
  {
    const size_t o = (size_t)step * 4U;

    for (int k = 0; k < 4; k++)
    {
      w[k] = (ar * w[k]) + (ar_s * wh[o + (size_t)k]);
      const double uk = clamp_d(nom[o + (size_t)k] + (w[k] * j->sigma[k]), j->lo[k], j->hi[k]);

      u_out[o + (size_t)k] = uk;
      ns_out[o + (size_t)k] = uk - nom[o + (size_t)k];
    }
  }
}

static void prepare_chunk(const mppi_job_t *j, int base, int stop)
{
  const size_t stride = (size_t)((j->h > 0) ? j->h : 0) * 4U;
  const int    end = (j->h > 0) ? stop : base;

  for (int i = base; i < end; i++)
  {
    const size_t  off = (size_t)i * stride;
    const double *wh = &j->white[off];
    double       *u_out = &j->u_mut[off];
    double       *ns_out = &j->noise[off];

    if ((i == 0) && (j->prior != NULL))
    {
      prior_held(j, u_out, ns_out);
    }
    else
    {
      prepare_sample(j, wh, u_out, ns_out);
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

static worker_end_t WORKER_CALL pool_worker_loop(void *arg)
{
  /* misra-deviation(11.5): the thread's start handed back the worker it was handed */
  mppi_worker_t *w = (mppi_worker_t *)arg;

  while (w->worker.started != WORKER_UNTRIED)
  {
    if (!worker_woken(&w->worker, MPPI_SPIN))
    {
      continue;
    }
    run_chunks();
    worker_answered(&w->worker);
  }
  return (worker_end_t)0;
}

#ifdef _WIN32
static int count_cores(DWORD_PTR mask)
{
  int cores = 0;

  for (int c = 0; c < ((int)sizeof(DWORD_PTR) * 4); c++)
  {
    const DWORD_PTR pair = (DWORD_PTR)3U << (2U * (unsigned int)c);

    cores += ((mask & pair) != (DWORD_PTR)0U) ? 1 : 0;
  }
  return cores;
}

/* The process' cores; the processors of them that are not the asking thread's core's, in `rest`. */
static int cores_told(pool_mask_t *rest)
{
  DWORD_PTR       proc_mask = 0U;
  DWORD_PTR       sys_mask = 0U;
  const bool      told = GetProcessAffinityMask(GetCurrentProcess(), &proc_mask, &sys_mask) != 0;
  const DWORD     cpu = GetCurrentProcessorNumber();
  const DWORD_PTR own = (cpu < (DWORD)(8U * sizeof(DWORD_PTR))) ? ((DWORD_PTR)3U << (cpu & ~(DWORD)1U)) : (DWORD_PTR)0U;
  const int       cores = told ? count_cores(proc_mask) : 1;

  *rest = (cores > 1) ? (proc_mask & ~own) : (DWORD_PTR)0U;
  return cores;
}

/* A worker off the asking thread's core, on any other of the process': one core each, picked by its place in the mask,
   put the workers of fifty processes that share a mask on the same two cores, the rest of the machine idle. */
static void worker_pinned(mppi_worker_t *w, pool_mask_t rest)
{
  if ((rest != (pool_mask_t)0U) && (rest != w->pinned))
  {
    (void)SetThreadAffinityMask(w->worker.thread, rest);
    w->pinned = rest;
  }
}

static bool pool_open(void)
{
  return true;
}
#else
/* The process' cores, two processors each but on Arm; no processors told of in `rest`. */
static int cores_told(pool_mask_t *rest)
{
  int bits = 0;

#if defined(__linux__)
  cpu_set_t set;

  bits = (sched_getaffinity(0, sizeof(set), &set) == 0) ? CPU_COUNT(&set) : 0;
#endif
  if (bits <= 0)
  {
    const long onln = sysconf(_SC_NPROCESSORS_ONLN);

    bits = (onln > 1L) ? (int)onln : 1;
  }
  *rest = 0U;
#if defined(__aarch64__) || defined(__arm__)
  return bits;
#else
  return (bits >= 2) ? (bits / 2) : 1;
#endif
}

static void worker_pinned(mppi_worker_t *w, pool_mask_t rest)
{
  w->pinned = rest;
}

/* A batch before a fork is told of the pool, or on a host that refuses, is its caller's alone. */
static bool pool_open(void)
{
  return worker_fork_told(&pool_fork, pool_forked);
}
#endif

/* The threads a batch may run on, this one among them, one a core and no more than the pool has. */
static int available_threads(pool_mask_t *rest)
{
  const int cores = cores_told(rest);
  const int most = (cores > (MPPI_WORKERS + 1)) ? (MPPI_WORKERS + 1) : cores;

  return (most > 1) ? most : 1;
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

/* Worker `idx` asked to run the pool's job, begun where it was not yet: whether it was. */
static bool worker_asked(int idx, pool_mask_t rest)
{
  mppi_worker_t *w = &pool_workers[idx];

  w->worker.loop = pool_worker_loop;
  w->worker.arg = w;

  const bool runs = worker_begun(&w->worker);

  if (runs)
  {
    worker_pinned(w, rest);
    worker_ask(&w->worker);
  }
  return runs;
}

/* The first `total` - 1 workers asked to run the pool's job beside this thread: how many were. */
static int workers_asked(int total, pool_mask_t rest)
{
  int launched = 0;

  while ((launched < (total - 1)) && worker_asked(launched, rest))
  {
    launched++;
  }
  return launched;
}

/* The pool's gate, one batch at a time behind it. */
static void gate_shut(void)
{
#ifdef _WIN32
  static INIT_ONCE pool_once = INIT_ONCE_STATIC_INIT;

  (void)InitOnceExecuteOnce(&pool_once, init_gate, NULL, NULL);
  EnterCriticalSection(&pool_gate);
#else
  (void)pthread_mutex_lock(&pool_gate);
#endif
}

static void gate_opened(void)
{
#ifdef _WIN32
  LeaveCriticalSection(&pool_gate);
#else
  (void)pthread_mutex_unlock(&pool_gate);
#endif
}

/* The batch `job` across `total` threads, this one among them, behind the pool's gate. */
static void run_pooled(const mppi_job_t *job, int total, pool_mask_t rest)
{ /* measured(FN_AOS): a worker keeps a cache line of its own (MPPI_LINE), none shared between threads; once a batch */
  gate_shut();
  pool_job = *job;
  __atomic_store_n(&pool_next.at, 0, __ATOMIC_RELEASE);

  const int launched = workers_asked(total, rest);

  run_chunks();
  for (int idx = 0; idx < launched; idx++)
  {
    worker_join(&pool_workers[idx].worker, MPPI_JOIN);
  }
  gate_opened();
}

static void dispatch_job(const mppi_job_t *job)
{
  /* the skimmed points are the first `ns` of the `nc` contacts: more of them would read past `c` */
  const bool  sound = (job->n > 0) && (job->h > 0) && (job->ns <= job->nc);
  pool_mask_t rest = 0U;
  const int   avail = (sound && (job->n >= MPPI_MIN_BATCH) && pool_open()) ? available_threads(&rest) : 1;
  const int   by_n = job->n / MPPI_A_THREAD;
  const int   total = (avail < by_n) ? avail : by_n;

  if (sound && (total > 1))
  {
    run_pooled(job, total, rest);
  }
  else if (sound)
  {
    run_alone(job);
  }
  else
  {
    /* no rollouts, no horizon, or points past the contacts */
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
