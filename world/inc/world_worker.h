/** world_worker.h - a thread kept beside its caller for work asked of it again and again: its making, its waits and the
    hand-over between the two. A pool (world_drive.c, vision_epi.c, mppi_pool.c) keeps its workers, what they run and how
    long each side spins before it sleeps. Host-only, portable C11 on Windows' events or POSIX's conditions; a header
    alone, each pool's its own.

    A worker's state goes round: IDLE, ASKED by the caller (`worker_ask`), DONE by the worker (`worker_answered`) and
    IDLE again as the caller has the answer (`worker_join`). A caller that sleeps on the answer makes ASKED AWAITED
    first, and then the worker tells it. */
#ifndef WORLD_WORKER_H
#define WORLD_WORKER_H

#include <stdbool.h>
#include <stddef.h>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <pthread.h>
#include <sched.h>
#endif

/** Whether a worker was ever begun: refused where the host gave it no thread. */
enum { WORKER_REFUSED = -1, WORKER_UNTRIED = 0, WORKER_RUNS = 1 };

/** Where the asking of a worker stands. */
enum { WORKER_IDLE = 0, WORKER_ASKED = 1, WORKER_DONE = 2, WORKER_AWAITED = 3 };

#ifndef _WIN32
/** The host's fork told of a pool. */
enum { WORKER_FORK_REFUSED = -1, WORKER_FORK_UNASKED = 0, WORKER_FORK_TOLD = 1, WORKER_FORK_ASKING = 2 };

/** The turns a caller yields its core for before it sleeps on an answer (`worker_join`). */
#define WORKER_YIELDS 256
#endif

/** What a worker's loop is, and what it returns, on each host. */
#ifdef _WIN32
typedef DWORD worker_end_t;
#define WORKER_CALL WINAPI
#else
typedef void *worker_end_t;
#define WORKER_CALL
#endif
typedef worker_end_t(WORKER_CALL *worker_loop_fn)(void *arg);

/** A worker: what it runs and what that is handed, laid by its pool ahead of `worker_begun`; whether it was begun, where its
    asking stands, and what each side sleeps on. */
typedef struct
{
  worker_loop_fn loop;
  void          *arg;
  int            started;
  int            state;
#ifdef _WIN32
  int            parked;
  HANDLE         thread;
  HANDLE         asked;
  HANDLE         done;
#else
  pthread_mutex_t lock;
  pthread_cond_t  turn;
  pthread_cond_t  done;
#endif
} worker_t;

static inline int worker_state(const worker_t *w)
{
  return __atomic_load_n(&w->state, __ATOMIC_ACQUIRE);
}

/** Whether a worker at `state` has work to do. */
static inline bool worker_wanted(int state)
{
  return (state == WORKER_ASKED) || (state == WORKER_AWAITED);
}

/** The core told that this thread spins. */
static inline void worker_pause(void)
{
#if defined(_WIN32)
  YieldProcessor();
#elif defined(__x86_64__) || defined(__i386__)
  __builtin_ia32_pause();
#elif defined(__aarch64__)
  __asm__ volatile("yield" ::: "memory");
#else
  /* no such word: the state read again is all */
#endif
}

/** The worker's state once it is asked, or after `spins` turns. */
static inline int worker_spun(const worker_t *w, int spins)
{
  int state = worker_state(w);

  for (int spin = 0; !worker_wanted(state) && (spin < spins); spin++)
  {
    worker_pause();
    state = worker_state(w);
  }
  return state;
}

/** The worker asleep till it is asked; one asked as it lies down sees that and does not sleep. */
static inline void worker_parked(worker_t *w)
{
#ifdef _WIN32
  __atomic_store_n(&w->parked, 1, __ATOMIC_SEQ_CST);
  if (!worker_wanted(__atomic_load_n(&w->state, __ATOMIC_SEQ_CST)))
  {
    (void)WaitForSingleObject(w->asked, INFINITE);
  }
  __atomic_store_n(&w->parked, 0, __ATOMIC_RELEASE);
#else
  (void)pthread_mutex_lock(&w->lock);
  while (!worker_wanted(worker_state(w)))
  {
    (void)pthread_cond_wait(&w->turn, &w->lock);
  }
  (void)pthread_mutex_unlock(&w->lock);
#endif
}

/** The worker's next asking waited for, `spins` turns awake and then asleep: false where it was woken for none. */
static inline bool worker_woken(worker_t *w, int spins)
{
  if (!worker_wanted(worker_spun(w, spins)))
  {
    worker_parked(w);
  }
  return worker_wanted(worker_state(w));
}

/** The worker's work done: told to the caller where that sleeps on it. */
static inline void worker_answered(worker_t *w)
{
  int expected = WORKER_ASKED;

  if (!__atomic_compare_exchange_n(&w->state, &expected, WORKER_DONE, 0, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE))
  {
#ifdef _WIN32
    __atomic_store_n(&w->state, WORKER_DONE, __ATOMIC_RELEASE);
    (void)SetEvent(w->done);
#else
    (void)pthread_mutex_lock(&w->lock);
    __atomic_store_n(&w->state, WORKER_DONE, __ATOMIC_RELEASE);
    (void)pthread_cond_signal(&w->done);
    (void)pthread_mutex_unlock(&w->lock);
#endif
  }
}

/** The worker asked to do what its pool laid for it, and woken where it sleeps. */
static inline void worker_ask(worker_t *w)
{
#ifdef _WIN32
  __atomic_store_n(&w->state, WORKER_ASKED, __ATOMIC_SEQ_CST);
  if (__atomic_load_n(&w->parked, __ATOMIC_SEQ_CST) != 0)
  {
    (void)SetEvent(w->asked);
  }
#else
  (void)pthread_mutex_lock(&w->lock);
  __atomic_store_n(&w->state, WORKER_ASKED, __ATOMIC_RELEASE);
  (void)pthread_cond_signal(&w->turn);
  (void)pthread_mutex_unlock(&w->lock);
#endif
}

/** The worker told that its caller sleeps on its answer: false where that is in already. */
static inline bool worker_awaited(worker_t *w)
{
  int expected = WORKER_ASKED;

  return (worker_state(w) != WORKER_DONE)
         && __atomic_compare_exchange_n(&w->state, &expected, WORKER_AWAITED, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

/** The worker's answer waited for, awake for `turns` at first - spun on Windows, the core yielded elsewhere -, then asleep;
    the worker idle again. */
static inline void worker_join(worker_t *w, int turns)
{
#ifdef _WIN32
  for (int turn = 0; (turn < turns) && (worker_state(w) != WORKER_DONE); turn++)
  {
    worker_pause();
  }
  if (worker_awaited(w))
  {
    (void)WaitForSingleObject(w->done, INFINITE);
  }
#else
  for (int turn = 0; (turn < turns) && (worker_state(w) != WORKER_DONE); turn++)
  {
    (void)sched_yield();
  }
  if (worker_state(w) != WORKER_DONE)
  {
    (void)pthread_mutex_lock(&w->lock);
    const bool waits = worker_awaited(w);

    while (waits && (worker_state(w) != WORKER_DONE))
    {
      (void)pthread_cond_wait(&w->done, &w->lock);
    }
    (void)pthread_mutex_unlock(&w->lock);
  }
#endif
  __atomic_store_n(&w->state, WORKER_IDLE, __ATOMIC_RELEASE);
}

/** What the worker waits on and its thread, on its `loop`: whether the host gave it them all - those it gave handed
    back where not, none of them used yet. */
static inline bool worker_made(worker_t *w)
{
  w->state = WORKER_IDLE;
  w->started = WORKER_RUNS;
#ifdef _WIN32
  w->parked = 1;
  w->asked = CreateEventA(NULL, FALSE, FALSE, NULL);
  w->done = CreateEventA(NULL, FALSE, FALSE, NULL);
  w->thread = ((w->asked != NULL) && (w->done != NULL)) ? CreateThread(NULL, 0U, w->loop, w->arg, 0U, NULL) : NULL;

  const bool made = w->thread != NULL;

  if (!made && (w->asked != NULL))
  {
    (void)CloseHandle(w->asked);
    w->asked = NULL;
  }
  if (!made && (w->done != NULL))
  {
    (void)CloseHandle(w->done);
    w->done = NULL;
  }
#else
  pthread_t  thread;
  const bool locks = pthread_mutex_init(&w->lock, NULL) == 0;
  const bool turns = locks && (pthread_cond_init(&w->turn, NULL) == 0);
  const bool ends = turns && (pthread_cond_init(&w->done, NULL) == 0);
  const bool made = ends && (pthread_create(&thread, NULL, w->loop, w->arg) == 0);

  if (made)
  {
    (void)pthread_detach(thread);
  }
  if (ends && !made)
  {
    (void)pthread_cond_destroy(&w->done);
  }
  if (turns && !made)
  {
    (void)pthread_cond_destroy(&w->turn);
  }
  if (locks && !made)
  {
    (void)pthread_mutex_destroy(&w->lock);
  }
#endif
  return made;
}

/** Whether the worker runs its `loop`: begun here at the first asking, and never tried again where the host refused
    it. */
static inline bool worker_begun(worker_t *w)
{
  if ((w->started == WORKER_UNTRIED) && !worker_made(w))
  {
    w->started = WORKER_REFUSED;
  }
  return w->started == WORKER_RUNS;
}

#ifdef _WIN32
/** The thread's handle let go: the worker runs on, pinned to no other processors than it stands on. Elsewhere it is
    detached as it is made. */
static inline void worker_loosed(worker_t *w)
{
  (void)CloseHandle(w->thread);
  w->thread = NULL;
}
#else
/** In a forked child, the forking thread its only one: the worker as never begun. Words stored - no lock taken, nothing
    waited on. */
static inline void worker_forgotten(worker_t *w)
{
  w->started = WORKER_UNTRIED;
  w->state = WORKER_IDLE;
}

/** Whether a fork leaves its child the pool never started (`forked`, its handler): asked of the host once, in `told`, and
    never waited on - a call meanwhile, or on a host that refuses, is its caller's alone. */
static inline bool worker_fork_told(int *told, void (*forked)(void))
{
  int was = __atomic_load_n(told, __ATOMIC_ACQUIRE);

  if ((was == WORKER_FORK_UNASKED)
      && __atomic_compare_exchange_n(told, &was, WORKER_FORK_ASKING, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
  {
    was = (pthread_atfork(NULL, NULL, forked) == 0) ? WORKER_FORK_TOLD : WORKER_FORK_REFUSED;
    __atomic_store_n(told, was, __ATOMIC_RELEASE);
  }
  return was == WORKER_FORK_TOLD;
}
#endif

#endif /* WORLD_WORKER_H */
