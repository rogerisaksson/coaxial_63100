/** wbc_rcu.c - the robot's loop's side of the shared block and the tuner's publication into it (wbc_rcu.h,
    machine.process.rcu). */
#include "wbc_rcu.h"

#include <stdbool.h>
#include <stdatomic.h>
#include <stddef.h>
#include <string.h>

/* A line's alignment told by where it lies after a char: no keyword C11 adds for it. */
struct rcu_aligned
{
  char           lead;
  wbc_rcu_line_t line;
};
_Static_assert((sizeof(wbc_rcu_line_t) == (size_t)WBC_RCU_LINE)
               && (offsetof(struct rcu_aligned, line) == (size_t)WBC_RCU_LINE),
               "a line is 64 bytes on its boundary");

static _Atomic int64_t *word(void *block, int64_t at)
{
  /* misra-deviation(11.5): shared RCU mmap block passed as void * across the C boundary */
  return &((_Atomic int64_t *)block)[at];
}

static int64_t got(const void *block, int64_t at)
{
  /* misra-deviation(11.5): shared RCU mmap block passed as const void * across the C boundary */
  return atomic_load_explicit(&((const _Atomic int64_t *)block)[at], memory_order_acquire);
}

static double *dbls(void *block, int64_t at)
{
  /* misra-deviation(11.5): shared RCU mmap block passed as void * across the C boundary */
  return &((double *)block)[at];
}

static const double *cdbls(const void *block, int64_t at)
{
  /* misra-deviation(11.5): shared RCU mmap block passed as const void * across the C boundary */
  return &((const double *)block)[at];
}

int64_t wbc_rcu_lines(int64_t words)
{
  return (words + WBC_RCU_PER_LINE - 1) / WBC_RCU_PER_LINE * WBC_RCU_PER_LINE;
}

int64_t wbc_rcu_ring_at(int k)
{
  return wbc_rcu_lines(WBC_RCU_HEADER) + (int64_t)WBC_RCU_PER_LINE * k;
}

int64_t wbc_rcu_slots_at(const void *block, int k)
{
  return got(block, wbc_rcu_ring_at(k) + WBC_RCU_AT);
}

int64_t wbc_rcu_bank_at(const void *block, int k)
{
  const int64_t rings = got(block, WBC_RCU_RINGS);
  int64_t       end = wbc_rcu_lines(WBC_RCU_HEADER);

  if (rings > 0)
  {
    const int64_t r = wbc_rcu_ring_at((int)(rings - 1));

    end = got(block, r + WBC_RCU_AT) + got(block, r + WBC_RCU_SLOTS) * wbc_rcu_lines(got(block, r + WBC_RCU_WIDTH));
  }
  return end + (int64_t)k * got(block, WBC_RCU_COLS) * wbc_rcu_lines(got(block, WBC_RCU_CAPACITY));
}

int wbc_rcu_tap(void *block, int ring, const double *sample, int n)
{
  /* a ring of the block's; the sample one of its records; a slot of it free: each word read once what was read before
     it stands */
  const bool    known = (block != NULL) && (ring >= 0) && ((int64_t)ring < got(block, WBC_RCU_RINGS));
  const int64_t r = known ? wbc_rcu_ring_at(ring) : 0;
  const int64_t head = known ? atomic_load_explicit(word(block, r + WBC_RCU_HEAD), memory_order_relaxed) : 0;
  const int64_t slots = known ? got(block, r + WBC_RCU_SLOTS) : 0;
  const int64_t width = known ? got(block, r + WBC_RCU_WIDTH) : 0;
  const bool    fits = (slots > 0) && (n >= 0) && (n <= width);
  const bool    room = fits && ((head - got(block, r + WBC_RCU_TAIL)) < slots);

  if (room)
  {
    (void)memcpy(dbls(block, got(block, r + WBC_RCU_AT) + ((head % slots) * wbc_rcu_lines(width))),
                 sample, (size_t)n * sizeof(double));
    atomic_store_explicit(word(block, r + WBC_RCU_HEAD), head + 1, memory_order_release);
  }
  else if (fits)
  {
    atomic_fetch_add_explicit(word(block, r + WBC_RCU_DROPPED), 1, memory_order_relaxed);
  }
  else
  {
    /* no record of a ring of the block's */
  }
  return room ? 1 : 0;
}

int64_t wbc_rcu_taken(void *block, double *table, int64_t *rows)
{
  const bool    given = (block != NULL) && (table != NULL) && (rows != NULL);
  const int64_t seq = given ? got(block, WBC_RCU_SEQ) : 0;
  const int64_t cols = given ? got(block, WBC_RCU_COLS) : -1;
  const int64_t capacity = given ? got(block, WBC_RCU_CAPACITY) : -1;
  int64_t       taken = 0;

  /* each word is read once what was read before it stands */
  bool      stands = given && (seq != got(block, WBC_RCU_TOOK));
  const int b = stands ? (int)got(block, WBC_RCU_BANK) : -1;

  stands = (b >= 0) && (b < 2) && (cols >= 0) && (capacity >= 0);
  if (stands)
  {
    *rows = got(block, WBC_RCU_ROWS);
  }
  stands = stands && (*rows >= 0) && (*rows <= capacity);
  if (stands)
  {
    const double *bank = cdbls(block, wbc_rcu_bank_at(block, b));

    for (int64_t c = 0; c < cols; c++)
    {
      (void)memcpy(&table[c * capacity], &bank[c * wbc_rcu_lines(capacity)], (size_t)*rows * sizeof(double));
    }
  }
  stands = stands && (got(block, WBC_RCU_SEQ) == seq);
  if (stands)
  {
    atomic_store_explicit(word(block, WBC_RCU_TOOK), seq, memory_order_release);
    taken = seq;
  }
  return taken;
}

int64_t wbc_rcu_published(void *block, const double *table, int64_t rows)
{
  int64_t done = 0;

  const bool    given = (block != NULL) && (table != NULL);
  const int64_t seq = given ? got(block, WBC_RCU_SEQ) : -1;
  const int64_t cols = given ? got(block, WBC_RCU_COLS) : -1;
  const int64_t capacity = given ? got(block, WBC_RCU_CAPACITY) : -1;

  if ((seq >= 0) && (seq == got(block, WBC_RCU_TOOK)) && (rows >= 0) && (rows <= capacity) && (cols >= 0))
  {
    const int64_t b = (seq + 1) % 2;
    double       *bank = dbls(block, wbc_rcu_bank_at(block, (int)b));

    for (int64_t c = 0; c < cols; c++)
    {
      (void)memcpy(&bank[c * wbc_rcu_lines(capacity)], &table[c * rows], (size_t)rows * sizeof(double));
    }
    atomic_store_explicit(word(block, WBC_RCU_ROWS), rows, memory_order_relaxed);
    atomic_store_explicit(word(block, WBC_RCU_BANK), b, memory_order_relaxed);
    atomic_store_explicit(word(block, WBC_RCU_SEQ), seq + 1, memory_order_release);
    done = seq + 1;
  }
  return done;
}
