/** board_mem.c - memcpy and memset a word a turn, from ITCM. */

/* newlib-nano's moved a byte a turn, a taken branch each, behind a veneer from D2 SRAM
   (tools/target/hot.py). */
#include "board/mem.h"

#include <stdint.h>

/* A word that may alias whatever it copies. */
typedef uint32_t __attribute__((may_alias)) word_t;

/* Not turned back into calls to themselves: a byte loop is GCC's memcpy. */
#define MEM_OWN __attribute__((optimize("no-tree-loop-distribute-patterns")))

MEM_OWN void *memcpy(void *restrict dst, const void *restrict src, size_t n)
{
  size_t left = n;
  /* misra-deviation(11.5): the C library's void * in, read as the bytes it copies */
  uint8_t *d = (uint8_t *)dst;
  /* misra-deviation(11.5): the C library's void * in, read as the bytes it copies */
  const uint8_t *s = (const uint8_t *)src;

  /* misra-deviation(11.4): an address's low bits, read for its alignment */
  if ((((uintptr_t)d ^ (uintptr_t)s) & 3U) == 0U)
  {
    /* misra-deviation(11.4): an address's low bits, read for its alignment */
    for (; (left > 0U) && (((uintptr_t)d & 3U) != 0U); left--)
    {
      const uint8_t *const from = s;
      uint8_t *const to = d;

      s++;
      d++;
      *to = *from;
    }
    /* misra-deviation(11.5): the aligned bytes copied a word a turn, word_t may alias them */
    word_t *dw = (word_t *)(void *)d;
    /* misra-deviation(11.5): the aligned bytes copied a word a turn, word_t may alias them */
    const word_t *sw = (const word_t *)(const void *)s;

    for (; left >= 16U; left -= 16U)
    {
      dw[0] = sw[0];
      dw[1] = sw[1];
      dw[2] = sw[2];
      dw[3] = sw[3];
      dw = &dw[4];
      sw = &sw[4];
    }
    for (; left >= 4U; left -= 4U)
    {
      *dw = *sw;
      dw++;
      sw++;
    }
    d = (uint8_t *)dw;
    s = (const uint8_t *)sw;
  }
  for (; left > 0U; left--)
  {
    const uint8_t *const from = s;
    uint8_t *const to = d;

    s++;
    d++;
    *to = *from;
  }
  return dst;
}

MEM_OWN void *memset(void *dst, int c, size_t n)
{
  /* misra-deviation(11.5): the C library's void * in, read as the bytes it sets */
  uint8_t *d = (uint8_t *)dst;
  const uint8_t byte = (uint8_t)c;
  const uint32_t word = 0x01010101U * byte;
  size_t left = n;

  /* misra-deviation(11.4): an address's low bits, read for its alignment */
  for (; (left > 0U) && (((uintptr_t)d & 3U) != 0U); left--)
  {
    *d = byte;
    d++;
  }
  /* misra-deviation(11.5): the aligned bytes set a word a turn, word_t may alias them */
  word_t *dw = (word_t *)(void *)d;

  for (; left >= 16U; left -= 16U)
  {
    dw[0] = word;
    dw[1] = word;
    dw[2] = word;
    dw[3] = word;
    dw = &dw[4];
  }
  for (; left >= 4U; left -= 4U)
  {
    *dw = word;
    dw++;
  }
  d = (uint8_t *)dw;
  for (; left > 0U; left--)
  {
    *d = byte;
    d++;
  }
  return dst;
}
