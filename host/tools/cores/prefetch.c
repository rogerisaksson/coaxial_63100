/** prefetch.c - tiered L1, L2 and L3 cache prefetch and working-set loader for host C cores. */
#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#elif defined(__linux__)
#include <fcntl.h>
#include <link.h>
#include <sys/mman.h>
#include <unistd.h>
#endif

#ifdef _WIN32
typedef struct
{
  PVOID  VirtualAddress;
  SIZE_T NumberOfBytes;
} pf_mem_range_t;

typedef BOOL(WINAPI *pf_prefetch_vm_fn)(HANDLE, ULONG_PTR, pf_mem_range_t *, ULONG);
#endif

#if defined(__GNUC__) || defined(__clang__)
#define PF_LINE(addr, rw, loc) __builtin_prefetch((const void *)(addr), (rw), (loc))
#else
#define PF_LINE(addr, rw, loc) ((void)(addr), (void)(rw), (void)(loc))
#endif

void     pf_caches(uint64_t out[5]);
int      pf_pin_code(uint64_t sym_addr, uint64_t out_span[2]);
uint64_t pf_prefetch_all(const uint64_t *addrs, const uint64_t *lens, const int32_t cuts[6], uint64_t line_b);
uint64_t pf_prefetch_hot(const uint64_t *addrs, const uint64_t *lens, const int32_t cuts[6], uint64_t line_b);
uint64_t pf_prefetch_l1(const uint64_t *addrs, const uint64_t *lens, const int32_t cuts[6], uint64_t line_b);

/* One line's prefetch at a tier: read or written, kept at L3, L2 or L1 (the builtin's locality 1, 2, 3 - its
   constants, so a function a tier). */
static inline void pf_line_l3_r(uintptr_t p)
{
  PF_LINE(p, 0, 1);
}

static inline void pf_line_l3_w(uintptr_t p)
{
  PF_LINE(p, 1, 1);
}

static inline void pf_line_l2_r(uintptr_t p)
{
  PF_LINE(p, 0, 2);
}

static inline void pf_line_l2_w(uintptr_t p)
{
  PF_LINE(p, 1, 2);
}

static inline void pf_line_l1_r(uintptr_t p)
{
  PF_LINE(p, 0, 3);
}

static inline void pf_line_l1_w(uintptr_t p)
{
  PF_LINE(p, 1, 3);
}

/* The `len` bytes from `p0`, a `line` every `step` of them, four a pass and the rest one by one: how many lines. */
static uint64_t pf_span(void (*line)(uintptr_t), uintptr_t p0, uintptr_t len, uintptr_t step)
{
  const uintptr_t step2 = step * 2u;
  const uintptr_t step3 = step * 3u;
  const uintptr_t step4 = step * 4u;
  const uintptr_t end = p0 + len;
  uintptr_t       p = p0;
  uint64_t        lines = 0u;

  while ((p < end) && ((end - p) >= step4))
  {
    line(p);
    line(p + step);
    line(p + step2);
    line(p + step3);
    p += step4;
    lines += 4u;
  }
  while (p < end)
  {
    line(p);
    p = ((end - p) > step) ? (p + step) : end;
    lines += 1u;
  }
  return lines;
}

/* The spans `addrs[from..to)`, `lens` long each, a `line` every `step` bytes (`pf_span`): how many lines. A span at
   zero, of none or past the address space is passed over. */
static uint64_t pf_sweep(void (*line)(uintptr_t), const uint64_t *addrs, const uint64_t *lens, int from,
                         int to, uintptr_t step)
{
  uint64_t lines = 0u;

  for (int i = (from >= 0) ? from : to; i < to; i++)
  {
    const uintptr_t p0 = (uintptr_t)addrs[i];
    const uintptr_t len = (uintptr_t)lens[i];

    if ((p0 != 0u) && (len != 0u) && (len <= (UINTPTR_MAX - p0)))
    {
      lines += pf_span(line, p0, len, step);
    }
  }
  return lines;
}

static uint64_t pf_sweep_l3_r(const uint64_t *addrs, const uint64_t *lens, int from, int to, uintptr_t step)
{
  return pf_sweep(pf_line_l3_r, addrs, lens, from, to, step);
}

static uint64_t pf_sweep_l3_w(const uint64_t *addrs, const uint64_t *lens, int from, int to, uintptr_t step)
{
  return pf_sweep(pf_line_l3_w, addrs, lens, from, to, step);
}

static uint64_t pf_sweep_l2_r(const uint64_t *addrs, const uint64_t *lens, int from, int to, uintptr_t step)
{
  return pf_sweep(pf_line_l2_r, addrs, lens, from, to, step);
}

static uint64_t pf_sweep_l2_w(const uint64_t *addrs, const uint64_t *lens, int from, int to, uintptr_t step)
{
  return pf_sweep(pf_line_l2_w, addrs, lens, from, to, step);
}

static uint64_t pf_sweep_l1_r(const uint64_t *addrs, const uint64_t *lens, int from, int to, uintptr_t step)
{
  return pf_sweep(pf_line_l1_r, addrs, lens, from, to, step);
}

static uint64_t pf_sweep_l1_w(const uint64_t *addrs, const uint64_t *lens, int from, int to, uintptr_t step)
{
  return pf_sweep(pf_line_l1_w, addrs, lens, from, to, step);
}

#ifdef __linux__
static ssize_t pf_read_sysfs_text(const char *path, char *buf, size_t cap)
{
  const int fd = open(path, O_RDONLY);
  const ssize_t got = (fd >= 0) ? read(fd, buf, cap - 1u) : 0;

  if (fd >= 0)
  {
    (void)close(fd);
  }
  if (got > 0)
  {
    buf[got] = '\0';
  }
  return got;
}

static uint64_t pf_read_sysfs_u64(const char *path)
{
  char          buf[64];
  uint64_t      val = 0u;
  const ssize_t n = pf_read_sysfs_text(path, buf, sizeof(buf));
  bool          parsing = n > 0;

  for (size_t i = 0u; parsing && (i < (size_t)n) && (buf[i] != '\0'); i++)
  {
    const char c = buf[i];

    if ((c >= '0') && (c <= '9'))
    {
      val = (val * 10u) + ((uint64_t)c - (uint64_t)'0');
    }
    else if ((c == 'K') || (c == 'k'))
    {
      val *= 1024u;
      parsing = false;
    }
    else if ((c == 'M') || (c == 'm'))
    {
      val *= 1048576u;
      parsing = false;
    }
    else
    {
      parsing = false;
    }
  }
  return val;
}

typedef struct
{
  uintptr_t sym;
  uint64_t  text_addr;
  uint64_t  text_len;
  int       pinned;
} pf_dl_ctx_t;

/* Readable segment `i`'s pages asked for ahead, its span told where it is the most code yet. */
static void pf_segment(const struct dl_phdr_info *info, int i, uintptr_t base, uintptr_t mask, pf_dl_ctx_t *ctx)
{
  const ElfW(Phdr) *ph = &info->dlpi_phdr[i];
  const uintptr_t seg_lo = base + (uintptr_t)ph->p_vaddr;
  const uintptr_t seg_hi = seg_lo + (uintptr_t)ph->p_memsz;
  const uintptr_t pg_lo = seg_lo & mask;
  const uintptr_t pg_hi = (seg_hi + ~mask) & mask;

  if (pg_hi > pg_lo)
  {
    (void)posix_madvise((void *)pg_lo, (size_t)(pg_hi - pg_lo), POSIX_MADV_WILLNEED);
    ctx->pinned = 1;
  }
  if (((ph->p_flags & PF_X) != 0u) && ((uint64_t)(seg_hi - seg_lo) > ctx->text_len))
  {
    ctx->text_addr = (uint64_t)seg_lo;
    ctx->text_len = (uint64_t)(seg_hi - seg_lo);
  }
}

static int pf_dl_walk(struct dl_phdr_info *info, size_t size, void *data)
{
  pf_dl_ctx_t    *ctx = (pf_dl_ctx_t *)data;
  const uintptr_t base = (uintptr_t)info->dlpi_addr;
  const long      pg = sysconf(_SC_PAGESIZE);
  const uintptr_t mask = (pg > 0) ? ~((uintptr_t)pg - 1u) : ~(uintptr_t)4095u;
  int             hit = 0;

  (void)size;
  for (int i = 0; (hit == 0) && (i < (int)info->dlpi_phnum); i++)
  {
    const ElfW(Phdr) *ph = &info->dlpi_phdr[i];

    if ((ph->p_type == PT_LOAD) && (ph->p_memsz > 0u))
    {
      const uintptr_t lo = base + (uintptr_t)ph->p_vaddr;
      const uintptr_t hi = lo + (uintptr_t)ph->p_memsz;

      hit = ((ctx->sym >= lo) && (ctx->sym < hi)) ? 1 : hit;
    }
  }
  const int segments = (hit != 0) ? (int)info->dlpi_phnum : 0;

  for (int i = 0; i < segments; i++)
  {
    const ElfW(Phdr) *ph = &info->dlpi_phdr[i];

    if ((ph->p_type == PT_LOAD) && (ph->p_memsz > 0u) && ((ph->p_flags & PF_R) != 0u))
    {
      pf_segment(info, i, base, mask, ctx);
    }
  }
  return hit;
}
#endif

/* A host's caches as they are told: a line's bytes, then each cache's, 0 where nothing tells one. */
enum
{
  PF_LINE = 0,
  PF_L1D,
  PF_L1I,
  PF_L2,
  PF_L3,
  PF_CACHES
};

/* The levels of a processor's caches, as the hosts number them. */
#define PF_LEVEL_1 1u
#define PF_LEVEL_2 2u
#define PF_LEVEL_3 3u

/* The least and the most bytes a line is believed at. */
#define PF_LINE_LEAST 32u
#define PF_LINE_MOST  256u

#ifdef _WIN32
/* One cache's record `c` taken into `told`: the least of the first and the second level's, the most of the third's. */
static void pf_caches_win_rec(const CACHE_RELATIONSHIP *c, uint64_t told[PF_CACHES])
{
  const uint64_t sz = (uint64_t)c->CacheSize;
  const bool     data = (c->Type == CacheData) || (c->Type == CacheUnified);
  const bool     code = (c->Type == CacheInstruction) || (c->Type == CacheUnified);

  if ((c->LineSize >= PF_LINE_LEAST) && (c->LineSize <= PF_LINE_MOST))
  {
    told[PF_LINE] = (uint64_t)c->LineSize;
  }
  switch (c->Level)
  {
    case PF_LEVEL_1:
      told[PF_L1D] = (data && ((told[PF_L1D] == 0u) || (sz < told[PF_L1D]))) ? sz : told[PF_L1D];
      told[PF_L1I] = (code && ((told[PF_L1I] == 0u) || (sz < told[PF_L1I]))) ? sz : told[PF_L1I];
      break;
    case PF_LEVEL_2:
      told[PF_L2] = ((told[PF_L2] == 0u) || (sz < told[PF_L2])) ? sz : told[PF_L2];
      break;
    case PF_LEVEL_3:
      told[PF_L3] = (sz > told[PF_L3]) ? sz : told[PF_L3];
      break;
    default:
      break;                    /* no other level is asked for */
  }
}

/* The cache records of `buf`, `need` bytes of them, each read (`pf_caches_win_rec`). */
static void pf_caches_recs(DWORD need, unsigned char buf[65536], uint64_t told[PF_CACHES])
{
  const DWORD min_sz =
    (DWORD)(offsetof(SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX, Cache) + sizeof(CACHE_RELATIONSHIP));
  DWORD at = 0u;

  while ((at + min_sz) <= need)
  {
    const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX *rec =
      (const SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX *)(const void *)&buf[at];

    if ((rec->Size < min_sz) || (rec->Size > (need - at)))
    {
      break;
    }
    if (rec->Relationship == RelationCache)
    {
      pf_caches_win_rec(&rec->Cache, told);
    }
    at += rec->Size;
  }
}

#define PF_RECORDS 65536u   /* the cache records' bytes at the most */

static void pf_caches_win(uint64_t told[PF_CACHES])
{
  DWORD need = 0u;

  (void)GetLogicalProcessorInformationEx(RelationCache, NULL, &need);
  _Alignas(SYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX) unsigned char buf[PF_RECORDS];

  if ((need > 0u) && (need <= PF_RECORDS)
      && (GetLogicalProcessorInformationEx(RelationCache, (PSYSTEM_LOGICAL_PROCESSOR_INFORMATION_EX)(void *)buf, &need) != 0))
  {
    pf_caches_recs(need, buf, told);
  }
}
#elif defined(__linux__)
static void pf_sysfs_path(char dst[64], int idx, const char *leaf)
{
  static const char HEAD[] = "/sys/devices/system/cpu/cpu0/cache/index0/";
  const size_t      head_len = sizeof(HEAD) - 1u;
  const size_t      leaf_len = strlen(leaf);
  const int         ch = (int)'0' + idx;

  (void)memcpy(dst, HEAD, head_len);
  dst[head_len - 2u] = (char)ch;
  (void)memcpy(&dst[head_len], leaf, leaf_len + 1u);
}

/* Cache `idx`, `sz` bytes of level `lvl`, taken into `told` by its kind; its line where that is one. */
static void pf_cache_told(int idx, uint64_t lvl, uint64_t sz, uint64_t told[PF_CACHES])
{
  char path[64];
  char tp[32];

  pf_sysfs_path(path, idx, "coherency_line_size");
  const uint64_t ln = pf_read_sysfs_u64(path);

  told[PF_LINE] = ((ln >= PF_LINE_LEAST) && (ln <= PF_LINE_MOST)) ? ln : told[PF_LINE];
  pf_sysfs_path(path, idx, "type");
  tp[0] = '\0';
  (void)pf_read_sysfs_text(path, tp, sizeof(tp));
  switch (lvl)
  {
    case PF_LEVEL_1:
      told[PF_L1D] = ((tp[0] == 'D') || (tp[0] == 'U')) ? sz : told[PF_L1D];
      told[PF_L1I] = ((tp[0] == 'I') || (tp[0] == 'U')) ? sz : told[PF_L1I];
      break;
    case PF_LEVEL_2:
      told[PF_L2] = sz;
      break;
    case PF_LEVEL_3:
      told[PF_L3] = (sz > told[PF_L3]) ? sz : told[PF_L3];
      break;
    default:
      break;                    /* no other level is asked for */
  }
}

/* The most caches a processor's folder numbers. */
#define PF_INDICES 8

static void pf_caches_linux(uint64_t told[PF_CACHES])
{
  for (int idx = 0; idx < PF_INDICES; idx++)
  {
    char path[64];

    pf_sysfs_path(path, idx, "level");
    const uint64_t lvl = pf_read_sysfs_u64(path);
    pf_sysfs_path(path, idx, "size");
    const uint64_t sz = pf_read_sysfs_u64(path);

    if ((lvl != 0u) && (sz != 0u))
    {
      pf_cache_told(idx, lvl, sz, told);
    }
  }
}
#endif

/** Query host cache geometry into `out[5] = {line_b, l1d_b, l1i_b, l2_b, l3_b}`: a common processor's where the host tells
    none. */
void pf_caches(uint64_t out[5])
{
  static const uint64_t COMMON[PF_CACHES] = {64u, 32768u, 32768u, 524288u, 8388608u};
  uint64_t              told[PF_CACHES] = {0};

#ifdef _WIN32
  pf_caches_win(told);
#elif defined(__linux__)
  pf_caches_linux(told);
#endif

  for (int k = 0; k < (int)PF_CACHES; k++)
  {
    out[k] = (told[k] != 0u) ? told[k] : COMMON[k];
  }
}

#ifdef _WIN32
/* The most regions of a module prefetched at once. */
#define PF_RANGES 24u

/* A module's region `mbi`, committed code or read-only data: laid into `ranges` after the `nr` there, and its span into
   `out_span` where it is the code holding `sym_addr`, or the first code met. The ranges then laid. */
static ULONG_PTR pf_region(const MEMORY_BASIC_INFORMATION *mbi, uint64_t sym_addr, pf_mem_range_t ranges[PF_RANGES],
                           ULONG_PTR nr, uint64_t out_span[2])
{
  const DWORD prot = mbi->Protect;
  const bool  exec = (prot & (PAGE_EXECUTE | PAGE_EXECUTE_READ | PAGE_EXECUTE_READWRITE | PAGE_EXECUTE_WRITECOPY))
                     != 0u;
  const bool  ro = (prot & PAGE_READONLY) != 0u;
  const bool  told = (mbi->State == MEM_COMMIT) && ((prot & PAGE_GUARD) == 0u) && (exec || ro);
  ULONG_PTR   laid = nr;

  if (told && (nr < PF_RANGES))
  {
    ranges[nr].VirtualAddress = mbi->BaseAddress;
    ranges[nr].NumberOfBytes = mbi->RegionSize;
    laid++;
  }
  const uintptr_t rlo = (uintptr_t)mbi->BaseAddress;
  const uintptr_t rhi = rlo + (uintptr_t)mbi->RegionSize;
  const bool      holds = (sym_addr >= (uint64_t)rlo) && (sym_addr < (uint64_t)rhi);

  if (told && exec && (holds || (out_span[1] == 0u)))
  {
    out_span[0] = (uint64_t)rlo;
    out_span[1] = (uint64_t)mbi->RegionSize;
  }
  return laid;
}

/* kernel32's PrefetchVirtualMemory as the loader gives it: NULL on a Windows that has none. */
static FARPROC pf_vm(void)
{
  HMODULE k32 = GetModuleHandleA("kernel32.dll");

  return (k32 != NULL) ? GetProcAddress(k32, "PrefetchVirtualMemory") : NULL;
}

/* The module `mod`'s regions told (`pf_region`), those of code and of read-only data prefetched. */
static void pf_module(HMODULE mod, uint64_t sym_addr, uint64_t out_span[2])
{
  const FARPROC            raw = pf_vm();
  pf_prefetch_vm_fn        pvm = NULL;
  pf_mem_range_t           ranges[PF_RANGES];
  ULONG_PTR                nr = 0u;
  uintptr_t                cur = (uintptr_t)mod;
  MEMORY_BASIC_INFORMATION mbi;

  if (raw != NULL)
  {
    (void)memcpy(&pvm, &raw, sizeof(pvm));
  }
  while ((VirtualQuery((LPCVOID)cur, &mbi, sizeof(mbi)) == sizeof(mbi)) && (mbi.AllocationBase == (PVOID)mod))
  {
    nr = pf_region(&mbi, sym_addr, ranges, nr, out_span);
    if (mbi.RegionSize == 0u)
    {
      break;
    }
    cur = (uintptr_t)mbi.BaseAddress + (uintptr_t)mbi.RegionSize;
  }
  if ((pvm != NULL) && (nr > 0u))
  {
    (void)pvm(GetCurrentProcess(), nr, ranges, 0u);
  }
}

/* The module holding `sym_addr`: its committed code and read-only regions prefetched into memory, the code region
   holding the symbol - else the first - into `out_span`; 1 where one is. */
static int pf_pin_module(uint64_t sym_addr, uint64_t out_span[2])
{
  HMODULE mod = NULL;

  if ((GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                          (LPCSTR)(uintptr_t)sym_addr, &mod) != 0)
      && (mod != NULL))
  {
    pf_module(mod, sym_addr, out_span);
  }
  return (out_span[1] > 0u) ? 1 : 0;
}
#endif

/** Pin OS pages of the shared library holding `sym_addr` and write `.text` `(addr, len)` to `out_span`. */
int pf_pin_code(uint64_t sym_addr, uint64_t out_span[2])
{
  int pinned = 0;

  out_span[0] = 0u;
  out_span[1] = 0u;
  if (sym_addr != 0u)
  {
#ifdef _WIN32
    pinned = pf_pin_module(sym_addr, out_span);
#elif defined(__linux__)
    pf_dl_ctx_t ctx;
    ctx.sym = (uintptr_t)sym_addr;
    ctx.text_addr = 0u;
    ctx.text_len = 0u;
    ctx.pinned = 0;
    (void)dl_iterate_phdr(pf_dl_walk, &ctx);
    out_span[0] = ctx.text_addr;
    out_span[1] = ctx.text_len;
    pinned = ((ctx.pinned != 0) || (ctx.text_len > 0u)) ? 1 : 0;
#endif
  }
  return pinned;
}

/** Prefetch all tiers bottom-up (`L3 -> L2 -> L1`) so L1 lines land last without eviction. */
uint64_t pf_prefetch_all(const uint64_t *addrs, const uint64_t *lens, const int32_t cuts[6], uint64_t line_b)
{
  const uintptr_t step = ((line_b >= 32u) && (line_b <= 256u)) ? (uintptr_t)line_b : (uintptr_t)64u;
  uint64_t        lines = 0u;

  if ((addrs != NULL) && (lens != NULL) && (cuts != NULL))
  {
    lines += pf_sweep_l3_r(addrs, lens, 0, cuts[0], step);
    lines += pf_sweep_l3_w(addrs, lens, cuts[0], cuts[1], step);
    lines += pf_sweep_l2_r(addrs, lens, cuts[1], cuts[2], step);
    lines += pf_sweep_l2_w(addrs, lens, cuts[2], cuts[3], step);
    lines += pf_sweep_l1_r(addrs, lens, cuts[3], cuts[4], step);
    lines += pf_sweep_l1_w(addrs, lens, cuts[4], cuts[5], step);
  }
  return lines;
}

/** Prefetch hot law and 1 kHz inner-loop tiers (`L2 -> L1`) on slice wakeup. */
uint64_t pf_prefetch_hot(const uint64_t *addrs, const uint64_t *lens, const int32_t cuts[6], uint64_t line_b)
{
  const uintptr_t step = ((line_b >= 32u) && (line_b <= 256u)) ? (uintptr_t)line_b : (uintptr_t)64u;
  uint64_t        lines = 0u;

  if ((addrs != NULL) && (lens != NULL) && (cuts != NULL))
  {
    lines += pf_sweep_l2_r(addrs, lens, cuts[1], cuts[2], step);
    lines += pf_sweep_l2_w(addrs, lens, cuts[2], cuts[3], step);
    lines += pf_sweep_l1_r(addrs, lens, cuts[3], cuts[4], step);
    lines += pf_sweep_l1_w(addrs, lens, cuts[4], cuts[5], step);
  }
  return lines;
}

/** Prefetch only the 1 kHz inner-loop working set (`L1`). */
uint64_t pf_prefetch_l1(const uint64_t *addrs, const uint64_t *lens, const int32_t cuts[6], uint64_t line_b)
{
  const uintptr_t step = ((line_b >= 32u) && (line_b <= 256u)) ? (uintptr_t)line_b : (uintptr_t)64u;
  uint64_t        lines = 0u;

  if ((addrs != NULL) && (lens != NULL) && (cuts != NULL))
  {
    lines += pf_sweep_l1_r(addrs, lens, cuts[3], cuts[4], step);
    lines += pf_sweep_l1_w(addrs, lens, cuts[4], cuts[5], step);
  }
  return lines;
}
