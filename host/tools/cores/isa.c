/** isa.c - which of the robot's cores' targets this processor runs (tools/cores/build.py's TARGETS): asked of the
 * machine, never looked up by its name. On x86 the compiler's own runtime reads cpuid and the state the system
 * saves; on ARM the system says what it runs - Linux by its hwcaps (what an emulator's processor has too), Windows by
 * IsProcessorFeaturePresent, macOS by sysctl's hw.optional.arm. 1 where it runs one, else 0; 0 on another processor
 * or a system that says nothing of one. The host's alone. */
#if defined(__aarch64__) || defined(_M_ARM64)
#if defined(__linux__)
#include <asm/hwcap.h>
#include <sys/auxv.h>
#elif defined(_WIN32)
#include <windows.h>
#elif defined(__APPLE__)
#include <stddef.h>
#include <sys/sysctl.h>
#endif
#endif

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API int isa_avx(void);
API int isa_fma3(void);
API int isa_avx2(void);
API int isa_avx512(void);
API int isa_sve2(void);
API int isa_sme2(void);

#if defined(__x86_64__) || defined(__i386__)

API int isa_avx(void)
{
  __builtin_cpu_init();
  return (__builtin_cpu_supports("x86-64-v2") != 0) && (__builtin_cpu_supports("avx") != 0);
}

API int isa_fma3(void)
{
  __builtin_cpu_init();
  return (__builtin_cpu_supports("x86-64-v2") != 0) && (__builtin_cpu_supports("avx") != 0) &&
         (__builtin_cpu_supports("fma") != 0);
}

API int isa_avx2(void)
{
  __builtin_cpu_init();
  return __builtin_cpu_supports("x86-64-v3") != 0;
}

API int isa_avx512(void)
{
  __builtin_cpu_init();
  return __builtin_cpu_supports("x86-64-v4") != 0;
}

#else

API int isa_avx(void) { return 0; }
API int isa_fma3(void) { return 0; }
API int isa_avx2(void) { return 0; }
API int isa_avx512(void) { return 0; }

#endif

/* SME2 beside SVE2 on every system: the compilers build SME only with SVE2 (gcc 15: "no support for 'sme' without
 * 'sve2'"). */
#if defined(__aarch64__) && defined(__linux__)

API int isa_sve2(void)
{
  return (getauxval(AT_HWCAP2) & HWCAP2_SVE2) != 0UL;
}

API int isa_sme2(void)
{
  return (getauxval(AT_HWCAP2) & (HWCAP2_SVE2 | HWCAP2_SME2)) == (HWCAP2_SVE2 | HWCAP2_SME2);
}

#elif (defined(__aarch64__) || defined(_M_ARM64)) && defined(_WIN32)

/* Windows' numbers for the two (winnt.h since its SDK 26100, Windows 11 24H2; a toolchain's older headers lack them). */
#ifndef PF_ARM_SVE2_INSTRUCTIONS_AVAILABLE
#define PF_ARM_SVE2_INSTRUCTIONS_AVAILABLE 47
#endif
#ifndef PF_ARM_SME2_INSTRUCTIONS_AVAILABLE
#define PF_ARM_SME2_INSTRUCTIONS_AVAILABLE 71
#endif

API int isa_sve2(void)
{
  return IsProcessorFeaturePresent(PF_ARM_SVE2_INSTRUCTIONS_AVAILABLE) != 0;
}

API int isa_sme2(void)
{
  return (isa_sve2() != 0) && (IsProcessorFeaturePresent(PF_ARM_SME2_INSTRUCTIONS_AVAILABLE) != 0);
}

#elif defined(__aarch64__) && defined(__APPLE__)

/* Whether macOS says its processor has the feature `name` of hw.optional.arm: 0 where it knows no such name. */
static int isa_told(const char *name)
{
  int value = 0;
  size_t size = sizeof(value);
  return (sysctlbyname(name, &value, &size, NULL, 0U) == 0) && (value != 0);
}

API int isa_sve2(void)
{
  return isa_told("hw.optional.arm.FEAT_SVE2");
}

API int isa_sme2(void)
{
  return (isa_sve2() != 0) && (isa_told("hw.optional.arm.FEAT_SME2") != 0);
}

#else

API int isa_sve2(void) { return 0; }
API int isa_sme2(void) { return 0; }

#endif
