/** harness_laid.c - the cores' layouts held for the host (wbc_gmo_laid.c, wbc_pass_laid.c): each told once as
    Python lays its struct, a layout that reads past what it indexes refused there (tools.cores.gmo, wbc). */
#include "wbc_gmo.h"
#include "wbc_pass.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API int wbh_gmo_laid(const wbc_gmo_t *o);
API int wbh_pass_contacts_laid(const wbc_contacts_t *c);
API int wbh_pass_drives_laid(const wbc_drives_t *p, int nq, int nv, int ny);
API int wbh_pass_tick_laid(const wbc_tick_t *t, int nst, int nout, int na);
API int wbh_pass_tapped_laid(const int *at, int width);

API int wbh_gmo_laid(const wbc_gmo_t *o)
{
  return wbc_gmo_laid(o);
}

API int wbh_pass_contacts_laid(const wbc_contacts_t *c)
{
  return wbc_pass_contacts_laid(c);
}

API int wbh_pass_drives_laid(const wbc_drives_t *p, int nq, int nv, int ny)
{
  return wbc_pass_drives_laid(p, nq, nv, ny);
}

API int wbh_pass_tick_laid(const wbc_tick_t *t, int nst, int nout, int na)
{
  return wbc_pass_tick_laid(t, nst, nout, na);
}

API int wbh_pass_tapped_laid(const int *at, int width)
{
  return wbc_pass_tapped_laid(at, width);
}
