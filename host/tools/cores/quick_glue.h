/** quick_glue.h - the soma's and the emancipation's glue's dict reads (quick_glue.c, quick_em.c). The host's alone. */
#ifndef QUICK_GLUE_H
#define QUICK_GLUE_H

#include "quick.h"

/* d[quick_lk[k]], borrowed; NULL where it is not there or an error is pending: nothing is asked past one. */
static inline PyObject *got(PyObject *d, int k)
{
  return (PyErr_Occurred() != NULL) ? NULL : PyDict_GetItemWithError(d, quick_lk[k]);
}

/* got(d, k) as a double, 0.0 where it is not there; *ok cleared on an error, or where `need`ed and not there. */
static inline double dict_f64(PyObject *d, int k, int need, int *ok)
{
  PyObject *v = (*ok != 0) ? got(d, k) : NULL;
  double    f = 0.0;

  if (v != NULL)
  {
    f = quick_float(v, ok);
  }
  else if ((need != 0) || (PyErr_Occurred() != NULL))
  {
    *ok = 0;
  }
  else
  {
    /* not there and not needed: 0.0 */
  }
  return f;
}

#endif
