/** quick_run_path.h - the way to a leaf in a call's arguments, key by key, as a runner's checks, its walk and its result go it
 * (quick_run.c, quick_run_made.c). The host's alone. */
#ifndef QUICK_RUN_PATH_H
#define QUICK_RUN_PATH_H

#include "quick_run.h"

/* Whether the exception set is one glue.head's try takes as not traced (KeyError, IndexError, TypeError): cleared. */
static inline bool caught(void)
{
  const bool is = (PyErr_ExceptionMatches(PyExc_KeyError) != 0) || (PyErr_ExceptionMatches(PyExc_IndexError) != 0)
                  || (PyErr_ExceptionMatches(PyExc_TypeError) != 0);

  if (is)
  {
    PyErr_Clear();
  }
  return is;
}

/* A dict of the path without its key: what `owned` held let go, a KeyError set where no error stands. */
static inline void key_missing(PyObject **owned, PyObject *key)
{
  Py_XDECREF(*owned);
  if (PyErr_Occurred() == NULL)
  {
    PyErr_SetObject(PyExc_KeyError, key);
  }
}

/* A dict's own item of the path, borrowed: NULL with an exception set, `owned` let go. */
static inline PyObject *stepped_dict(PyObject *a, PyObject *key, PyObject **owned)
{
  PyObject *got = PyDict_GetItemWithError(a, key);

  if (got == NULL)
  {
    key_missing(owned, key);
  }
  return got;
}

/* a[key], a step of a path: a dict's item borrowed, any other's taken into `owned` and what that held let go; NULL with
 * an exception set, `owned` let go. */
static inline PyObject *stepped(PyObject *a, PyObject *key, PyObject **owned)
{
  PyObject *got;

  if (PyDict_CheckExact(a) != 0)
  {
    got = stepped_dict(a, key, owned);
  }
  else
  {
    got = PyObject_GetItem(a, key);
    Py_XDECREF(*owned);
    *owned = got;
  }
  return got;
}

/* The path's end `a`, `owned_a` what the last step took: a new reference of `a`, what held it let go where that is
   another. */
static inline PyObject *handed_over(PyObject *a, PyObject *owned_a)
{
  if (a != owned_a)
  {
    Py_INCREF(a);
    Py_DECREF(owned_a);
  }
  return a;
}

/* a[p0][p1]..., a step of `path` at a time: a new reference, or NULL with an exception set. */
static inline PyObject *followed(PyObject *args, Py_ssize_t k, PyObject *path)
{
  PyObject        *got = NULL;
  PyObject        *a = PyTuple_GET_ITEM(args, k);
  PyObject        *owned_a = NULL;
  const Py_ssize_t depth = PyTuple_GET_SIZE(path);
  bool             ok = true;

  for (Py_ssize_t p = 0; ok && (p < depth); p++)
  {
    a = stepped(a, PyTuple_GET_ITEM(path, p), &owned_a);
    ok = a != NULL;
  }
  if (ok && (owned_a == NULL))
  {
    got = Py_NewRef(a);
  }
  else if (ok)
  {
    got = handed_over(a, owned_a);
  }
  else
  {
    /* the path's error is set */
  }
  return got;
}

/* args[k][p0][p1]...: a new reference, or NULL with an exception set. */
static inline PyObject *reached(PyObject *args, Py_ssize_t k, PyObject *path)
{
  PyObject *got = NULL;

  if ((k >= 0) && (k < PyTuple_GET_SIZE(args)))
  {
    got = followed(args, k, path);
  }
  else
  {
    PyErr_SetString(PyExc_IndexError, "tuple index out of range");
  }
  return got;
}

/* The part's C called on what is laid and its result made: NULL with an error. */
PyObject *quick_run_called(run_t *r, const walk_t *w, PyObject *given);

#endif
