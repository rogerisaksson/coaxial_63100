/** quick_abi.h - centralized CPython and NumPy C-API typed pointer conversions for quick*.c and libm_quick.c.
 * Keeps CPython/NumPy ABI casts (MISRA 11.3-11.6) in one audited header with explicit deviations instead of
 * scattering raw casts across every extension translation unit. Host-only. */
#ifndef QUICK_ABI_H
#define QUICK_ABI_H

#include <stddef.h>
#include <stdint.h>

struct quick_walk_s;
struct quick_given_s;
struct quick_step_s;
struct quick_part_s;
struct quick_runner_s;
struct quick_run_s;
struct quick_frame_s;
struct quick_leaf_s;

typedef int (*quick_part_i_t)(void *, void *, void *, void *, void *, void *, void *, void *);
typedef void (*quick_part_v_t)(void *, void *, void *, void *, void *, void *, void *, void *);
typedef int (*quick_step_fn_t)(void *);
typedef void (*quick_beat_fn_t)(void *, double, double, double, double);
typedef int (*quick_paired_fn_t)(void *, void *, void *, double);
typedef void (*quick_avg_fn_t)(void *, double, void *, void *);
typedef double (*quick_drawn_fn_t)(void *, void *, void *, void *, void *, void *, void *, double, double);
typedef int (*quick_stalest_fn_t)(int *);
typedef void (*quick_twist_fn_t)(void *, void *, double, const void *, const void *, const void *);
typedef void (*quick_touch_fn_t)(void *, void *, const void *, void *, double, double, double, const void *);
typedef void (*quick_backs_fn_t)(void *, void *, void *, int, void *, void *, void *, void *, void *, double, double,
                                 void *);
typedef double (*quick_surety_fn_t)(void *, void *, double, double, double, double, void *);

/* ---- CPython / NumPy object hierarchy casts (MISRA 11.3 / 11.5) -------------------- */

static inline PyArrayObject *quick_as_arr(PyObject *o)
{
  /* misra-deviation(11.3): CPython PyObject* to NumPy PyArrayObject* subtype ABI cast. */
  return (PyArrayObject *)o;
}

static inline const PyArrayObject_fields *quick_arr_fields(const PyObject *o)
{
  /* misra-deviation(11.3): CPython PyObject* to NumPy PyArrayObject_fields ABI header view. */
  return (const PyArrayObject_fields *)o;
}

static inline PyObject *quick_as_obj(void *o)
{
  /* misra-deviation(11.5): CPython opaque pointer to PyObject* ABI conversion. */
  return (PyObject *)o;
}

static inline PyObject *quick_arr_as_obj(PyArrayObject *a)
{
  /* misra-deviation(11.3): NumPy PyArrayObject* to CPython PyObject* base-type ABI cast. */
  return (PyObject *)a;
}

static inline PyTypeObject *quick_as_type(PyObject *o)
{
  /* misra-deviation(11.3): CPython PyObject* to PyTypeObject* subtype ABI cast. */
  return (PyTypeObject *)o;
}

static inline PyArray_Descr *quick_as_descr(PyObject *o)
{
  /* misra-deviation(11.3): CPython PyObject* to NumPy PyArray_Descr* subtype ABI cast. */
  return (PyArray_Descr *)o;
}

static inline struct quick_part_s *quick_as_part(PyObject *o)
{
  /* misra-deviation(11.2): misra-deviation(11.3): CPython PyObject* to extension subtype part_t* ABI cast. */
  return (struct quick_part_s *)o;
}

static inline struct quick_runner_s *quick_as_runner(PyObject *o)
{
  /* misra-deviation(11.2): misra-deviation(11.3): CPython PyObject* to extension subtype runner_t* ABI cast. */
  return (struct quick_runner_s *)o;
}

static inline struct quick_part_s *quick_alloc_part(PyTypeObject *type)
{
  /* misra-deviation(11.2): misra-deviation(11.3): CPython tp_alloc PyObject* to extension subtype part_t* ABI cast. */
  return (struct quick_part_s *)type->tp_alloc(type, 0);
}

/* ---- NumPy array data & metadata helpers (MISRA 11.3 / 11.5) ----------------------- */

static inline double *quick_arr_f64(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to float64 buffer pointer. */
  return (double *)PyArray_DATA(a);
}

static inline const double *quick_arr_cf64(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to const float64 buffer pointer. */
  return (const double *)PyArray_DATA(a);
}

static inline int64_t *quick_arr_i64(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to int64 buffer pointer. */
  return (int64_t *)PyArray_DATA(a);
}

static inline const npy_int64 *quick_arr_ci64(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to const npy_int64 buffer pointer. */
  return (const npy_int64 *)PyArray_DATA(a);
}

static inline const npy_int32 *quick_arr_ci32(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to const npy_int32 buffer pointer. */
  return (const npy_int32 *)PyArray_DATA(a);
}

static inline const uint64_t *quick_arr_cu64(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to const uint64_t buffer pointer. */
  return (const uint64_t *)PyArray_DATA(a);
}

static inline npy_intp *quick_arr_intp(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to npy_intp buffer pointer. */
  return (npy_intp *)PyArray_DATA(a);
}

static inline const npy_intp *quick_arr_cintp(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to const npy_intp buffer pointer. */
  return (const npy_intp *)PyArray_DATA(a);
}

static inline npy_bool *quick_arr_bool(PyArrayObject *a)
{
  /* misra-deviation(11.5): NumPy PyArray_DATA void* to npy_bool buffer pointer. */
  return (npy_bool *)PyArray_DATA(a);
}

static inline const double *quick_fields_cf64(const PyArrayObject_fields *f)
{
  /* misra-deviation(11.3): NumPy PyArrayObject_fields char* data to const float64 pointer. */
  return (const double *)f->data;
}

static inline const npy_int64 *quick_fields_ci64(const PyArrayObject_fields *f)
{
  /* misra-deviation(11.3): NumPy PyArrayObject_fields char* data to const npy_int64 pointer. */
  return (const npy_int64 *)f->data;
}

static inline const npy_int32 *quick_fields_ci32(const PyArrayObject_fields *f)
{
  /* misra-deviation(11.3): NumPy PyArrayObject_fields char* data to const npy_int32 pointer. */
  return (const npy_int32 *)f->data;
}

static inline int quick_arr_is_f64_exact(PyObject *x)
{
  PyArrayObject *a = quick_as_arr(x);

  /* misra-deviation(11.5): NumPy PyArray_CheckExact/PyArray_TYPE macro expansion ABI cast. */
  return PyArray_CheckExact(x) && (PyArray_TYPE(a) == (int)NPY_DOUBLE) && PyArray_ISNOTSWAPPED(a);
}

static inline int quick_arr_same_shape(PyArrayObject *a, PyArrayObject *b)
{
  /* misra-deviation(11.5): NumPy PyArray_DIMS macro expansion ABI cast. */
  return (PyArray_NDIM(a) == PyArray_NDIM(b)) && PyArray_CompareLists(PyArray_DIMS(a), PyArray_DIMS(b), PyArray_NDIM(a));
}

static inline PyArrayObject *quick_arr_copy_c(PyObject *x)
{
  /* misra-deviation(11.3): NumPy PyArray_NewCopy PyObject* return to PyArrayObject* ABI cast. */
  return (PyArrayObject *)PyArray_NewCopy(quick_as_arr(x), NPY_CORDER);
}

/* ---- Raw buffer & struct slot pointer views (MISRA 11.3 / 11.5) -------------------- */

static inline int *quick_slot_int(char *base, size_t off)
{
  /* misra-deviation(11.3): Aligned C struct byte-offset slot to int* view. */
  return (int *)&base[off];
}

static inline double *quick_slot_f64(char *base, size_t off)
{
  /* misra-deviation(11.3): Aligned C struct byte-offset slot to double* view. */
  return (double *)&base[off];
}

static inline uint64_t *quick_slot_u64(char *base, size_t idx)
{
  /* misra-deviation(11.3): misra-deviation(11.5): Aligned C struct byte buffer to uint64_t* pointer table. */
  return &((uint64_t *)(void *)base)[idx];
}

static inline const int *quick_buf_cint(const void *p)
{
  /* misra-deviation(11.5): CPython/ctypes void* buffer to const int* view. */
  return (const int *)p;
}

static inline const int64_t *quick_buf_ci64(const void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to const int64_t* view. */
  return (const int64_t *)p;
}

static inline const int32_t *quick_buf_ci32(const void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to const int32_t* view. */
  return (const int32_t *)p;
}

static inline int32_t *quick_buf_i32(void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to int32_t* view. */
  return (int32_t *)p;
}

static inline int64_t *quick_buf_i64(void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to int64_t* view. */
  return (int64_t *)p;
}

static inline uint32_t *quick_buf_u32(void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to uint32_t* view. */
  return (uint32_t *)p;
}

static inline uint64_t *quick_buf_u64(void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to uint64_t* view. */
  return (uint64_t *)p;
}

static inline uint8_t *quick_buf_u8(void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to uint8_t* view. */
  return (uint8_t *)p;
}

static inline const uint8_t *quick_buf_cu8(const void *p)
{
  /* misra-deviation(11.5): CPython Py_buffer void* to const uint8_t* view. */
  return (const uint8_t *)p;
}

/* ---- CPython capsules and PyMem allocators (MISRA 11.5) ---------------------------- */

static inline struct quick_walk_s *quick_capsule_walk(PyObject *cap)
{
  /* misra-deviation(11.5): CPython PyCapsule_GetPointer void* to walk_t*. */
  return PyCapsule_GetPointer(cap, "quick.walk");
}

static inline struct quick_given_s *quick_capsule_given(PyObject *cap)
{
  /* misra-deviation(11.5): CPython PyCapsule_GetPointer void* to given_t*. */
  return PyCapsule_GetPointer(cap, "quick.given");
}

static inline struct quick_step_s *quick_capsule_step(PyObject *cap)
{
  /* misra-deviation(11.5): CPython PyCapsule_GetPointer void* to step_t*. */
  return PyCapsule_GetPointer(cap, "quick.step");
}

static inline struct quick_walk_s *quick_calloc_walk(size_t sz)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to walk_t*. */
  return PyMem_Calloc(1U, sz);
}

static inline struct quick_given_s *quick_calloc_given(size_t sz)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to given_t*. */
  return PyMem_Calloc(1U, sz);
}

static inline struct quick_step_s *quick_calloc_step(size_t sz)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to step_t*. */
  return PyMem_Calloc(1U, sz);
}

static inline struct quick_run_s *quick_calloc_run(size_t sz)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to run_t*. */
  return PyMem_Calloc(1U, sz);
}

static inline struct quick_leaf_s *quick_calloc_leaves(size_t n, size_t sz)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to leaf_t*. */
  return PyMem_Calloc(n, sz);
}

static inline double *quick_calloc_f64(size_t n)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to double*. */
  return PyMem_Calloc(n, sizeof(double));
}

static inline PyObject **quick_calloc_objs(size_t n)
{
  /* misra-deviation(11.5): CPython PyMem_Calloc void* to PyObject**. */
  return PyMem_Calloc(n, sizeof(PyObject *));
}

static inline int64_t *quick_malloc_i64(size_t n)
{
  /* misra-deviation(11.5): CPython PyMem_Malloc void* to int64_t*. */
  return PyMem_Malloc(n * sizeof(int64_t));
}

static inline struct quick_frame_s *quick_realloc_frames(struct quick_frame_s *prev, size_t n, size_t sz)
{
  /* misra-deviation(11.5): CPython PyMem_Realloc void* to frame_t*. */
  return (struct quick_frame_s *)PyMem_Realloc(prev, n * sz);
}

/* ---- Integer <-> pointer & function-pointer ABI bridges (MISRA 11.4 / 11.5 / 11.6) - */

static inline void *quick_from_addr(uint64_t addr)
{
  /* misra-deviation(11.6): ctypes integer address to void* ABI conversion. */
  return (void *)(uintptr_t)addr;
}

static inline double *quick_f64_from_addr(uint64_t addr)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes integer address to double* ABI conversion. */
  return (double *)(uintptr_t)addr;
}

static inline uint64_t quick_ptr_u64(const void *p)
{
  /* misra-deviation(11.4): misra-deviation(11.6): Pointer to uint64_t address slot for ctypes/cache key. */
  return (uint64_t)(uintptr_t)p;
}

static inline void *quick_unconst_f64(const double *p)
{
  /* misra-deviation(11.4): misra-deviation(11.6): NumPy view API requires non-const void* data pointer. */
  return (void *)(uintptr_t)p;
}

static inline PyObject *quick_new_f64_view(PyArray_Descr *descr, int nd, npy_intp *dims, const double *ptr)
{
  /* misra-deviation(11.4): misra-deviation(11.6): NumPy PyArray_NewFromDescr requires void* data pointer. */
  return PyArray_NewFromDescr(&PyArray_Type, descr, nd, dims, NULL, (void *)(uintptr_t)ptr, NPY_ARRAY_CARRAY, NULL);
}

static inline PyObject *quick_new_f64_view_ro(PyArray_Descr *descr, int nd, npy_intp *dims, const double *ptr)
{
  /* misra-deviation(11.4): misra-deviation(11.6): NumPy PyArray_NewFromDescr requires void* data pointer. */
  return PyArray_NewFromDescr(&PyArray_Type, descr, nd, dims, NULL, (void *)(uintptr_t)ptr, NPY_ARRAY_CARRAY_RO, NULL);
}

static inline const int64_t *quick_long_ci64(PyObject *o)
{
  /* misra-deviation(11.5): CPython PyLong_AsVoidPtr void* to const int64_t*. */
  return PyLong_AsVoidPtr(o);
}

static inline uint64_t *quick_long_u64(PyObject *o)
{
  /* misra-deviation(11.5): CPython PyLong_AsVoidPtr void* to uint64_t*. */
  return PyLong_AsVoidPtr(o);
}

static inline const uint64_t *quick_long_cu64(PyObject *o)
{
  /* misra-deviation(11.5): CPython PyLong_AsVoidPtr void* to const uint64_t*. */
  return PyLong_AsVoidPtr(o);
}

static inline double *quick_long_f64(PyObject *o)
{
  /* misra-deviation(11.5): CPython PyLong_AsVoidPtr void* to double*. */
  return (double *)PyLong_AsVoidPtr(o);
}

static inline const int *quick_long_cint(PyObject *o)
{
  /* misra-deviation(11.5): CPython PyLong_AsVoidPtr void* to const int*. */
  return (const int *)PyLong_AsVoidPtr(o);
}

static inline char *quick_long_char(PyObject *o)
{
  /* misra-deviation(11.5): CPython PyLong_AsVoidPtr void* to char* struct base. */
  return (char *)PyLong_AsVoidPtr(o);
}

static inline int quick_call_part_i(void *fn, void *a0, void *a1, void *a2, void *a3, void *a4, void *a5, void *a6,
                                    void *a7)
{
  /* misra-deviation(11.4): misra-deviation(11.6): Dynamic compiled C kernel void* to int-returning function pointer. */
  return ((quick_part_i_t)(uintptr_t)fn)(a0, a1, a2, a3, a4, a5, a6, a7);
}

static inline void quick_call_part_v(void *fn, void *a0, void *a1, void *a2, void *a3, void *a4, void *a5, void *a6,
                                     void *a7)
{
  /* misra-deviation(11.4): misra-deviation(11.6): Dynamic compiled C kernel void* to void-returning function pointer. */
  ((quick_part_v_t)(uintptr_t)fn)(a0, a1, a2, a3, a4, a5, a6, a7);
}

static inline quick_step_fn_t quick_fn_step(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to step_fn_t. */
  return (quick_step_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_beat_fn_t quick_fn_beat(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to beat_fn_t. */
  return (quick_beat_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_paired_fn_t quick_fn_paired(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to paired_fn_t. */
  return (quick_paired_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_avg_fn_t quick_fn_avg(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to avg_fn_t. */
  return (quick_avg_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_drawn_fn_t quick_fn_drawn(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to drawn_fn_t. */
  return (quick_drawn_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_stalest_fn_t quick_fn_stalest(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to stalest_fn_t. */
  return (quick_stalest_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_twist_fn_t quick_fn_twist(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to twist_fn_t. */
  return (quick_twist_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_touch_fn_t quick_fn_touch(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to touch_fn_t. */
  return (quick_touch_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_backs_fn_t quick_fn_backs(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to backs_fn_t. */
  return (quick_backs_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

static inline quick_surety_fn_t quick_fn_surety(PyObject *o)
{
  /* misra-deviation(11.4): misra-deviation(11.6): ctypes function address PyLong to surety_fn_t. */
  return (quick_surety_fn_t)(uintptr_t)PyLong_AsVoidPtr(o);
}

#endif
