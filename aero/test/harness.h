/** harness.h - The flat C API harness.c lays over aero/, as tools/cores/aero.py binds it. */
#ifndef AERO_HARNESS_H
#define AERO_HARNESS_H

#include "aero.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API unsigned aeh_size(int which);
API void aeh_row(const aero_t *s, int row, float out[AERO_MODES + AERO_AXES]);
API void aeh_held(const aero_t *s, float out[AERO_ROTORS]);

#endif /* AERO_HARNESS_H */
