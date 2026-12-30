/** world_sto_circuit.h - The STO chain's circuit (world_sto_circuit.c), for the chain alone (world_sto.c). */
#ifndef WORLD_STO_CIRCUIT_H
#define WORLD_STO_CIRCUIT_H

#include "world_sto.h"

static inline double lower(double a, double b)
{
  return (a < b) ? a : b;
}

static inline double upper(double a, double b)
{
  return (a > b) ? a : b;
}

/** `dt` of the circuit, a substep each WORLD_STO_DT with what is over owed to the next, PA10's edges at their instants. */
void world_sto_run(world_sto_t *s, const world_sto_in_t *in, float dt);

#endif /* WORLD_STO_CIRCUIT_H */
