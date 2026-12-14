/** wbc_soa.h - the kernel's SoA ABI (ast_to_soa_lowering.lisp, machine.texts.lowering): a bank of floats on
    64-byte lines a tuner lowers a gait into and the robot's loop reads. The text's fields at its
    offsets, SI; a float a node where a field is each node's (the robot's nominal gait's nodes, in its
    order); a biquad a node, a column a coefficient or state; the manifolds' weights; the body
    schema's capsules, a column a coordinate. A bank rides machine.process.rcu's table as its words.
    */
#ifndef WBC_SOA_H
#define WBC_SOA_H

#include <stddef.h>

#define WBC_SOA_LINE 64
/** Floats a line: a node column's room. */
#define WBC_SOA_NODES 16
/** The capsules' room: the schema's 18 and its 4 payload slots on whole lines. */
#define WBC_SOA_CAPSULES 32

typedef struct
{
  _Alignas(WBC_SOA_LINE) float hz; /**< the robot's clock, Hz */
  float duty;                      /**< the robot's stance's share of a stride */
  float clock_[14];
  float sole_stack; /**< m */
  float plantar_[15];
  float track;      /**< m */
  float stride;
  float clearance;
  float tarsal_[13];
  float free_[16];
  float dc_offset[4 * WBC_SOA_NODES]; /**< rad, a node each */
  float gamma;                        /**< the robot's capture point's barrier, 1/s */
  float capture_margin;               /**< m */
  float barrier_[14];
  float eta;            /**< the wayfinder's ECBF pullback */
  float shin_clearance; /**< m */
  float wayfinder_[14];
  float b0[WBC_SOA_NODES];
  float b1[WBC_SOA_NODES];
  float b2[WBC_SOA_NODES];
  float a1[WBC_SOA_NODES];
  float a2[WBC_SOA_NODES];
  float s1[WBC_SOA_NODES];
  float s2[WBC_SOA_NODES];
  float weight[WBC_SOA_NODES];                               /**< each manifold's */
  float p0[3][WBC_SOA_CAPSULES];                             /**< m, in its segment's frame */
  float p1[3][WBC_SOA_CAPSULES];
  float r0[WBC_SOA_CAPSULES];                                /**< m */
  float r1[WBC_SOA_CAPSULES];
} wbc_soa_t;

/* The text's offsets (*abi-field-descriptors*). */
_Static_assert(offsetof(wbc_soa_t, hz) == 0x0000U, "bpm");
_Static_assert(offsetof(wbc_soa_t, duty) == 0x0004U, "stance-duty-pwm");
_Static_assert(offsetof(wbc_soa_t, sole_stack) == 0x0040U, "sole-stack-z-mm");
_Static_assert(offsetof(wbc_soa_t, track) == 0x0080U, "track-width-mm");
_Static_assert(offsetof(wbc_soa_t, stride) == 0x0084U, "stride-length-mm");
_Static_assert(offsetof(wbc_soa_t, clearance) == 0x0088U, "swing-clearance-z-mm");
_Static_assert(offsetof(wbc_soa_t, dc_offset) == 0x0100U, "dc-offset-rad");
_Static_assert(offsetof(wbc_soa_t, gamma) == 0x0200U, "barrier-gamma");
_Static_assert(offsetof(wbc_soa_t, capture_margin) == 0x0204U, "min-capture-margin-mm");
_Static_assert(offsetof(wbc_soa_t, eta) == 0x0240U, "ecbf-pullback-stiffness-eta");
_Static_assert(offsetof(wbc_soa_t, shin_clearance) == 0x0244U, "min-shin-clearance-mm");
_Static_assert(((offsetof(wbc_soa_t, b0) % (size_t)WBC_SOA_LINE) == 0U)
                   && ((offsetof(wbc_soa_t, weight) % (size_t)WBC_SOA_LINE) == 0U)
                   && ((offsetof(wbc_soa_t, p0) % (size_t)WBC_SOA_LINE) == 0U)
                   && ((sizeof(wbc_soa_t) % (size_t)WBC_SOA_LINE) == 0U),
               "each column on its own lines");

/** The robot's loop's pass of node `k`'s biquad of bank `b` on `x`, direct form II transposed: its
    output, its states advanced. */
float wbc_soa_biquad(wbc_soa_t *b, int k, float x);

#endif
