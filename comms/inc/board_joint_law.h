/** board_joint_law.h - A joint's drive law, one source for the board and the world's pass. */

/* The torque from the setpoint carried on at the setpoint's own rate, the joint as its encoder sees it, the
   stiffness, damping and feed (wbc_pass.c the world's). Double precision on both: the H753's FPU is double. */
#ifndef BOARD_JOINT_LAW_H
#define BOARD_JOINT_LAW_H

/** The joint's torque, N m, before its clamp: stiffness `kp` (N m/rad) on the reference `ref` less what is
    `seen` (rad), damping `kd` (N m s/rad) on the reference's rate `rate` less the rate seen `seen_d`
    (rad/s), and the feed `feed` (N m). */
static inline double board_joint_law(double kp, double kd, double ref, double seen, double rate,
                                     double seen_d, double feed)
{
  return ((kp * (ref - seen)) + (kd * (rate - seen_d))) + feed;
}

#endif /* BOARD_JOINT_LAW_H */
