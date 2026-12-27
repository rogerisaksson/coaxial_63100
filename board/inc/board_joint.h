/** board_joint.h - The board as its joint's servo, on the onboard computer's banks. */

/* The banks broadcast on the bus, this unit's slice of each kept; the joint the A1335's shaft angle through the
   gearbox; the torque the joint law's (board_joint_law.h), clamped, as the drive's q current; the state for the
   onboard computer's poll. */
#ifndef BOARD_JOINT_H
#define BOARD_JOINT_H

#include <stdbool.h>
#include <stdint.h>

/** The banks' first holding registers, a unit's i32 two registers up the bus from the bank's (unit 1's)
    first, its high word first: setpoint urad, stiffness mN m/rad, feed mN m, limit mN m, and the q
    current mA a parallel pair's boards are told outright. */
#define BOARD_JOINT_SETPOINT 0x0100U
#define BOARD_JOINT_KP       0x0140U
#define BOARD_JOINT_FEED     0x0180U
#define BOARD_JOINT_LIMIT    0x01C0U
#define BOARD_JOINT_CURRENT  0x0240U
#define BOARD_JOINT_BANKS    5U
/** A bank's span: 0x40 registers. */
#define BOARD_JOINT_BANK_WORDS 0x40U
/** The state's registers, read: angle urad (i32), rate mrad/s (i32), the worst NTC 0.01 C (i16), the
    envelope spent and the derate 1/10000 (u16 each), the status word (u16); then the BNO085's rotation vector
    (i, j, k, real, Q14), its gyro (Q9 rad/s) and accelerometer (Q8 m/s^2), each its own frame's, and its
    status (u16: whether each is had, bits 0-2, the rotation vector's accuracy bits 8-9). */
#define BOARD_JOINT_STATE       0x0200U
#define BOARD_JOINT_STATE_WORDS 19U
/** The board's own, written once a unit: damping uN m s/rad, the gearbox's ratio 1e-6, the joint's torque
    a q amp uN m/A, the joint's zero urad, its BNO085's report interval us (i32 each); a ratio of 0 makes the
    board a pair's, told its current; an interval its BNO085 the robot's attitude, its 9-axis rotation vector,
    gyro and accelerometer reported that often. */
#define BOARD_JOINT_CONFIG       0x0280U
#define BOARD_JOINT_CONFIG_WORDS 10U
/** The board's own command block, its turn round the limb (FC23 writes it and reads the state back in one
    transaction): setpoint urad, stiffness mN m/rad, feed mN m, limit mN m and the q current mA (i32 each, high
    word first) - the banks' order, this board's alone. */
#define BOARD_JOINT_TURN       0x0400U
#define BOARD_JOINT_TURN_WORDS 10U
/** The gate's register, written by FC06. Off: no torque and nothing switched, the bridge open. Shorted: the phases
    through the low sides. Either takes the drive's mode with it, and on gives the mode back - refused, exception 4,
    where the drive will not have it. */
#define BOARD_JOINT_GATE      0x0300U
#define BOARD_JOINT_GATE_OFF  0U
#define BOARD_JOINT_GATE_ON   1U
#define BOARD_JOINT_GATE_SHORT 2U

/** Whether `addr` is a joint register a write may land on, and a read on. */
bool Board_JointWritable(uint16_t addr);
bool Board_JointReadable(uint16_t addr);

/** A word written at `addr` (a bank's, the config's or the gate's) for unit `unit` (this board's): another
    unit's slice of a bank is passed over. 0, or a Modbus exception code. */
uint8_t Board_JointWrite(uint8_t unit, uint16_t addr, uint16_t value);

/** The state's or the config's word at `addr`. */
uint16_t Board_JointRead(uint16_t addr);

/** The joint's law a sample of `ts` s on (the drive's interrupt): its angle and rate seen, its torque asked as
    the drive's q current (A). False while the joint is not driven: unconfigured, no setpoint yet, or its gate
    off. */
bool Board_JointTick(float ts, float *iq_amps);

#endif /* BOARD_JOINT_H */
