/** daq_sums.h - The limits a record's sum is held to, for the engine and its test signal. */
#ifndef DAQ_SUMS_H
#define DAQ_SUMS_H

#define DAQ_SUM_MIN_F    (-2147483648.0f)   /* counts: INT32_MIN, a float's exactly */
#define DAQ_SUM_MAX_F    2147483520.0f      /* counts: the largest float under INT32_MAX, 2^31 - 128 */

#endif /* DAQ_SUMS_H */
