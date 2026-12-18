#ifndef META_DRONE_ESC_RANGE_H
#define META_DRONE_ESC_RANGE_H

static constexpr int ESC_MIN_US = 1000;
static constexpr int ESC_MAX_US = 2000;
// Keep the motor outputs above the lowest observed unreliable operating range.
// This is the armed flight floor; disarmed/ESC startup remains at 1000 us.
// It does not replace the ESC manufacturer's endpoint-calibration procedure.
static constexpr int ESC_MIN_FLIGHT_US = 1375;
// GPIO27 / Motor 2 and GPIO33 / Motor 3 need a lower tested flight floor.
static constexpr int ESC_MIN_FLIGHT_M2_US = 1275;
static constexpr int ESC_MIN_FLIGHT_M3_US = 1275;

#endif
