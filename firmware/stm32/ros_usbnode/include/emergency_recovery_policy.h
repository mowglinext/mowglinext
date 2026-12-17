#ifndef EMERGENCY_RECOVERY_POLICY_H
#define EMERGENCY_RECOVERY_POLICY_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "emergency_clear_policy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Maximum wheel linear speed [m/s] allowed during remote emergency recovery
 * crawl. Firmware enforces this hard cap regardless of host commands. */
#define EMERGENCY_RECOVERY_MAX_WHEEL_MPS 0.15f

/* Dead-man timeout [ms]: if no fresh PKT_ID_CMD_RECOVERY_VEL arrives within
 * this window, recovery motion stops immediately. */
#define EMERGENCY_RECOVERY_TIMEOUT_MS 250u

typedef struct {
  uint8_t emergency_latched;
  uint8_t onboard_i2c_healthy;
  EmergencyPhysicalInputs inputs;
  uint8_t blade_target_on;
  uint8_t blade_active;
  uint16_t blade_rpm;
  uint8_t charging;
} EmergencyRecoveryEligibilityInputs;

/* Returns true iff the robot is in an emergency state eligible for slow,
 * blade-off remote recovery crawl.
 *
 * Allowed ONLY when:
 *  - An emergency is latched,
 *  - Onboard safety I2C accelerometer is healthy (no 0x40 sensor fault),
 *  - Neither physical STOP button (yellow/white) is pressed,
 *  - Both wheels are NOT lifted simultaneously (robot is not being carried),
 *  - At least one eligible trigger is active: single wheel lift (blue XOR red)
 *    OR mechanical/accelerometer tilt,
 *  - Blade is commanded OFF, inactive, and at 0 RPM,
 *  - Robot is not charging on the dock. */
static inline bool emergency_recovery_is_eligible(
    EmergencyRecoveryEligibilityInputs in) {
  if (!in.emergency_latched || !in.onboard_i2c_healthy || in.charging) {
    return false;
  }
  if (in.blade_target_on || in.blade_active || in.blade_rpm != 0u) {
    return false;
  }
  if (in.inputs.stop_yellow || in.inputs.stop_white) {
    return false;
  }
  const bool lift_blue = in.inputs.wheel_lift_blue != 0u;
  const bool lift_red = in.inputs.wheel_lift_red != 0u;
  if (lift_blue && lift_red) {
    return false;
  }
  const bool single_wheel_lift = (lift_blue != lift_red);
  const bool tilt_active =
      (in.inputs.mechanical_tilt != 0u) ||
      (in.inputs.accelerometer_tilt != 0u);
  return single_wheel_lift || tilt_active;
}

/* Returns true iff a recovery velocity command received at last_tick is still
 * inside the dead-man timeout window. */
static inline bool emergency_recovery_is_fresh(uint32_t now_ms,
                                               uint32_t last_tick_ms,
                                               uint8_t seen,
                                               uint32_t timeout_ms) {
  if (!seen) {
    return false;
  }
  return (uint32_t)(now_ms - last_tick_ms) <= timeout_ms;
}

/* Clamps a per-wheel recovery velocity target [m/s] to the stricter of
 * EMERGENCY_RECOVERY_MAX_WHEEL_MPS and max_mps. Non-finite values yield 0. */
static inline float emergency_recovery_clamp_wheel_mps(float wheel_mps,
                                                       float max_mps) {
  if (!isfinite(wheel_mps) || !isfinite(max_mps) || max_mps <= 0.0f) {
    return 0.0f;
  }
  float cap = EMERGENCY_RECOVERY_MAX_WHEEL_MPS;
  if (max_mps < cap) {
    cap = max_mps;
  }
  if (wheel_mps > cap) {
    return cap;
  }
  if (wheel_mps < -cap) {
    return -cap;
  }
  return wheel_mps;
}

#ifdef __cplusplus
}
#endif

#endif /* EMERGENCY_RECOVERY_POLICY_H */
