#ifndef __EMERGENCY_H
#define __EMERGENCY_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

uint8_t Emergency_State(void);
void Emergency_SetState(uint8_t new_emergency_state);
void Emergency_OnboardSensorFault(void);
/* Firmware-authoritative final gate for slow, blade-off remote recovery drive
 * during an eligible emergency (single wheel lift or tilt). Implemented in
 * cpp_main.cpp where both emergency sensors and recovery dead-man state live. */
uint8_t Emergency_RecoveryOutputAuthorized(void);
int Emergency_Tilt(void);
int Emergency_StopButtonYellow(void);
int Emergency_StopButtonWhite(void);
int Emergency_WheelLiftBlue(void);
int Emergency_WheelLiftRed(void);
int Emergency_LowZAccelerometer(void);
void EmergencyController(void);
void Emergency_Init(void);
/* Runtime emergency-sensor timeouts (fw_params, protocol v7). Each is clamped
 * to its absolute envelope in fw_param_catalog.h; the compile-time values are
 * the default when no persisted or host value exists. */
void emergency_set_timeouts(uint32_t one_wheel_lift_ms,
                            uint32_t both_wheels_lift_ms, uint32_t tilt_ms,
                            uint32_t stop_button_ms, uint32_t play_clear_ms);

#ifdef __cplusplus
}
#endif

#endif  /* __EMERGENCY_H */
