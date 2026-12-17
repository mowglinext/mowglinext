/**
 ******************************************************************************
 * @file    cpp_main.cpp
 * @author  Georg Swoboda <cn@warp.at>
 * @date    21/09/2022
 * @version 2.0.0
 * @brief   COBS protocol bridge — replaces rosserial with direct COBS packets
 ******************************************************************************
 *
 * Migration from rosserial to COBS:
 *   - All ROS topic publish/subscribe removed
 *   - All ROS service servers/clients removed
 *   - ros::NodeHandle replaced by mowgli_comms COBS layer
 *   - USB CDC RX feeds mowgli_comms_process_rx() instead of ringbuffer
 *   - Packet send uses mowgli_comms_send_*() convenience wrappers
 *   - cmd_vel timeout uses HAL_GetTick() instead of nh.now()
 *
 ******************************************************************************
 */

#include "adc.h"
#include "board.h"
#include "main.h"

#include "blademotor.h"
#include "actuator_authorization.h"
#include "charger.h"
#include "drivemotor.h"
#include "emergency.h"
#include "emergency_recovery_policy.h"
#include "blade_emergency_policy.hpp"
#include "heartbeat_emergency_policy.hpp"
#include "motor_output_safety.hpp"
#include "nbt.h"
#include "panel.h"
#include "pid.hpp"
#include "stm32f_board_hal.h"
#include "ultrasonic_sensor.h"
#include <cpp_main.h>

// USB CDC
#include "usbd_cdc_if.h"

// COBS protocol (replaces rosserial)
#include "mowgli_comms.h"
#include "mowgli_protocol.h"
#include "drive_tuning_defaults.h"
#include "fw_params.h"
#include "fw_param_reset.h"
#include "i2c.h"
#include "cmd_vel_safety.hpp"

// Math
#include <cmath>
#include <cstring>

// IMU
#include "imu/imu.h"

#ifdef OPTION_PERIMETER
#include "perimeter.h"
#endif

/* ---------------------------------------------------------------------------
 * Timer intervals
 * ---------------------------------------------------------------------------*/
/*
 * 10 ms (100 Hz) IMU rate. The MEMS sensor (LSM6DS33 / WT901 / LIS3MDL)
 * I2C read takes <1 ms, leaving plenty of CPU headroom in the 10 ms
 * window. At 115200 baud the additional ~50-byte IMU packet costs
 * ~4 ms wire time per second, so total serial usage stays comfortably
 * under the 11.5 KB/s budget alongside the existing 47 Hz odom and
 * 4 Hz status streams.
 */
#define IMU_NBT_TIME_MS 10
#define MOTORS_NBT_TIME_MS 20
#define STATUS_NBT_TIME_MS 250
#define PANEL_NBT_TIME_MS 100
#define LED_NBT_TIME_MS 1000
#define BLADE_NBT_TIME_MS 250

/* ---------------------------------------------------------------------------
 * Drive motor control state
 * ---------------------------------------------------------------------------*/
/* Target wheel velocities written by on_cmd_vel (ISR context) and read by
 * motors_handler() at MOTORS_NBT_TIME_MS cadence. Replaces the previous
 * "ISR writes PWM directly" path so motors_handler can run a wheel-level
 * PI loop using encoder feedback instead of forwarding an open-loop
 * cmd_vel × PWM_PER_MPS mapping. */
static volatile float left_target_mps = 0.0f;
static volatile float right_target_mps = 0.0f;

/* PWM ultimately sent to the PAC5210. Output of the PI loop in motors_handler;
 * legacy globals kept under the same names so the snapshot+watchdog logic
 * downstream is unchanged. */
static int16_t left_pwm_signed = 0;
static int16_t right_pwm_signed = 0;

/* ---------------------------------------------------------------------------
 * Wheel-level PI controller
 * ---------------------------------------------------------------------------
 * Brushed-DC motors driven by the PAC5210 have a hard static-friction
 * deadband (~PWM 40). Open-loop cmd_vel × PWM_PER_MPS produces PWM=2 for
 * a 0.05 m/s target — well below deadband, motors buzz, the chassis
 * doesn't move. We can't fix the motor physics but we CAN bridge the
 * deadband with closed-loop feedback: while the target says "move" and
 * the encoder says "stalled", the PI integrator ramps PWM up until the
 * motor breaks free, then settles around whatever PWM keeps the wheel
 * at target speed.
 *
 * Run at MOTORS_NBT_TIME_MS = 20 ms (50 Hz). Encoder feedback comes from
 * left_ticks_signed / right_ticks_signed (signed cumulative ticks
 * maintained by drivemotor.c, already direction-aware).
 *
 * Output = feedforward (target × PWM_PER_MPS, preserves the open-loop
 * behaviour above deadband) + Kp × error + integral_pwm. The integral is
 * stored pre-multiplied by Ki for trivial anti-windup.
 *
 * Set USE_WHEEL_PI to 0 to fall back to open-loop forwarding for
 * debugging / hardware bring-up. */
#define USE_WHEEL_PI 1
/* Power-on gains: drive_tuning_defaults.h. The live gains come from fw_params
 * (flash, then the host) — see apply_drive_params(). */
#define WHEEL_PI_DT_S (MOTORS_NBT_TIME_MS / 1000.0f)
/* Per-wheel velocity PI — battle-tested PX4 PID core (pid.hpp). Gains/limits
 * set once in init_ROS(). The integrator (kept inside the PID object) is what
 * bridges the static-friction deadband; output is the closed-loop PWM trim
 * added to the open-loop feedforward below. */
static PID left_wheel_pid;
static PID right_wheel_pid;
static int32_t prev_left_ticks_signed_pi = 0;
static int32_t prev_right_ticks_signed_pi = 0;
static float prev_left_target_mps = 0.0f;
static float prev_right_target_mps = 0.0f;

/* ---------------------------------------------------------------------------
 * Firmware-level anti-dig (task #46). ALWAYS active, in every mode, and
 * un-bypassable by any ROS controller: motors_handler drives the wheels for
 * docking, mowing AND transit alike (opennav_docking's cmd_vel arrives on the
 * same PKT_ID_CMD_VEL path), so cutting power here catches the "stuck wheels
 * keep spinning and dig holes in the lawn" failure that the FTC-level
 * anti-wheelspin (host, coverage-only) never sees. Per wheel: if it is
 * COMMANDED to move (|target| > MIN_TARGET) and the loop is actually PUSHING
 * (|PWM| > MIN_ABS_PWM — the PI integrator has wound past the deadband) but the
 * encoder logs LESS THAN PROGRESS_FRACTION of the travel the COMMANDED speed
 * implies over WINDOW_MS, latch the wheel OFF (force PWM 0) until the command
 * clears. Only ever REDUCES output.
 *
 * 2026-07-21: the test is now EXPECTED-vs-ACTUAL, not an absolute floor. The
 * old gate reset the window whenever the wheel travelled >= a fixed 0.03 m
 * within it, so a robot slowly PLOWING an obstacle (any creep above that floor,
 * trivially reachable on soft turf) reset forever and never latched -> it dug
 * continuously. Comparing actual travel to the distance the *commanded* speed
 * implies closes that loophole: a wheel plowing at a small fraction of its
 * command never clears PROGRESS_FRACTION and therefore latches, while a wheel
 * that keeps up with its command (any speed, any load) is left alone. The
 * fraction (not an absolute distance) is also self-scaling to the command, so a
 * slow legitimate dock creep at, say, 0.03 m/s is judged against 0.03 m/s of
 * expected travel — not against a fixed bar it would fail. */
#define ANTIDIG_WINDOW_MS 1500u          /* sustained plow/stall before cut [ms] (was 2500) */
#define ANTIDIG_MIN_TARGET_MPS 0.02f     /* below this the wheel isn't "commanded" */
#define ANTIDIG_MIN_ABS_PWM 60           /* below this it isn't really "pushing" (deadband ~40) */
#define ANTIDIG_PROGRESS_FRACTION 0.30f  /* latch if actual travel < 30% of commanded travel over the window */
static uint32_t l_dig_stall_ms = 0u;
static uint32_t r_dig_stall_ms = 0u;
static int32_t l_dig_stall_ticks = 0;     /* actual |ticks| accumulated over the window */
static int32_t r_dig_stall_ticks = 0;
static float l_dig_exp_ticks = 0.0f;      /* commanded-speed "expected" ticks over the window */
static float r_dig_exp_ticks = 0.0f;
static bool l_dig_latched = false;
static bool r_dig_latched = false;

/* Open-loop feedforward velocity->PWM scale. Runtime copy of the board.h
 * PWM_PER_MPS default, set from fw_params (FW_PARAM_PWM_PER_MPS). */
static volatile float g_pwm_per_mps = (float)PWM_PER_MPS;

/* Runtime wheel base (centre-to-centre track) used by the differential-drive
 * inverse kinematics. Seeded with the board.h/template WHEEL_BASE, then set from
 * fw_params (FW_PARAM_WHEEL_BASE).
 * The runtime max-speed cap lives in drivemotor.c (g_max_mps / DRIVEMOTOR_*MaxMps)
 * because it is also consumed there for the anti-dig frame ceiling. */
static volatile float g_wheel_base = (float)WHEEL_BASE;

/* ---------------------------------------------------------------------------
 * Gyro-local closed yaw-rate loop (Option C).
 *
 * The per-wheel PIs below regulate each wheel's SPEED independently, so the
 * chassis yaw rate was only their emergent difference — on soft/uneven turf the
 * actual yaw lagged/overshot the commanded wz (the weave). This loop closes a
 * real regulator on (commanded wz − measured gyro wz) at the 50 Hz motor
 * cadence and injects the correction as a SYMMETRIC differential velocity trim
 * (+right / −left), i.e. it rotates the robot WITHOUT changing mean forward
 * speed. Consequences of "symmetric": it never fights the host-side
 * anti-wheelspin forward-speed easing (that only scales vx), and it only shifts
 * the per-wheel PI setpoints (their deadband-bridging integrators still run).
 *
 * SAFETY: firmware stays the sole blade authority; this loop only shapes drive.
 * Fail-safe by construction — on gyro read failure, hard_stop, or disable, the
 * trim is 0 and the yaw integrator is reset, degrading to today's open-diff
 * behaviour. The trim is hard-clamped to ±g_yaw_trim_limit_mps (also the PID
 * output limit), so even a wrong gyro_sign (positive feedback) can only add a
 * bounded differential the per-wheel loops still cap at ±MAX_MPS — a bounded
 * veer, never an unbounded spin. Gains/sign/enable are runtime-tunable via
 * PKT_ID_SET_YAW_PID. */
/* Power-on gains/limit: drive_tuning_defaults.h (YAW_PI_*_DEFAULT). */
/* Integral term is clamped TIGHTER than the total trim (leaves headroom for the
 * P term and limits integral-driven overshoot/hunting). */
#define YAW_INT_LIMIT_FRAC 0.60f
/* Turn-exit anti-windup (task #37): when |commanded wz| falls from clearly
 * turning (> HI) to nearly straight (< LO) in one step, dump the integrator so
 * the wind-up built up through a U-turn doesn't drive a lingering differential
 * on the straight that follows (the reported post-U-turn wiggle). */
#define YAW_TURN_EXIT_HI_RADPS 0.40f
#define YAW_TURN_EXIT_LO_RADPS 0.15f
/* Low-speed authority scaling (task #37): below REF forward speed the yaw
 * correction (trim + a per-cycle integral leak) is scaled toward FLOOR so the
 * loop doesn't hunt on gyro noise when nearly stopped at the dock. The base
 * rotation still comes from the IK feedforward (snap targets), so an in-place
 * PRE_ROTATE pivot — commanded vx≈0 — is unaffected; only the closed-loop
 * correction is de-rated. On straights (vx ≥ REF) the scale is 1.0, so the
 * working straight-line weave rejection is untouched. */
#define YAW_LOWSPEED_REF_MPS 0.15f
#define YAW_LOWSPEED_FLOOR 0.25f
#define YAW_INT_LEAK_AT_FLOOR 0.90f /* per-cycle integral retain factor at FLOOR authority */
/* Anti-self-oscillation (task #39): the loop was self-exciting a ~2-4 Hz yaw
 * limit-cycle against the wheel deadband/stiction while the command was smooth
 * (~0.15 Hz). Two damping terms, both only REDUCE aggressiveness:
 *  - 1st-order IIR low-pass on the gyro feedback: alpha = dt / (RC + dt). At the
 *    50 Hz (dt=20 ms) motor rate, alpha=0.30 → RC≈47 ms → cutoff ≈ 3.4 Hz: it
 *    attenuates the 2-4 Hz self-oscillation the loop was chasing while adding
 *    little phase lag at the ~0.15 Hz of a real turn.
 *  - Slew-rate limit on the injected trim: caps |Δtrim| per 20 ms cycle so the
 *    output can't snap across the wheel deadband and re-excite the cycle. At
 *    0.03 m/s/cycle, full-scale (±0.15) takes ~5 cycles (100 ms) — invisible to a
 *    0.15 Hz command, fatal to a 2-4 Hz one. */
#define YAW_GYRO_LP_ALPHA 0.30f
#define YAW_TRIM_SLEW_MPS_PER_CYCLE 0.03f
static PID yaw_pid;
static float prev_yaw_trim_mps = 0.0f;
static float prev_applied_yaw_trim_mps = 0.0f; /* last trim actually injected (slew-limit state) */
static float yaw_gyro_filt = 0.0f;             /* low-passed gyro yaw rate [rad/s] */
static uint8_t yaw_gyro_filt_valid = 0u;       /* 0 until the IIR is seeded after a reset */
static float prev_cmd_wz = 0.0f;
static volatile float cmd_wz = 0.0f; /* commanded yaw rate [rad/s], set by on_cmd_vel */
static volatile uint8_t g_yaw_loop_enabled = 1;   /* default on for A/B */
static volatile float g_yaw_gyro_sign = 1.0f;     /* gyro Z sign vs robot +yaw */
static volatile float g_yaw_trim_limit_mps = YAW_TRIM_LIMIT_MPS_DEFAULT;
/* Host-measured mean at-rest gyro-Z bias [rad/s], raw sensor frame. Subtracted
 * before the sign multiply so open-loop moves (BackUp) hold a true straight line
 * instead of tracing the bias as an arc. 0 until the host sends it
 * (FW_PARAM_YAW_GYRO_BIAS_RADPS, never persisted: re-measured on every dock). */
static volatile float g_yaw_gyro_bias = 0.0f;

/* ---------------------------------------------------------------------------
 * Blade motor control state
 * ---------------------------------------------------------------------------*/
static volatile uint8_t target_blade_on_off = 0;
static volatile uint32_t target_blade_authorization_epoch = 0;
static volatile uint32_t cmd_vel_authorization_epoch = 0;
static volatile uint32_t host_zero_phase_sequence = 0u;
static volatile uint8_t host_zero_motion_intent = 0u;
static volatile uint8_t host_yaw_inhibit = 1u;
static mowgli_motor_safety::LinkRearmState motor_link_rearm_state{};
static volatile uint8_t motor_link_rearm_required = 1u;
static uint8_t blade_on_off = 0;
static uint8_t blade_direction = 0;

/* ---------------------------------------------------------------------------
 * cmd_vel timeout tracking (replaces ros::Time)
 * ---------------------------------------------------------------------------*/
static volatile uint32_t last_cmd_vel_tick = 0;
static volatile uint8_t valid_cmd_vel_seen = 0u;

/* Remote emergency recovery crawl state (blade-off, single-wheel-lift or tilt
 * only, hard-capped at EMERGENCY_RECOVERY_MAX_WHEEL_MPS with a 250 ms dead-man).
 * Kept completely separate from normal cmd_vel so ordinary navigation/teleop
 * can never drive the wheels during an emergency. */
static volatile float recovery_left_target_mps = 0.0f;
static volatile float recovery_right_target_mps = 0.0f;
static volatile uint32_t last_recovery_cmd_tick = 0u;
static volatile uint8_t valid_recovery_cmd_seen = 0u;

/* ---------------------------------------------------------------------------
 * High-level state received from host
 * ---------------------------------------------------------------------------*/
static uint8_t hl_current_mode = 0;
static uint8_t hl_gps_quality = 0;

/* ---------------------------------------------------------------------------
 * Heartbeat watchdog
 * ---------------------------------------------------------------------------*/
static volatile uint32_t last_heartbeat_tick = 0;
static volatile uint8_t heartbeat_seen = 0u;
#define CMD_VEL_TIMEOUT_MS 200u
#define HEARTBEAT_TIMEOUT_MS 2000u

/* True when the CURRENTLY latched emergency was raised SOLELY by the heartbeat
 * watchdog (host comms lost), with no physical safety sensor asserted. A pure
 * comms-loss latch is a fail-safe stop, not a physical hazard, so it is
 * auto-cleared when heartbeats resume (and no sensor is asserted) instead of
 * stranding the robot until a manual play-button / GUI reset. A physical
 * trigger (e-stop button, lift, tilt) clears this flag so its latch still
 * requires an explicit operator release. The blade stays cut throughout — it
 * only re-arms on an explicit CMD_BLADE after the emergency clears. */
static volatile bool heartbeat_only_latch = false;

/* Any physical safety sensor currently asserted? Firmware is the sole safety
 * authority; this gates every automatic emergency clear. */
static inline bool any_physical_emergency(void) {
  return Emergency_StopButtonYellow() || Emergency_StopButtonWhite() ||
         Emergency_WheelLiftBlue() || Emergency_WheelLiftRed() ||
         Emergency_Tilt() || Emergency_LowZAccelerometer();
}

static inline bool emergency_recovery_eligible_now(void) {
  const EmergencyRecoveryEligibilityInputs in = {
      Emergency_State() != 0u ? 1u : 0u,
      I2C_OnboardHealthy() ? 1u : 0u,
      {
          (uint8_t)Emergency_StopButtonYellow(),
          (uint8_t)Emergency_StopButtonWhite(),
          (uint8_t)Emergency_WheelLiftBlue(),
          (uint8_t)Emergency_WheelLiftRed(),
          (uint8_t)Emergency_Tilt(),
          (uint8_t)Emergency_LowZAccelerometer(),
      },
      target_blade_on_off,
      BLADEMOTOR_bActivated ? 1u : 0u,
      BLADEMOTOR_u16RPM,
      chargecontrol_is_charging != 0 ? 1u : 0u,
  };
  return emergency_recovery_is_eligible(in);
}

extern "C" uint8_t Emergency_RecoveryOutputAuthorized(void) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const bool eligible = emergency_recovery_eligible_now();
  const bool fresh = emergency_recovery_is_fresh(
      HAL_GetTick(), last_recovery_cmd_tick, valid_recovery_cmd_seen,
      EMERGENCY_RECOVERY_TIMEOUT_MS);
  const bool non_zero =
      (recovery_left_target_mps != 0.0f) || (recovery_right_target_mps != 0.0f);
  const bool authorized = eligible && fresh && non_zero &&
                          (motor_link_rearm_required == 0u);
  __set_PRIMASK(primask);
  return authorized ? 1u : 0u;
}

/* ---------------------------------------------------------------------------
 * Reboot flag
 * ---------------------------------------------------------------------------*/
static bool reboot_flag = false;

/* ---------------------------------------------------------------------------
 * Non-blocking timers
 * ---------------------------------------------------------------------------*/
static nbt_t motors_nbt;
static nbt_t panel_nbt;
static nbt_t imu_nbt;
static nbt_t status_nbt;
static nbt_t led_nbt;
static nbt_t blade_nbt;

/* ---------------------------------------------------------------------------
 * Odometry timing
 * ---------------------------------------------------------------------------*/
static uint32_t last_odom_tick = 0;

/* Forward declarations */
static void update_blade_led(void);

/* ---------------------------------------------------------------------------
 * Broadcast backpressure helpers
 * ---------------------------------------------------------------------------*/
static inline bool nbt_due(const nbt_t *nbt, const uint32_t now_tick) {
  return (now_tick - nbt->previousMillis) > nbt->timeout;
}

static inline void nbt_consume(nbt_t *nbt, const uint32_t now_tick) {
  nbt->previousMillis = now_tick;
}

static inline uint32_t usb_cdc_framed_packet_size(const size_t raw_packet_size) {
  /* All current packets are far below 254 bytes, so COBS adds at most one
   * overhead byte. Framed wire size = leading 0x00 + encoded payload + trailing
   * 0x00 <= raw + 3. */
  return (uint32_t)raw_packet_size + 3u;
}

static inline bool usb_cdc_can_queue_bytes(const uint32_t wire_bytes) {
  return CDC_TXQueue_GetWriteAvailable() >= wire_bytes;
}

static inline bool usb_cdc_should_send_telemetry_packet(
    const uint32_t wire_bytes) {
  if (!CDC_ShouldSendTelemetry()) {
    return false;
  }

  if (!usb_cdc_can_queue_bytes(wire_bytes)) {
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_CDC_TX_QUEUE_FULL);
    return false;
  }

  return true;
}

/* ---------------------------------------------------------------------------
 * COBS packet handlers (Host -> Firmware)
 * ---------------------------------------------------------------------------*/

static void on_heartbeat(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_heartbeat_t) - 2u) {
    return;
  }

  const pkt_heartbeat_t *pkt = reinterpret_cast<const pkt_heartbeat_t *>(data);

  last_heartbeat_tick = HAL_GetTick();
  heartbeat_seen = 1u;

  const bool emergency_requested = pkt->emergency_requested != 0u;
  const bool emergency_release_requested =
      pkt->emergency_release_requested != 0u;
  const bool watchdog_latch_active =
      heartbeat_only_latch && Emergency_State() == 1u;
  /* A STOP request needs no sensor read: it always wins. This preserves the
   * previous sensor-read conditions for all other inputs. */
  const bool physical_emergency =
      !emergency_requested &&
      (watchdog_latch_active || emergency_release_requested) &&
      any_physical_emergency();
  const HeartbeatEmergencyDecision decision = decide_heartbeat_emergency(
      emergency_requested, emergency_release_requested, physical_emergency,
      watchdog_latch_active);

  switch (decision.action) {
    case HeartbeatEmergencyAction::Assert:
      Emergency_SetState(1);
      break;
    case HeartbeatEmergencyAction::Release:
      Emergency_SetState(0);
      break;
    case HeartbeatEmergencyAction::AutoClearWatchdog:
      Emergency_SetState(0);
      debug_printf("heartbeat resumed: comms-loss emergency auto-cleared\r\n");
      break;
    case HeartbeatEmergencyAction::Unchanged:
      break;
  }

  if (decision.clear_heartbeat_only_latch) {
    heartbeat_only_latch = false;
  }

  if (emergency_release_requested && !emergency_requested &&
      physical_emergency) {
    debug_printf("emergency release rejected: physical sensor still active\r\n");
  }
}

static void on_cmd_vel(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_cmd_vel_t) - 2u) {
    return;
  }

  const pkt_cmd_vel_t *pkt = reinterpret_cast<const pkt_cmd_vel_t *>(data);

  const float vx = pkt->linear_x;
  const float wz = pkt->angular_z;

  /* Firmware is the final safety authority.  Validate before refreshing the
   * watchdog: NaN defeats ordinary >/< clamps, and an invalid packet must
   * never preserve or refresh a motion target.  Clear all command state so a
   * malformed packet deterministically stops the next motor cycle. */
  mowgli_cmd_vel::SafetyState safety_state{
      cmd_wz, left_target_mps, right_target_mps, last_cmd_vel_tick};
  if (!mowgli_cmd_vel::apply_safety_for_mode(
          vx, wz, HAL_GetTick(),
          main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE, safety_state)) {
    cmd_wz = safety_state.cmd_wz;
    left_target_mps = safety_state.left_target_mps;
    right_target_mps = safety_state.right_target_mps;
    host_zero_motion_intent = safety_state.zero_motion_intent ? 1u : 0u;
    host_yaw_inhibit = 1u;
    valid_cmd_vel_seen = 0u;
    DRIVEMOTOR_SetHostZeroMotionIntent(1u);
    return;
  }

  const bool zero_motion = safety_state.zero_motion_intent;
  const bool idle = main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE;
  uint32_t accepted_authorization_epoch = 0u;
  const uint32_t authorization_primask = __get_PRIMASK();
  __disable_irq();
  const bool safety_boundary_active =
      mowgli_cmd_vel::authorization_boundary_active(
          idle, zero_motion, Emergency_State() != 0u);
  const bool drive_command_accepted =
      ActuatorAuthorization_AcceptDriveCommand(
          zero_motion, safety_boundary_active,
          &accepted_authorization_epoch);
  __set_PRIMASK(authorization_primask);
  if (!drive_command_accepted) {
    cmd_wz = 0.0f;
    left_target_mps = 0.0f;
    right_target_mps = 0.0f;
    host_zero_motion_intent = 1u;
    host_yaw_inhibit = 1u;
    valid_cmd_vel_seen = 0u;
    DRIVEMOTOR_SetHostZeroMotionIntent(1u);
    return;
  }

  if (idle) {
    /* A zero observed in IDLE satisfies only the fresh-zero re-arm phase.
     * The IDLE/emergency gates still hold the physical output at zero, and
     * this path must not make blade commands look fresh or extend motion TTL. */
    cmd_vel_authorization_epoch = accepted_authorization_epoch;
    cmd_wz = 0.0f;
    left_target_mps = 0.0f;
    right_target_mps = 0.0f;
    host_zero_motion_intent = 1u;
    host_yaw_inhibit = 1u;
    valid_cmd_vel_seen = 0u;
    DRIVEMOTOR_SetHostZeroMotionIntent(1u);
    if (target_blade_on_off == 0u) {
      ++host_zero_phase_sequence;
    }
    return;
  }

  /* Only a validated, currently authorized command is a new cmd_vel
   * heartbeat. The epoch is captured atomically with the zero re-arm. */
  cmd_vel_authorization_epoch = accepted_authorization_epoch;
  last_cmd_vel_tick = safety_state.last_valid_tick;
  valid_cmd_vel_seen = 1u;
  host_zero_motion_intent = zero_motion ? 1u : 0u;
  host_yaw_inhibit = safety_state.yaw_inhibited ? 1u : 0u;
  DRIVEMOTOR_SetHostZeroMotionIntent(zero_motion ? 1u : 0u);

  /* Commanded yaw rate for the firmware yaw-rate loop (Option C), read in the
   * motor timebase by motors_handler. Stored raw (pre-IK) so the loop tracks
   * the operator/Nav2 intent, not the clamped per-wheel reconstruction. */
  cmd_wz = wz;

  /* Differential-drive inverse kinematics — per-wheel linear speed. Wheel base
   * and the ±cap are runtime values (PKT_ID_SET_KINEMATICS); the compile-time
   * WHEEL_BASE/MAX_MPS remain the power-on fallback. The cap can only be lowered
   * below the compiled MAX_MPS ceiling (DRIVEMOTOR_GetMaxMps clamps it). */
  const float wheel_base = g_wheel_base;
  const float max_mps = DRIVEMOTOR_GetMaxMps();
  float left_mps = vx - wz * wheel_base * 0.5f;
  float right_mps = vx + wz * wheel_base * 0.5f;

  if (left_mps > max_mps)
    left_mps = max_mps;
  if (left_mps < -max_mps)
    left_mps = -max_mps;
  if (right_mps > max_mps)
    right_mps = max_mps;
  if (right_mps < -max_mps)
    right_mps = -max_mps;

  /* Hand the target wheel velocities to the PI loop in motors_handler.
   * The mapping to PWM (feedforward + closed-loop correction) lives
   * there now so the integrator can bridge the static-friction
   * deadband on sub-deadband commands. */
  left_target_mps = left_mps;
  right_target_mps = right_mps;
  if (zero_motion && target_blade_on_off == 0u) {
    ++host_zero_phase_sequence;
  }
}

static void on_cmd_recovery_vel(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_cmd_recovery_vel_t) - 2u) {
    return;
  }
  pkt_cmd_recovery_vel_t pkt;
  memcpy(&pkt, data, sizeof(pkt) - 2u);
  if (pkt.magic != PKT_RECOVERY_VEL_MAGIC) {
    return;
  }

  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  if (!std::isfinite(pkt.linear_x) || !std::isfinite(pkt.angular_z) ||
      !emergency_recovery_eligible_now()) {
    recovery_left_target_mps = 0.0f;
    recovery_right_target_mps = 0.0f;
    valid_recovery_cmd_seen = 0u;
    __set_PRIMASK(primask);
    return;
  }

  const float wheel_base = g_wheel_base;
  const float max_mps = DRIVEMOTOR_GetMaxMps();
  const float left_mps = emergency_recovery_clamp_wheel_mps(
      pkt.linear_x - pkt.angular_z * wheel_base * 0.5f, max_mps);
  const float right_mps = emergency_recovery_clamp_wheel_mps(
      pkt.linear_x + pkt.angular_z * wheel_base * 0.5f, max_mps);
  recovery_left_target_mps = left_mps;
  recovery_right_target_mps = right_mps;
  last_recovery_cmd_tick = HAL_GetTick();
  valid_recovery_cmd_seen = 1u;
  __set_PRIMASK(primask);
}

/* ---------------------------------------------------------------------------
 * Runtime parameters (protocol v8). Handlers run in USB RX interrupt context:
 * they only store the coerced value (fw_params_set). The subsystems are updated
 * from the main loop by apply_param_groups(), one group at a time, so no loop
 * ever sees a half-applied set.
 * ---------------------------------------------------------------------------*/
static void on_set_param(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_set_param_t) - 2u) {
    return;
  }
  pkt_set_param_t pkt;
  memcpy(&pkt, data, sizeof(pkt) - 2u);
  (void)fw_params_set(pkt.param_id, pkt.value);
}

static void on_get_param(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_get_param_t) - 2u) {
    return;
  }
  pkt_get_param_t pkt;
  memcpy(&pkt, data, sizeof(pkt) - 2u);
  fw_params_request_report(pkt.param_id);
}

static void on_param_commit(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_param_commit_t) - 2u) {
    return;
  }
  if (data[1] == PKT_PARAM_COMMIT_MAGIC) {
    fw_params_request_commit();
  }
}

/* An explicit reset is accepted only with fresh feedback and every firmware
 * stop predicate satisfied. The callback only queues the request; RTC marker
 * writes are done by fw_params_service() from the main loop. The flash erase
 * itself runs at the following boot, before the window watchdog is armed. */
static void on_param_store_reset(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_param_store_reset_t) - 2u) {
    return;
  }
  pkt_param_store_reset_t pkt;
  memcpy(&pkt, data, sizeof(pkt) - 2u);
  if (pkt.magic != PKT_PARAM_STORE_RESET_MAGIC || pkt.request_id == 0u) {
    fw_params_report_reset_rejected();
    return;
  }

  fw_param_reset_safety_t safety = {};
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  safety.firmware_idle =
      main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE ? 1u : 0u;
  safety.drive_feedback_healthy = DRIVEMOTOR_FeedbackHealthy() ? 1u : 0u;
  safety.blade_feedback_healthy = BLADEMOTOR_FeedbackHealthy() ? 1u : 0u;
  safety.left_target_mps = left_target_mps;
  safety.right_target_mps = right_target_mps;
  safety.left_measured_speed = left_wheel_speed_val;
  safety.right_measured_speed = right_wheel_speed_val;
  safety.blade_target_on = target_blade_on_off;
  safety.blade_active = BLADEMOTOR_bActivated ? 1u : 0u;
  safety.blade_reported_rpm = BLADEMOTOR_u16RPM;
  __set_PRIMASK(primask);

  if (!fw_param_reset_is_safe(&safety) ||
      !fw_params_request_reset(pkt.request_id)) {
    fw_params_report_reset_rejected();
  }
}

/* Per-wheel velocity PI + encoder scale + feedforward. Both wheels share the
 * gains; the output limit stays 255 PWM (motor controller max) and is
 * re-asserted so it never depends on init order (the PX4 PID default-inits
 * _limit_output to 0). */
static void apply_drive_params() {
  const float kp = fw_params_get(FW_PARAM_WHEEL_KP);
  const float ki = fw_params_get(FW_PARAM_WHEEL_KI);
  const float kd = fw_params_get(FW_PARAM_WHEEL_KD);
  const float ilim = fw_params_get(FW_PARAM_WHEEL_INTEGRAL_LIMIT);
  left_wheel_pid.setGains(kp, ki, kd);
  left_wheel_pid.setIntegralLimit(ilim);
  left_wheel_pid.setOutputLimit(255.0f);
  right_wheel_pid.setGains(kp, ki, kd);
  right_wheel_pid.setIntegralLimit(ilim);
  right_wheel_pid.setOutputLimit(255.0f);
  DRIVEMOTOR_SetTicksPerMeter(fw_params_get(FW_PARAM_TICKS_PER_METER));
  g_pwm_per_mps = fw_params_get(FW_PARAM_PWM_PER_MPS);
}

/* Gyro yaw-rate loop. The trim limit is also capped to the live speed cap,
 * and the integral limit is pinned below it so the integrator alone can never
 * exceed the differential clamp. */
static void apply_yaw_params() {
  const float tl = pid_constrain(fw_params_get(FW_PARAM_YAW_TRIM_LIMIT_MPS), 0.0f,
                                 DRIVEMOTOR_GetMaxMps());
  yaw_pid.setGains(fw_params_get(FW_PARAM_YAW_KP), fw_params_get(FW_PARAM_YAW_KI), 0.0f);
  yaw_pid.setIntegralLimit(tl * YAW_INT_LIMIT_FRAC);
  yaw_pid.setOutputLimit(tl);
  g_yaw_trim_limit_mps = tl;
  g_yaw_gyro_sign = fw_params_get(FW_PARAM_YAW_GYRO_SIGN) < 0.0f ? -1.0f : 1.0f;
  g_yaw_gyro_bias = fw_params_get(FW_PARAM_YAW_GYRO_BIAS_RADPS);
  g_yaw_loop_enabled = fw_params_get(FW_PARAM_YAW_LOOP_ENABLED) != 0.0f ? 1u : 0u;
}

static void apply_kinematics_params() {
  /* on_cmd_vel (USB interrupt) reads both: update them together. */
  __disable_irq();
  DRIVEMOTOR_SetMaxMps(fw_params_get(FW_PARAM_MAX_MPS));
  g_wheel_base = fw_params_get(FW_PARAM_WHEEL_BASE);
  __enable_irq();
}

static void apply_charge_params() {
  charger_set_charge_limits(fw_params_get(FW_PARAM_MAX_CHARGE_VOLTAGE),
                            fw_params_get(FW_PARAM_MAX_CHARGE_CURRENT));
}

static void apply_emergency_params() {
  emergency_set_timeouts((uint32_t)fw_params_get(FW_PARAM_ONE_WHEEL_LIFT_MS),
                         (uint32_t)fw_params_get(FW_PARAM_BOTH_WHEELS_LIFT_MS),
                         (uint32_t)fw_params_get(FW_PARAM_TILT_MS),
                         (uint32_t)fw_params_get(FW_PARAM_STOP_BUTTON_MS),
                         (uint32_t)fw_params_get(FW_PARAM_PLAY_CLEAR_MS));
}

static void apply_imu_params() {
  /* Queued: I2C_Onboard_Service rewrites the LIS3DH register from its own
   * state machine, never mid-transaction. */
  I2C_Onboard_SetInclinationThreshold(
      (uint8_t)fw_params_get(FW_PARAM_IMU_INCLINATION_THRESHOLD));
}

static void apply_param_groups(uint32_t groups) {
  if (groups & (1u << FW_PARAM_GROUP_DRIVE)) {
    apply_drive_params();
  }
  if (groups & (1u << FW_PARAM_GROUP_KINEMATICS)) {
    apply_kinematics_params();
  }
  /* The yaw trim is capped by max_mps: re-apply it when the cap moves. */
  if (groups & ((1u << FW_PARAM_GROUP_YAW) | (1u << FW_PARAM_GROUP_KINEMATICS))) {
    apply_yaw_params();
  }
  if (groups & (1u << FW_PARAM_GROUP_CHARGE)) {
    apply_charge_params();
  }
  if (groups & (1u << FW_PARAM_GROUP_EMERGENCY)) {
    apply_emergency_params();
  }
  if (groups & (1u << FW_PARAM_GROUP_IMU)) {
    apply_imu_params();
  }
}

static void on_hl_state(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_hl_state_t) - 2u) {
    return;
  }

  const pkt_hl_state_t *pkt = reinterpret_cast<const pkt_hl_state_t *>(data);
  const bool was_idle = main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE;

  hl_current_mode = pkt->current_mode;
  hl_gps_quality = pkt->gps_quality;

  // Update panel LEDs based on mode
  if (hl_gps_quality < 90) {
    PANEL_Set_LED(PANEL_LED_LOCK, PANEL_LED_OFF);
  } else {
    PANEL_Set_LED(PANEL_LED_LOCK, PANEL_LED_ON);
  }

  // Map host mode to internal status for motor safety.
  // Constants defined in mowgli_protocol.h — keep in sync with
  // HighLevelStatus.msg.
  switch (hl_current_mode) {
  case HL_MODE_AUTONOMOUS:
    PANEL_Set_LED(PANEL_LED_S1, PANEL_LED_ON);
    PANEL_Set_LED(PANEL_LED_S2, PANEL_LED_OFF);
    main_eOpenmowerStatus = OPENMOWER_STATUS_MOWING;
    break;
  case HL_MODE_RECORDING:
    PANEL_Set_LED(PANEL_LED_S1, PANEL_LED_OFF);
    PANEL_Set_LED(PANEL_LED_S2, PANEL_LED_ON);
    main_eOpenmowerStatus = OPENMOWER_STATUS_RECORD;
    break;
  case HL_MODE_MANUAL_MOWING:
    PANEL_Set_LED(PANEL_LED_S1, PANEL_LED_ON);
    PANEL_Set_LED(PANEL_LED_S2, PANEL_LED_ON);
    main_eOpenmowerStatus = OPENMOWER_STATUS_MOWING;
    break;
  case HL_MODE_NULL:
  case HL_MODE_IDLE:
  default:
    PANEL_Set_LED(PANEL_LED_S1, PANEL_LED_OFF);
    PANEL_Set_LED(PANEL_LED_S2, PANEL_LED_OFF);
    PANEL_Set_LED(PANEL_LED_4H, PANEL_LED_OFF);
    PANEL_Set_LED(PANEL_LED_6H, PANEL_LED_OFF);
    PANEL_Set_LED(PANEL_LED_8H, PANEL_LED_OFF);
    if (!was_idle) {
      ActuatorAuthorization_Invalidate();
    }
    main_eOpenmowerStatus = OPENMOWER_STATUS_IDLE;
    left_target_mps = right_target_mps = 0.0f;
    /* IDLE invalidates the controller's already prepared UART speeds too. A
     * rapid later mode change still needs a fresh post-IDLE cmd_vel. */
    DRIVEMOTOR_SetHostZeroMotionIntent(1u);
    DRIVEMOTOR_SetSpeedSigned(0, 0, ActuatorAuthorization_Epoch());
    cmd_wz = 0.0f;
    blade_on_off = target_blade_on_off = 0;
    target_blade_authorization_epoch = ActuatorAuthorization_Epoch();
    valid_cmd_vel_seen = 0u;
    host_zero_motion_intent = 1u;
    host_yaw_inhibit = 1u;
    break;
  }

  update_blade_led();
}

static void on_cmd_blade(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_cmd_blade_t) - 2u) {
    return;
  }

  const pkt_cmd_blade_t *pkt = reinterpret_cast<const pkt_cmd_blade_t *>(data);
  /* Bind each explicit request to the emergency generation it followed.
   * Commands received during an emergency are rejected by the shared policy. */
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  const uint32_t emergency_generation = ActuatorAuthorization_Epoch();
  const bool emergency_active = Emergency_State() != 0u;
  const bool blade_command_fresh = blade_on_command_is_fresh(
      HAL_GetTick(), last_cmd_vel_tick, valid_cmd_vel_seen != 0u,
      CMD_VEL_TIMEOUT_MS, last_heartbeat_tick, heartbeat_seen != 0u,
      HEARTBEAT_TIMEOUT_MS) &&
      ActuatorAuthorization_DriveRequestIsCurrent(
          cmd_vel_authorization_epoch);
  const std::uint8_t accepted_blade_request =
      pkt->blade_on != 0u && !blade_command_fresh ? 0u : pkt->blade_on;
  const BladeIntentDecision decision = decide_blade_intent(
      target_blade_on_off, target_blade_authorization_epoch, true,
      accepted_blade_request, emergency_generation,
      main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE, emergency_active,
      motor_link_rearm_required != 0u,
      emergency_generation);
  target_blade_on_off = decision.retained_request;
  target_blade_authorization_epoch = decision.request_generation;
  blade_direction = pkt->blade_dir;
  if (pkt->blade_on == 0u && host_zero_motion_intent != 0u &&
      left_target_mps == 0.0f && right_target_mps == 0.0f &&
      main_eOpenmowerStatus != OPENMOWER_STATUS_IDLE) {
    ++host_zero_phase_sequence;
  }
  __set_PRIMASK(primask);
}

/* Host -> Firmware reboot request. Sets reboot_flag so chatter_handler issues
 * NVIC_SystemReset on its next tick (lets the current packet/ISR unwind first).
 * Gated on the magic byte so a corrupt/misframed packet can't reset the board.
 */
static void on_reboot(const uint8_t *data, size_t len) {
  if (len < sizeof(pkt_reboot_t) - 2u) {
    return;
  }
  const pkt_reboot_t *pkt = reinterpret_cast<const pkt_reboot_t *>(data);
  if (pkt->magic == PKT_REBOOT_MAGIC) {
    debug_printf("reboot requested by host\r\n");
    reboot_flag = true;
  }
}

/* Host -> Firmware config/version request. Replies with this firmware's
 * wire-protocol version (the compatibility key the host checks) and its
 * human-readable semver, so the ROS 2 image can confirm it is talking to a
 * compatible firmware and warn the operator to reflash on mismatch. Firmware
 * older than this handshake never registers this handler, so it simply never
 * replies — which the host reads as "incompatible firmware". */
static void on_config_req(const uint8_t *data, size_t len) {
  if (len < 1u) {
    return;
  }
  const uint8_t flags = (len >= 2u) ? data[1] : 0u;
  g_firmware_debug_enabled = (flags & CONFIG_FLAG_FIRMWARE_DEBUG) != 0u ? 1u : 0u;

  pkt_config_rsp_t rsp;
  rsp.type = PKT_ID_CONFIG_RSP;
  rsp.protocol_version = MOWGLI_PROTOCOL_VERSION;
  rsp.active_flags = g_firmware_debug_enabled != 0u ? CONFIG_FLAG_FIRMWARE_DEBUG : 0u;
  rsp.fw_version_major = MOWGLI_FW_VERSION_MAJOR;
  rsp.fw_version_minor = MOWGLI_FW_VERSION_MINOR;
  rsp.fw_version_patch = MOWGLI_FW_VERSION_PATCH;
  mowgli_comms_send(&rsp, sizeof(rsp));
}

/* on_hl_state blade LED feedback (moved out of on_hl_state for clarity) */
static void update_blade_led(void) {
  if (target_blade_on_off) {
#ifdef PANEL_LED_2H
    if (BLADEMOTOR_bActivated) {
      PANEL_Set_LED(PANEL_LED_2H, PANEL_LED_FLASH_SLOW);
    } else {
      PANEL_Set_LED(PANEL_LED_2H, PANEL_LED_ON);
    }
#endif
  } else {
#ifdef PANEL_LED_2H
    PANEL_Set_LED(PANEL_LED_2H, PANEL_LED_OFF);
#endif
  }
}

/* ---------------------------------------------------------------------------
 * USB CDC receive callback — feeds COBS layer
 * ---------------------------------------------------------------------------*/
uint8_t CDC_DataReceivedHandler(const uint8_t *Buf, uint32_t len) {
  WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_CDC_RX_PROCESS);
  mowgli_comms_process_rx(Buf, (size_t)len);
  WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_CDC_RX_EXIT);
  return CDC_RX_DATA_HANDLED;
}

/* ---------------------------------------------------------------------------
 * usb_cdc_transmit — required by mowgli_comms.c
 * ---------------------------------------------------------------------------*/
void usb_cdc_transmit(const uint8_t *buf, size_t len) {
  CDC_Transmit(buf, (uint32_t)len);
}

/* ---------------------------------------------------------------------------
 * LED blink + reboot handler (replaces chatter_handler)
 * ---------------------------------------------------------------------------*/
extern "C" void chatter_handler() {
  if (NBT_handler(&led_nbt)) {
    HAL_GPIO_TogglePin(LED_GPIO_PORT, LED_PIN);

    if (reboot_flag) {
      NVIC_SystemReset();
    }
  }
}

/* Anti-dig per-wheel step (task #46). Returns true when the wheel must be cut
 * (caller forces PWM 0 + resets that wheel's integrator). Over each window it
 * accumulates BOTH the actual travel (|dticks|) AND the travel the commanded
 * speed implies (|target| × ticks_per_meter × dt); at window end it latches iff
 * the wheel kept less than PROGRESS_FRACTION of that commanded travel while
 * pushing. Comparing to the *command* (not a fixed distance) means a wheel that
 * keeps up with its setpoint — fast or slow, light or heavy load — is never
 * flagged, while a wheel PLOWING at a small fraction of its command latches
 * even if its absolute creep is non-trivial (the loophole in the old fixed-
 * 0.03 m floor, which reset forever on any creep above it). Clears the latch
 * the instant the command drops below MIN_TARGET.
 *
 * MANUAL FIELD TEST (supervised, 2026-07-21 — no host test harness for this
 * TU): 1) On turf, command a straight drive into a fixed obstacle (wall/post)
 * so both wheels stall while cmd_vel keeps requesting ~0.15 m/s. Expect BOTH
 * wheels to cut within ~WINDOW_MS (~1.5 s) — verify no continued grinding.
 * 2) Back off; confirm the latch clears (wheels drive again) once cmd_vel
 * returns to ~0. 3) Regression: a full normal mow + a slow dock approach must
 * NOT trip the latch (heavy grass load and slope climbing keep >30% of the
 * commanded travel). 4) Half-block ONE wheel (e.g. against a low kerb) and
 * confirm only that wheel latches. */
static bool antidig_step(uint32_t *stall_ms, int32_t *stall_ticks,
                         float *exp_ticks, bool *latched, float target,
                         int16_t pwm, int32_t dticks, float ticks_per_meter) {
  const bool commanded = fabsf(target) > ANTIDIG_MIN_TARGET_MPS;
  if (!commanded) {
    *stall_ms = 0u;
    *stall_ticks = 0;
    *exp_ticks = 0.0f;
    *latched = false;
    return false;
  }
  if (*latched) {
    return true; /* hold until the command clears (handled above) */
  }
  const bool pushing = (pwm > ANTIDIG_MIN_ABS_PWM) || (pwm < -ANTIDIG_MIN_ABS_PWM);
  if (!pushing) {
    *stall_ms = 0u;
    *stall_ticks = 0;
    *exp_ticks = 0.0f;
    return false;
  }
  *stall_ms += MOTORS_NBT_TIME_MS;
  *stall_ticks += (dticks < 0) ? -dticks : dticks;
  *exp_ticks += fabsf(target) * ticks_per_meter * WHEEL_PI_DT_S;
  if (*stall_ms >= ANTIDIG_WINDOW_MS) {
    if ((float)(*stall_ticks) < ANTIDIG_PROGRESS_FRACTION * (*exp_ticks)) {
      *latched = true; /* pushed the whole window, kept <30% of commanded travel → dig */
    } else {
      *stall_ms = 0u; /* keeping up with the command — reset the window */
      *stall_ticks = 0;
      *exp_ticks = 0.0f;
    }
  }
  return *latched;
}

/* ---------------------------------------------------------------------------
 * Drive & blade motors handler
 * ---------------------------------------------------------------------------*/
extern "C" void motors_handler() {
  if (NBT_handler(&motors_nbt)) {
    /* Snapshot ISR-written variables under interrupt lock */
    __disable_irq();
    float snap_left_target = left_target_mps;
    float snap_right_target = right_target_mps;
    float snap_cmd_wz = cmd_wz;
    uint8_t snap_target_blade = target_blade_on_off;
    uint32_t snap_blade_generation = target_blade_authorization_epoch;
    uint32_t snap_cmd_vel = last_cmd_vel_tick;
    uint32_t snap_cmd_vel_authorization_epoch = cmd_vel_authorization_epoch;
    float snap_recovery_left = recovery_left_target_mps;
    float snap_recovery_right = recovery_right_target_mps;
    uint32_t snap_recovery_tick = last_recovery_cmd_tick;
    uint8_t snap_recovery_seen = valid_recovery_cmd_seen;
    bool snap_recovery_eligible = emergency_recovery_eligible_now();
    uint32_t snap_zero_phase = host_zero_phase_sequence;
    bool snap_zero_intent = host_zero_motion_intent != 0u;
    bool snap_yaw_inhibit = host_yaw_inhibit != 0u;
    float snap_ticks_per_meter = DRIVEMOTOR_GetTicksPerMeter();
    uint32_t snap_emergency_generation = ActuatorAuthorization_Epoch();
    bool emergency_active = Emergency_State() != 0u;
    bool idle = main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE;
    bool links_healthy = DRIVEMOTOR_FeedbackHealthy() &&
                         BLADEMOTOR_FeedbackHealthy();
    uint32_t drive_fault_sequence = DRIVEMOTOR_FaultSequence();
    uint32_t blade_fault_sequence = BLADEMOTOR_FaultSequence();
    bool link_inhibited = MOTORLINK_OutputInhibited() != 0u;
    __enable_irq();

    const bool cmd_vel_authorization_current =
        ActuatorAuthorization_DriveRequestIsCurrent(
            snap_cmd_vel_authorization_epoch);

    motor_link_rearm_required = mowgli_motor_safety::update_link_rearm(
        motor_link_rearm_state, links_healthy, snap_zero_phase,
        snap_zero_intent, snap_target_blade == 0u, drive_fault_sequence,
        blade_fault_sequence, link_inhibited);
    if (motor_link_rearm_required != 0u) {
      MOTORLINK_ForceInhibit();
    } else if (motor_link_rearm_state.rearm_completed) {
      /* Revalidate only the zero/off -> armed transition. Requiring zero/off
       * again during ordinary motion would inhibit every nonzero drive/blade
       * request. Live link health and final output checks still run each cycle.
       * Close the race with a UART fault or a host update between the snapshot
       * and inhibit clear. The source links must still be healthy and no newer
       * zero/off intent may have arrived. */
      const uint32_t primask = __get_PRIMASK();
      __disable_irq();
      const bool still_healthy = DRIVEMOTOR_FeedbackHealthy() &&
                                 BLADEMOTOR_FeedbackHealthy() &&
          DRIVEMOTOR_FaultSequence() == drive_fault_sequence &&
          BLADEMOTOR_FaultSequence() == blade_fault_sequence &&
          host_zero_phase_sequence == snap_zero_phase &&
          host_zero_motion_intent != 0u && target_blade_on_off == 0u &&
          left_target_mps == 0.0f && right_target_mps == 0.0f &&
          Emergency_State() == 0u &&
          ActuatorAuthorization_DriveRequestIsCurrent(
              cmd_vel_authorization_epoch);
      if (still_healthy) {
        MOTORLINK_ClearInhibit();
      } else {
        motor_link_rearm_required = 1u;
        motor_link_rearm_state.required = true;
        motor_link_rearm_state.zero_phase_baseline = host_zero_phase_sequence;
        MOTORLINK_ForceInhibit();
      }
      __set_PRIMASK(primask);
    }

    /* Emergency and IDLE gates discard retained blade intent as well as
     * forcing the output OFF, so clearing a gate cannot revive an older
     * enable request. */
    const BladeIntentDecision blade_decision = decide_blade_intent(
        snap_target_blade, snap_blade_generation, false, 0u,
        snap_emergency_generation, idle, emergency_active,
        motor_link_rearm_required != 0u, snap_emergency_generation);
    blade_on_off = blade_decision.effective_output;
    if (blade_decision.retained_request != snap_target_blade ||
        blade_decision.request_generation != snap_blade_generation) {
      const uint32_t primask = __get_PRIMASK();
      __disable_irq();
      const uint32_t current_generation = ActuatorAuthorization_Epoch();
      const bool emergency_active_now = Emergency_State() != 0u;
      const bool idle_now = main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE;
      if (target_blade_on_off != 0u &&
          (emergency_active_now || idle_now ||
           motor_link_rearm_required != 0u ||
           target_blade_authorization_epoch != current_generation)) {
        target_blade_on_off = 0;
        target_blade_authorization_epoch = current_generation;
      }
      __set_PRIMASK(primask);
    }

    /* --- decide effective drive target ---
     * Emergency or cmd_vel watchdog timeout overrides the drive output. */
    bool hard_stop = false;
    if (!cmd_vel_authorization_current) {
      hard_stop = true;
      const uint32_t auth_primask = __get_PRIMASK();
      __disable_irq();
      if (cmd_vel_authorization_epoch ==
          snap_cmd_vel_authorization_epoch) {
        left_target_mps = 0.0f;
        right_target_mps = 0.0f;
        cmd_wz = 0.0f;
        valid_cmd_vel_seen = 0u;
        host_zero_motion_intent = 1u;
        host_yaw_inhibit = 1u;
        DRIVEMOTOR_SetHostZeroMotionIntent(1u);
      }
      __set_PRIMASK(auth_primask);
    }
    const bool recovery_cmd_fresh = emergency_recovery_is_fresh(
        HAL_GetTick(), snap_recovery_tick, snap_recovery_seen,
        EMERGENCY_RECOVERY_TIMEOUT_MS);
    const bool recovery_drive_active =
        (motor_link_rearm_required == 0u) && emergency_active &&
        snap_recovery_eligible && recovery_cmd_fresh;
    if (!recovery_drive_active && snap_recovery_seen != 0u) {
      const uint32_t rec_primask = __get_PRIMASK();
      __disable_irq();
      recovery_left_target_mps = 0.0f;
      recovery_right_target_mps = 0.0f;
      valid_recovery_cmd_seen = 0u;
      __set_PRIMASK(rec_primask);
    }

    if (motor_link_rearm_required != 0u) {
      hard_stop = true;
      blade_on_off = 0;
    } else if (recovery_drive_active) {
      /* Blade-off remote recovery crawl: firmware-capped wheel targets only,
       * yaw-rate loop disabled, blade remains unconditionally OFF above. */
      snap_left_target = snap_recovery_left;
      snap_right_target = snap_recovery_right;
      snap_cmd_wz = 0.0f;
      snap_yaw_inhibit = true;
      hard_stop = (snap_left_target == 0.0f && snap_right_target == 0.0f);
    } else if (emergency_active) {
      hard_stop = true;
    } else if (idle) {
      /* Re-assert the IDLE gate HERE — in the one place that actually
       * drives the wheels AND the blade — so the "never move / never
       * spin the blade while idle/docked" guarantee holds regardless of
       * the relative arrival order of CMD_PWM, CMD_BLADE and HL_STATE.
       * on_hl_state zeroes the targets when the IDLE packet arrives, but
       * a CMD_BLADE(on=1) arriving AFTER it would otherwise re-arm the
       * blade with no gate (on_cmd_blade is fire-and-forget). Firmware is
       * the sole blade safety authority. */
      hard_stop = true;
      blade_on_off = 0;
    } else {
      const uint32_t cmd_vel_age_ms = HAL_GetTick() - snap_cmd_vel;
      if (cmd_vel_age_ms > CMD_VEL_TIMEOUT_MS) {
        /* Command-vel watchdog: zero motors if the host hasn't
         * sent a twist in 200 ms (Pi hang, USB glitch, etc). */
        hard_stop = true;
        const uint32_t watchdog_primask = __get_PRIMASK();
        __disable_irq();
        if ((uint32_t)(HAL_GetTick() - last_cmd_vel_tick) >
            CMD_VEL_TIMEOUT_MS) {
          DRIVEMOTOR_SetHostZeroMotionIntent(1u);
        }
        __set_PRIMASK(watchdog_primask);
      }
      if (cmd_vel_age_ms > 25000u) {
        /* This timeout is a blade authorization boundary. Recheck freshness
         * under the same lock used by packet handlers so a concurrent fresh
         * command is not erased, and never retain an old ON for later replay. */
        const uint32_t timeout_primask = __get_PRIMASK();
        __disable_irq();
        if ((uint32_t)(HAL_GetTick() - last_cmd_vel_tick) > 25000u) {
          const BladeIntentDecision stopped =
              stop_blade_intent(ActuatorAuthorization_Epoch());
          target_blade_on_off = stopped.retained_request;
          target_blade_authorization_epoch = stopped.request_generation;
          blade_on_off = stopped.effective_output;
        }
        __set_PRIMASK(timeout_primask);
      }
    }

    /* --- Option C: gyro-local closed yaw-rate loop ---
     * Regulate (commanded wz − measured gyro wz) and fold the output in as a
     * symmetric differential velocity trim on the per-wheel setpoints (below).
     * Runs before the per-wheel PIs so their integrators track the trimmed
     * setpoint. See the block comment at the yaw-loop globals for rationale and
     * the bounded-failure argument. */
    float yaw_trim_mps = 0.0f;
    const bool zero_host_motion = snap_yaw_inhibit &&
                                  snap_left_target == 0.0f &&
                                  snap_right_target == 0.0f;
    const bool yaw_loop_active = mowgli_motor_safety::yaw_loop_active(
        g_yaw_loop_enabled != 0u, hard_stop, zero_host_motion);
    /* Reset the yaw integrator on stop / yaw-direction reversal (mirrors the
     * per-wheel resets) AND at turn-exit — a sharp drop in |commanded wz| from
     * turning to straight (task #37). Dumping the wind-up here is what kills the
     * reported post-U-turn wiggle: without it the integral accumulated while
     * holding the turn keeps driving a differential onto the following straight. */
    const bool yaw_turn_exit = (fabsf(prev_cmd_wz) > YAW_TURN_EXIT_HI_RADPS &&
                                fabsf(snap_cmd_wz) < YAW_TURN_EXIT_LO_RADPS);
    const bool yaw_reset = !yaw_loop_active ||
                           (snap_cmd_wz == 0.0f && prev_cmd_wz != 0.0f) ||
                           (snap_cmd_wz * prev_cmd_wz < 0.0f) || yaw_turn_exit;
    if (yaw_reset) {
      yaw_pid.resetIntegral();
      yaw_pid.resetDerivative();
      yaw_gyro_filt_valid = 0u; /* re-seed the gyro low-pass after a reset */
    }
    prev_cmd_wz = snap_cmd_wz;

    /* Low-speed authority scale from COMMANDED mean forward speed: 1.0 at/above
     * REF, ramping down to FLOOR as vx→0. Uses the commanded (not measured)
     * speed so a momentary stall doesn't collapse authority, and so an in-place
     * pivot (vx≈0) is de-rated to FLOOR rather than zeroed — the pivot itself
     * still comes from the IK feedforward. On straights this is 1.0, leaving the
     * (working) weave rejection untouched. */
    const float yaw_vx_cmd = 0.5f * (snap_left_target + snap_right_target);
    float yaw_speed_scale = fabsf(yaw_vx_cmd) / YAW_LOWSPEED_REF_MPS;
    if (yaw_speed_scale > 1.0f)
      yaw_speed_scale = 1.0f;
    yaw_speed_scale =
        YAW_LOWSPEED_FLOOR + (1.0f - YAW_LOWSPEED_FLOOR) * yaw_speed_scale;

    if (yaw_loop_active) {
      float gx = 0.0f, gy = 0.0f, gz = 0.0f;
      /* Fresh gyro read in the motor timebase. On I2C failure hold trim at 0
       * (degrade to open-diff) rather than injecting a stale/bogus correction.
       * Both this and the IMU broadcast read run in the cooperative main loop,
       * so there is no re-entrancy on the software-I2C bus. */
      if (IMU_TryReadGyro(&gx, &gy, &gz)) {
        /* Subtract the host-measured at-rest gyro-Z bias BEFORE the sign
         * multiply — meas = sign*(gz - bias) — so nulling the loop drives the
         * TRUE yaw rate to the setpoint. Without this, an open-loop BackUp
         * (wz=0) would hold sign*gz=0, i.e. true_rate=-bias, a constant arc. */
        const float meas_wz_raw =
            g_yaw_gyro_sign * (gz - g_yaw_gyro_bias); /* rad/s, robot +yaw = CCW */
        /* 1st-order IIR low-pass on the gyro feedback (seeded on the first
         * sample after a reset to avoid a startup transient) so the loop stops
         * chasing the 2-4 Hz self-oscillation. */
        if (!yaw_gyro_filt_valid) {
          yaw_gyro_filt = meas_wz_raw;
          yaw_gyro_filt_valid = 1u;
        } else {
          yaw_gyro_filt += YAW_GYRO_LP_ALPHA * (meas_wz_raw - yaw_gyro_filt);
        }
        const float meas_wz = yaw_gyro_filt;
        const float yaw_err = snap_cmd_wz - meas_wz;
        /* Conditional-integration anti-windup: freeze the integrator only in
         * the direction that would push |trim| further past the clamp (same
         * pattern as the per-wheel loop). Keyed on the RAW (unscaled) trim so
         * the low-speed scaling below doesn't defeat the saturation test. */
        const bool yaw_update_integral =
            !((prev_yaw_trim_mps >= g_yaw_trim_limit_mps && yaw_err > 0.0f) ||
              (prev_yaw_trim_mps <= -g_yaw_trim_limit_mps && yaw_err < 0.0f));
        yaw_pid.setSetpoint(snap_cmd_wz);
        float raw_trim =
            yaw_pid.update(meas_wz, WHEEL_PI_DT_S, yaw_update_integral);
        /* Hard clamp (belt-and-suspenders over the PID output limit) — the
         * differential correction is bounded so a wrong gyro_sign can only veer,
         * never spin unbounded. */
        if (raw_trim > g_yaw_trim_limit_mps)
          raw_trim = g_yaw_trim_limit_mps;
        if (raw_trim < -g_yaw_trim_limit_mps)
          raw_trim = -g_yaw_trim_limit_mps;
        prev_yaw_trim_mps = raw_trim; /* anti-windup uses the unscaled value */

        /* Low-speed integral leak: bleed the integrator toward 0 when authority
         * is de-rated (retain=1.0 at full speed → no leak; approaches
         * YAW_INT_LEAK_AT_FLOOR near the dock) so accumulated bias can't sit and
         * hunt while nearly stopped. */
        const float yaw_int_retain =
            YAW_INT_LEAK_AT_FLOOR +
            (1.0f - YAW_INT_LEAK_AT_FLOOR) * yaw_speed_scale;
        yaw_pid.setIntegral(yaw_pid.getIntegral() * yaw_int_retain);

        /* Apply the low-speed authority scale to the correction actually
         * injected (base rotation is unaffected — it rides the IK feedforward). */
        yaw_trim_mps = raw_trim * yaw_speed_scale;
      }
      /* Slew-rate limit the injected trim (runs even on a gyro-read failure,
       * where yaw_trim_mps is 0, so prev tracks the applied value): the output
       * can't snap across the wheel deadband in one cycle and re-excite the
       * limit-cycle. */
      const float yaw_dtrim = yaw_trim_mps - prev_applied_yaw_trim_mps;
      if (yaw_dtrim > YAW_TRIM_SLEW_MPS_PER_CYCLE)
        yaw_trim_mps = prev_applied_yaw_trim_mps + YAW_TRIM_SLEW_MPS_PER_CYCLE;
      else if (yaw_dtrim < -YAW_TRIM_SLEW_MPS_PER_CYCLE)
        yaw_trim_mps = prev_applied_yaw_trim_mps - YAW_TRIM_SLEW_MPS_PER_CYCLE;
      prev_applied_yaw_trim_mps = yaw_trim_mps;
    } else {
      prev_yaw_trim_mps = 0.0f;
      prev_applied_yaw_trim_mps = 0.0f;
    }

    /* Apply the symmetric differential trim to the per-wheel setpoints
     * (+right / −left increases yaw rate, matching the IK in on_cmd_vel), then
     * re-clamp to the physical wheel-speed limit. hard_stop forces 0. */
    const mowgli_motor_safety::WheelTargets adjusted_targets =
        mowgli_motor_safety::apply_yaw_trim(
            snap_left_target, snap_right_target, yaw_trim_mps,
            zero_host_motion, hard_stop);
    float l_target = adjusted_targets.left_mps;
    float r_target = adjusted_targets.right_mps;
    const float max_mps = DRIVEMOTOR_GetMaxMps();
    if (l_target > max_mps)
      l_target = max_mps;
    if (l_target < -max_mps)
      l_target = -max_mps;
    if (r_target > max_mps)
      r_target = max_mps;
    if (r_target < -max_mps)
      r_target = -max_mps;

#if USE_WHEEL_PI
    /* Wheel-level PI loop.
     *
     * Reads the signed cumulative encoder count maintained by
     * drivemotor.c, derives actual_mps over the 20 ms loop
     * period, computes a feedforward + PI PWM. The integrator
     * is what bridges the static-friction deadband: while the
     * target says "move 0.05 m/s" and the encoder says "0",
     * Ki × error × dt accumulates until the PWM crosses the
     * deadband (~40), the motor breaks free, the wheel starts
     * counting ticks, error drops, and the integrator settles
     * at whatever PWM keeps that wheel at target speed.
     *
     * Read left_ticks_signed/right_ticks_signed directly (these are
     * 32-bit and updated from the drivemotor rx-decode path —
     * not strictly atomic, but a torn read here costs at most
     * one 20 ms loop of incorrect velocity, then converges). */
    const int32_t cur_left_ticks = left_ticks_signed;
    const int32_t cur_right_ticks = right_ticks_signed;
    const int32_t dleft_ticks = cur_left_ticks - prev_left_ticks_signed_pi;
    const int32_t dright_ticks = cur_right_ticks - prev_right_ticks_signed_pi;
    prev_left_ticks_signed_pi = cur_left_ticks;
    prev_right_ticks_signed_pi = cur_right_ticks;

    const float l_actual_mps =
        ((float)dleft_ticks) / snap_ticks_per_meter / WHEEL_PI_DT_S;
    const float r_actual_mps =
        ((float)dright_ticks) / snap_ticks_per_meter / WHEEL_PI_DT_S;

    /* Reset the integrator on direction reversal / stop-to-go / hard-stop.
     * Without this the integral built up while decelerating would drive the
     * motor backwards as soon as the chassis stopped (micro-oscillation). */
    const bool l_target_sign_changed =
        (l_target * prev_left_target_mps < 0.0f) ||
        (l_target == 0.0f && prev_left_target_mps != 0.0f) || hard_stop;
    const bool r_target_sign_changed =
        (r_target * prev_right_target_mps < 0.0f) ||
        (r_target == 0.0f && prev_right_target_mps != 0.0f) || hard_stop;
    if (l_target_sign_changed) {
      left_wheel_pid.resetIntegral();
      left_wheel_pid.resetDerivative();
    }
    if (r_target_sign_changed) {
      right_wheel_pid.resetIntegral();
      right_wheel_pid.resetDerivative();
    }
    prev_left_target_mps = l_target;
    prev_right_target_mps = r_target;

    /* Conditional-integration anti-windup, DIRECTION-AWARE: freeze the
     * integrator only in the direction that would worsen an already-
     * saturated output; always allow it to unwind OUT of saturation. Keying
     * on the error sign (not just the saturation bit) avoids a one-
     * directional integral latch — e.g. on overspeed (err < 0) while the
     * output is railed high, the integrator must still be able to wind down
     * to cut PWM. *_pwm_signed is the previous cycle's total (feedforward +
     * trim), saturated by DRIVEMOTOR_SetSpeedSigned at ±255. This sits on
     * top of the PID's own ±100 integral-magnitude clamp. */
    const float l_err = l_target - l_actual_mps;
    const float r_err = r_target - r_actual_mps;
    const bool l_update_integral = !((left_pwm_signed >= 255 && l_err > 0.0f) ||
                                     (left_pwm_signed <= -255 && l_err < 0.0f));
    const bool r_update_integral =
        !((right_pwm_signed >= 255 && r_err > 0.0f) ||
          (right_pwm_signed <= -255 && r_err < 0.0f));

    /* Closed-loop PI trim (Kp·err + integrator; D gain = 0). The PID
     * computes error = setpoint − feedback internally and integrates AFTER
     * forming the output (PX4 form), so a fresh integral increment reaches
     * the actuator one 50 Hz cycle later than the old integrate-before form
     * — steady-state identical, ~20 ms transient shift (immaterial here). */
    left_wheel_pid.setSetpoint(l_target);
    right_wheel_pid.setSetpoint(r_target);
    const float l_trim =
        left_wheel_pid.update(l_actual_mps, WHEEL_PI_DT_S, l_update_integral);
    const float r_trim =
        right_wheel_pid.update(r_actual_mps, WHEEL_PI_DT_S, r_update_integral);

    /* Open-loop feedforward (deadband-bridge, preserves the above-deadband
     * mapping) + closed-loop PI trim. Sign carried through. */
    const float l_pwm_f = l_target * g_pwm_per_mps + l_trim;
    const float r_pwm_f = r_target * g_pwm_per_mps + r_trim;

    /* When the target is exactly zero AND we're not braking from a
     * larger speed, force PWM to zero outright — avoids the residual
     * "hum" from a non-zero integral applied to a stopped wheel. */
    left_pwm_signed = mowgli_motor_safety::suppress_stationary_zero_output(
        l_target, l_actual_mps, (int16_t)l_pwm_f);
    right_pwm_signed = mowgli_motor_safety::suppress_stationary_zero_output(
        r_target, r_actual_mps, (int16_t)r_pwm_f);

    /* Anti-dig cutout (always active, all modes). The step compares actual
     * travel to the travel the commanded speed implies, using the live
     * ticks_per_meter so both sides of the ratio track calibration.
     * dleft/dright_ticks and left/right_pwm_signed are this cycle's values. */
    if (antidig_step(&l_dig_stall_ms, &l_dig_stall_ticks, &l_dig_exp_ticks,
                     &l_dig_latched, l_target, left_pwm_signed, dleft_ticks,
                     snap_ticks_per_meter)) {
      left_pwm_signed = 0;
      left_wheel_pid.resetIntegral();
    }
    if (antidig_step(&r_dig_stall_ms, &r_dig_stall_ticks, &r_dig_exp_ticks,
                     &r_dig_latched, r_target, right_pwm_signed, dright_ticks,
                     snap_ticks_per_meter)) {
      right_pwm_signed = 0;
      right_wheel_pid.resetIntegral();
    }
#else
    /* Open-loop fallback for bring-up / regression A/B. Replicates the
     * pre-PI mapping exactly: PWM = target × PWM_PER_MPS, no encoder
     * feedback, no integrator. */
    left_pwm_signed = (int16_t)(l_target * g_pwm_per_mps);
    right_pwm_signed = (int16_t)(r_target * g_pwm_per_mps);
#endif

    // Heartbeat watchdog: if no heartbeat for HEARTBEAT_TIMEOUT_MS, emergency
    // stop. Tag a PURE comms-loss latch (no physical sensor asserted) so it can
    // be auto-cleared when heartbeats resume (on_heartbeat), instead of
    // stranding the robot. If a physical sensor is asserted, leave the flag
    // cleared so the latch needs an explicit operator release.
    const uint32_t heartbeat_primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t current_heartbeat = last_heartbeat_tick;
    if (heartbeat_timed_out(HAL_GetTick(), current_heartbeat,
                             HEARTBEAT_TIMEOUT_MS)) {
      if (any_physical_emergency()) {
        heartbeat_only_latch = false;
      } else if (!Emergency_State()) {
        heartbeat_only_latch = true;
      }
      Emergency_SetState(1);
      target_blade_on_off = 0;
      target_blade_authorization_epoch = ActuatorAuthorization_Epoch();
      blade_on_off = 0;
    }
    __set_PRIMASK(heartbeat_primask);

    /* Close the interrupt window between the earlier snapshot and the motor
     * request. A new emergency generation, emergency state, IDLE transition,
     * or explicit OFF command must still force this cycle's output OFF. */
    const uint32_t output_primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t output_generation = ActuatorAuthorization_Epoch();
    const bool output_links_healthy =
        DRIVEMOTOR_FeedbackHealthy() && BLADEMOTOR_FeedbackHealthy() &&
        DRIVEMOTOR_FaultSequence() == drive_fault_sequence &&
        BLADEMOTOR_FaultSequence() == blade_fault_sequence &&
        MOTORLINK_OutputInhibited() == 0u;
    if (!output_links_healthy) {
      MOTORLINK_ForceInhibit();
      motor_link_rearm_required = 1u;
      motor_link_rearm_state.required = true;
      motor_link_rearm_state.zero_phase_baseline = host_zero_phase_sequence;
      target_blade_on_off = 0u;
      target_blade_authorization_epoch = output_generation;
      blade_on_off = 0u;
      hard_stop = true;
    }
    if (Emergency_State() != 0u ||
        main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE ||
        motor_link_rearm_required != 0u ||
        target_blade_on_off == 0u ||
        target_blade_authorization_epoch != output_generation) {
      blade_on_off = 0;
    }
    const bool recovery_output_ok =
        Emergency_RecoveryOutputAuthorized() != 0u;
    const bool final_drive_stop =
        !output_links_healthy || hard_stop ||
        (!recovery_output_ok &&
         (!cmd_vel_authorization_current || Emergency_State() != 0u ||
          main_eOpenmowerStatus == OPENMOWER_STATUS_IDLE));
    if (final_drive_stop) {
      DRIVEMOTOR_SetSpeedSigned(0, 0,
                                snap_cmd_vel_authorization_epoch);
    } else {
      DRIVEMOTOR_SetSpeedSigned(left_pwm_signed, right_pwm_signed,
                                snap_cmd_vel_authorization_epoch);
    }
    BLADEMOTOR_Set(blade_on_off, blade_direction,
                   snap_blade_generation);
    __set_PRIMASK(output_primask);
  }
}

/* ---------------------------------------------------------------------------
 * Panel handler — button presses generate UI events over COBS
 * ---------------------------------------------------------------------------*/
extern "C" void panel_handler() {
  if (NBT_handler(&panel_nbt)) {
    PANEL_Tick();

    if (buttonupdated == 1 && buttoncleared == 0) {
      const uint32_t ui_event_wire_bytes =
          usb_cdc_framed_packet_size(sizeof(pkt_ui_event_t));
      pkt_ui_event_t evt;
      evt.type = PKT_ID_UI_EVENT;
      evt.press_duration = 0; // short press

      // Map physical buttons to IDs
      if (buttonstate[PANEL_BUTTON_DEF_S1]) {
        evt.button_id = 1;
        if (usb_cdc_should_send_telemetry_packet(ui_event_wire_bytes)) {
          mowgli_comms_send(&evt, sizeof(evt));
        }
      }
      if (buttonstate[PANEL_BUTTON_DEF_S2]) {
        evt.button_id = 2;
        if (usb_cdc_should_send_telemetry_packet(ui_event_wire_bytes)) {
          mowgli_comms_send(&evt, sizeof(evt));
        }
      }
      if (buttonstate[PANEL_BUTTON_DEF_LOCK]) {
        evt.button_id = 3;
        if (usb_cdc_should_send_telemetry_packet(ui_event_wire_bytes)) {
          mowgli_comms_send(&evt, sizeof(evt));
        }
      }
      if (buttonstate[PANEL_BUTTON_DEF_START]) {
        evt.button_id = 4;
        if (usb_cdc_should_send_telemetry_packet(ui_event_wire_bytes)) {
          mowgli_comms_send(&evt, sizeof(evt));
        }
      }
      if (buttonstate[PANEL_BUTTON_DEF_HOME]) {
        evt.button_id = 5;
        if (usb_cdc_should_send_telemetry_packet(ui_event_wire_bytes)) {
          mowgli_comms_send(&evt, sizeof(evt));
        }
      }

      buttonupdated = 0;
    }
  }
}

#if OPTION_ULTRASONIC == 1
extern "C" void ultrasonic_handler(void) {
  // USS data is included in the status packet — no separate packet needed.
  // This handler is kept for the main loop call in main.c.
}
#endif

/* ---------------------------------------------------------------------------
 * Wheel ticks handler — called from DRIVEMOTOR_App_Rx() every 20 ms.
 *
 * Builds the odometry packet from signed cumulative ticks. Per-wheel
 * velocity is computed here (not on the Pi) because the firmware has the
 * hardware-timer-accurate dt. All four quantities in the packet are
 * signed; the host doesn't need a direction byte or to re-sign anything.
 * ---------------------------------------------------------------------------*/
extern "C" void
wheelTicks_handler(int32_t p_s32LeftTicksSigned, int32_t p_s32RightTicksSigned,
                   int16_t p_s16LeftSpeed, /* currently unused — reserved for
                                              future telemetry */
                   int16_t p_s16RightSpeed) {
  (void)p_s16LeftSpeed;
  (void)p_s16RightSpeed;

  static int32_t prev_left_ticks = 0;
  static int32_t prev_right_ticks = 0;

  const uint32_t now_tick = HAL_GetTick();
  const uint32_t dt_ms = now_tick - last_odom_tick;
  last_odom_tick = now_tick;

  const int32_t delta_left = p_s32LeftTicksSigned - prev_left_ticks;
  const int32_t delta_right = p_s32RightTicksSigned - prev_right_ticks;
  prev_left_ticks = p_s32LeftTicksSigned;
  prev_right_ticks = p_s32RightTicksSigned;

  /* Velocity: mm/s = (delta_ticks / ticks_per_meter) * (1000 / dt_ms) * 1000
   *                = delta_ticks * 1e6 / (ticks_per_meter * dt_ms).
   * ticks_per_meter starts from board.h TICKS_PER_M, then the ROS host can
   * override it at runtime. Use float math here so fractional tuning values
   * (e.g. 319.305) survive end-to-end. */
  int16_t left_v_mm_s = 0;
  int16_t right_v_mm_s = 0;
  if (dt_ms > 0) {
    const float ticks_per_meter = DRIVEMOTOR_GetTicksPerMeter();
    const float scale = 1000000.0f / (ticks_per_meter * (float)dt_ms);
    int32_t v_l = (int32_t)((float)delta_left * scale);
    int32_t v_r = (int32_t)((float)delta_right * scale);
    if (v_l > 32767)
      v_l = 32767;
    if (v_l < -32768)
      v_l = -32768;
    if (v_r > 32767)
      v_r = 32767;
    if (v_r < -32768)
      v_r = -32768;
    left_v_mm_s = (int16_t)v_l;
    right_v_mm_s = (int16_t)v_r;
  }

  pkt_odometry_t odom;
  odom.type = PKT_ID_ODOMETRY;
  // Time belongs to this encoder acquisition, regardless of USB send gating.
  odom.acquisition_millis = now_tick;
  odom.left_ticks = p_s32LeftTicksSigned;
  odom.right_ticks = p_s32RightTicksSigned;
  odom.left_velocity_mm_s = left_v_mm_s;
  odom.right_velocity_mm_s = right_v_mm_s;

  if (usb_cdc_should_send_telemetry_packet(
          usb_cdc_framed_packet_size(sizeof(pkt_odometry_t)))) {
    mowgli_comms_send_odometry(&odom);
  }
}

/* ---------------------------------------------------------------------------
 * IMU + status broadcast handler
 * ---------------------------------------------------------------------------*/
extern "C" void broadcast_handler() {
  WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_ENTER);
  const uint32_t now_tick = HAL_GetTick();

  /* Bound this section to one broadcast group per pass. Without that bound a
   * delayed loop can emit IMU + reset/status + blade packets back-to-back in
   * the same WATCHDOG_STAGE_BROADCAST window. The USB CDC enqueue path is
   * non-blocking, but building and queueing several packets in one pass still
   * stretches the watchdog window unnecessarily when USB is backpressured. */
  if (nbt_due(&status_nbt, now_tick)) {
    const uint32_t status_group_bytes =
        usb_cdc_framed_packet_size(sizeof(pkt_reset_cause_t)) +
        usb_cdc_framed_packet_size(sizeof(pkt_status_t));
    if (!usb_cdc_should_send_telemetry_packet(status_group_bytes)) {
      WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
      return;
    }

    nbt_consume(&status_nbt, now_tick);

    pkt_status_t status_pkt;
    status_pkt.type = PKT_ID_STATUS;

    // Build status bitmask
    uint8_t status_bits = STATUS_BIT_INITIALIZED | STATUS_BIT_RASPI_POWER;
    if (chargecontrol_is_charging) {
      status_bits |= STATUS_BIT_CHARGING;
    }
    if (RAIN_Sense()) {
      status_bits |= STATUS_BIT_RAIN;
    }
    // Sound and UI availability from panel
    status_bits |= STATUS_BIT_UI_AVAIL;
    status_pkt.status_bitmask = status_bits;

    // USS ranges — fill from ultrasonic sensors
    for (unsigned int i = 0; i < MOWGLI_USS_COUNT; i++) {
      status_pkt.uss_ranges_m[i] = 0.0f;
    }
#if OPTION_ULTRASONIC == 1
    status_pkt.uss_ranges_m[0] =
        (float)(ULTRASONICSENSOR_u32GetLeftDistance()) / 10000.0f;
    status_pkt.uss_ranges_m[1] =
        (float)(ULTRASONICSENSOR_u32GetRightDistance()) / 10000.0f;
#endif

    // Emergency bitmask
    uint8_t emergency_bits = 0u;
    if (Emergency_State()) {
      const bool lift_blue = Emergency_WheelLiftBlue() != 0;
      const bool lift_red = Emergency_WheelLiftRed() != 0;
      emergency_bits |= EMERGENCY_BIT_LATCH;
      if (Emergency_StopButtonYellow() || Emergency_StopButtonWhite()) {
        emergency_bits |= EMERGENCY_BIT_STOP;
      }
      if (lift_blue || lift_red) {
        emergency_bits |= EMERGENCY_BIT_LIFT;
      }
      if (lift_blue && lift_red) {
        emergency_bits |= EMERGENCY_BIT_BOTH_LIFT;
      }
      if (Emergency_Tilt() || Emergency_LowZAccelerometer()) {
        emergency_bits |= EMERGENCY_BIT_TILT;
      }
      if (!I2C_OnboardHealthy()) {
        emergency_bits |= EMERGENCY_BIT_SENSOR_FAULT;
      }
      if (emergency_recovery_eligible_now()) {
        emergency_bits |= EMERGENCY_BIT_RECOVERY_ELIGIBLE;
      }
      if (Emergency_RecoveryOutputAuthorized() != 0u) {
        emergency_bits |= EMERGENCY_BIT_RECOVERY_ACTIVE;
      }
    }
    status_pkt.emergency_bitmask = emergency_bits;

    // Power
    status_pkt.v_charge = charge_voltage;
    status_pkt.v_system = battery_voltage;
    status_pkt.charging_current = current;
    // No verified SoC source exists.  Keep the legacy byte for wire
    // compatibility; the ROS bridge publishes percentage as unknown (NaN),
    // not 0 %.  Do not infer SoC from voltage here.
    status_pkt.batt_percentage = 0;

    pkt_reset_cause_t reset_pkt;
    reset_pkt.type = PKT_ID_RESET_CAUSE;
    reset_pkt.reset_cause = g_boot_reset_cause_code;
    reset_pkt.last_stage_before_reset = g_boot_last_watchdog_stage_code;
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_RESET_SEND);
    mowgli_comms_send(&reset_pkt, sizeof(reset_pkt));
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_STATUS_SEND);
    mowgli_comms_send_status(&status_pkt);
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
    return;
  }

  if (nbt_due(&imu_nbt, now_tick)) {
    const uint32_t imu_wire_bytes = usb_cdc_framed_packet_size(sizeof(pkt_imu_t));
    if (!usb_cdc_should_send_telemetry_packet(imu_wire_bytes)) {
      WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
      return;
    }

    nbt_consume(&imu_nbt, now_tick);
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_IMU_BUILD);

    static uint32_t last_imu_tick = 0;
    float ax = 0.0f;
    float ay = 0.0f;
    float az = 0.0f;
    float gx = 0.0f;
    float gy = 0.0f;
    float gz = 0.0f;
    float mx = 0.0f;
    float my = 0.0f;
    float mz = 0.0f;

#ifdef EXTERNAL_IMU_ACCELERATION
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_IMU_ACCEL);
    if (!IMU_TryReadAccelerometer(&ax, &ay, &az)) {
      WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
      return;
    }
#endif

#ifdef EXTERNAL_IMU_ANGULAR
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_IMU_GYRO);
    if (!IMU_TryReadGyro(&gx, &gy, &gz)) {
      WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
      return;
    }
#endif

    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_IMU_MAG);
    if (!IMU_TryReadMag(&mx, &my, &mz)) {
      WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
      return;
    }

    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_IMU_PACKET_FILL);

    pkt_imu_t imu_pkt = {};
    imu_pkt.type = PKT_ID_IMU;
    imu_pkt.dt_millis = (uint16_t)(now_tick - last_imu_tick);
    last_imu_tick = now_tick;
    imu_pkt.acceleration_mss[0] = ax;
    imu_pkt.acceleration_mss[1] = ay;
    imu_pkt.acceleration_mss[2] = az;
    imu_pkt.gyro_rads[0] = gx;
    imu_pkt.gyro_rads[1] = gy;
    imu_pkt.gyro_rads[2] = gz;
    imu_pkt.mag_uT[0] = mx;
    imu_pkt.mag_uT[1] = my;
    imu_pkt.mag_uT[2] = mz;

    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_IMU_SEND);
    mowgli_comms_send_imu(&imu_pkt);
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
    return;
  }

  // Blade motor status (4 Hz) — only after system has initialized
  if (last_heartbeat_tick != 0u && nbt_due(&blade_nbt, now_tick)) {
    const uint32_t blade_wire_bytes =
        usb_cdc_framed_packet_size(sizeof(pkt_blade_status_t));
    if (!usb_cdc_should_send_telemetry_packet(blade_wire_bytes)) {
      WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
      return;
    }

    nbt_consume(&blade_nbt, now_tick);

    pkt_blade_status_t blade_pkt = {};
    blade_pkt.type = PKT_ID_BLADE_STATUS;
    blade_pkt.is_active = BLADEMOTOR_bActivated ? 1u : 0u;
    blade_pkt.rpm = BLADEMOTOR_u16RPM;
    blade_pkt.power_watts = BLADEMOTOR_u16Power;
    blade_pkt.temperature = blade_temperature;
    blade_pkt.error_count = BLADEMOTOR_u32Error;
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_BLADE_SEND);
    mowgli_comms_send(&blade_pkt, sizeof(blade_pkt));
    WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
    return;
  }

  WATCHDOG_SetMainLoopStage(WATCHDOG_STAGE_BROADCAST_EXIT);
}

/* ---------------------------------------------------------------------------
 * spinOnce — no-op (rosserial spin removed)
 * ---------------------------------------------------------------------------*/
extern "C" void spinOnce() {
  // COBS RX is handled in CDC_DataReceivedHandler(). The main loop applies the
  // parameter groups the host changed and services the flash commit / reports.
  apply_param_groups(fw_params_take_dirty_groups());
  fw_params_service(HAL_GetTick());
}

/* ---------------------------------------------------------------------------
 * Initialisation (replaces init_ROS)
 * ---------------------------------------------------------------------------*/
extern "C" void init_ROS() {
  // Initialise COBS comms layer
  mowgli_comms_init();

  // Register handlers for Host -> Firmware packets
  mowgli_comms_register_handler(PKT_ID_HEARTBEAT, on_heartbeat);
  mowgli_comms_register_handler(PKT_ID_CMD_VEL, on_cmd_vel);
  mowgli_comms_register_handler(PKT_ID_CMD_RECOVERY_VEL, on_cmd_recovery_vel);
  mowgli_comms_register_handler(PKT_ID_HL_STATE, on_hl_state);
  mowgli_comms_register_handler(PKT_ID_CMD_BLADE, on_cmd_blade);
  mowgli_comms_register_handler(PKT_ID_REBOOT, on_reboot);
  mowgli_comms_register_handler(PKT_ID_SET_PARAM, on_set_param);
  mowgli_comms_register_handler(PKT_ID_GET_PARAM, on_get_param);
  mowgli_comms_register_handler(PKT_ID_PARAM_COMMIT, on_param_commit);
  mowgli_comms_register_handler(PKT_ID_PARAM_STORE_RESET,
                                on_param_store_reset);
  mowgli_comms_register_handler(PKT_ID_CONFIG_REQ, on_config_req);

  // Initialise timers
  NBT_init(&led_nbt, LED_NBT_TIME_MS);
  NBT_init(&panel_nbt, PANEL_NBT_TIME_MS);
  NBT_init(&status_nbt, STATUS_NBT_TIME_MS);
  NBT_init(&imu_nbt, IMU_NBT_TIME_MS);
  NBT_init(&motors_nbt, MOTORS_NBT_TIME_MS);
  NBT_init(&blade_nbt, BLADE_NBT_TIME_MS);

  // Apply every runtime parameter group: the values fw_params_init() loaded
  // from flash (or the compiled defaults when none are stored), so a board the
  // host never talks to still runs the persisted configuration. The wheel PIs
  // are the vendored PX4 PID (pid.hpp) in PWM units; the yaw loop's output and
  // integral are both clamped to the trim limit.
  fw_params_mark_all_dirty();
  apply_param_groups(fw_params_take_dirty_groups());

  last_odom_tick = HAL_GetTick();
  /* Start the heartbeat watchdog at initialization, not at the first packet:
   * a host that sends actuator commands but omits HEARTBEAT must time out. */
  last_heartbeat_tick = HAL_GetTick();
  last_cmd_vel_tick = 0;
  valid_cmd_vel_seen = 0u;
  last_recovery_cmd_tick = 0u;
  valid_recovery_cmd_seen = 0u;
  recovery_left_target_mps = 0.0f;
  recovery_right_target_mps = 0.0f;
  heartbeat_seen = 0u;
  DRIVEMOTOR_SetHostZeroMotionIntent(1u);
}

float clamp(float d, float min, float max) {
  const float t = d < min ? min : d;
  return t > max ? max : t;
}
