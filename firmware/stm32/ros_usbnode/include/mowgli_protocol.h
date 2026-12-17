/* SPDX-License-Identifier: GPL-3.0 */
/**
 * @file mowgli_protocol.h
 * @brief Shared wire-protocol definitions for the Mowgli STM32 firmware.
 *
 * This header is the single source of truth for packet IDs, status/emergency
 * bitmasks, and packed wire-format structs. It is intentionally written in
 * plain C99 so it can be included by both the STM32 firmware (C) and the
 * ROS 2 bridge (C++ includes it via extern "C" guards or direct inclusion).
 *
 * Every struct is declared with #pragma pack(push,1) / #pragma pack(pop) to
 * guarantee no compiler-inserted padding. Fields are little-endian (native on
 * both STM32 Cortex-M3 and x86/ARM64 Linux).
 *
 * Wire frame format (per packet):
 *   [0x00] [COBS-encoded payload] [0x00]
 *   payload = packed struct bytes + CRC-16 CCITT (appended as last 2 bytes)
 *
 * IMPORTANT: Keep this header in sync with ll_datatypes.hpp on the ROS 2 side.
 * The struct layouts and packet IDs MUST be identical on both ends.
 */

#ifndef MOWGLI_PROTOCOL_H
#define MOWGLI_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Protocol version — increment when wire format changes incompatibly.
 * v2 moves runtime drive tuning to packet 0x54 and adds ticks_per_meter to
 * the payload so old firmware safely ignores the new packet instead of
 * mis-parsing it as legacy PID-only data.
 * v3 extends pkt_reset_cause_t with last_stage_before_reset so the host can
 * see which main-loop section was running when the WWDG fired. The same v3
 * diagnostic stack also uses the config request/response flags byte to gate
 * optional firmware diagnostics/breadcrumb detail on demand.
 * v4 adds packet 0x56 (pkt_set_kinematics_t) so the host can retune the runtime
 * max wheel-speed cap and wheel base without a reflash; old firmware safely
 * ignores the new packet ID (its compile-time MAX_MPS/WHEEL_BASE stay in force).
 * v5 adds packet 0x57 (pkt_set_safety_limits_t) so the host can TIGHTEN the
 * charge-voltage/current ceiling and the emergency-sensor timeouts without a
 * reflash. Every field is clamped so the wire can only make protection stronger
 * (lower charge limits, faster e-stop trips, harder emergency-clear), never
 * weaker; old firmware ignores the new ID and keeps its compile-time limits.
 * v6 GROWS pkt_set_yaw_pid_t (0x55) by one float (gyro_bias_radps, 17->21 B) so
 * the host can forward the freshly-measured gyro-Z bias into the firmware yaw
 * loop, which subtracts it before regulation. Unlike v4/v5 (new packet IDs that
 * old firmware ignores), this is a BREAKING layout change to an EXISTING packet:
 * host and firmware MUST match. The compat gate (MOWGLI_PROTOCOL_VERSION) blocks
 * mowing on a mismatch, and the CRC over the grown body means a v5 firmware fed
 * a 21-byte packet fails the CRC and safely drops it rather than misapplying it.
 * v7 REPLACES the four per-group runtime packets (0x54 drive PID, 0x55 yaw PID,
 * 0x56 kinematics, 0x57 safety limits) with one generic parameter protocol:
 * SET_PARAM (0x58) / GET_PARAM (0x59) / PARAM_COMMIT (0x5A) host->firmware and
 * PARAM_VALUE (0x13) / PARAM_STORE_STATUS (0x14) firmware->host. Every runtime
 * parameter has a stable id and an absolute envelope (fw_param_catalog.h); the
 * firmware reports the value it actually applied, and persists the set in an
 * append-only flash log (fw_param_log.h) that is re-applied at boot, before the
 * host connects. Breaking: 0x54-0x57 are no longer handled — never reuse those
 * ids.
 * v8 adds an explicitly requested, request-id guarded parameter-log reset
 * (0x5B). It is armed only while the board is stopped and is carried out at
 * the next boot before the watchdog starts. A log with a committed record is
 * never erased automatically.
 * v9 replaces odometry dt_millis with a 32-bit acquisition_millis HAL tick
 * (17->19 bytes). Receivers subtract acquisition time and cumulative ticks
 * between the same received samples, retaining time across USB packet drops.
 * Host and firmware must be upgraded together; the compatibility gate blocks
 * mowing with an older protocol. IMU timing is unchanged.
 * v10 adds remote emergency recovery crawl: packet PKT_ID_CMD_RECOVERY_VEL
 * (0x5C, magic 0xE7, 12 bytes) and status emergency_bitmask flags
 * EMERGENCY_BIT_TILT / BOTH_LIFT / SENSOR_FAULT / RECOVERY_ELIGIBLE /
 * RECOVERY_ACTIVE. Normal PKT_ID_CMD_VEL remains unconditionally blocked
 * during any emergency; only firmware-verified blade-off single-wheel-lift or
 * tilt recovery is permitted, capped at 0.15 m/s with a 250 ms dead-man.
 * ---------------------------------------------------------------------------*/

#define MOWGLI_PROTOCOL_VERSION 10u

/* ---------------------------------------------------------------------------
 * Firmware version (semantic version of THIS firmware build).
 *
 * Reported to the host in pkt_config_rsp_t (PKT_ID_CONFIG_RSP) so the ROS 2
 * image can confirm it is talking to a compatible firmware and, if not, tell
 * the operator to reflash. The COMPATIBILITY key is MOWGLI_PROTOCOL_VERSION
 * (the wire format); this semver is the human-readable build identity shown in
 * the GUI / logs. Bump the patch on any firmware release, and major/minor for
 * notable changes.
 * ---------------------------------------------------------------------------*/

/* Injected at compile time from git by git_build_id.py (PlatformIO pre-build
 * hook) so every commit auto-bumps the reported firmware_version with no manual
 * step. These #ifndef fallbacks apply only to builds where the hook did not run
 * (e.g. a source-tarball build with no git). Display/identity only — the
 * host↔firmware COMPATIBILITY key is MOWGLI_PROTOCOL_VERSION, never this. */
#ifndef MOWGLI_FW_VERSION_MAJOR
#define MOWGLI_FW_VERSION_MAJOR 1u
#endif
#ifndef MOWGLI_FW_VERSION_MINOR
#define MOWGLI_FW_VERSION_MINOR 0u
#endif
#ifndef MOWGLI_FW_VERSION_PATCH
#define MOWGLI_FW_VERSION_PATCH 0u
#endif

/* ---------------------------------------------------------------------------
 * Packet IDs
 * Firmware -> Host (STM32 -> Raspberry Pi)
 * ---------------------------------------------------------------------------*/

/** System status packet (LlStatus / pkt_status_t). */
#define PKT_ID_STATUS 0x01u

/** IMU data packet (LlImu / pkt_imu_t). */
#define PKT_ID_IMU 0x02u

/** UI button event packet (LlUiEvent / pkt_ui_event_t). */
#define PKT_ID_UI_EVENT 0x03u

/** Wheel odometry packet (LlOdometry / pkt_odometry_t). */
#define PKT_ID_ODOMETRY 0x04u

/** STM32 boot reset cause packet. */
#define PKT_ID_RESET_CAUSE 0x06u

/** Blade motor status packet (pkt_blade_status_t). */
#define PKT_ID_BLADE_STATUS 0x05u

/** High-level config response packet. */
#define PKT_ID_CONFIG_RSP 0x12u

/** One runtime parameter's applied value + envelope (pkt_param_value_t).
 *  Sent after every SET_PARAM and in answer to GET_PARAM. */
#define PKT_ID_PARAM_VALUE 0x13u

/** Flash persistence state (pkt_param_store_status_t). Sent after a
 *  PARAM_COMMIT is processed and in answer to GET_PARAM(FW_PARAM_ID_ALL). */
#define PKT_ID_PARAM_STORE_STATUS 0x14u

/* ---------------------------------------------------------------------------
 * Packet IDs
 * Host -> Firmware (Raspberry Pi -> STM32)
 * ---------------------------------------------------------------------------*/

/** High-level config request packet. */
#define PKT_ID_CONFIG_REQ 0x11u

/**
 * Heartbeat packet.
 * Must be sent at regular intervals (~250 ms). STM32 declares an emergency
 * stop if the heartbeat is absent for more than its timeout window.
 */
#define PKT_ID_HEARTBEAT 0x42u

/** High-level state packet (mode + GPS quality). */
#define PKT_ID_HL_STATE 0x43u

/** Velocity command packet (forward + angular velocity). */
#define PKT_ID_CMD_VEL 0x50u

/** Blade motor control packet (on/off + direction). */
#define PKT_ID_CMD_BLADE 0x51u

/** Reboot request (Host -> Firmware). Triggers NVIC_SystemReset when the
 *  payload magic byte matches PKT_REBOOT_MAGIC — recovers a wedged board
 *  (e.g. IMU emitting NaN) without a manual power-cycle. */
#define PKT_ID_REBOOT 0x52u
#define PKT_REBOOT_MAGIC 0xB0u

/* 0x54-0x57 (SET_DRIVE_PID, SET_YAW_PID, SET_KINEMATICS, SET_SAFETY_LIMITS)
 * were retired in protocol v7 in favour of SET_PARAM. Never reuse them. */

/** Set one runtime parameter (pkt_set_param_t). The firmware coerces the
 *  value into the parameter's absolute envelope (fw_param_catalog.h), applies
 *  it from the main loop, and answers with PKT_ID_PARAM_VALUE. */
#define PKT_ID_SET_PARAM 0x58u

/** Ask for one parameter's PKT_ID_PARAM_VALUE, or every parameter's plus a
 *  PKT_ID_PARAM_STORE_STATUS with id FW_PARAM_ID_ALL (pkt_get_param_t). */
#define PKT_ID_GET_PARAM 0x59u

/** Persist the current parameter set to flash (pkt_param_commit_t). A set
 *  identical to the stored one is not rewritten, so the host may commit after
 *  every reconnect burst without wearing the flash. */
#define PKT_ID_PARAM_COMMIT 0x5Au
#define PKT_PARAM_COMMIT_MAGIC 0xC5u
/** Explicitly reset the parameter flash log at next boot. */
#define PKT_ID_PARAM_STORE_RESET 0x5Bu
#define PKT_PARAM_STORE_RESET_MAGIC 0xD3u

/** Bounded, blade-off remote recovery velocity command during an eligible
 *  emergency (single wheel lift or tilt). Requires PKT_RECOVERY_VEL_MAGIC. */
#define PKT_ID_CMD_RECOVERY_VEL 0x5Cu
#define PKT_RECOVERY_VEL_MAGIC 0xE7u

/* ---------------------------------------------------------------------------
 * status_bitmask bit definitions  (pkt_status_t::status_bitmask)
 * ---------------------------------------------------------------------------*/

/** Firmware has completed its initialisation sequence. */
#define STATUS_BIT_INITIALIZED (1u << 0u)

/** Raspberry Pi power rail is active. */
#define STATUS_BIT_RASPI_POWER (1u << 1u)

/** Charging is currently active. */
#define STATUS_BIT_CHARGING (1u << 2u)

/* Bit 3 is reserved. */

/** Rain sensor has detected moisture. */
#define STATUS_BIT_RAIN (1u << 4u)

/** Sound hardware is present and available. */
#define STATUS_BIT_SOUND_AVAIL (1u << 5u)

/** Sound hardware is currently playing audio. */
#define STATUS_BIT_SOUND_BUSY (1u << 6u)

/** UI panel hardware is present and available. */
#define STATUS_BIT_UI_AVAIL (1u << 7u)

/* ---------------------------------------------------------------------------
 * emergency_bitmask bit definitions  (pkt_status_t::emergency_bitmask)
 * ---------------------------------------------------------------------------*/

/** Emergency condition is latched (requires explicit release). */
#define EMERGENCY_BIT_LATCH (1u << 0u)

/** Stop-button emergency is active. */
#define EMERGENCY_BIT_STOP (1u << 1u)

/** Wheel-lift emergency is active (at least one wheel lifted). */
#define EMERGENCY_BIT_LIFT (1u << 2u)

/** Mechanical or accelerometer tilt emergency is active. */
#define EMERGENCY_BIT_TILT (1u << 3u)

/** Both wheels are lifted simultaneously (recovery forbidden). */
#define EMERGENCY_BIT_BOTH_LIFT (1u << 4u)

/** Onboard safety I2C sensor fault (0x40, recovery forbidden). */
#define EMERGENCY_BIT_SENSOR_FAULT (1u << 5u)

/** Firmware-authoritative flag: remote recovery crawl is currently eligible. */
#define EMERGENCY_BIT_RECOVERY_ELIGIBLE (1u << 6u)

/** Firmware-authoritative flag: recovery crawl output is currently active. */
#define EMERGENCY_BIT_RECOVERY_ACTIVE (1u << 7u)

/* ---------------------------------------------------------------------------
 * Reset cause values  (pkt_reset_cause_t::reset_cause)
 * ---------------------------------------------------------------------------*/

#define RESET_CAUSE_UNKNOWN 0u
#define RESET_CAUSE_PIN 1u
#define RESET_CAUSE_POR_PDR 2u
#define RESET_CAUSE_BOR 3u
#define RESET_CAUSE_SFTRST 4u
#define RESET_CAUSE_IWDG 5u
#define RESET_CAUSE_WWDG 6u
#define RESET_CAUSE_LPWR 7u

/* ---------------------------------------------------------------------------
 * Watchdog breadcrumb values  (pkt_reset_cause_t::last_stage_before_reset)
 * ---------------------------------------------------------------------------*/

#define WATCHDOG_STAGE_NONE 0u
#define WATCHDOG_STAGE_CHATTER 1u
#define WATCHDOG_STAGE_MOTORS 2u
#define WATCHDOG_STAGE_PANEL 3u
#define WATCHDOG_STAGE_ROS_SPIN 4u
#define WATCHDOG_STAGE_BROADCAST 5u
#define WATCHDOG_STAGE_DRIVEMOTOR_RX 6u
#define WATCHDOG_STAGE_PERIMETER 7u
#define WATCHDOG_STAGE_ADC 8u
#define WATCHDOG_STAGE_CHARGER 9u
#define WATCHDOG_STAGE_STATUS_LED 10u
#define WATCHDOG_STAGE_ULTRASONIC_HANDLER 11u
#define WATCHDOG_STAGE_ULTRASONIC_APP 12u
#define WATCHDOG_STAGE_WATCHDOG_REFRESH 13u
#define WATCHDOG_STAGE_DRIVEMOTOR_10MS 14u
#define WATCHDOG_STAGE_BLADEMOTOR 15u
#define WATCHDOG_STAGE_BUZZER 16u
#define WATCHDOG_STAGE_EMERGENCY 17u
#define WATCHDOG_STAGE_BROADCAST_ENTER 18u
#define WATCHDOG_STAGE_BROADCAST_IMU_BUILD 19u
#define WATCHDOG_STAGE_BROADCAST_IMU_SEND 20u
#define WATCHDOG_STAGE_BROADCAST_RESET_SEND 21u
#define WATCHDOG_STAGE_BROADCAST_STATUS_SEND 22u
#define WATCHDOG_STAGE_BROADCAST_BLADE_SEND 23u
#define WATCHDOG_STAGE_BROADCAST_EXIT 24u
#define WATCHDOG_STAGE_CDC_TX_ENTER 25u
#define WATCHDOG_STAGE_CDC_TX_QUEUE 26u
#define WATCHDOG_STAGE_CDC_TX_RESUME 27u
#define WATCHDOG_STAGE_CDC_TX_EXIT 28u
#define WATCHDOG_STAGE_IMU_ACCEL 29u
#define WATCHDOG_STAGE_IMU_GYRO 30u
#define WATCHDOG_STAGE_IMU_MAG 31u
#define WATCHDOG_STAGE_IMU_PACKET_FILL 32u
#define WATCHDOG_STAGE_USB_IRQ_ENTER 33u
#define WATCHDOG_STAGE_USB_IRQ_EXIT 34u
#define WATCHDOG_STAGE_CDC_RX_ENTER 35u
#define WATCHDOG_STAGE_CDC_RX_PROCESS 36u
#define WATCHDOG_STAGE_CDC_RX_EXIT 37u
#define WATCHDOG_STAGE_CDC_TX_PACKET 38u
#define WATCHDOG_STAGE_CDC_TX_COMPLETE 39u
#define WATCHDOG_STAGE_USB_RESET 40u
#define WATCHDOG_STAGE_USB_SUSPEND 41u
#define WATCHDOG_STAGE_USB_RESUME 42u
#define WATCHDOG_STAGE_CDC_TX_PACKET_FAIL 43u
#define WATCHDOG_STAGE_CDC_TX_BUSY_STUCK 44u
#define WATCHDOG_STAGE_CDC_TX_QUEUE_FULL 45u
#define WATCHDOG_STAGE_CDC_HOST_CLOSED 46u

/* ---------------------------------------------------------------------------
 * USS sensor count
 * ---------------------------------------------------------------------------*/

/** Number of ultrasonic range sensors reported in pkt_status_t. */
#define MOWGLI_USS_COUNT 5u

/* ---------------------------------------------------------------------------
 * Config flags
 * ---------------------------------------------------------------------------*/

/** Optional firmware diagnostics / fine-grained breadcrumbs enabled. */
#define CONFIG_FLAG_FIRMWARE_DEBUG (1u << 0u)

/* ---------------------------------------------------------------------------
 * Packed wire-format structs
 *
 * All structs begin with a uint8_t 'type' field that holds the PKT_ID_*
 * constant for that message, followed by payload fields, and end with a
 * uint16_t 'crc' field that holds the CRC-16 CCITT computed over all bytes
 * that precede it (i.e. from 'type' up to but not including 'crc').
 * ---------------------------------------------------------------------------*/

#pragma pack(push, 1)

/**
 * @brief System status packet — Firmware -> Host (PKT_ID_STATUS = 0x01).
 *
 * Sent periodically by the STM32 at approximately 25 Hz. Contains battery
 * voltages, ultrasonic ranges, charging state, and emergency flags.
 *
 * Wire size: 36 bytes (must match sizeof(LlStatus) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;                         /**< PKT_ID_STATUS */
  uint8_t status_bitmask;               /**< See STATUS_BIT_* defines */
  float uss_ranges_m[MOWGLI_USS_COUNT]; /**< Ultrasonic ranges [m] */
  uint8_t emergency_bitmask;            /**< See EMERGENCY_BIT_* defines */
  float v_charge;                       /**< Charge input voltage [V] */
  float v_system;                       /**< Battery / system voltage [V] */
  float charging_current;               /**< Charging current [A] */
  uint8_t batt_percentage;              /**< Reserved until a verified SoC provider exists; currently 0. */
  uint16_t crc; /**< CRC-16 CCITT over preceding bytes */
} pkt_status_t;

/**
 * @brief IMU data packet — Firmware -> Host (PKT_ID_IMU = 0x02).
 *
 * Sent at the IMU sample rate (typically 50-100 Hz).
 *
 * Wire size: 40 bytes (must match sizeof(LlImu) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;              /**< PKT_ID_IMU */
  uint16_t dt_millis;        /**< Time delta since previous packet [ms] */
  float acceleration_mss[3]; /**< Linear acceleration x/y/z [m/s^2] */
  float gyro_rads[3];        /**< Angular velocity x/y/z [rad/s] */
  float mag_uT[3];           /**< Magnetic field x/y/z [uT] */
  uint16_t crc;              /**< CRC-16 CCITT over preceding bytes */
} pkt_imu_t;

/**
 * @brief UI button event packet — Firmware -> Host (PKT_ID_UI_EVENT = 0x03).
 *
 * Sent once per user interaction on the panel.
 *
 * Wire size: 5 bytes (must match sizeof(LlUiEvent) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;           /**< PKT_ID_UI_EVENT */
  uint8_t button_id;      /**< Panel button identifier */
  uint8_t press_duration; /**< 0 = short, 1 = long, 2 = very long */
  uint16_t crc;           /**< CRC-16 CCITT over preceding bytes */
} pkt_ui_event_t;

/**
 * @brief Wheel odometry packet — Firmware -> Host (PKT_ID_ODOMETRY = 0x04).
 *
 * Sent every 20 ms when the drive motor controller responds with encoder data.
 *
 * Signed, self-contained representation: the encoder tick counters are
 * signed cumulative counts (polarity = direction), and per-wheel velocity
 * is computed firmware-side using the hardware-timer-accurate dt so the
 * host doesn't have to divide by a jittery USB-arrival interval.
 *
 * Acquisition time and cumulative ticks identify the same sample. Receivers
 * subtract both between received samples, including any skipped transmissions.
 *
 * Wire size: 19 bytes (must match sizeof(LlOdometry) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;        /**< PKT_ID_ODOMETRY */
  uint32_t acquisition_millis; /**< HAL tick at encoder acquisition [ms], wraps at 2^32 */
  int32_t left_ticks;  /**< Signed cumulative left encoder ticks */
  int32_t right_ticks; /**< Signed cumulative right encoder ticks */
  int16_t left_velocity_mm_s;  /**< Signed left wheel velocity [mm/s] */
  int16_t right_velocity_mm_s; /**< Signed right wheel velocity [mm/s] */
  uint16_t crc;                /**< CRC-16 CCITT over preceding bytes */
} pkt_odometry_t;

/**
 * @brief Boot reset cause packet — Firmware -> Host (PKT_ID_RESET_CAUSE = 0x06).
 *
 * Sent periodically so the host can recover the current boot cause even if it
 * connected after the STM32 had already started streaming. When the boot cause
 * is WWDG, last_stage_before_reset carries the persisted main-loop breadcrumb
 * saved by the watchdog early-wakeup callback just before the reset.
 *
 * Wire size: 5 bytes.
 */
typedef struct {
  uint8_t type;                    /**< PKT_ID_RESET_CAUSE */
  uint8_t reset_cause;             /**< RESET_CAUSE_* enum value */
  uint8_t last_stage_before_reset; /**< WATCHDOG_STAGE_* enum value */
  uint16_t crc;                    /**< CRC-16 CCITT over preceding bytes */
} pkt_reset_cause_t;

/**
 * @brief Heartbeat packet — Host -> Firmware (PKT_ID_HEARTBEAT = 0x42).
 *
 * The host must send this at least once every ~500 ms or the STM32 will
 * declare an emergency stop. The emergency_requested / emergency_release
 * fields allow the host to assert or release the emergency state
 * independently of the timeout watchdog.
 *
 * Wire size: 5 bytes (must match sizeof(LlHeartbeat) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;                /**< PKT_ID_HEARTBEAT */
  uint8_t emergency_requested; /**< Non-zero: assert emergency stop */
  uint8_t
      emergency_release_requested; /**< Non-zero: release latched emergency */
  uint16_t crc;                    /**< CRC-16 CCITT over preceding bytes */
} pkt_heartbeat_t;

/**
 * @brief High-level state packet — Host -> Firmware (PKT_ID_HL_STATE = 0x43).
 *
 * Informs the STM32 of the current operating mode and GPS fix quality so it
 * can make contextual decisions (e.g. UI feedback, docking speed limits).
 *
 * Wire size: 5 bytes (must match sizeof(LlHighLevelState) in ll_datatypes.hpp).
 */
/**
 * High-level operating modes sent by the ROS 2 host.
 * These MUST match the constants in mowgli_interfaces/msg/HighLevelStatus.msg.
 */
#define HL_MODE_NULL 0u          /**< Emergency or transitional */
#define HL_MODE_IDLE 1u          /**< Idle, docked, charging */
#define HL_MODE_AUTONOMOUS 2u    /**< Autonomous mowing */
#define HL_MODE_RECORDING 3u     /**< Area boundary recording */
#define HL_MODE_MANUAL_MOWING 4u /**< Manual teleop with blade */

typedef struct {
  uint8_t type;         /**< PKT_ID_HL_STATE */
  uint8_t current_mode; /**< High-level operating mode (HL_MODE_*) */
  uint8_t gps_quality;  /**< GPS fix quality [0-100] */
  uint16_t crc;         /**< CRC-16 CCITT over preceding bytes */
} pkt_hl_state_t;

/**
 * @brief Velocity command packet — Host -> Firmware (PKT_ID_CMD_VEL = 0x50).
 *
 * Bridges geometry_msgs/Twist from the ROS 2 navigation stack into the
 * firmware's differential-drive motion controller.
 *
 * Wire size: 11 bytes (must match sizeof(LlCmdVel) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;    /**< PKT_ID_CMD_VEL */
  float linear_x;  /**< Forward velocity [m/s] */
  float angular_z; /**< Yaw (angular) velocity [rad/s] */
  uint16_t crc;    /**< CRC-16 CCITT over preceding bytes */
} pkt_cmd_vel_t;

/**
 * @brief Emergency recovery crawl velocity packet — Host -> Firmware
 * (PKT_ID_CMD_RECOVERY_VEL = 0x5C).
 *
 * Separate from PKT_ID_CMD_VEL so normal navigation/teleop commands can never
 * move the robot during an emergency. Accepted only when magic matches
 * PKT_RECOVERY_VEL_MAGIC and firmware recovery eligibility holds.
 *
 * Wire size: 12 bytes (must match sizeof(LlCmdRecoveryVel) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;    /**< PKT_ID_CMD_RECOVERY_VEL */
  uint8_t magic;   /**< Must equal PKT_RECOVERY_VEL_MAGIC (0xE7) */
  float linear_x;  /**< Forward velocity [m/s] (clamped firmware-side) */
  float angular_z; /**< Yaw (angular) velocity [rad/s] (clamped firmware-side) */
  uint16_t crc;    /**< CRC-16 CCITT over preceding bytes */
} pkt_cmd_recovery_vel_t;

/**
 * @brief Blade motor control packet — Host -> Firmware (PKT_ID_CMD_BLADE =
 * 0x51).
 *
 * Commands the blade motor on/off and direction.
 *
 * Wire size: 5 bytes.
 */
typedef struct {
  uint8_t type;      /**< PKT_ID_CMD_BLADE */
  uint8_t blade_on;  /**< 1=start blade, 0=stop blade */
  uint8_t blade_dir; /**< 0=normal, 1=reverse */
  uint16_t crc;      /**< CRC-16 CCITT over preceding bytes */
} pkt_cmd_blade_t;

/**
 * @brief Reboot request packet — Host -> Firmware (PKT_ID_REBOOT = 0x52).
 *
 * Triggers NVIC_SystemReset, but only when magic == PKT_REBOOT_MAGIC, so a
 * corrupt/misframed packet cannot accidentally reset the board.
 *
 * Wire size: 4 bytes.
 */
typedef struct {
  uint8_t type;  /**< PKT_ID_REBOOT */
  uint8_t magic; /**< Must equal PKT_REBOOT_MAGIC (0xB0) */
  uint16_t crc;  /**< CRC-16 CCITT over preceding bytes */
} pkt_reboot_t;

/**
 * @brief Set one runtime parameter — Host -> Firmware (PKT_ID_SET_PARAM = 0x58).
 *
 * value is always a float on the wire; integer, boolean and sign parameters
 * are rounded/coerced by the firmware (fw_param_coerce). A non-finite value is
 * rejected and leaves the parameter unchanged.
 *
 * Wire size: 9 bytes (must match sizeof(LlSetParam) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;      /**< PKT_ID_SET_PARAM */
  uint16_t param_id; /**< FW_PARAM_* id (fw_param_catalog.h) */
  float value;       /**< Requested value */
  uint16_t crc;      /**< CRC-16 CCITT over preceding bytes */
} pkt_set_param_t;

/**
 * @brief Request parameter reports — Host -> Firmware (PKT_ID_GET_PARAM = 0x59).
 *
 * Wire size: 5 bytes (must match sizeof(LlGetParam) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;      /**< PKT_ID_GET_PARAM */
  uint16_t param_id; /**< FW_PARAM_* id, or FW_PARAM_ID_ALL (0xFFFF) */
  uint16_t crc;      /**< CRC-16 CCITT over preceding bytes */
} pkt_get_param_t;

/**
 * @brief Persist the parameter set — Host -> Firmware (PKT_ID_PARAM_COMMIT = 0x5A).
 *
 * Wire size: 4 bytes (must match sizeof(LlParamCommit) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;  /**< PKT_ID_PARAM_COMMIT */
  uint8_t magic; /**< Must equal PKT_PARAM_COMMIT_MAGIC (0xC5) */
  uint16_t crc;  /**< CRC-16 CCITT over preceding bytes */
} pkt_param_commit_t;

/**
 * @brief Arm an explicit next-boot parameter-log reset — Host -> Firmware.
 *
 * Wire size: 8 bytes (must match LlParamStoreReset in ll_datatypes.hpp).
 * request_id is nonzero and unique for each operator reset action. The
 * firmware compares it with the currently retained RTC ID; this is bounded
 * duplicate protection, not durable history (an interrupted later arm can
 * partially replace the retained ID before its marker becomes valid).
 */
typedef struct {
  uint8_t type;        /**< PKT_ID_PARAM_STORE_RESET */
  uint8_t magic;       /**< Must equal PKT_PARAM_STORE_RESET_MAGIC (0xD3) */
  uint32_t request_id; /**< Nonzero ID for this explicit reset action */
  uint16_t crc;        /**< CRC-16 CCITT over preceding bytes */
} pkt_param_store_reset_t;

/** pkt_param_value_t::flags */
#define PARAM_VALUE_FLAG_PERSISTED 0x01u /**< applied value == the one in flash */
#define PARAM_VALUE_FLAG_VOLATILE 0x02u  /**< never persisted (re-measured) */

/**
 * @brief One parameter's state — Firmware -> Host (PKT_ID_PARAM_VALUE = 0x13).
 *
 * status is the fw_param_status_t of the LAST set of this parameter (OK when it
 * was never set since boot); value is what the firmware is running with now.
 *
 * Wire size: 23 bytes (must match sizeof(LlParamValue) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;        /**< PKT_ID_PARAM_VALUE */
  uint16_t param_id;   /**< FW_PARAM_* id */
  uint8_t status;      /**< fw_param_status_t */
  uint8_t flags;       /**< PARAM_VALUE_FLAG_* */
  float value;         /**< Applied value */
  float default_value; /**< Compiled power-on default */
  float min_value;     /**< Absolute envelope, lower bound */
  float max_value;     /**< Absolute envelope, upper bound */
  uint16_t crc;        /**< CRC-16 CCITT over preceding bytes */
} pkt_param_value_t;

/** pkt_param_store_status_t::boot_source */
#define PARAM_BOOT_DEFAULTS 0u    /**< no valid record: compiled defaults */
#define PARAM_BOOT_FLASH 1u       /**< values loaded from the flash log */
#define PARAM_BOOT_FLASH_ERASED 2u /**< explicitly reset, or invalid data without a valid record */

/** pkt_param_store_status_t::last_commit */
#define PARAM_COMMIT_NONE 0u      /**< no commit since boot */
#define PARAM_COMMIT_WRITTEN 1u   /**< new record programmed */
#define PARAM_COMMIT_UNCHANGED 2u /**< identical to the stored set: skipped */
#define PARAM_COMMIT_PENDING 3u   /**< programming in progress */
#define PARAM_COMMIT_LOG_FULL 4u  /**< no room: operator reset is required */
#define PARAM_COMMIT_ERROR 5u     /**< flash program error */
#define PARAM_COMMIT_RESET_PENDING 6u /**< reset armed or boot reset unresolved */

/**
 * @brief Flash persistence state — Firmware -> Host
 * (PKT_ID_PARAM_STORE_STATUS = 0x14).
 *
 * Wire size: 9 bytes (must match sizeof(LlParamStoreStatus) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;           /**< PKT_ID_PARAM_STORE_STATUS */
  uint8_t boot_source;    /**< PARAM_BOOT_* */
  uint8_t last_commit;    /**< PARAM_COMMIT_* */
  uint16_t records_left;  /**< full records that still fit before an erase */
  uint16_t param_count;   /**< parameters this firmware knows */
  uint32_t reset_request_id; /**< retained reset ID, not durable request history; zero if blank */
  uint16_t crc;           /**< CRC-16 CCITT over preceding bytes */
} pkt_param_store_status_t;

/**
 * @brief Blade motor status packet — Firmware -> Host (PKT_ID_BLADE_STATUS =
 * 0x05).
 *
 * Sent periodically (~4 Hz) with blade motor telemetry.
 *
 * Wire size: 16 bytes.
 */
typedef struct {
  uint8_t type;         /**< PKT_ID_BLADE_STATUS */
  uint8_t is_active;    /**< 1=running, 0=stopped */
  uint16_t rpm;         /**< Blade motor RPM */
  uint16_t power_watts; /**< ESC current [mA]; legacy field name, not watts */
  float temperature;    /**< Blade/motor temperature [C] */
  uint32_t error_count; /**< Cumulative error counter */
  uint16_t crc;         /**< CRC-16 CCITT over preceding bytes */
} pkt_blade_status_t;

/**
 * @brief Config request packet — Host -> Firmware (PKT_ID_CONFIG_REQ = 0x11).
 *
 * A bare trigger sent by the host on every (re)connect; the firmware replies
 * with pkt_config_rsp_t. Firmware that predates this handshake simply ignores
 * the unknown packet ID and never replies — which the host reads (after a
 * timeout) as "incompatible firmware, reflash required".
 *
 * The flags byte is a runtime control surface piggybacked onto the existing
 * handshake path; CONFIG_FLAG_FIRMWARE_DEBUG keeps optional firmware
 * diagnostics off by default and lets the GUI enable them temporarily.
 *
 * Wire size: 4 bytes (must match sizeof(LlConfigReq) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type; /**< PKT_ID_CONFIG_REQ */
  uint8_t flags; /**< CONFIG_FLAG_* requested by the host */
  uint16_t crc; /**< CRC-16 CCITT over preceding bytes */
} pkt_config_req_t;

/**
 * @brief Config response packet — Firmware -> Host (PKT_ID_CONFIG_RSP = 0x12).
 *
 * Reports the firmware's wire-protocol version (MOWGLI_PROTOCOL_VERSION — the
 * compatibility key the host compares against its own), the currently-active
 * runtime config flags, and the human-readable firmware semantic version. Sent
 * in reply to PKT_ID_CONFIG_REQ.
 *
 * Wire size: 8 bytes (must match sizeof(LlConfigRsp) in ll_datatypes.hpp).
 */
typedef struct {
  uint8_t type;             /**< PKT_ID_CONFIG_RSP */
  uint8_t protocol_version; /**< MOWGLI_PROTOCOL_VERSION on this firmware */
  uint8_t active_flags;     /**< CONFIG_FLAG_* currently active on firmware */
  uint8_t fw_version_major; /**< MOWGLI_FW_VERSION_MAJOR */
  uint8_t fw_version_minor; /**< MOWGLI_FW_VERSION_MINOR */
  uint8_t fw_version_patch; /**< MOWGLI_FW_VERSION_PATCH */
  uint16_t crc;             /**< CRC-16 CCITT over preceding bytes */
} pkt_config_rsp_t;

#pragma pack(pop)

/* ---------------------------------------------------------------------------
 * Compile-time layout verification
 *
 * Computed sizes (all fields packed, no padding):
 *
 *   pkt_status_t:
 *     type(1) + status_bitmask(1) + uss_ranges_m[5](20) +
 *     emergency_bitmask(1) + v_charge(4) + v_system(4) +
 *     charging_current(4) + batt_percentage(1) + crc(2) = 38
 *
 *   pkt_imu_t:
 *     type(1) + dt_millis(2) + acceleration_mss[3](12) +
 *     gyro_rads[3](12) + mag_uT[3](12) + crc(2) = 41
 *
 *   pkt_ui_event_t:
 *     type(1) + button_id(1) + press_duration(1) + crc(2) = 5
 *
 *   pkt_odometry_t:
 *     type(1) + acquisition_millis(4) + left_ticks(4) + right_ticks(4) +
 *     left_velocity_mm_s(2) + right_velocity_mm_s(2) + crc(2) = 19
 *
 *   pkt_reset_cause_t:
 *     type(1) + reset_cause(1) + last_stage_before_reset(1) + crc(2) = 5
 *
 *   pkt_heartbeat_t:
 *     type(1) + emergency_requested(1) + emergency_release_requested(1) +
 *     crc(2) = 5
 *
 *   pkt_hl_state_t:
 *     type(1) + current_mode(1) + gps_quality(1) + crc(2) = 5
 *
 *   pkt_cmd_vel_t:
 *     type(1) + linear_x(4) + angular_z(4) + crc(2) = 11
 *
 * NOTE: The static_assert() values in ll_datatypes.hpp (36 and 40 for
 * LlStatus and LlImu respectively) appear to be incorrect — the field-by-
 * field sums above yield 38 and 41. The struct layouts here are the
 * authoritative wire-format definition; the ll_datatypes.hpp assert values
 * should be corrected to match.
 * ---------------------------------------------------------------------------*/

#if defined(__STDC_VERSION__) && (__STDC_VERSION__ >= 201112L)
_Static_assert(sizeof(pkt_status_t) == 38u, "pkt_status_t layout unexpected");
_Static_assert(sizeof(pkt_imu_t) == 41u, "pkt_imu_t layout unexpected");
_Static_assert(sizeof(pkt_ui_event_t) == 5u,
               "pkt_ui_event_t layout unexpected");
_Static_assert(sizeof(pkt_odometry_t) == 19u,
               "pkt_odometry_t layout unexpected");
_Static_assert(sizeof(pkt_reset_cause_t) == 5u,
               "pkt_reset_cause_t layout unexpected");
_Static_assert(sizeof(pkt_heartbeat_t) == 5u,
               "pkt_heartbeat_t layout unexpected");
_Static_assert(sizeof(pkt_hl_state_t) == 5u,
               "pkt_hl_state_t layout unexpected");
_Static_assert(sizeof(pkt_cmd_vel_t) == 11u, "pkt_cmd_vel_t layout unexpected");
_Static_assert(sizeof(pkt_cmd_recovery_vel_t) == 12u,
               "pkt_cmd_recovery_vel_t layout unexpected");
_Static_assert(offsetof(pkt_cmd_recovery_vel_t, magic) == 1u,
               "pkt_cmd_recovery_vel_t.magic offset unexpected");
_Static_assert(offsetof(pkt_cmd_recovery_vel_t, linear_x) == 2u,
               "pkt_cmd_recovery_vel_t.linear_x offset unexpected");
_Static_assert(offsetof(pkt_cmd_recovery_vel_t, angular_z) == 6u,
               "pkt_cmd_recovery_vel_t.angular_z offset unexpected");
_Static_assert(offsetof(pkt_cmd_recovery_vel_t, crc) == 10u,
               "pkt_cmd_recovery_vel_t.crc offset unexpected");
_Static_assert(sizeof(pkt_config_req_t) == 4u,
               "pkt_config_req_t layout unexpected");
_Static_assert(sizeof(pkt_config_rsp_t) == 8u,
               "pkt_config_rsp_t layout unexpected");
_Static_assert(sizeof(pkt_set_param_t) == 9u, "pkt_set_param_t layout unexpected");
_Static_assert(offsetof(pkt_set_param_t, param_id) == 1u,
               "pkt_set_param_t.param_id offset unexpected");
_Static_assert(offsetof(pkt_set_param_t, value) == 3u,
               "pkt_set_param_t.value offset unexpected");
_Static_assert(offsetof(pkt_set_param_t, crc) == 7u,
               "pkt_set_param_t.crc offset unexpected");

_Static_assert(sizeof(pkt_get_param_t) == 5u, "pkt_get_param_t layout unexpected");
_Static_assert(offsetof(pkt_get_param_t, param_id) == 1u,
               "pkt_get_param_t.param_id offset unexpected");

_Static_assert(sizeof(pkt_param_commit_t) == 4u,
               "pkt_param_commit_t layout unexpected");
_Static_assert(sizeof(pkt_param_store_reset_t) == 8u,
               "pkt_param_store_reset_t layout unexpected");
_Static_assert(offsetof(pkt_param_store_reset_t, request_id) == 2u,
               "pkt_param_store_reset_t.request_id offset unexpected");

_Static_assert(sizeof(pkt_param_value_t) == 23u,
               "pkt_param_value_t layout unexpected");
_Static_assert(offsetof(pkt_param_value_t, param_id) == 1u,
               "pkt_param_value_t.param_id offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, status) == 3u,
               "pkt_param_value_t.status offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, flags) == 4u,
               "pkt_param_value_t.flags offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, value) == 5u,
               "pkt_param_value_t.value offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, default_value) == 9u,
               "pkt_param_value_t.default_value offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, min_value) == 13u,
               "pkt_param_value_t.min_value offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, max_value) == 17u,
               "pkt_param_value_t.max_value offset unexpected");
_Static_assert(offsetof(pkt_param_value_t, crc) == 21u,
               "pkt_param_value_t.crc offset unexpected");

_Static_assert(sizeof(pkt_param_store_status_t) == 13u,
               "pkt_param_store_status_t layout unexpected");
_Static_assert(offsetof(pkt_param_store_status_t, reset_request_id) == 7u,
               "pkt_param_store_status_t.reset_request_id offset unexpected");
_Static_assert(offsetof(pkt_param_store_status_t, records_left) == 3u,
               "pkt_param_store_status_t.records_left offset unexpected");
_Static_assert(offsetof(pkt_param_store_status_t, param_count) == 5u,
               "pkt_param_store_status_t.param_count offset unexpected");
#endif

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* MOWGLI_PROTOCOL_H */
