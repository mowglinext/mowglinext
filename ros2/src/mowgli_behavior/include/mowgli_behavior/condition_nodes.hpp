// Copyright 2026 Mowgli Project
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.

#pragma once

#include <chrono>
#include <string>

#include "behaviortree_cpp/behavior_tree.h"
#include "mowgli_behavior/bt_context.hpp"
#include "mowgli_interfaces/srv/get_mowing_area.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace mowgli_behavior
{

// ---------------------------------------------------------------------------
// IsEmergency
// ---------------------------------------------------------------------------

/// Returns SUCCESS when an active emergency is flagged in the hardware bridge.
class IsEmergency : public BT::ConditionNode
{
public:
  IsEmergency(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// HasPowerSample
// ---------------------------------------------------------------------------

/// Startup readiness only; runtime stream freshness keeps its existing policy.
class HasPowerSample : public BT::ConditionNode
{
public:
  HasPowerSample(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsCharging
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the charger relay is enabled (robot is on the dock).
///
/// Input ports:
///   stable_for_sec (double, default "0.0") - debounce window. SUCCESS is only
///     returned once charger_enabled has read true on every tick for at least
///     this many seconds. 0.0 reports the RAW bit and is the default precisely
///     so that every pre-existing <IsCharging/> call site keeps its exact
///     current semantics; only a site that opts in by naming the port pays for
///     the debounce.
///
/// Why the port exists: the firmware charger bit is not a clean signal. It
/// stays high for ~100 ms into a BackUp undock (CLAUDE.md invariant 11) and it
/// can bounce when the mower brushes the dock contacts on a swath that passes
/// close to the station. Every historical reader of this node treated a
/// transient as harmless, so the raw bit was fine. ManualChargeGuard is the
/// first reader for which a transient is a STATE TRANSITION (blade off, stop,
/// publish CHARGING, wait, publish MOWING), so it needs the bit to have
/// settled before it acts.
class IsCharging : public BT::ConditionNode
{
public:
  IsCharging(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("stable_for_sec",
                                  0.0,
                                  "Seconds the charger bit must read true "
                                  "continuously before SUCCESS. 0 = raw bit.")};
  }

  BT::NodeStatus tick() override;

private:
  // Steady-clock stamp of the first tick in the current unbroken run of
  // charger_enabled == true. Default-constructed (epoch) means "the last tick
  // saw the charger off", matching the IsNewRain / rain_first_detected_time
  // idiom. Deliberately PER-INSTANCE rather than on BTContext: the debounced
  // ManualChargeGuard node must not share a window with the other ten raw
  // <IsCharging/> nodes elsewhere in the tree.
  //
  // BT.CPP halts (and therefore stops ticking) this node whenever an earlier
  // child of the StripGuards ReactiveSequence goes RUNNING, and halt does not
  // clear this member. That is deliberate: the only way the stamp survives a
  // halt is if charging was already true when the halt began, in which case
  // re-engaging the guard promptly on re-entry is the correct outcome anyway -
  // the mower really is sitting on the dock.
  std::chrono::steady_clock::time_point charging_since_{};
};

// ---------------------------------------------------------------------------
// IsBatteryLow
// ---------------------------------------------------------------------------

/// Returns SUCCESS when battery_percent falls below the given percent
/// threshold OR (when voltage_threshold > 0) when the raw battery voltage
/// falls below that voltage threshold. Either condition is sufficient —
/// voltage trips first on a sagging pack even if percent is still nominal.
///
/// Input ports:
///   threshold (float, default "22.0") – low-battery threshold in percent.
///   voltage_threshold (float, default "0.0") – low-battery threshold in
///     volts. 0 disables the voltage check (percent only).
class IsBatteryLow : public BT::ConditionNode
{
public:
  IsBatteryLow(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<float>("threshold", 22.0f, "Low-battery percent threshold"),
        BT::InputPort<float>("voltage_threshold",
                             0.0f,
                             "Low-battery voltage threshold (0 = disabled)"),
    };
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsRainDetected
// ---------------------------------------------------------------------------

/// Returns SUCCESS when it is raining: the mower's own rain sensor OR a fresh
/// external "wet" verdict from /external_rain (BTContext::RainingNow).
class IsRainDetected : public BT::ConditionNode
{
public:
  IsRainDetected(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// NeedsDocking
// ---------------------------------------------------------------------------

/// Returns SUCCESS when battery_percent is at or below the docking threshold.
///
/// Input ports:
///   threshold (float, default "20.0") – return-to-dock battery level in percent.
class NeedsDocking : public BT::ConditionNode
{
public:
  NeedsDocking(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<float>("threshold", 20.0f, "Docking threshold in percent")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsBatteryAbove
// ---------------------------------------------------------------------------

/// Returns SUCCESS when battery_percent is at or above the given threshold.
/// Used to wait until the battery is sufficiently charged before resuming.
///
/// Input ports:
///   threshold (float, default "95.0") – battery percent to consider "charged".
class IsBatteryAbove : public BT::ConditionNode
{
public:
  IsBatteryAbove(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<float>("threshold", 95.0f, "Battery percent threshold")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsChargeCurrentBelow
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the live charge current is at or below the given
/// threshold AND the charger reports itself enabled. Combined with
/// IsBatteryAbove (both required — see main_tree.xml's BatteryGuard /
/// CriticalBatteryDock charge-hold loops) this closes the gap where
/// battery_percent, derived from raw pack voltage under load
/// (battery_filter.hpp), reads a premature "full" while the charger is still
/// in constant-voltage bulk charging: charging current polarizes the
/// terminal voltage well above the true state-of-charge-equivalent resting
/// voltage for the whole CC/CV charge, not just a brief transient, so no
/// amount of voltage smoothing fixes it — only the current actually has to
/// taper. The default threshold (0.08 A) mirrors the firmware's OWN
/// already-calibrated "battery full" tail-current constant,
/// CHARGE_END_LIMIT_CURRENT (firmware/stm32/ros_usbnode/include/
/// board_defaults.h) — charger.c's CHARGER_STATE_CHARGING_CV case tests the
/// identical `current < CHARGE_END_LIMIT_CURRENT` condition itself (its own
/// state transition to CHARGER_STATE_END_CHARGING is dead code, commented
/// out, but the tail-current physics it tests is real and already the
/// firmware's answer to "is this pack actually full").
///
/// Requiring charger_enabled==true (not just a low current reading) is
/// deliberate: an unset/never-received Power message default-constructs to
/// charger_enabled=false, so a missing or stale charging telemetry feed
/// FAILS this condition rather than being silently read as "tapered,
/// therefore full" — errs toward waiting, never toward a premature resume.
///
/// Input ports:
///   threshold (float, default "0.08") – charge current in amps at/below
///                                       which the pack is considered full.
class IsChargeCurrentBelow : public BT::ConditionNode
{
public:
  IsChargeCurrentBelow(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<float>("threshold", 0.08f, "Charge current threshold (A)")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsManualResumeRequested
// ---------------------------------------------------------------------------

/// Operator-forced exit from a charge hold. Returns SUCCESS — and CONSUMES
/// BTContext::manual_resume_requested — when the ~/high_level_control handler
/// has flagged a COMMAND_START received during CHARGING /
/// CRITICAL_BATTERY_CHARGING AND the battery is at or above min_battery_pct.
///
/// A request below the floor is REFUSED: logged once at WARN, cleared, and the
/// node returns FAILURE so the wait loop keeps charging. A request older than
/// BTContext::kManualResumeMaxAgeSec is dropped the same way (stale token from
/// a branch that never consumed it). With no request pending it is a plain
/// FAILURE, so the enclosing Fallback falls through to the timed wait.
///
/// Input ports:
///   min_battery_pct (float): floor below which a manual resume is refused;
///                            the tree pulls {battery_manual_resume_pct}.
class IsManualResumeRequested : public BT::ConditionNode
{
public:
  IsManualResumeRequested(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<float>("min_battery_pct",
                                 30.0f,
                                 "Battery percent floor for an operator-forced resume")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsCommand
// ---------------------------------------------------------------------------

/// Returns SUCCESS when context.current_command equals the requested command.
///
/// Input ports:
///   command (uint8_t) – expected command value (see HighLevelControl.srv).
class IsCommand : public BT::ConditionNode
{
public:
  IsCommand(const std::string& name, const BT::NodeConfig& config) : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<uint8_t>("command", "Expected HighLevelControl command value")};
  }

  BT::NodeStatus tick() override;
};

/// Returns SUCCESS for a latched critical charge-hold STOP. The optional port
/// also latches a current COMMAND_STOP when used inside the post-dock hold.
/// Used before critical docking and within its charge hold so the completed
/// dock action is not reissued on later root ticks.
class IsCriticalChargeStopHeld : public BT::ConditionNode
{
public:
  IsCriticalChargeStopHeld(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("latch_current_stop",
                                false,
                                "Latch COMMAND_STOP here; false only reads the persisted latch")};
  }

  BT::NodeStatus tick() override;
};

/// Succeeds only when the most recent DockRobot action completed successfully.
class IsLastDockSucceeded : public BT::ConditionNode
{
public:
  IsLastDockSucceeded(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

/// Reads the critical docking failure latch, reset by a command or charger contact.
class IsCriticalDockFailureLatched : public BT::ConditionNode
{
public:
  IsCriticalDockFailureLatched(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

/// Latches a failed critical docking attempt until a command or charger contact.
class LatchCriticalDockFailure : public BT::SyncActionNode
{
public:
  LatchCriticalDockFailure(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

/// Accept physical charger contact as docking success. Used reactively before
/// DockRobot so an already charging robot never navigates to its staging pose.
/// Contact also resolves a previous critical docking failure, including one
/// restored from disk after the operator placed the mower on its charger.
class ConfirmChargingDock : public BT::SyncActionNode
{
public:
  ConfirmChargingDock(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

class IsBatteryChargePending : public BT::ConditionNode
{
public:
  IsBatteryChargePending(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }
  static BT::PortsList providedPorts()
  {
    return {};
  }
  BT::NodeStatus tick() override;
};

class SetBatteryChargePending : public BT::SyncActionNode
{
public:
  SetBatteryChargePending(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config)
  {
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<bool>("pending")};
  }
  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsCoverageComplete
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the last GetNextUnmowedArea run ended because every
/// area is genuinely mowed (ctx->coverage_all_complete), FAILURE otherwise
/// (transient service error / timeout / no areas defined). Lets the coverage
/// subtree route a normal finish to MOWING_COMPLETE instead of the
/// COVERAGE_FAILED_DOCKING path.
class IsCoverageComplete : public BT::ConditionNode
{
public:
  IsCoverageComplete(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsGPSFixed
// ---------------------------------------------------------------------------

/// Returns SUCCESS when GPS has RTK fixed quality (high precision).
class IsGPSFixed : public BT::ConditionNode
{
public:
  IsGPSFixed(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// ReplanNeeded
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the obstacle map has changed and a coverage replan
/// is required.  The flag is set by the main node from the
/// /map_server_node/replan_needed topic.
class ReplanNeeded : public BT::ConditionNode
{
public:
  ReplanNeeded(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsBoundaryViolation
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the robot is detected outside the allowed mowing area.
class IsBoundaryViolation : public BT::ConditionNode
{
public:
  IsBoundaryViolation(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsLocalizationDegraded — true while the fused σ_xy is too high to mow
// (hysteresis latched in the /odometry/filtered_map callback).
// ---------------------------------------------------------------------------

class IsLocalizationDegraded : public BT::ConditionNode
{
public:
  IsLocalizationDegraded(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsDigEscalated — the robot has latched the dig detector repeatedly at one
// spot and cannot free itself there (issue #500).
// ---------------------------------------------------------------------------

/// Returns SUCCESS while /hardware_bridge/dig_escalated is true, i.e. the
/// bridge has seen dig_escalate_count latches inside dig_escalate_radius_m
/// within dig_escalate_window_s. A single dig is handled entirely by the
/// bridge (hard stop, bounded reverse) and by map_server's pending keepout,
/// and does NOT set this; repeated latches at one spot mean the next planned
/// manoeuvre keeps aiming the robot back at the same physical object, which
/// no amount of reversing or keeping-out can fix. The bridge only raises the
/// flag — stopping the mission is the tree's job.
class IsDigEscalated : public BT::ConditionNode
{
public:
  IsDigEscalated(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsLethalBoundaryViolation
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the robot is outside all allowed areas by more than
/// the configured lethal margin. Used to escalate BoundaryGuard from
/// "try to navigate back inside" to "emergency stop + wait for operator"
/// — blade/motors operating this far outside the authorised zone can
/// cause real damage. State is fed from
/// /map_server_node/lethal_boundary_violation (std_msgs/Bool).
class IsLethalBoundaryViolation : public BT::ConditionNode
{
public:
  IsLethalBoundaryViolation(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsDocking
// ---------------------------------------------------------------------------

/// Returns SUCCESS while a DockRobot action is actively running
/// (ctx->docking_active, maintained by the DockRobot node's onStart/onRunning/
/// onHalted lifecycle). Pure read — no side effects on the context.
///
/// Used by BoundaryGuard to exempt the blade-OFF dock transit under
/// command 1 from the SoftBoundaryHandler: docking is always preceded by
/// SetMowerEnabled(false) and can never overlap the blade-on FollowStrip
/// subtree, so this can never be true during blade-on mowing. See the
/// docking_active comment in bt_context.hpp and the BoundaryGuard block in
/// main_tree.xml.
class IsDocking : public BT::ConditionNode
{
public:
  IsDocking(const std::string& name, const BT::NodeConfig& config) : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsUndocking
// ---------------------------------------------------------------------------

/// Returns SUCCESS while an undock BackUp action (is_undock="true") is actively
/// running (ctx->undocking_active, maintained by BackUp's onStart/onRunning/
/// onHalted lifecycle). Pure read — no side effects on the context.
///
/// Used by LocalizationGuard and BoundaryGuard to exempt the blade-OFF undock
/// reverse under command 1 so leaving the charger contacts under a dock canopy
/// (poor GPS) or outside the mowing polygon does not cancel BackUp mid-reverse.
/// Blade-ON mowing and mid-mow obstacle-recovery BackUp (is_undock=false) keep
/// full guard protection.
class IsUndocking : public BT::ConditionNode
{
public:
  IsUndocking(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsNewRain
// ---------------------------------------------------------------------------

/// Returns SUCCESS when rain is currently detected AND it was NOT raining
/// when mowing started (i.e., rain is new since mow start) AND rain has
/// been continuous for at least rain_debounce_sec (read from blackboard,
/// 0 disables debounce). Returns FAILURE unconditionally when rain_mode
/// is 0 (rain handling disabled).
class IsNewRain : public BT::ConditionNode
{
public:
  IsNewRain(const std::string& name, const BT::NodeConfig& config) : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsRainModeAtLeast
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the configured rain_mode (read from blackboard) is
/// at least the requested level.
///
/// Modes: 0 = off, 1 = pause-in-place, 2 = dock-and-pause.
///
/// Input ports:
///   mode (int) – minimum rain_mode level required for SUCCESS.
class IsRainModeAtLeast : public BT::ConditionNode
{
public:
  IsRainModeAtLeast(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("mode", "Minimum rain_mode level (0/1/2)")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsResumeUndockAllowed
// ---------------------------------------------------------------------------

/// Returns SUCCESS if the number of resume-undock failures this session is
/// below the configured maximum.  Prevents infinite dock/charge/undock loops
/// when undocking is mechanically broken.
///
/// Input ports:
///   max_attempts (int, default "3") – maximum resume-undock attempts per session.
class IsResumeUndockAllowed : public BT::ConditionNode
{
public:
  IsResumeUndockAllowed(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<int>("max_attempts", 3, "Max resume-undock attempts per session")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsChargingProgressing
// ---------------------------------------------------------------------------

/// Returns SUCCESS if battery has increased by at least 1% in the last
/// 30 minutes of charging.  Returns FAILURE if charging appears stalled
/// (broken charger, bad connection, etc.).  On first call it records the
/// baseline and always returns SUCCESS.
///
/// At or above `full_pct` the pack is SATURATED and a flat percentage is not a
/// stall (charge_progress.hpp): battery_percent is voltage-derived and cannot
/// rise during the charger's CV tail, which is exactly where the charge loops
/// wait for IsChargeCurrentBelow. Leaving `full_pct` unset keeps the classic
/// rule everywhere.
class IsChargingProgressing : public BT::ConditionNode
{
public:
  IsChargingProgressing(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<float>(
        "full_pct",
        "Resume level [%]; at or above it a flat percentage is a saturated pack, not a stall")};
  }

  BT::NodeStatus tick() override;

private:
  bool baseline_set_{false};
  bool charger_failed_{false};
  float baseline_battery_{0.0f};
  std::chrono::steady_clock::time_point baseline_time_{};
  // Session-boundary detection: the node is ticked continuously while the BT is
  // inside the charging branch. A gap longer than session_gap_sec_ between ticks
  // means the BT LEFT the charging branch (undocked / mowed / re-docked), i.e. a
  // NEW charge session — so a previously latched charger_failed_ must be cleared,
  // or one transient stall would disable auto-charge-resume for the whole process
  // lifetime (the early `if (charger_failed_) return FAILURE` ran before the only
  // clear site, making it permanently unreachable).
  std::chrono::steady_clock::time_point last_tick_time_{};
  bool last_tick_set_{false};

  static constexpr double check_interval_sec_{1800.0};  // 30 minutes
  static constexpr float min_increase_{1.0f};  // 1% minimum
  static constexpr double session_gap_sec_{60.0};  // tick gap that ends a session
};

// ---------------------------------------------------------------------------
// PreFlightCheck
// ---------------------------------------------------------------------------

/// Comprehensive readiness gate before undocking to start mowing.
///
/// Returns SUCCESS only when ALL the following are true at tick time:
///   - No emergency asserted
///   - Battery >= min_battery
///   - GPS fix type >= min_gps_fix_type
///   - TF chain map -> base_footprint is resolvable within tf_timeout_sec
///     (implicitly confirms ekf_odom_node is publishing odom→base_footprint
///      AND ekf_map_node is publishing map→odom)
///   - At least one mowing area is defined in map_server (service call
///     to /map_server_node/get_coverage_status with area_index=0)
///
/// Returns FAILURE on any missing condition, with a single-line summary log
/// so the operator knows exactly which check blocked undocking. Meant to be
/// wrapped in a RetryUntilSuccessful so transient issues (GPS not yet RTK,
/// etc.) have a grace window.
///
/// Input ports:
///   min_battery       (float,   default 20.0) — require at least this %.
///   min_gps_fix_type  (int,     default 2)    — quality-monotonic encoding
///                                               (see behavior_tree_node.cpp):
///                                               0=no fix, 2=DGPS, 3=RTK float,
///                                               4=RTK fixed (1=autonomous, unused).
///                                               Higher = better, so require-RTK-Fixed
///                                               is min=4. Default 2 accepts DGPS+.
///   tf_timeout_sec    (double,  default 0.5)  — how long to wait for TF.
class PreFlightCheck : public BT::ConditionNode
{
public:
  PreFlightCheck(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<float>("min_battery", 20.0f, "Minimum battery percent to start mowing"),
        BT::InputPort<int>("min_gps_fix_type",
                           2,
                           "Min GPS fix type (monotonic: 0=no,2=DGPS,3=RTKfloat,4=RTKfix)"),
        BT::InputPort<double>("tf_timeout_sec", 0.5, "Max wait for map→base_footprint TF"),
    };
  }

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<mowgli_interfaces::srv::GetMowingArea>::SharedPtr coverage_client_;
};

// ---------------------------------------------------------------------------
// Nav2Active
// ---------------------------------------------------------------------------

/// Returns SUCCESS when Nav2's lifecycle_manager reports all managed nodes
/// as active (bt_navigator, controller_server, planner_server,
/// behavior_server). Used as a pre-undock / pre-transit gate so the BT
/// doesn't issue goals into a half-activated Nav2 stack — one observed
/// failure mode had bt_navigator stuck in inactive state while the rest of
/// Nav2 was up, causing every NavigateToPose to be instantly rejected and
/// the strip loop to skip-cascade through the area.
///
/// Calls /lifecycle_manager_navigation/is_active (std_srvs/srv/Trigger).
///
/// Input ports:
///   timeout_sec (double, default 0.5) – max time to wait for the service
///                                       call; on timeout returns FAILURE.
class Nav2Active : public BT::ConditionNode
{
public:
  Nav2Active(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<double>("timeout_sec", 0.5, "Max service call wait in seconds"),
    };
  }

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr client_;
};

// ---------------------------------------------------------------------------
// IsObstacleStuck
// ---------------------------------------------------------------------------

/// Returns SUCCESS when collision_monitor's PolygonStop has been
/// continuously active for at least min_duration_sec AND we are still
/// under max_count obstacle-backoffs for this session AND the cooldown
/// since the previous backoff has elapsed. On success, increments
/// ctx->obstacle_backoff_count and stamps ctx->last_obstacle_backoff_time
/// — that is the side effect the StuckBackoff sequence relies on for its
/// per-session cap and cooldown.
///
/// Field problem this solves: collision_monitor's front-stop polygon can
/// wedge the robot motionless for minutes when LiDAR sees an obstacle.
/// /cmd_vel_nav stays nonzero (Nav2 wants to move) but /cmd_vel reaches
/// the motors as zero, so progress_checker eventually escalates to
/// MarkBlockedAndSkip — which then re-plants the robot on the same
/// obstacle. This node lets the BT trigger a 0.40 m reverse + costmap
/// clear when collision_monitor has stopped us for ≥5 s, capped at
/// max_count attempts/session with a cooldown between firings.
///
/// "Stuck" detection is sourced from /collision_monitor_state
/// (nav2_msgs/CollisionMonitorState). The behavior_tree_node subscribes
/// and updates ctx->collision_action_type + ctx->collision_stop_since;
/// this node only consumes those fields. Note that we deliberately do
/// NOT read /cmd_vel{,_nav} as a fallback heuristic — collision_monitor
/// publishes its state directly, so the heuristic would just be a noisier
/// proxy for the same signal.
///
/// Input ports:
///   min_duration_sec (double, default 5.0) — STOP must be active this
///                                            long before we trip.
///   max_count        (int,    default 3)   — per-session backoff cap.
///   cooldown_sec     (double, default 8.0) — min gap between firings.
class IsObstacleStuck : public BT::ConditionNode
{
public:
  IsObstacleStuck(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<double>("min_duration_sec",
                              5.0,
                              "Seconds collision_monitor must be in STOP before tripping"),
        BT::InputPort<int>("max_count", 3, "Per-session cap on obstacle-backoff firings"),
        BT::InputPort<double>("cooldown_sec", 8.0, "Minimum gap between obstacle-backoff firings"),
    };
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// WasRecentlyInCollisionStop
// ---------------------------------------------------------------------------

/// Returns SUCCESS if collision_monitor is currently in STOP OR the most
/// recent STOP→non-STOP transition happened within the last `max_age_sec`
/// seconds. FAILURE otherwise.
///
/// Field problem this solves: a dynamic obstacle (person, animal) wedges
/// the robot just long enough for the controller to abort the FollowStrip
/// goal, then walks off before IsObstacleStuck's check fires. Without this
/// guard the BT falls through to MarkBlockedAndSkip and DEAD-marks cells
/// the robot was perfectly capable of mowing once the obstacle moved.
/// Inserted as a guard before MarkBlockedAndSkip: if we WERE recently
/// stopped, treat the failure as a transient dynamic-obstacle event,
/// clear the costmap, and let SegmentLoop fetch a fresh segment without
/// permanently penalizing the cells.
///
/// Source signal: ctx->collision_action_type and ctx->last_collision_stop_end,
/// both maintained by the /collision_monitor_state subscriber in
/// behavior_tree_node. Pure read — no side effects on the context.
///
/// Input ports:
///   max_age_sec (double, default 10.0) — how recently STOP must have ended
///                                        for this guard to fire.
class WasRecentlyInCollisionStop : public BT::ConditionNode
{
public:
  WasRecentlyInCollisionStop(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<double>("max_age_sec",
                              10.0,
                              "Seconds since last STOP exit to still count as recent"),
    };
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsScanStale
// ---------------------------------------------------------------------------

/// SAFETY (SAFETY_REVIEW_2026-07-23 A-C2). Returns SUCCESS when the LiDAR
/// scan stream has DIED: at least one /scan_collision message was received
/// this session AND the most recent one is older than max_age_sec. Returns
/// FAILURE while the stream is healthy — or when NO scan has ever been
/// received (a no-LiDAR install publishes nothing; the guard must stay inert
/// there, which also spares us lidar_enabled plumbing into the BT).
///
/// Field problem this solves: when the LiDAR container (or the scan-filter
/// chain feeding /scan_collision) dies mid-mow, collision_monitor's
/// source_timeout zeroes cmd_vel but nothing CUTS THE BLADE or tells the
/// tree — the robot sat blade-on, with zero reactive obstacle detection.
/// Consumed by the SensorSafetyGuard in main_tree.xml, which halts mowing
/// (blade off via FollowStrip::onHalted) until the stream returns.
///
/// Source signal: ctx->last_scan_time, stamped by the /scan_collision
/// subscriber in behavior_tree_node. Pure read — no side effects.
///
/// Input ports:
///   max_age_sec (double, default 1.0) — scan age beyond which the stream
///                                       is declared dead (LD19 ≈ 10 Hz →
///                                       1 s = ~10 missed scans).
class IsScanStale : public BT::ConditionNode
{
public:
  IsScanStale(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<double>("max_age_sec",
                              1.0,
                              "Scan age (s) beyond which the LiDAR stream is declared dead"),
    };
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsCollisionStopSustained
// ---------------------------------------------------------------------------

/// SAFETY (SAFETY_REVIEW_2026-07-23 A-H1). Returns SUCCESS when
/// collision_monitor has been in STOP continuously for at least
/// min_duration_sec. Unlike IsObstacleStuck (which fires ONCE to trigger a
/// bounded backoff recovery, with a per-session cap and cooldown), this is a
/// pure stateless read used by the SensorSafetyGuard: a sustained STOP means
/// the robot is parked against something the monitor refuses to approach —
/// and without this guard it sat there with the BLADE STILL SPINNING (the
/// monitor only zeroes cmd_vel; it raises no firmware emergency, so
/// FollowStrip::onHalted never ran). The guard threshold must exceed
/// IsObstacleStuck's min_duration_sec plus its backoff time, so the backoff
/// recovery gets its chance first.
///
/// Source signal: ctx->collision_action_type + ctx->collision_stop_since +
/// ctx->last_collision_state_time, maintained by the /collision_monitor_state
/// subscriber. Pure read.
///
/// FRESHNESS (field 2026-07-23 deadlock): the monitor only publishes state
/// while cmd_vel_nav flows, so once this guard halts the tree the latched
/// action goes stale — the first deployment held the robot forever (268 s
/// observed) because the STOP could never clear. The guard therefore requires
/// the state to be FRESH (≤ max_state_age_sec); a stale latch releases it,
/// and if the obstacle is real the resumed cmd_vel flow re-publishes STOP
/// within one monitor cycle (the subscriber then re-stamps a fresh episode,
/// handing the recovery machinery a full new window).
///
/// min_duration_sec must exceed IsObstacleStuck's FULL backoff sequence —
/// 3 attempts × (5 s STOP + backoff + 8 s cooldown) ≈ 45–50 s — or this
/// guard preempts the recovery machinery before it can free the robot.
///
/// Input ports:
///   min_duration_sec  (double, default 60.0) — continuous STOP duration
///                                              before the guard trips.
///   max_state_age_sec (double, default 3.0)  — /collision_monitor_state
///                                              freshness bound; older = the
///                                              latch is stale → guard inert.
class IsCollisionStopSustained : public BT::ConditionNode
{
public:
  IsCollisionStopSustained(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<double>("min_duration_sec",
                              60.0,
                              "Continuous STOP duration (s) before the guard trips"),
        BT::InputPort<double>("max_state_age_sec",
                              3.0,
                              "collision_monitor_state freshness bound (s); stale = inert"),
    };
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// IsCoverageStartBlocked
// ---------------------------------------------------------------------------

/// Returns SUCCESS when the FollowStrip pass that just failed did so because
/// the ROBOT'S OWN POSE is a cell nav2 refuses to plan from (every blade-off
/// sub-path transit came back START_OCCUPIED and zero swaths were mowed).
/// FAILURE otherwise.
///
/// Field problem this solves (issue #487, 2026-08-24): the robot undocked into
/// the inflated keepout around a 0.25 m obstacle circle. SmacPlanner2D has no
/// start tolerance, so all 26 plan calls answered "Start occupied", FollowStrip
/// skipped all four sub-paths in a row, and the whole field was declared
/// unmowable at 0 % coverage. The area was perfectly mowable — a second attempt
/// 13 minutes later completed it at 100 %.
///
/// CONSUMING condition: it clears ctx->coverage_start_blocked on read, so the
/// recovery branch fires exactly once per blocked pass and a later, unrelated
/// FollowStrip failure cannot re-trigger it. (ctx->start_blocked_area is a
/// SEPARATE field with a separate consumer — GetNextUnmowedArea — so this read
/// does not disturb the retirement-budget exemption.)
///
/// SAFETY: this node also ARMS the bounded escape motion
/// (ctx->start_blocked_escape_armed, consumed by EscapeStartBlocked). It is the
/// ONLY place that token is set, which is what makes the escape provably unable
/// to fire on any other failure. See mowgli_behavior/start_blocked_escape.hpp
/// for the bounds and the stand-down conditions; arming is not itself a
/// commitment to move — every stand-down there degrades to the non-motion
/// recovery this node originally shipped with.
class IsCoverageStartBlocked : public BT::ConditionNode
{
public:
  IsCoverageStartBlocked(const std::string& name, const BT::NodeConfig& config)
      : BT::ConditionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;
};

}  // namespace mowgli_behavior
