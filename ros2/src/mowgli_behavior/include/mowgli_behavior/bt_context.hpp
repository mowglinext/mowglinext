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
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "mowgli_behavior/blade_direction.hpp"
#include "mowgli_behavior/blade_ready.hpp"
#include "mowgli_behavior/cross_hatch.hpp"
#include "mowgli_behavior/dig_skip.hpp"
#include "mowgli_behavior/dock_alignment.hpp"
#include "mowgli_behavior/fleet_yield.hpp"
#include "mowgli_behavior/start_blocked_escape.hpp"
#include "mowgli_behavior/transit_avoidance.hpp"
#include "mowgli_interfaces/msg/emergency.hpp"
#include "mowgli_interfaces/msg/high_level_status.hpp"
#include "mowgli_interfaces/msg/power.hpp"
#include "mowgli_interfaces/msg/status.hpp"
#include "mowgli_interfaces/srv/get_mowing_area.hpp"
#include "mowgli_interfaces/srv/mower_control.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace mowgli_behavior
{

/// Shared context passed to all BehaviorTree nodes via the blackboard.
///
/// The main node keeps this struct alive and updates it from ROS2 topic
/// callbacks before each tree tick.  BT nodes retrieve a shared_ptr to
/// this struct with:
///
///   auto ctx = config().blackboard->get<std::shared_ptr<BTContext>>("context");
struct BTContext
{
  /// ROS2 node used by action/service nodes to create clients.
  /// BehaviorTreeNode::releaseResources breaks this owning reference after
  /// callbacks stop and the tree is released; otherwise it forms a self-cycle.
  rclcpp::Node::SharedPtr node;

  // -----------------------------------------------------------------------
  // Latest sensor state (updated by topic subscribers in the main node)
  // -----------------------------------------------------------------------

  mowgli_interfaces::msg::Status latest_status;
  /// Latest ~/mow_progress sample (map_server_node), used ONLY by
  /// FollowStrip's end-of-pass coverage-plausibility cross-check (issue
  /// #680) — see BTContext::coverage_plausibility_warning. transient_local
  /// on the subscription (bt matches the publisher) so this is populated
  /// before the first pass ever completes, not just after the first publish
  /// tick following node start.
  nav_msgs::msg::OccupancyGrid latest_mow_progress;
  /// Arrival time of the most recent /hardware_bridge/status message.
  /// Default-constructed = none has ever arrived, so latest_status is all
  /// zeroes and describes nothing. EscapeStartBlocked (issue #487) needs this:
  /// `mow_enabled == false` on a message that stopped arriving minutes ago is
  /// NOT a verified blade-off, and the escape must stand down rather than drive
  /// on an unverified blade state.
  std::chrono::steady_clock::time_point last_status_time{};
  mowgli_interfaces::msg::Emergency latest_emergency;
  mowgli_interfaces::msg::Power latest_power;
  /// Startup barrier: set only after live power has supplied a usable battery
  /// reading and restored charging intent has been reconciled. Never persisted.
  bool power_sample_received{false};

  /// Timestamp of the last emergency message received.
  std::chrono::steady_clock::time_point last_emergency_time{std::chrono::steady_clock::now()};

  /// Shared IsEmergency/fleet predicate. Caller holds context_mutex.
  /// A stale stream (>2 s) fails safe even when cached bits are clear. The
  /// firmware latch also counts: software e-stop can latch without an active
  /// physical trigger. Keep the existing startup grace and strict > boundary.
  bool emergencyActiveOrStale(
      std::chrono::steady_clock::time_point steady_now = std::chrono::steady_clock::now()) const
  {
    return latest_emergency.active_emergency || latest_emergency.latched_emergency ||
           steady_now - last_emergency_time > std::chrono::seconds(2);
  }

  // -----------------------------------------------------------------------
  // Thread safety
  // -----------------------------------------------------------------------

  /// Mutex protecting fields written by subscriber callbacks and read by
  /// BT condition/action nodes.  Use std::lock_guard for RAII locking.
  ///
  /// Does NOT cover the coverage-tracking fields below (command state +
  /// swath-completion model: target_area_index, single_area_target,
  /// attempted_areas, incomplete_retired_areas, area_attempt_count, area_last_coverage,
  /// area_last_partial_poses,
  /// area_completed_swaths,
  /// area_swath_count, area_resume_pose_index, area_path_pose_count,
  /// area_plan_fingerprint, completed_areas, session_failed_transit_targets,
  /// coverage_all_complete, area_ids, current_area_list_generation,
  /// area_verified_generation). Those
  /// are mutated ONLY from this node's own BT action-node callbacks
  /// (FollowStrip, GetNextUnmowedArea, EndSession), the deferred
  /// ~/clear_coverage_resume handling in tickTree(), and (for
  /// current_area_list_generation only) the ~/area_list_generation topic
  /// subscription — every callback of
  /// behavior_tree_node shares its default MutuallyExclusive callback group,
  /// so the tick thread and every service/timer callback are already
  /// serialized against each other even under the MultiThreadedExecutor (see
  /// behavior_tree_node.cpp's ~/clear_coverage_resume comment for the full
  /// rationale). Locking context_mutex around them is therefore redundant —
  /// and 2026-07-17 (task #15) was actively HARMFUL: GetNextUnmowedArea was
  /// the one place still taking it inconsistently, which is what produced
  /// the non-recursive-mutex deadlock documented at
  /// GetNextUnmowedArea::processResponse (advanceAndProbe() re-locking from
  /// inside an already-held lock). Do not add locking back here without
  /// first re-deriving why the MutuallyExclusive guarantee no longer holds
  /// (e.g. a future Reentrant-group conversion) — see the atomic-future-
  /// proofing note on behavior_tree_node's clear_resume_requested_ for the
  /// pattern to follow instead of a mutex if that ever happens.
  mutable std::mutex context_mutex;

  // Set by the behavior node; absent evidence denies coverage dispatch.
  std::function<bool()> coverage_precision_ready;

  /// Fleet stop ownership is never persisted; all access takes context_mutex.
  FleetYieldState fleet_yield;

  // -----------------------------------------------------------------------
  // Command state (set by HighLevelControl service handler)
  // -----------------------------------------------------------------------

  /// Last command received via the ~/high_level_control service.
  /// Constants match HighLevelControl.srv (COMMAND_START=1, COMMAND_HOME=2,
  /// COMMAND_S1=3, COMMAND_S2=4, COMMAND_MANUAL_MOW=7,
  /// COMMAND_RESET_EMERGENCY=254, …).
  uint8_t current_command{0};

  /// Blade policy is owned by the default MutuallyExclusive group: tick,
  /// operator service and explicit start handlers. Direction resets only at
  /// EndSession; operator inhibition also clears on an explicit mowing start.
  bool blade_auto_reverse{false};
  bool mowing_enabled{true};  // explicit commissioning dry run; hardware also enforces it
  BladeReadyConfig blade_ready_config;
  // Sticky provenance: a controller stream that disappears cannot become a
  // telemetry-less installation and regain permission via the timer fallback.
  bool blade_telemetry_seen{false};  // guarded by context_mutex
  BladeDirection blade_direction;
  // One DDS request writer preserves ordering between coverage, manual and
  // operator blade requests. Access only from the owning callback group.
  rclcpp::Client<mowgli_interfaces::srv::MowerControl>::SharedPtr blade_command_client;

  rclcpp::Client<mowgli_interfaces::srv::MowerControl>::SharedPtr bladeClient()
  {
    if (!blade_command_client)
      blade_command_client = node->create_client<mowgli_interfaces::srv::MowerControl>(
          "/hardware_bridge/mower_control");
    return blade_command_client;
  }
  // ONE get_mowing_area client for the lifetime of the context. A service
  // client is only "ready" once ITS OWN request writer and response reader have
  // matched the server's endpoints, which takes a discovery round-trip after
  // create_client(). GetNextUnmowedArea used to create its client in the node
  // instance, so every tree (re)build started with a client that reported "not
  // available" until discovery caught up — a spurious FAILURE on the first tick,
  // and the reason test_get_next_unmowed_area failed at random on loaded CI
  // runners (three different tests in three runs, 2026-09-20).
  rclcpp::Client<mowgli_interfaces::srv::GetMowingArea>::SharedPtr mowing_area_client;

  rclcpp::Client<mowgli_interfaces::srv::GetMowingArea>::SharedPtr mowingAreaClient()
  {
    if (!mowing_area_client)
      mowing_area_client = helper_node->create_client<mowgli_interfaces::srv::GetMowingArea>(
          "/map_server_node/get_mowing_area");
    return mowing_area_client;
  }
  /// Operator-forced resume from a mid-session charge hold. Set by the
  /// ~/high_level_control handler when a COMMAND_START arrives while the tree
  /// is parked in a charge hold (last published state_name CHARGING or
  /// CRITICAL_BATTERY_CHARGING — see isChargeHoldState()), where
  /// current_command is ALREADY 1 and a plain START would otherwise be a
  /// no-op. Consumed (cleared) by IsManualResumeRequested inside both charge
  /// wait loops of main_tree.xml, which honours it only above
  /// {battery_manual_resume_pct}. Protected by context_mutex.
  ///
  /// Stamped so a request the wait loop never consumed (e.g. Play pressed
  /// during ManualChargeGuard's CHARGING, whose exit is the operator lifting
  /// the mower off, not this flag) cannot survive to a LATER low-battery dock
  /// and cut that charge short: IsManualResumeRequested refuses a request
  /// older than kManualResumeMaxAgeSec. The loops poll every 5 s, so the
  /// window is generous for the intended path and tight for the stale one.
  bool manual_resume_requested{false};
  std::chrono::steady_clock::time_point manual_resume_requested_time{};
  static constexpr double kManualResumeMaxAgeSec = 30.0;

  /// Latched after COMMAND_STOP is observed in CriticalBatteryDock's
  /// post-dock charge hold. The critical-battery branch otherwise re-enters
  /// on every root tick and would send another DockRobot goal before reaching
  /// StopHoldSequence. Explicit new commands clear this latch. Protected by
  /// context_mutex.
  bool critical_charge_stop_latched{false};

  /// Battery-driven charge waits survive guard halts and process restarts.
  /// Both low and critical holds re-enter the shared critical recovery branch.
  bool battery_charge_pending{false};

  /// After restoring an active mow, inspect the first power sample. An old
  /// snapshot may predate battery_charge_pending, but booting on the charger
  /// must still complete charging before resuming the saved mission.
  bool restored_mow_charge_check_pending{false};

  /// Outcome of the most recent DockRobot attempt. Reset when an action starts
  /// and set after its action result or physical charger contact reports success. Used by the
  /// critical-battery tree to avoid treating a failed navigation attempt as
  /// arrival at the charger.
  bool last_dock_succeeded{false};

  /// Latches a failed critical-battery dock attempt. The mower stays stopped
  /// until a new operator command or physical charger contact resolves it,
  /// rather than retrying at BT rate.
  bool critical_dock_failure_latched{false};

  /// Set by battery recovery state transitions and consumed after the current
  /// tree tick, so persistence remains serialized with coverage-map access.
  bool critical_dock_failure_persistence_requested{false};

  /// Set by the ~/start_in_area service to REQUEST mowing a single, specific
  /// area instead of iterating all areas. This is the one-shot *request*:
  /// GetNextUnmowedArea consumes it on the next onStart() and latches the
  /// index into single_area_target (below), which is what actually constrains
  /// the run. Consuming it exactly once matters — it is also what triggers
  /// the completed/attempted erase for an explicit re-mow.
  std::optional<int> target_area_index;

  /// SESSION-scoped "single-area mode": the area index a targeted run
  /// (~/start_in_area) is clipped to. Every GetNextUnmowedArea::onStart()
  /// honours it, so the constraint survives the BT re-entering
  /// MowingSequence after the targeted area finishes.
  ///
  /// It exists because the clip used to live ONLY in GetNextUnmowedArea's
  /// own members (current_area_idx_ / max_areas_), which onStart() resets on
  /// every entry, while target_area_index was consumed on the FIRST entry —
  /// so the second entry had no memory of the request and iterated from area
  /// 0. Field log 2026-08-24: "targeted run — mowing only area 1", ~56 min
  /// later "area 0 selected" with no targeted-run line, i.e. the robot rolled
  /// over into an area the operator never asked for.
  ///
  /// Cleared at the session boundary by EndSession, and by a plain
  /// COMMAND_START (see clearSingleAreaMode) so the next full-lawn run
  /// iterates normally.
  std::optional<uint32_t> single_area_target;

  /// True while coverage progress was KEPT at the end of a session that did not finish
  /// (EndSession keep_incomplete: failed coverage, HOME) and has not been resumed yet. The next
  /// plain COMMAND_START then continues it — the area that was in progress, and the single-area
  /// target it was run under — instead of starting the whole lawn from scratch. Set only by
  /// EndSession (which also resets it on every other session end), consumed by the START
  /// handler; see keepsSingleAreaOnStart() and incompleteResumeExpired().
  bool resume_after_incomplete_end{false};
  std::chrono::steady_clock::time_point resume_after_incomplete_end_time{};

  /// Set by an operator START (~/high_level_control COMMAND_START, ~/start_in_area) and cleared
  /// by the first area GetNextUnmowedArea dispatches after it. While set, a scan that finds every
  /// area already COMPLETE has not mowed a thing for this Start: the progress it found belongs to
  /// a session that finished without reaching EndSession (its dock was preempted, or the stack
  /// restarted first). GetNextUnmowedArea then discards that progress and mows the lawn again
  /// instead of reporting MOWING_COMPLETE — field 2026-10-26, v1.6.0: every Play undocked, said
  /// "mowing complete" and drove back, for good. Not persisted: a restart is not a Start.
  bool start_awaiting_dispatch{false};

  /// Stable id (mowglinext#637) of the area single_area_target's index
  /// pointed at when it was locked in — captured from the FIRST probe
  /// response after the request was consumed (NOT from the ~/start_in_area
  /// request itself, which only ever carries an index). Every later probe
  /// of single_area_target's index is checked against this in
  /// GetNextUnmowedArea::processResponse(); a mismatch means the area list
  /// was edited/reordered since selection and single_area_target's index
  /// now names a DIFFERENT area than the one requested — the targeted run
  /// ends rather than silently mowing whatever is there now. Reset
  /// alongside single_area_target (both cleared together, always).
  std::optional<uint32_t> single_area_target_id;

  /// Areas already dispatched to PlanCoverageArea+FollowStrip in the
  /// current session. GetNextUnmowedArea skips any index in this set
  /// when iterating. An area is added here only after it is genuinely
  /// exhausted — either because all swaths were mowed, or because the
  /// per-area attempt counter (area_attempt_count) hit kMaxAreaAttempts.
  /// Cleared by EndSession.
  std::set<uint32_t> attempted_areas;

  /// Areas skipped for the rest of this session because they exhausted the
  /// bounded no-progress budget without completing. Kept separate from
  /// attempted_areas so an exhausted candidate cannot be reported as a clean
  /// MOWING_COMPLETE merely because no dispatchable areas remain. Cleared by
  /// EndSession and an explicit "Start fresh"; an explicit target re-mow
  /// clears that target only.
  std::set<uint32_t> incomplete_retired_areas;

  /// Per-area count of CONSECUTIVE GetNextUnmowedArea dispatches that
  /// made NO coverage progress. Reset to 0 whenever a dispatch shows the
  /// area's coverage_percent advanced beyond the last dispatch (see
  /// area_last_coverage). Only a genuinely stuck area — one that cannot
  /// add any coverage across kMaxAreaAttempts successive passes — is
  /// promoted into attempted_areas and skipped. Previously this counted
  /// EVERY dispatch, so a progressing-but-stuttering area (each
  /// FollowStrip abort at a hard obstacle costs a dispatch) gave up while
  /// still climbing — observed 2026-05-29 as area 0 abandoned at 18.6 %
  /// despite advancing 0.3 → 18.6 % across the 5 dispatches. Cleared by
  /// EndSession.
  std::map<uint32_t, uint32_t> area_attempt_count;
  /// High-water mark of the units booked fully mowed in an area this session
  /// (area_completed_swaths size), used to decide whether a dispatch made
  /// progress and thus resets the no-progress attempt counter. Cleared by
  /// EndSession.
  std::map<uint32_t, float> area_last_coverage;
  /// Its partner (area_progress.hpp): the high-water mark of the furthest
  /// poses reached inside the area's UNFINISHED units (area_unit_progress), so
  /// a pass that mowed a long stretch of a long unit is not "no progress".
  /// Reset with area_last_coverage, everywhere.
  std::map<uint32_t, std::size_t> area_last_partial_poses;
  static constexpr uint32_t kMaxAreaAttempts = 5;
  /// Share of an area's plan an unfinished unit must gain to count as
  /// progress (minPartialProgressPoses, never below ~1 m of path).
  static constexpr float kAreaProgressEpsilonPct = 0.5f;

  // -----------------------------------------------------------------------
  // Start-pose-blocked passes (issue #487)
  // -----------------------------------------------------------------------
  /// Set by FollowStrip when a whole pass ended with EVERY sub-path skipped
  /// because Nav2's planner refused to plan from the ROBOT'S OWN pose
  /// (ComputePathToPose START_OCCUPIED) and ZERO swaths were mowed. That is a
  /// property of where the robot is STANDING, not of the field: the area is
  /// perfectly mowable from one metre away. Observed 2026-08-24 — the robot
  /// undocked into the inflated keepout of a 0.25 m obstacle circle and
  /// forfeited a whole field at 0 % coverage.
  ///
  /// Two consumers, deliberately split:
  ///   * IsCoverageStartBlocked (condition node) CONSUMES this bool, so the
  ///     coverage subtree can run a non-motion recovery (stop, clear costmaps,
  ///     wait) and re-tick FollowStrip;
  ///   * GetNextUnmowedArea reads `start_blocked_area` to keep the pass from
  ///     burning the no-progress retirement budget (see below).
  /// Cleared by EndSession.
  bool coverage_start_blocked{false};
  /// Area index whose most recent FollowStrip pass ended start-pose-blocked.
  /// Consumed (reset) by the next GetNextUnmowedArea dispatch of that area.
  std::optional<uint32_t> start_blocked_area;
  /// Per-area count of dispatches that were EXEMPTED from the no-progress
  /// retirement counter because the previous pass was start-pose-blocked.
  /// Bounded by kMaxStartBlockedAttempts so a robot that is genuinely parked on
  /// a lethal cell forever still retires the area and docks — the exemption buys
  /// a real second chance, it does not create an infinite loop. Cleared by
  /// EndSession.
  std::map<uint32_t, uint32_t> area_start_blocked_count;
  /// Maximum start-pose-blocked dispatches exempted from area_attempt_count per
  /// area. Worst case an area gets kMaxStartBlockedAttempts + kMaxAreaAttempts
  /// dispatches before retirement.
  static constexpr uint32_t kMaxStartBlockedAttempts = 3;

  // -----------------------------------------------------------------------
  // Guard-halted passes (field 2026-09-07 / 2026-09-08)
  // -----------------------------------------------------------------------
  /// Set by MarkGuardHalt from a Root guard handler (SensorFaultHandler,
  /// LocalizationDegradedHandler) while that guard is halting the tree.
  /// Halting the Root interrupts FollowStrip ("area N interrupted at pose K —
  /// resume cursor saved"), and the next GetNextUnmowedArea dispatch of that
  /// area used to charge the re-dispatch to the no-progress budget exactly as
  /// if the pass had aborted at an obstacle. With an intermittent LiDAR serial
  /// link IsScanStale halted the Root every few seconds: three scan-stale
  /// halts in 25 s burnt the five kMaxAreaAttempts, the mow "completed" with
  /// ZERO swaths and the robot sat on the lawn. LocalizationGuard pauses did
  /// the same. A transient sensor / localization fault must PAUSE a mow,
  /// never fail it — the pass never had a chance to make progress.
  ///
  /// Carries the guard's reason string ("scan_stale", "localization_degraded")
  /// for the log line. Consumed (reset) by the next GetNextUnmowedArea
  /// dispatch: it describes ONE finished pass. Cleared by EndSession.
  std::optional<std::string> guard_halted_reason;
  /// Per-area count of dispatches that were EXEMPTED from the no-progress
  /// retirement counter because the previous pass was interrupted by a guard.
  /// Cleared by EndSession.
  std::map<uint32_t, uint32_t> area_guard_halt_count;
  /// Maximum guard-halted dispatches exempted from area_attempt_count per
  /// area. A one-second scan blip is absorbed inside FollowStrip; the Root
  /// scan guard only halts after >20 s. Thirty exemptions therefore allow at
  /// least ten minutes of actual blind intervals before the normal five-pass
  /// retirement budget resumes. Fleet yields share this bounded counter.
  static constexpr uint32_t kMaxGuardHaltedPasses = 30;

  /// Live FollowStrip overlay: true only while an active coverage goal is held
  /// blade-off for a short stale-/scan_collision interval. It is deliberately
  /// context-owned so the 1 Hz HighLevelStatus republisher can expose it
  /// without a tree transition. FollowStrip and EndSession clear it on every
  /// lifecycle and terminal path; it never changes the numeric state or goal.
  bool coverage_scan_paused{false};

  // -----------------------------------------------------------------------
  // Fleet coordination (docs/MULTI_ROBOT.md)
  // -----------------------------------------------------------------------
  /// Areas that currently belong to ANOTHER fleet member (another robot is
  /// mowing them, or finished them this fleet session). Written ONLY on the
  /// tick thread from the deferred ~/set_fleet_assignment handling in
  /// tickTree(), read by GetNextUnmowedArea (skipped like completed /
  /// attempted areas) and by FollowStrip (a pass whose area becomes excluded
  /// mid-mow yields). Deliberately NOT cleared by EndSession: the GUI fleet
  /// coordinator owns its lifetime and sends an empty list when it stops.
  std::set<uint32_t> fleet_excluded_areas;
  /// Where the ascending area scan should START (it wraps to the lower
  /// indices afterwards), so idle fleet members do not all race for area 0.
  /// nullopt = plain ascending order. Ignored during a targeted run.
  std::optional<uint32_t> fleet_preferred_start;
  /// The area that was in progress when the previous session ended unfinished (it has a resume
  /// cursor): the next Start scans from here first and then wraps to the lower indices, the same
  /// way fleet_preferred_start does. Without it the scan always began at the lowest incomplete
  /// area, so a Play after the operator moved the mower sent it across the garden to an area it
  /// had not started (field 2026-10-26). Kept until that area is completed or retired, so a
  /// short interruption does not lose it; cleared by EndSession (a finished session).
  std::optional<uint32_t> resume_preferred_start;
  /// Areas whose most recent FollowStrip pass ended because the area became
  /// excluded mid-mow (fleet yield, resume cursor saved). Consumed per area by
  /// the next GetNextUnmowedArea dispatch of that area, which exempts the pass
  /// from the no-progress budget exactly like a guard halt (bounded by
  /// kMaxGuardHaltedPasses through area_guard_halt_count). Cleared by
  /// EndSession and by ~/clear_coverage_resume.
  std::set<uint32_t> fleet_yielded_areas;

  // -----------------------------------------------------------------------
  // Start-pose escape motion (issue #487, follow-up to the above)
  // -----------------------------------------------------------------------
  //
  // SAFETY: these three fields are the entire gate on the only new PHYSICAL
  // MOTION in the #487 workstream. Read mowgli_behavior/start_blocked_escape.hpp
  // before touching any of them.

  /// Arming token for EscapeStartBlocked, set by IsCoverageStartBlocked at the
  /// moment it CONSUMES a confirmed start-pose-blocked pass, and consumed in
  /// turn by EscapeStartBlocked.
  ///
  /// A separate token rather than a second read of coverage_start_blocked
  /// because that bool is already consumed by the condition node one step
  /// earlier in the same sequence. Keeping the arming explicit means the escape
  /// node can refuse to move when it is ticked from anywhere else in the tree,
  /// so the XML placement is not the only thing standing between a tree edit
  /// and an unexpected drive command.
  bool start_blocked_escape_armed{false};
  /// When the token above was armed. A token older than
  /// kStartBlockedEscapeArmMaxAgeSec is refused: the escape follows the blocked
  /// pass immediately in the same branch, so a stale arming means the tree took
  /// a path nobody modelled.
  std::chrono::steady_clock::time_point start_blocked_escape_armed_time{};
  static constexpr double kStartBlockedEscapeArmMaxAgeSec = 30.0;

  /// Escape bounds + stand-down thresholds, loaded from ROS parameters at
  /// startup and already passed through SanitizeEscapeCfg.
  StartBlockedEscapeCfg start_blocked_escape_cfg{};

  // -----------------------------------------------------------------------
  // Last commanded motion (direction source for the escape above)
  // -----------------------------------------------------------------------
  //
  // Updated from twist_mux's MERGED output (/cmd_vel) — i.e. what actually
  // reached the wheels, across every motion lane (coverage, transit, docking,
  // undock BackUp, teleop). A single controller's lane would miss the undock
  // case, which is exactly the case #487 reported.

  /// Last commanded forward velocity whose magnitude exceeded the escape's
  /// min_signal_speed deadband [m/s]. Sign is what matters: it says which way
  /// the robot was travelling when it last actually moved, and therefore which
  /// way it arrived at wherever it is standing now.
  double last_motion_cmd_vx{0.0};
  /// False until such a command has been seen at least once. Cleared by
  /// EndSession so a signal from a previous session can never steer an escape.
  bool last_motion_valid{false};
  /// Arrival time of that command.
  std::chrono::steady_clock::time_point last_motion_time{};
  /// While now() is before this instant the tracker IGNORES /cmd_vel samples.
  /// EscapeStartBlocked keeps it bumped for the duration of its own manoeuvre
  /// plus a short hold-off, because the escape's own commands are not an
  /// ARRIVAL: letting them become "the last motion" would make a second escape
  /// on the next blocked pass drive straight back into the cell the first one
  /// left. The hold-off also covers the round trip through collision_monitor
  /// and twist_mux, so a command published on the final escape tick cannot be
  /// recorded after the node has finished.
  std::chrono::steady_clock::time_point last_motion_suppress_until{};

  // -----------------------------------------------------------------------
  // Swath-completion model (replaces the mow_progress cell grid)
  // -----------------------------------------------------------------------
  /// Indices of swaths already mowed for each area, in the deterministic F2C
  /// swath order. FollowStrip inserts a swath index once its FollowPath goal
  /// succeeds; on a re-plan (resume after recharge / preempt) it skips any
  /// index already present. F2C is deterministic for a fixed area+params, so
  /// indices are stable across re-plans within a session. Persisted with the
  /// area set so resume survives a restart. Cleared per area by EndSession /
  /// a coverage reset.
  std::map<uint32_t, std::set<std::size_t>> area_completed_swaths;
  /// Total swath count for each area, set by FollowStrip after segmenting the
  /// planned path. 0 until the area has been planned at least once.
  std::map<uint32_t, std::size_t> area_swath_count;
  /// Resume cursor: the furthest pose index reached along the area's CONTINUOUS
  /// full_path. FollowStrip drives the plan as one continuous path, so the
  /// per-segment "completed swath index" model can only ever record index 0 (on
  /// full completion). Without this cursor, an interruption mid-path (recharge,
  /// preempt, controller abort) restarts the WHOLE path from the beginning, an
  /// area needing >1 charge never finishes, and a single abort that made real
  /// progress used to fail/abandon the area. FollowStrip persists the furthest
  /// reached index here on abort/halt and, on re-dispatch, trims the already-
  /// driven prefix so it resumes near where it stopped. F2C is deterministic for
  /// a fixed area+params, so the re-planned path is identical and the index is
  /// stable. Cleared (erased) when the area completes; reset by EndSession.
  std::map<uint32_t, std::size_t> area_resume_pose_index;
  /// How far each INTERRUPTED unit of an area got: area -> (unit -> local pose index inside the
  /// full unit). area_resume_pose_index is ONE scalar for the unit being driven, so the moment a
  /// later unit is dispatched it forgets an earlier unit that was abandoned at 99 % (field
  /// 2026-10-14: a 2294-pose unit was re-driven from pose 0 on four passes in a row). FollowStrip
  /// records a unit's furthest progress here whenever it persists the cursor and trims the unit at
  /// it on the next pass; erased when the unit is booked mowed, with the rest of an area's state
  /// when the plan changes, and by EndSession. Persisted with the resume cursor.
  std::map<uint32_t, std::map<std::size_t, std::size_t>> area_unit_progress;
  /// Total pose count of the area's continuous full_path (the denominator for
  /// the resume-cursor coverage_percent). Set by FollowStrip at dispatch.
  std::map<uint32_t, std::size_t> area_path_pose_count;
  /// Plan-GEOMETRY fingerprint of the area's freshly-planned drivable units
  /// (hash of every unit's quantized pose positions + per-unit counts). This is
  /// the resume-cursor STALENESS key: the pose COUNT alone is not sufficient
  /// because the AUTO mow-angle tie-break (longest-edge, coverage_planning.cpp)
  /// or the sub-path split can yield a geometrically DIFFERENT concatenation with
  /// the SAME pose count — resuming a cursor against that different geometry would
  /// re-enable the blade at the wrong location. On re-plan, FollowStrip discards
  /// the persisted resume state when this fingerprint no longer matches. Set at
  /// dispatch; persisted with the area row; cleared with the other resume maps.
  std::map<uint32_t, uint64_t> area_plan_fingerprint;
  /// Areas whose every swath is completed-or-skipped this session. Skipped by
  /// GetNextUnmowedArea. Cleared by EndSession.
  std::set<uint32_t> completed_areas;
  /// Blade-off inter-unit transit targets that have already failed this
  /// session (issue #732 — transit_avoidance.hpp). sendCurrentSwath checks
  /// every transit dispatch against this, regardless of which unit or
  /// dispatch attempt, so a permanently blocked transit (a LiDAR-observed,
  /// undrawn obstacle) is skipped immediately instead of being retried
  /// identically on every subsequent dispatch of the area — each attempt
  /// used to burn the full transitDeadlineSec bound plus nav2's own retry
  /// cycle before the area was finally given up on. Recorded by the
  /// transit_active_ abort handler when a transit fails for a reason OTHER
  /// than the robot's own pose being blocked (isStartPoseBlocked) — a
  /// START_OCCUPIED refusal is about where the robot stands, not the target,
  /// so it is not a fact about this target and must not be recorded here.
  /// Cleared by EndSession.
  std::vector<FailedTransitTarget> session_failed_transit_targets;

  // -----------------------------------------------------------------------
  // Area re-index safety (mowglinext#637 phase 2)
  // -----------------------------------------------------------------------
  /// Stable area id (MapArea.id, mowglinext#637) last OBSERVED for each area
  /// INDEX. Every map above is keyed by INDEX, not id — but the GUI's area
  /// edit/delete flow rebuilds the WHOLE area list (map_server's
  /// on_add_area, `area_manager.cpp`: clear_map + one add_area per surviving
  /// area) which can shift what area a given index refers to, LIVE and
  /// mid-session, not only across a process restart. GetNextUnmowedArea
  /// compares the freshly-probed id against this map on EVERY probe (never
  /// "verify once and trust forever") and discards the per-index state
  /// above for that slot on a mismatch, so a re-indexed area is never
  /// mistaken for the old one that used to sit at that index — it cannot
  /// silently inherit a stale "completed" flag (and so get skipped forever
  /// while genuinely unmowed) nor another area's swath/cross-hatch history.
  /// Loaded from disk (the id column of the "area" row,
  /// coverage_persistence.cpp) so the check also covers a restart; updated
  /// in place by every probe thereafter. Never cleared by EndSession — an id
  /// is a fact about the CURRENT area list, not per-session state.
  std::map<uint32_t, uint32_t> area_ids;
  /// Live area-list generation, updated by a subscription to map_server's
  /// ~/area_list_generation (transient_local — the topic, not a probe
  /// response, so it is current by the time any BT tick runs regardless of
  /// whether GetNextUnmowedArea has been ticking). map_server bumps it on
  /// every successful ~/add_area — i.e. on every edit/delete/save, since the
  /// GUI's rebuild flow re-adds every surviving area too.
  uint64_t current_area_list_generation{0};
  /// Per-index: current_area_list_generation as of the last time THIS index
  /// was actually reconciled by a live probe (set alongside area_ids in
  /// GetNextUnmowedArea::processResponse). GetNextUnmowedArea's synchronous
  /// fast-skip path (onStart/advanceAndProbe skipping already-completed/
  /// attempted indices without firing a probe) may only trust an index's
  /// cached completed_areas/attempted_areas flag when this equals
  /// current_area_list_generation — i.e. nothing has changed since this
  /// index was last actually verified. An index with no entry here (never
  /// probed this process) or a stale entry (probed, but the area list has
  /// since been edited) always falls through to a real probe instead, which
  /// re-populates both this and area_ids and runs the full id-reconciliation
  /// in processResponse. Not persisted — a fresh boot starts empty, which is
  /// safe: nothing is trusted as verified until actually probed again.
  std::map<uint32_t, uint64_t> area_verified_generation;

  /// Set when FollowStrip's swath-completion bookkeeping reported an area
  /// fully mowed, but the mow_progress cross-check found the actually-
  /// stamped interior fraction below mowgli_behavior::kMinPlausibleMowedFraction
  /// (mow_coverage_plausibility.hpp) — issue #680: the robot drove only the
  /// headland ring, reported clean success, and nothing told the operator.
  /// Folded into HighLevelStatus.sub_state_name as "COVERAGE_INCOMPLETE" by
  /// withLiveStatusFields (status_snapshot.cpp). Deliberately NOT auto-
  /// cleared on the next area's completion — a warning from earlier in the
  /// session must survive to the final report, not just flash briefly.
  /// Cleared by EndSession so the next COMMAND_START starts without a stale
  /// warning from a previous, unrelated session.
  bool coverage_plausibility_warning{false};
  /// Why the mower is not mowing (HighLevelStatus.stop_reason / stop_detail). Written by
  /// recordStopReason (stop_reason.hpp) where a session ends or a hold begins without finishing,
  /// cleared by the next HighLevelControl command or accepted ~/goto_pose. Empty = nothing to
  /// report.
  std::string stop_reason;
  std::string stop_detail;

  /// Filesystem path the coverage RESUME state (the four maps above +
  /// completed_areas + current_area) is persisted to, so an interrupted session
  /// survives a full process/container restart — not just the in-RAM BT
  /// halt/resume. Set from the `coverage_resume_path` parameter at startup;
  /// empty disables disk persistence. Written on every interruption / swath
  /// completion, loaded once at node startup, and removed by EndSession. See
  /// coverage_persistence.{hpp,cpp}.
  std::string coverage_resume_path;
  /// Wall-clock time the snapshot at coverage_resume_path was written (its `saved_at` row),
  /// filled by loadCoverageResumeState. It is the AGE of restored progress: kept progress older
  /// than kIncompleteResumeMaxAge is discarded at boot (applyRestoredCommandPolicy) exactly as a
  /// live process ages it out at the next Play. Field 2026-10-25: without it, three updater
  /// restarts turned a 6-day-old "4 of 5 sub-paths done" snapshot into a mow that drove the one
  /// ring unit left and declared the lawn complete. Absent in files written before this row
  /// (unknown age, resumed as before).
  std::optional<std::chrono::system_clock::time_point> coverage_resume_saved_at;
  bool mow_cross_hatch{false};
  std::map<uint32_t, CrossHatch> cross_hatch;
  // Disabled sessions still latch their base orientation for resume, but do not
  // create persistent alternation history or trigger EndSession metadata writes.
  std::set<uint32_t> base_orientation_areas;
  /// True when GetNextUnmowedArea exhausted the area list because every area is
  /// genuinely DONE (not because of a transient service error / timeout / no
  /// areas defined). The coverage subtree reads this (IsCoverageComplete) to
  /// route a normal finish to the MOWING_COMPLETE terminal instead of the
  /// COVERAGE_FAILED_DOCKING path. Reset to false at the start of each
  /// GetNextUnmowedArea run so a transient failure never masquerades as done.
  bool coverage_all_complete{false};

  // -----------------------------------------------------------------------
  // Derived / convenience fields (computed from latest_* messages)
  // -----------------------------------------------------------------------

  float battery_percent{100.0f};

  /// Low-pass-filtered v_battery, in volts, from which battery_percent above is
  /// derived. 0 means no valid reading has arrived yet — check that before
  /// comparing against a voltage threshold. Raw latest_power.v_battery swings
  /// 0.5-1 V on motor transients; see battery_filter.hpp.
  float battery_voltage_filtered{0.0f};

  /// Steady-clock time of the last valid /hardware_bridge/power sample (the one
  /// battery_voltage_filtered was last updated from). Default-constructed until
  /// the first valid sample. Read by ~/goto_pose to refuse a GOTO on stale
  /// battery data.
  std::chrono::steady_clock::time_point last_power_time{};

  float gps_quality{0.0f};

  /// Latest GPS position in map frame (from /gps/absolute_pose)
  double gps_x{0.0};
  double gps_y{0.0};

  /// Latest fused (GNSS-anchored) pose in the map frame, from /odometry/filtered_map, with
  /// its receipt time. DockRobot's stall check reads it: a spinning wheel reports travel the
  /// chassis never made, the fused pose does not.
  double fused_x{0.0};
  double fused_y{0.0};
  double fused_yaw{0.0};
  std::chrono::steady_clock::time_point fused_pose_time{};
  bool fused_pose_valid{false};

  // -----------------------------------------------------------------------
  // GPS quality classification (derived from gps_quality / fix_type)
  // -----------------------------------------------------------------------

  /// Quality-monotonic GPS fix type derived from /gps/status:
  /// 0=no fix, 2=generic GNSS fix, 3=RTK float, 4=RTK fixed.
  uint8_t gps_fix_type{0};

  /// True when the authoritative /gps/status contract reports a stable RTK-fixed
  /// state at high confidence. SeedYawFromMotion and preflight RTK gates read
  /// this instead of inferring fix quality from /gps/absolute_pose covariance.
  bool gps_is_fixed{false};

  // -----------------------------------------------------------------------
  // Localization quality flags (set by boundary/replan monitors)
  // -----------------------------------------------------------------------

  /// Set to true when ObstacleTracker publishes updated obstacles that
  /// differ from the last coverage plan.
  bool replan_needed{false};

  /// Set to true when the robot is outside all allowed polygons.
  bool boundary_violation{false};

  /// Mirrors /hardware_bridge/dig_escalated: the bridge's dig detector has
  /// latched dig_escalate_count times inside dig_escalate_radius_m within
  /// dig_escalate_window_s, i.e. the robot is wedged against something it
  /// cannot get past (issue #500 — 17 latches, five in 23 s inside a 6 cm
  /// square, 5.5 min for 20 cm of progress). The bridge's per-event response
  /// is unchanged and it commands nothing extra; the DigObstructionGuard is
  /// what stops the mission. Cleared by the bridge when the robot reaches the
  /// charger.
  bool dig_escalated{false};

  /// Dig points reported by /hardware_bridge/dig_event during THIS session
  /// (map frame). FollowStrip skips every coverage pose within
  /// dig_skip_radius_m of one (dig_skip.hpp) — the anti re-dig protection of
  /// issue #500, which lives here instead of in the keepout mask so that it
  /// can never block planning from the robot's own pose. Written by the
  /// subscriber callback under context_mutex; cleared by EndSession.
  std::vector<DigPoint> session_dig_points;
  /// Monotonic count of dig events received since the node started. NOT reset
  /// by EndSession: FollowStrip compares it with the value it last saw to
  /// notice a dig that happened while its goal was active. Guarded by
  /// context_mutex.
  std::uint64_t dig_event_count{0};
  /// Skip radius around a dig point [m]. Injected by full_system.launch.py
  /// from robot_config_util.dig_skip_radius() (chassis circumscribed radius:
  /// inside it some part of the body is over the hole); <= 0 disables the
  /// skip zones. Set once at startup.
  double dig_skip_radius_m{kDefaultDigSkipRadiusM};

  /// Set to true when the robot is outside all allowed polygons by more
  /// than lethal_boundary_margin_m. Escalates the BoundaryGuard from
  /// "try to navigate back inside" to "emergency stop + wait for
  /// operator" — blade/motors past this margin can do real damage.
  bool lethal_boundary_violation{false};

  /// Set (with hysteresis, see behavior_tree_node's updateLocalizationHealthLocked)
  /// while ABSOLUTE POSITION is untrustworthy. The LocalizationGuard pauses
  /// blade-on mowing while set: field incident 2026-08-02 — RTK dropped to
  /// plain GPS (σ ≈ 1.5 m) for >60 s and FTC kept steering on the drifting
  /// estimate until the robot physically left the area and BoundaryGuard
  /// tripped.
  ///
  /// Driven by GNSS solution quality from /gps/status, NOT by the fused
  /// marginal covariance — fusion_graph inflates that deliberately on every
  /// pivot, which livelocked mowing at 0 % on 2026-08-20. σ_xy survives only
  /// as a generous divergence backstop. See localization_health.hpp.
  bool localization_degraded{false};

  /// Current navigation mode: "precise" or "degraded"
  std::string current_nav_mode{"precise"};
  /// lidar_enabled AND use_lidar_map_anchor (behavior_tree_node param
  /// precision_lidar_map_mode): the LiDAR map holds the pose, so RTK Float keeps
  /// the full transit/mowing speed in SetNavMode "degraded" (operator decision
  /// 2026-11-09, same as the precision gate's LiDAR-map mode).
  bool lidar_map_mode{false};

  /// Whether SetNav2Lifecycle has suspended (PAUSEd) the Nav2 lifecycle
  /// stack to save CPU/thermal budget while idle on the dock. Tracked here
  /// (rather than re-querying lifecycle_manager every tick) so the
  /// SetNav2Lifecycle RESUME/PAUSE nodes only issue a manage_nodes service
  /// call on an actual state transition — the BT is the sole pause/resume
  /// authority. Only meaningful when the idle_nav2_suspend feature flag is
  /// enabled; stays false otherwise. Protected by context_mutex.
  bool nav2_suspended{false};

  /// Operator-configured drive speeds (m/s), sourced from mowgli_robot.yaml
  /// by behavior_tree_node and applied to the live controllers by SetNavMode:
  /// transit_speed → FollowPath.primary_controller.max_linear_vel (RPP transit), mowing_speed
  /// → FollowCoveragePath.speed_fast (FTC coverage). Defaults match the shipped
  /// template; SetNavMode halves them in "degraded" mode (floored at the host
  /// min-drive clamp).
  double transit_speed{0.25};
  double mowing_speed{0.2};

  /// True if the MOWER's OWN sensor reported rain when the current mowing
  /// session started ("the operator chose to mow in the rain"). Set by
  /// WasRainingAtStart, checked by IsNewRain. Deliberately NOT fed by the
  /// external verdict: a wet roof station at start must not license mowing
  /// through the next real shower for the whole session.
  bool raining_at_mow_start{false};

  /// Rain verdict pushed by an EXTERNAL source on `/external_rain`
  /// (std_msgs/Bool, latched) — e.g. a roof weather station behind a Home
  /// Assistant automation, relayed by mqtt_bridge_node from
  /// `<prefix>/external_rain`. It only ever ADDS a reason to stop: the
  /// on-board sensor (latest_status.rain_detected) is OR-ed with it in
  /// RainingNow(), never overridden by it, so a "dry" external verdict can
  /// not hide rain the mower itself feels. Written by the subscription
  /// callback and read by the rain BT nodes under context_mutex.
  bool external_rain{false};
  /// Arrival time of the last /external_rain message; the epoch default
  /// means "never received".
  std::chrono::steady_clock::time_point external_rain_stamp{};
  /// `use_external_rain`: master switch; false ignores /external_rain entirely.
  bool use_external_rain{true};
  /// A "wet" verdict older than this is ignored (fail back to the on-board
  /// sensor alone) so a dead automation, broker or Home Assistant cannot park
  /// the mower in RAIN_WAITING forever. 0 = never expires.
  double external_rain_max_age_sec{7200.0};

  /// True while a fresh external "wet" verdict is in force. Caller holds
  /// context_mutex.
  bool ExternalRainActive(std::chrono::steady_clock::time_point now) const
  {
    if (!use_external_rain || !external_rain || external_rain_stamp.time_since_epoch().count() == 0)
    {
      return false;
    }
    if (external_rain_max_age_sec <= 0.0)
    {
      return true;
    }
    return std::chrono::duration<double>(now - external_rain_stamp).count() <=
           external_rain_max_age_sec;
  }

  /// Raining by ANY source: the on-board sensor or a fresh external verdict.
  /// Caller holds context_mutex.
  bool RainingNow(std::chrono::steady_clock::time_point now) const
  {
    return latest_status.rain_detected || ExternalRainActive(now);
  }

  /// First time we observed continuous rain since the last dry sample.
  /// Used by IsNewRain to debounce short rain pulses (rain_debounce_sec).
  /// Default-constructed time_point flags "no rain currently observed".
  std::chrono::steady_clock::time_point rain_first_detected_time{};

  // -----------------------------------------------------------------------
  // Session-level counters (reset at mowing session start)
  // -----------------------------------------------------------------------

  /// Number of resume-undock failures this mowing session.  Prevents
  /// infinite dock/charge/undock cycles when undocking is mechanically broken.
  int resume_undock_failures{0};

  // -----------------------------------------------------------------------
  // GPS snapshot for heading calibration during undock
  // -----------------------------------------------------------------------
  double undock_start_x{0.0};
  double undock_start_y{0.0};
  bool undock_start_recorded{false};

  /// GPS samples (map-frame x, y) accumulated by the GPS subscriber while
  /// undock_start_recorded is true. CalibrateHeadingFromUndock fits a line
  /// through these to derive yaw with ~3× the precision of just using the
  /// start/end endpoints, then persists the result into mowgli_robot.yaml
  /// via an angular EMA on dock_pose_yaw.
  ///
  /// The subscriber dedups by minimum spacing (0.05 m) so a stationary
  /// chassis doesn't bloat the buffer. Capacity is capped — entries past
  /// the cap drop the oldest sample.
  std::vector<std::pair<double, double>> undock_gps_samples;
  static constexpr size_t kUndockGpsSamplesCap = 200;

  // -----------------------------------------------------------------------
  // Obstacle-stuck recovery (collision_monitor wedging)
  // -----------------------------------------------------------------------

  /// Latest action_type from /collision_monitor_state
  /// (nav2_msgs/CollisionMonitorState). 0 = DO_NOTHING, 1 = STOP,
  /// 2 = SLOWDOWN, 3 = APPROACH, 4 = LIMIT.
  uint8_t collision_action_type{0};

  /// Time at which collision_monitor first transitioned into STOP and
  /// has remained in STOP continuously since. Default-constructed value
  /// flags "not currently in STOP".
  std::chrono::steady_clock::time_point collision_stop_since{};

  /// Arrival time of the most recent /collision_monitor_state message —
  /// ANY action_type. collision_monitor only processes (and republishes
  /// state) while cmd_vel_nav flows; once the tree halts, the stream goes
  /// silent and collision_action_type is a STALE LATCH, not live state.
  /// Field 2026-07-23: the first SensorSafetyGuard deployment deadlocked on
  /// exactly this — guard halts tree → Nav2 stops publishing → monitor stops
  /// publishing → STOP latched forever → guard never releases (268 s observed).
  /// Consumers MUST treat a stale latch as "unknown", not "still stopped".
  std::chrono::steady_clock::time_point last_collision_state_time{};

  /// Time of the most recent STOP→non-STOP transition. Default-constructed
  /// = no STOP has ever ended this session. Used by WasRecentlyInCollisionStop
  /// so transient obstacles that clear between FollowStrip retry attempts
  /// don't fall through to MarkBlockedAndSkip and get permanently DEAD-marked.
  std::chrono::steady_clock::time_point last_collision_stop_end{};

  /// Number of obstacle-backoff recoveries already attempted in the
  /// current session. Reset by EndSession.
  int obstacle_backoff_count{0};

  /// Time of the most recent obstacle-backoff success-tick. Used to
  /// enforce a cooldown so we don't re-fire on the same wedge while
  /// the BackUp + costmap clear is still settling.
  std::chrono::steady_clock::time_point last_obstacle_backoff_time{};

  /// Scan-stream liveness (SAFETY_REVIEW_2026-07-23 A-C2). Stamped by the
  /// /scan_collision subscriber in behavior_tree_node on every message.
  /// Default-constructed = no scan EVER received this session — IsScanStale
  /// treats that as "no LiDAR install" and stays inert, so no lidar_enabled
  /// plumbing is needed: the guard only arms once a real scan stream has
  /// existed and then died (LiDAR container crash, filter-chain death).
  std::chrono::steady_clock::time_point last_scan_time{};

  /// Nav2 behaviour tree handed to NavigateToPose for COVERAGE transits
  /// (trees/navigate_to_pose_transit.xml next to the main tree: selects
  /// transit_goal_checker, final heading ignored). Empty = Nav2 default tree
  /// (stopped_goal_checker, which opennav_docking still needs). Set once by
  /// behavior_tree_node from the main tree's directory.
  std::string transit_tree_xml;
  /// Dedicated planner selection for explicit BoundaryGuard recovery only.
  std::string boundary_recovery_tree_xml;

  /// Goal-checker instance the coverage controller is dispatched with.
  ///
  /// Defaults to `coverage_goal_checker` — mowgli_nav2_plugins'
  /// PathProgressGoalChecker, the only checker that survives a coverage path
  /// whose start and end coincide (a closed headland ring): it requires the
  /// robot to have tracked >= 95 % of the plan's poses before "reached" can
  /// fire. ROS 2 Lyrical added a stock alternative, `coverage_axis_goal_checker`
  /// (nav2_controller::AxisGoalChecker), which gates on the REMAINING length of
  /// the transformed plan instead; it is configured in nav2_params_base.yaml and
  /// selectable here for a field comparison. See docs/NAV2_LYRICAL_CONTROLLER_REVIEW.md.
  std::string coverage_goal_checker_id{"coverage_goal_checker"};

  // -----------------------------------------------------------------------
  // Per-session flags reset by ClearCommand at session end
  // -----------------------------------------------------------------------

  /// True after any seeding node (CalibrateHeadingFromUndock or
  /// SeedYawFromMotion) has successfully published a set_pose to ekf_map
  /// during the current autonomous session. Prevents the forward-drive
  /// SeedYawFromMotion from re-triggering when the root ReactiveSequence
  /// halts MowingSequence (e.g., BoundaryGuard or GpsMode transition) and
  /// later re-enters it from the top.
  bool yaw_seeded_this_session{false};

  // -----------------------------------------------------------------------
  // Docking transit lifecycle (owned by the DockRobot action node)
  // -----------------------------------------------------------------------

  /// True while a DockRobot action is actively running (between onStart's
  /// RUNNING return and its terminal SUCCESS/FAILURE or a parent halt).
  /// Maintained SOLELY by DockRobot (onStart sets true, onRunning clears on
  /// any terminal status, onHalted clears unconditionally) so the flag can
  /// never stick true — BehaviorTree.CPP guarantees onHalted() is invoked
  /// whenever a RUNNING StatefulActionNode is halted by a parent.
  ///
  /// Consumed by IsDocking, which BoundaryGuard uses to EXEMPT the blade-off
  /// dock transit (command 1, or command 9 for a GOTO) from the
  /// SoftBoundaryHandler: every DockRobot is entered only after
  /// SetMowerEnabled(false) and can never overlap the blade-on FollowStrip
  /// subtree, so "docking_active under command 1 or 9" is provably a blade-OFF
  /// transit — the boundary handler must NOT cancel it.
  /// Blade-ON mowing (FollowStrip) keeps full boundary protection because
  /// docking_active is false there. See main_tree.xml BoundaryGuard.
  bool docking_active{false};

  /// True while an undock BackUp action (is_undock="true") is actively running
  /// (between onStart's RUNNING return and its terminal SUCCESS/FAILURE or a
  /// parent halt). Maintained SOLELY by BackUp (onStart sets true when
  /// is_undock is true, onRunning clears on any terminal status, onHalted
  /// clears unconditionally) so the flag can never stick true.
  ///
  /// Consumed by IsUndocking, which LocalizationGuard and BoundaryGuard use to
  /// EXEMPT the blade-off undock reverse under command 1: on the dock,
  /// IsCharging short-circuits both guards, and the moment the robot backs off
  /// the contacts (~10-20 cm) IsCharging drops while the robot is still in the
  /// dock's GPS shadow (or outside the mowing polygon). Without this exemption,
  /// LocalizationGuard/BoundaryGuard immediately halts BackUp and strands the
  /// robot right in front of the dock instead of letting it reverse the full
  /// undock_distance into open sky. Mid-mow obstacle recovery BackUp leaves
  /// is_undock=false and keeps full guard protection.
  bool undocking_active{false};

  // -----------------------------------------------------------------------
  // Docking point (set from parameter or service call)
  // -----------------------------------------------------------------------

  double dock_x{0.0};
  double dock_y{0.0};
  double dock_yaw{0.0};
  /// False until map_server's latched /map_server_node/docking_pose arrives.
  bool dock_pose_known{false};
  DockStationZone dock_station_zone;

  // -----------------------------------------------------------------------
  // Legacy coverage path components (retained for potential future use).
  // -----------------------------------------------------------------------

  struct Swath
  {
    geometry_msgs::msg::Point32 start;
    geometry_msgs::msg::Point32 end;
  };

  struct CoveragePlan
  {
    std::vector<Swath> swaths;
    std::vector<nav_msgs::msg::Path> turns;  // N-1 turns for N swaths
    nav_msgs::msg::Path full_path;  // Full F2C discretized path (swaths + turns)
  };

  std::optional<CoveragePlan> coverage_plan;

  /// Already-traveled waypoints from the current plan (legacy).
  std::vector<geometry_msgs::msg::Point> visited_waypoints;

  // -----------------------------------------------------------------------
  // Swath-segmented coverage state
  // -----------------------------------------------------------------------

  /// Full-area coverage path — the concatenation of all segments, kept for
  /// the GUI/Foxglove full-plan view and empty-checks. Populated by
  /// PlanCoverageArea. Execution uses current_strip_segments, NOT this.
  nav_msgs::msg::Path current_strip_path;

  /// EXPLICIT ordered coverage segments from the coverage server (headland
  /// rings first, then straight serpentine swaths). Populated by
  /// PlanCoverageArea; FollowStrip dispatches ONE segment per
  /// FollowCoveragePath goal (RotationShim pivots in place at each segment
  /// start, FTC tracks the straight swath / smooth ring). Replaces the
  /// heading-jump re-segmentation heuristic, which silently failed on smooth
  /// turn arcs (field 2026-06-12: one 3982-pose "swath").
  std::vector<nav_msgs::msg::Path> current_strip_segments;

  /// Hole-free continuous SUB-PATHS from the coverage server (issue #333), in
  /// drive order. A forward turn-around connector can't route around a large
  /// interior obstacle, so the continuous path is split where it would cross a
  /// hole or heading discontinuity; FollowStrip drives each sub-path with FTC and bridges the gap
  /// between consecutive sub-paths with a blade-off, costmap-aware Nav2 transit
  /// (its existing >kSegmentTransitGap behaviour) that routes around the
  /// obstacle. Exactly ONE entry for a hole-free field (== current_strip_path).
  /// When present, FollowStrip drives THESE (one FollowCoveragePath goal per
  /// sub-path) instead of the single current_strip_path.
  std::vector<nav_msgs::msg::Path> current_strip_subpaths;

  /// The planned area's outer boundary + obstacle holes, populated by
  /// PlanCoverageArea alongside current_strip_* (from the same
  /// ~/get_mowing_area response). Used ONLY by FollowStrip's end-of-pass
  /// coverage-plausibility cross-check (issue #680,
  /// coverage_plausibility_warning above) — everything else that needs the
  /// area's geometry already has its own copy from planning.
  geometry_msgs::msg::Polygon current_area_polygon;
  std::vector<geometry_msgs::msg::Polygon> current_area_obstacles;

  /// Transit goal to reach the coverage path start (populated by
  /// PlanCoverageArea, consumed by TransitToStrip).
  geometry_msgs::msg::PoseStamped current_transit_goal;
  /// Target pose for COMMAND_GOTO (9), set once by ~/goto_pose under
  /// context_mutex and consumed by NavigateToPose's onStart() when its
  /// `goal` port is absent. Map frame. Left unset (nullopt) outside an
  /// active GOTO. Dropped once current_command is no longer COMMAND_GOTO.
  std::optional<geometry_msgs::msg::PoseStamped> goto_target_pose;
  /// True when the last tick ended with the tree parked in a rest branch;
  /// required by ~/goto_pose. Computed after each tick (see GotoRestObserver).
  bool tree_at_rest{false};
  /// Where TransitToStrip last FAILED to take the robot (map frame), if it did.
  /// FollowStrip consumes it to skip — not repeat — the identical transit to its
  /// first unit (field 2026-09-21: 53 s in TransitToStrip, then 43 s more in
  /// FollowStrip on the same unreachable start). BT-tick-thread only.
  std::optional<geometry_msgs::msg::Point> transit_to_strip_failed_at;

  /// Latest coverage percentage.
  float coverage_percent{0.0f};

  /// Progress tracking across charge cycles.
  size_t next_swath_index{0};

  /// Coverage progress (read by PublishHighLevelStatus).
  int current_area{-1};
  int total_swaths{0};
  int completed_swaths{0};
  int skipped_swaths{0};

  /// True while FollowStrip is driving a blade-off transit between sub-paths
  /// (its own transit_active_/transit_pending_ members, snapshotted at the
  /// start of every onRunning() tick — see coverage_nodes.cpp), false otherwise. Reset in
  /// onStart()/onHalted() so a stale true value can never survive past the
  /// FollowStrip invocation that set it. Read by withLiveStatusFields
  /// (status_snapshot.cpp) to fold "TRANSIT" into HighLevelStatus's
  /// sub_state_name — a LIVE override of that otherwise tree-owned field,
  /// because a transit begins/ends mid-FollowStrip, between tree ticks, so
  /// only the live-field projection (not PublishHighLevelStatus, which does
  /// not re-tick while FollowStrip runs) can track it accurately.
  bool transiting{false};

  // -----------------------------------------------------------------------
  // High-level status publishing (shared publisher + last-published cache)
  // -----------------------------------------------------------------------
  // PublishHighLevelStatus is a SyncActionNode that only ticks on tree
  // transitions, so during a multi-minute FollowStrip (which sits RUNNING with
  // no transitions) the topic goes SILENT for the whole traversal. The
  // publisher is volatile and the GUI frontend starts from an empty status and
  // only updates on live messages, so a dashboard opened/refreshed mid-mow
  // receives nothing and renders "idle". To keep the topic fresh, the publisher
  // is owned here and the behavior_tree_node re-publishes last_high_level_status
  // on a periodic timer. Protected by context_mutex.
  rclcpp::Publisher<mowgli_interfaces::msg::HighLevelStatus>::SharedPtr high_level_status_pub;
  mowgli_interfaces::msg::HighLevelStatus last_high_level_status;
  bool has_high_level_status{false};

  // -----------------------------------------------------------------------
  // TF buffer (shared across all BT nodes)
  // -----------------------------------------------------------------------
  std::shared_ptr<tf2_ros::Buffer> tf_buffer;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener;

  // -----------------------------------------------------------------------
  // Shared helper node for service calls (avoids creating/destroying DDS
  // participants on every call — the main node is in rclcpp::spin so it
  // cannot be used directly with spin_until_future_complete).
  // -----------------------------------------------------------------------
  rclcpp::Node::SharedPtr helper_node;
};

/// Drop any "mow only this area" constraint, so the next GetNextUnmowedArea
/// run iterates every area normally.
///
/// Two callers, two reasons, and BOTH are needed:
///   * EndSession — the real session boundary, alongside every other
///     per-session set (attempted_areas, completed_areas, …). This is the
///     normal path: a targeted run finishes its area, docks, EndSession runs.
///   * the ~/high_level_control handler on a plain COMMAND_START — a mowing
///     session does NOT always end with EndSession (a low-battery dock or an
///     emergency deliberately keeps the session alive so mowing auto-resumes),
///     so a stale single-area clip could otherwise still be latched when the
///     operator presses the ordinary "Start" button and expects the whole
///     lawn. The GUI's "mow this area" button calls ~/start_in_area, which
///     sets current_command itself and never goes through that handler, so
///     clearing there cannot cancel a targeted request.
///     EXCEPTIONS, decided at the call site by startClearsSingleAreaMode():
///       - a plain COMMAND_START received while parked in StopHoldSequence's
///         IDLE (the operator paused a run with "Pause" and pressed
///         Resume/Start again) does NOT call this — Resume must continue the
///         SAME targeted area, not silently widen to the whole lawn (field
///         report 2026-09-18: a paused single-area run restarted at area 0
///         instead of finishing the paused area).
///       - nor does a COMMAND_START received in a battery charge hold
///         (isChargeHoldState): there it is the operator's "Resume now"
///         (BTContext::manual_resume_requested), which continues the SAME run.
///         Clearing the clip there sent a targeted run that was nearly done
///         back to area 0 and a full-lawn plan (field report 2026-10-05, area
///         2 interrupted by the battery guard).
///     A START from IDLE_DOCKED or any other state keeps the historical clear.
/// Also drops an unconsumed target_area_index: a request that was never
/// picked up (e.g. start_in_area during an emergency) must not silently
/// hijack a later plain start.
inline void clearSingleAreaMode(BTContext& ctx)
{
  ctx.single_area_target.reset();
  ctx.single_area_target_id.reset();
  ctx.target_area_index.reset();
}

/// True for the HighLevelStatus state_name values published while the tree
/// is parked in a battery charge hold: BatteryGuardHandler's "CHARGING" and
/// CriticalBatteryDock's "CRITICAL_BATTERY_CHARGING" (main_tree.xml). A
/// COMMAND_START received in one of these states is an operator asking to
/// resume the mow before the pack reaches battery_full_pct — see
/// BTContext::manual_resume_requested.
inline bool isChargeHoldState(const std::string& state_name)
{
  return state_name == "CHARGING" || state_name == "CRITICAL_BATTERY_CHARGING";
}

/// True only for "IDLE" — StopHoldSequence's stop-in-place (COMMAND_STOP=8,
/// "Pause": mower off, halt where it stands, Nav2 left up so the mission can
/// resume promptly; main_tree.xml). A plain COMMAND_START received here is
/// the operator continuing the SAME run they just paused, targeted single
/// area included, not asking for the whole lawn — see the exception this
/// carves out of clearSingleAreaMode's unconditional-clear-on-Start rule at
/// the call site in behavior_tree_node.cpp.
///
/// Deliberately narrower than "not a charge hold": IDLE_DOCKED (a finished /
/// never-started session — EndSession already cleared the target, so this is
/// moot) and the charge-hold states (isChargeHoldState — a low-battery dock
/// or emergency that kept the session alive without EndSession, where the
/// operator pressing Start explicitly does expect the whole lawn per
/// clearSingleAreaMode's doc comment) must both keep the historical clear.
/// StopHoldSequence is the only branch that publishes IDLE without also
/// being reachable from a charge hold or a session end, so the state_name
/// alone disambiguates without needing extra context fields.
inline bool isResumableHoldState(const std::string& state_name)
{
  return state_name == "IDLE";
}

/// Kept coverage progress older than this is not resumed: the grass has grown back, and
/// "98 % of the area is done" no longer describes the lawn. The next START then begins fresh.
inline constexpr std::chrono::hours kIncompleteResumeMaxAge{24};

/// True when any coverage progress has been recorded: a finished area, a completed swath or a
/// mid-path resume cursor. Nothing to keep (or resume) otherwise.
inline bool hasRecordedCoverageProgress(const BTContext& ctx)
{
  if (!ctx.completed_areas.empty() || !ctx.area_resume_pose_index.empty() ||
      !ctx.area_unit_progress.empty())
  {
    return true;
  }
  for (const auto& entry : ctx.area_completed_swaths)
  {
    if (!entry.second.empty())
    {
      return true;
    }
  }
  return false;
}

/// Forget every recorded coverage progress — what hasRecordedCoverageProgress() looks at plus
/// the plan fingerprints, swath counts and the per-area high-water mark — so the next scan
/// plans and mows each area from its first line. Session budgets, flags and the single-area
/// target are the caller's business.
inline void clearRecordedCoverageProgress(BTContext& ctx)
{
  ctx.area_completed_swaths.clear();
  ctx.area_swath_count.clear();
  ctx.area_resume_pose_index.clear();
  ctx.area_unit_progress.clear();
  ctx.area_path_pose_count.clear();
  ctx.area_plan_fingerprint.clear();
  ctx.completed_areas.clear();
  ctx.area_last_coverage.clear();
  ctx.area_last_partial_poses.clear();
  ctx.coverage_plausibility_warning = false;
}

/// Forget the recorded progress of ONE area, for an explicit "mow this area" request.
inline void clearAreaCoverageProgress(BTContext& ctx, uint32_t area)
{
  ctx.area_completed_swaths.erase(area);
  ctx.area_resume_pose_index.erase(area);
  ctx.area_unit_progress.erase(area);
  ctx.area_last_coverage.erase(area);
  ctx.area_last_partial_poses.erase(area);
  ctx.completed_areas.erase(area);
}

/// Does a plain COMMAND_START keep the single-area clip it finds latched? Yes when the operator
/// paused a run (isResumableHoldState), and — new — when the previous session ended unfinished
/// and its progress was kept (BTContext::resume_after_incomplete_end): Play then continues the
/// area that was in progress rather than widening to the whole lawn.
inline bool keepsSingleAreaOnStart(const std::string& state_name, bool resume_after_incomplete_end)
{
  return isResumableHoldState(state_name) || resume_after_incomplete_end;
}

/// Has the progress kept by EndSession(keep_incomplete) aged out?
inline bool incompleteResumeExpired(std::chrono::steady_clock::time_point kept_at,
                                    std::chrono::steady_clock::time_point now)
{
  return now - kept_at > kIncompleteResumeMaxAge;
}

/// The same question for progress RESTORED from disk at boot, whose age is only known on the
/// wall clock (BTContext::coverage_resume_saved_at): a steady clock does not survive a restart.
/// A clock that went backwards since the save reads as a negative age, i.e. not expired — the Pi
/// has no RTC but systemd restores the last known time, so the wall clock never runs behind a
/// save made by this robot.
inline bool restoredProgressExpired(std::chrono::system_clock::time_point saved_at,
                                    std::chrono::system_clock::time_point now)
{
  return now - saved_at > kIncompleteResumeMaxAge;
}

/// True for mid-session safety, obstacle, or guard hold states and active mowing
/// states where a plain COMMAND_START is resuming or confirming the SAME run.
///
/// Covers two coupled cases:
///   * Safety / obstacle holds (DIG_OBSTRUCTION, EMERGENCY, BOUNDARY_EMERGENCY_STOP,
///     WAITING_FOR_RTK, RAIN_WAITING, MANUAL_CHARGING, ...): the GUI's Resume /
///     "Clear & resume" button sends COMMAND_START (after releasing the hold for
///     DIG_OBSTRUCTION), and clearing single_area_target there abandons the current
///     zone and restarts at area 0.
///   * Active mowing / guard-release transition states (PREFLIGHT_CHECK, UNDOCKING,
///     CALIBRATING_HEADING, PLANNING, TRANSIT, MOWING, ...): releasing a guard
///     (e.g. clear_dig_escalation or emergency re-arm) lets the BT re-enter
///     MowingSequence on the very next tick, BEFORE the GUI's follow-up
///     COMMAND_START arrives. Treating those states as a fresh full-lawn start
///     would still drop single_area_target and redirect the robot to area 0.
inline bool isMidSessionResumeState(const std::string& state_name)
{
  return state_name == "EMERGENCY" || state_name == "DIG_OBSTRUCTION" ||
         state_name == "BOUNDARY_EMERGENCY_STOP" || state_name == "BOUNDARY_RECOVERY" ||
         state_name == "WAITING_FOR_RTK" || state_name == "RAIN_WAITING" ||
         state_name == "RAIN_DETECTED_DOCKING" || state_name == "RAIN_DOCK_FAILED" ||
         state_name == "RAIN_TIMEOUT" || state_name == "MANUAL_CHARGING" ||
         state_name == "UNDOCK_FAILED" || state_name == "OBSTACLE_BACKOFF" ||
         state_name == "START_POSE_BLOCKED" || state_name == "DYNAMIC_OBSTACLE_CLEARED" ||
         state_name == "AREA_UNREACHABLE" || state_name == "PREFLIGHT_CHECK" ||
         state_name == "UNDOCKING" || state_name == "CALIBRATING_HEADING" ||
         state_name == "PLANNING" || state_name == "TRANSIT" || state_name == "MOWING" ||
         state_name == "RESUMING_UNDOCKING" || state_name == "RESUMING_AFTER_RAIN" ||
         state_name == "LOW_BATTERY_DOCKING" || state_name == "CRITICAL_BATTERY_DOCKING" ||
         state_name == "CRITICAL_BATTERY_NAV_FAILED";
}

/// Should a plain COMMAND_START received while the tree publishes `state_name`
/// drop the single-area clip (clearSingleAreaMode)? No when it continues the
/// SAME run — a Pause → Play from plain IDLE, a manual "Resume now" out of a
/// battery charge hold, a safety/obstacle hold or active mowing state
/// (isMidSessionResumeState), or a kept unfinished session
/// (BTContext::resume_after_incomplete_end). Yes from finished/idle-docked/non-
/// mowing states (IDLE_DOCKED, CHARGER_FAILED, MOWING_COMPLETE, no status yet,
/// ...) where Start means "mow the lawn".
inline bool startClearsSingleAreaMode(const std::string& state_name,
                                      bool resume_after_incomplete_end = false)
{
  return !keepsSingleAreaOnStart(state_name, resume_after_incomplete_end) &&
         !isChargeHoldState(state_name) && !isMidSessionResumeState(state_name);
}

/// When a plain COMMAND_START continues an active multi-area session (no
/// single-area clip) after a pause or safety/obstacle hold, prefer scanning
/// from the area that was in progress so GetNextUnmowedArea finishes it before
/// wrapping back to area 0.
inline bool shouldPreferCurrentAreaOnStart(const BTContext& ctx, bool keeps_active_session)
{
  if (!keeps_active_session || ctx.single_area_target.has_value() || ctx.current_area <= 0)
  {
    return false;
  }
  const auto area = static_cast<uint32_t>(ctx.current_area);
  return ctx.completed_areas.count(area) == 0 && ctx.attempted_areas.count(area) == 0;
}

}  // namespace mowgli_behavior
