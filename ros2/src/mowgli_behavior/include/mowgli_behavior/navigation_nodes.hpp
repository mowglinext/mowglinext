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
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mowgli_behavior/action_outcome.hpp"
#include "mowgli_behavior/bt_context.hpp"
#include "mowgli_behavior/cancel_goal.hpp"
#include "mowgli_interfaces/srv/get_recovery_point.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/srv/manage_lifecycle_nodes.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"

namespace mowgli_behavior
{

// ---------------------------------------------------------------------------
// StopMoving
// ---------------------------------------------------------------------------

/// Publishes zero velocity to /cmd_vel_emergency (twist_mux priority 100) to
/// halt the robot. Publishes continuously for `duration_sec` so that twist_mux
/// keeps the emergency channel latched and actively overrides any /cmd_vel_nav
/// commands still coming from a RUNNING Nav2 action (e.g. when BT branches
/// from TRANSIT into SkipStrip without first cancelling FollowPath). One-shot
/// wasn't enough: field session showed the robot drifting 0.40 m after a
/// supposed stop because FollowPath kept commanding forward velocity.
///
/// Input ports:
///   duration_sec (double, default 0.5) — how long to stream zero velocity.
class StopMoving : public BT::StatefulActionNode
{
public:
  StopMoving(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("duration_sec", 0.5, "Seconds to stream zero-velocity cmds (s)")};
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr pub_;
  rclcpp::Time start_time_;
  double duration_sec_{0.5};
  void publish_zero(const rclcpp::Node::SharedPtr& node);
};

// ---------------------------------------------------------------------------
// ClearCostmap
// ---------------------------------------------------------------------------

/// Calls the Nav2 clear_entirely service on both the global and local costmaps.
///
/// This is a synchronous fire-and-forget node: it sends both service requests
/// without waiting for responses (the node is already being spun by the main
/// executor), then returns SUCCESS immediately.  Useful after obstacle removal
/// to let the planner see a clean costmap before retrying coverage.
class ClearCostmap : public BT::SyncActionNode
{
public:
  ClearCostmap(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr global_client_;
  rclcpp::Client<nav2_msgs::srv::ClearEntireCostmap>::SharedPtr local_client_;
};

// ---------------------------------------------------------------------------
// SetNav2Lifecycle
// ---------------------------------------------------------------------------

/// PAUSEs or RESUMEs the Nav2 lifecycle stack via
/// /lifecycle_manager_navigation/manage_nodes, to drop idle CPU/thermal
/// load while the robot sits docked. The whole Nav2 navigation group
/// (controller/planner/smoother/behaviors/bt_navigator/waypoint/docking/
/// coverage/collision_monitor) is otherwise kept fully active and looping
/// its costmaps even while parked — on the Pi 4 that is the dominant idle
/// thermal cost (triaged 2026-06-16).
///
/// SAFETY: pausing the navigation group also deactivates collision_monitor,
/// so PAUSE is gated on charger_enabled — it only fires when the robot is
/// physically on the dock, where it cannot move (motors coast at zero, no
/// cmd_vel is issued in IDLE) and the firmware remains the sole safety
/// authority. RESUME is wired as a root guard that runs before any motion
/// branch, and the existing Nav2ReadyPoll in MowingSequence blocks all
/// motion until lifecycle_manager reports active — so collision_monitor is
/// always active again before the robot can drive.
///
/// Behaviour is gated behind the idle_nav2_suspend blackboard flag
/// (default false): when disabled this node is a pure no-op (a single
/// blackboard read, no service call). The node tracks ctx->nav2_suspended
/// so a manage_nodes request is only sent on an actual transition — RESUME
/// when already active, or a redundant PAUSE, costs nothing.
///
/// Input ports:
///   - command: "PAUSE" or "RESUME"
class SetNav2Lifecycle : public BT::SyncActionNode
{
public:
  SetNav2Lifecycle(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<std::string>("command", "PAUSE or RESUME"),
    };
  }

  BT::NodeStatus tick() override;

private:
  rclcpp::Client<nav2_msgs::srv::ManageLifecycleNodes>::SharedPtr client_;
};

// ---------------------------------------------------------------------------
// NavigateToPose
// ---------------------------------------------------------------------------

/// Stateful action that sends a goal to the Nav2 NavigateToPose action server
/// and waits for it to complete.
///
/// Input ports:
///   goal (string) – target pose encoded as "x;y;yaw" (metres / radians,
///                   frame_id = "map").
class NavigateToPose : public BT::StatefulActionNode
{
public:
  using Nav2Goal = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav2Goal>;

  NavigateToPose(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config)
  {
  }

  /// `goal` is optional: when absent, onStart() reads ctx->goto_target_pose
  /// (set by ~/goto_pose for COMMAND_GOTO), the same way other dynamic poses
  /// are read off BTContext rather than the blackboard (see current_transit_goal).
  ///
  /// `timeout_sec` (optional, 0 = none) bounds one run of the node: past it the
  /// goal is cancelled and the node FAILS, so a goal bt_navigator keeps
  /// recovering forever cannot hold the caller RUNNING indefinitely. Real
  /// elapsed time (steady clock, not the ROS/sim clock), checked on the tick
  /// thread like SeedYawFromMotion's — not BT.CPP's <Timeout> decorator, which
  /// halts its child from a timer thread. A negative or non-finite value fails
  /// the node before any goal is sent.
  static BT::PortsList providedPorts()
  {
    return {
        BT::InputPort<std::string>(
            "goal", "Target pose as 'x;y;yaw' (optional — falls back to ctx->goto_target_pose)"),
        BT::InputPort<double>("timeout_sec", 0.0, "Give up after this many seconds (0 = never)")};
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  std::chrono::steady_clock::time_point start_time_;
  double timeout_sec_{0.0};
  friend struct NavigateToPoseOutcomeTestAccess;
  rclcpp_action::Client<Nav2Goal>::SharedPtr action_client_;
  std::shared_future<GoalHandle::SharedPtr> goal_handle_future_;
  GoalHandle::SharedPtr goal_handle_;

  /// Terminal verdict from the result callback — a NavigateToPose goal to a
  /// pose the robot already occupies finishes instantly and its status
  /// message can be lost (action_outcome.hpp).
  std::shared_ptr<ActionOutcomeSlot> outcome_ = std::make_shared<ActionOutcomeSlot>();

  /// Cancels a goal that gets halted before the action server has answered it
  /// (goal_handle_future_ still pending), so bt_navigator never keeps an
  /// orphaned goal — see cancel_goal.hpp's GoalAbandonment and PR #972.
  std::shared_ptr<GoalAbandonment> abandonment_ = std::make_shared<GoalAbandonment>();

  /// Lazily creates the action client once and reuses it across ticks.
  void ensureActionClient(const rclcpp::Node::SharedPtr& node);
};

// ---------------------------------------------------------------------------
// BackUp
// ---------------------------------------------------------------------------

/// Calls the Nav2 /backup action to reverse the robot by a given distance.
/// Used for undocking (reverse away from charger) and recovery (back away
/// from unseen obstacles).
///
/// Input ports:
///   backup_dist  (double, default "0.5") – distance to reverse in metres.
///   backup_speed (double, default "0.15") – reverse speed in m/s.
///   is_undock    (bool, default "false") – when true, maintains
///                ctx->undocking_active for the lifetime of the action so
///                LocalizationGuard and BoundaryGuard do not cancel the
///                blade-off dock exit mid-reverse.
class BackUp : public BT::StatefulActionNode
{
public:
  using BackUpAction = nav2_msgs::action::BackUp;
  using GoalHandle = rclcpp_action::ClientGoalHandle<BackUpAction>;

  BackUp(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("backup_dist", 0.5, "Distance to reverse (m)"),
            BT::InputPort<double>("backup_speed", 0.15, "Reverse speed (m/s)"),
            BT::InputPort<bool>(
                "is_undock",
                false,
                "True when reversing off the dock (exempts LocalizationGuard/BoundaryGuard)")};
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  using WrappedResult = rclcpp_action::ClientGoalHandle<BackUpAction>::WrappedResult;
  friend struct BackUpTestAccess;

  // One slot per dispatch: a halt can precede the goal response, and a late
  // response must cancel that old goal even after this BT node is restarted.
  struct GoalDispatch
  {
    std::mutex mutex;
    bool halted{false};
    GoalHandle::SharedPtr handle;
  };
  std::shared_ptr<GoalDispatch> goal_dispatch_;

  rclcpp_action::Client<BackUpAction>::SharedPtr action_client_;
  std::shared_future<GoalHandle::SharedPtr> goal_handle_future_;
  GoalHandle::SharedPtr goal_handle_;
  std::shared_future<WrappedResult> result_future_;
  bool result_requested_{false};
  bool is_undock_{false};
};

// ---------------------------------------------------------------------------
// SetNavMode
// ---------------------------------------------------------------------------

/// Dynamically adjusts Nav2 controller speed and costmap inflation based on
/// GPS quality.  "precise" = full speed, "degraded" = half speed + wider
/// inflation.
///
/// Input ports:
///   mode (string) – "precise" or "degraded"
class SetNavMode : public BT::SyncActionNode
{
public:
  SetNavMode(const std::string& name, const BT::NodeConfig& config)
      : BT::SyncActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("mode", "precise", "Navigation mode: precise or degraded")};
  }

  BT::NodeStatus tick() override;
};

// ---------------------------------------------------------------------------
// NavigateInsideBoundary
// ---------------------------------------------------------------------------

/// Recovery node used when the robot has drifted past a polygon edge.
///
/// Phases:
///   1. Call `/map_server_node/get_recovery_point` for a pose
///      ~boundary_recovery_offset_m inside the nearest polygon, facing inward.
///   2. Temporarily disable the global_costmap's `keepout_filter` through its
///      `toggle_filter` service. Without this Smac refuses the plan with
///      `"Start occupied"` because the robot's current cell is in the
///      keepout-lethal zone (that's exactly what triggered the recovery —
///      robot drifted past the line). Disable → clear-costmap →
///      plan-against-clean-costmap → re-enable on exit.
///   3. Hand the recovery pose to Nav2 `/navigate_to_pose`.
///   4. On any termination (success / abort / cancel / halt), re-enable
///      `keepout_filter` so the boundary safety is back as soon as the
///      robot is inside.
///
/// Returns FAILURE if the recovery service is unreachable / unhappy, or if
/// Nav2 aborts/cancels the recovery goal. In that case the BT escalates to
/// the lethal-boundary emergency path. A failed disable aborts without
/// motion. Re-enabling remains best-effort because the node cannot safely
/// block forever during a halt.
class NavigateInsideBoundary : public BT::StatefulActionNode
{
public:
  using Nav2Goal = nav2_msgs::action::NavigateToPose;
  using GoalHandle = rclcpp_action::ClientGoalHandle<Nav2Goal>;
  using RecoverySrv = mowgli_interfaces::srv::GetRecoveryPoint;
  using ClearSrv = nav2_msgs::srv::ClearEntireCostmap;
  using ToggleFilterSrv = std_srvs::srv::SetBool;

  NavigateInsideBoundary(const std::string& name, const BT::NodeConfig& config)
      : BT::StatefulActionNode(name, config)
  {
  }

  static BT::PortsList providedPorts()
  {
    return {};
  }

  BT::NodeStatus onStart() override;
  BT::NodeStatus onRunning() override;
  void onHalted() override;

private:
  enum class Phase
  {
    WaitingForService,  // /map_server_node/get_recovery_point
    DisablingKeepout,  // /global_costmap/keepout_filter/toggle_filter false
    ClearingCostmap,  // global_costmap/clear_entirely_global_costmap
    WaitingForGoalHandle,  // /navigate_to_pose
    WaitingForResult,
    ReEnablingKeepout,  // /global_costmap/keepout_filter/toggle_filter true
  };

  // Reset Phase + tracking state for a fresh recovery attempt.
  void ResetState();

  // Best-effort fire-and-forget re-enable of the keepout filter. Used by
  // onHalted to leave the costmap in its normal state even if we never
  // reach Phase::ReEnablingKeepout cleanly.
  void RequestKeepoutEnable(bool enabled);

  // Send the /navigate_to_pose goal using recovery_pose_, transition into
  // WaitingForGoalHandle, and return RUNNING. Falls into BeginReEnableKeepout
  // if the action server isn't reachable. Always returns a tickable status.
  BT::NodeStatus SendNav2Goal();

  // Kick off the keepout re-enable service and transition into
  // ReEnablingKeepout. Short-circuits to the pending Nav2 result if there is
  // nothing to re-enable.
  BT::NodeStatus BeginReEnableKeepout();

  rclcpp::Client<RecoverySrv>::SharedPtr service_client_;
  rclcpp::Client<ClearSrv>::SharedPtr clear_client_;
  rclcpp::Client<ToggleFilterSrv>::SharedPtr keepout_toggle_client_;
  rclcpp_action::Client<Nav2Goal>::SharedPtr action_client_;

  std::shared_future<RecoverySrv::Response::SharedPtr> service_future_;
  std::shared_future<ToggleFilterSrv::Response::SharedPtr> toggle_filter_future_;
  std::shared_future<ClearSrv::Response::SharedPtr> clear_future_;
  std::shared_future<GoalHandle::SharedPtr> goal_handle_future_;
  GoalHandle::SharedPtr goal_handle_;
  std::shared_future<GoalHandle::WrappedResult> goal_result_future_;

  // Cached recovery target from the map_server, held across the
  // disable-keepout / clear-costmap phases until we actually send the
  // Nav2 goal.
  geometry_msgs::msg::Pose recovery_pose_;
  double distance_outside_{0.0};

  // Latched Nav2 outcome carried through ReEnablingKeepout so we return
  // the right BT status after the re-enable round-trip.
  BT::NodeStatus pending_nav_result_{BT::NodeStatus::FAILURE};
  // Set true between DisablingKeepout and ReEnablingKeepout — onHalted
  // checks this to fire the safety re-enable.
  bool keepout_disabled_{false};
  /// Bounded wait for the keepout-disable ack (Cyclone/ARM discovery is not
  /// a reliable readiness signal, so the ack — not service_is_ready() — decides).
  static constexpr double kToggleAckTimeoutSec = 5.0;
  std::chrono::steady_clock::time_point toggle_sent_time_{};
  Phase phase_{Phase::WaitingForService};
};

}  // namespace mowgli_behavior
