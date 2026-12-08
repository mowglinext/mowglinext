// Copyright (C) 2026 Cedric <cedric@mowgli.dev>
//
// PathProgressGoalChecker — a Nav2 GoalChecker plugin that fires only
// when the robot has traversed at least `progress_threshold` of the
// FTC path's poses, AND is near the final pose.
//
// Why: SimpleGoalChecker fires whenever the robot is within
// `xy_goal_tolerance` of the goal pose, REGARDLESS of how much of the
// path was actually traversed. F2C coverage paths can route the robot
// through the perimeter and end with a pose that happens to sit near
// the perimeter too — the goal-checker then fires during the headland
// phase, completing the action with <2% coverage.
//
// PathProgressGoalChecker gates completion on two conditions:
//   1. the robot has PROGRESSED along the path, i.e. EITHER
//      a. monotonically-tracked max-reached path index >= progress_threshold
//         * global_plan size (default 0.95 = 95%), OR
//      b. the path length still ahead of the furthest monotonically-reached
//         point is <= xy_goal_tolerance ("driven to within the goal
//         tolerance of the END").
//   2. robot is within xy_goal_tolerance of the goal pose AND yaw is
//      within yaw_goal_tolerance (matches SimpleGoalChecker semantics
//      for the final-pose check)
//
// Why 1b: FTC parks up to max_goal_distance_error (0.50 m, the floor of
// xy_goal_tolerance) short of the last pose and then emits zero velocity. On a
// long path that is < 5 % of the poses, so 1a passes; on a 0.6 m sub-path it is
// most of the path, 1a never passes and controller_server's progress checker
// aborts the goal 30 s later (field 2026-09-21: 2 of 6 sub-paths). 1b accepts
// exactly what 2 already accepts at the end of ANY path, measured along the
// path so it cannot be met by a robot that is merely NEAR the end — at the
// start of a looped path whose end is near its start, the whole path is still
// ahead. A path whose total length is itself <= xy_goal_tolerance lies
// entirely inside the goal tolerance and completes on proximity, as the
// short_path_poses paths already do.
//
// The plugin subscribes to the FTC controller's republished
// `<plugin_name>/global_plan` topic so it always has the latest path
// for index-tracking. Resets the max-reached index on a new path,
// detected by pose-count change OR the front pose moving more than 2 m.
// header.stamp is intentionally ignored — it is unreliable when
// controller_server forwards a stale plan and would defeat the
// republish-tolerance that keeps the index monotonic across per-tick
// republishes.

#ifndef MOWGLI_NAV2_PLUGINS__PATH_PROGRESS_GOAL_CHECKER_HPP_
#define MOWGLI_NAV2_PLUGINS__PATH_PROGRESS_GOAL_CHECKER_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mowgli_interfaces/coverage_path_invariants.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace mowgli_nav2_plugins
{

/// Longest path still ahead that the progress_threshold pose-ratio rule may
/// forgive [m]. It covers a sub-path that ends on a turn-around arc bending back
/// inside the xy tolerance; beyond it only the end-approach rule (remaining path
/// <= xy_goal_tolerance) completes the goal. Field 2026-09-22: without the bound,
/// a long sub-path completed at 97 % of its poses with 4.9 m still to mow.
constexpr double kRatioRuleMaxRemainingM = 1.0;

class PathProgressGoalChecker : public nav2_core::GoalChecker
{
public:
  PathProgressGoalChecker() = default;
  ~PathProgressGoalChecker() override = default;

 /* void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent,
                  const std::string& plugin_name,
                  const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void reset() override;

  bool isGoalReached(const geometry_msgs::msg::Pose& query_pose,
                     const geometry_msgs::msg::Pose& goal_pose,
                     const geometry_msgs::msg::Twist& velocity,
                     const nav_msgs::msg::Path& transformed_global_plan) override;

  bool isGoalXYReached(const geometry_msgs::msg::Pose& query_pose,
                       const geometry_msgs::msg::Pose& goal_pose,
                       const geometry_msgs::msg::Twist& velocity,
                       const nav_msgs::msg::Path& transformed_global_plan) override;

  bool getTolerances(geometry_msgs::msg::Pose& pose_tolerance,
                     geometry_msgs::msg::Twist& vel_tolerance) override;*/

void initialize(
    const nav2::LifecycleNode::WeakPtr& parent,
    const std::string& plugin_name,
    const std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

     void reset() override;

bool isGoalReached(
    const geometry_msgs::msg::Pose& query_pose,
    const geometry_msgs::msg::Pose& goal_pose,
    const geometry_msgs::msg::Twist& velocity,
    const nav_msgs::msg::Path& transformed_global_plan) override;

bool getTolerances(
    geometry_msgs::msg::Pose& pose_tolerance,
    geometry_msgs::msg::Twist& vel_tolerance,
    double& path_length_tolerance) override;

bool isGoalXYReached(
    const geometry_msgs::msg::Pose& query_pose,
    const geometry_msgs::msg::Pose& goal_pose,
    const geometry_msgs::msg::Twist& velocity,
    const nav_msgs::msg::Path& transformed_global_plan) override;

private:
  friend class PathProgressGoalCheckerTest;
  friend class PathProgressEndApproachTest;
  void onPath(nav_msgs::msg::Path::SharedPtr msg);
  // Path length from the furthest monotonically-reached point to the last pose.
  double remainingPathLength(const geometry_msgs::msg::Point& robot) const;

  rclcpp::Logger logger_{rclcpp::get_logger("path_progress_goal_checker")};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  std::shared_ptr<rclcpp::Clock> clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::string query_frame_;
  std::string path_frame_;

  // Parameters
  double progress_threshold_{0.95};
  double xy_goal_tolerance_{0.20};
  double yaw_goal_tolerance_{0.30};
  std::string plan_topic_{};
  // Per-swath DISCONTINUOUS coverage feeds short paths (a mow swath, or a tiny
  // turn-connector between swaths). On a path this short the monotonic
  // 95%-progress gate is unreliable — a 3-pose connector never registers enough
  // index advance and the goal hangs, stalling the whole swath sequence. For any
  // path with <= short_path_poses_ poses, fall back to SimpleGoalChecker
  // semantics (fire on xy+yaw proximity to the goal pose), same as the n<=1
  // degenerate guard. Long coverage paths keep the progress gate (the reason
  // this plugin exists — see header). 0 disables (only n<=1 uses proximity).
  size_t short_path_poses_{mowgli_interfaces::kCoverageShortPathPoses};
  // Bound on the forward search window in isGoalReached. Prevents
  // boustrophedon paths from letting max_reached_index_ kangaroo past
  // a loop-back point. Tuned at 10 poses (≥10× the per-call physical
  // bound at typical chassis speeds) — see the cpp for the calculation.
  size_t max_idx_advance_per_call_{10};

  // State guarded by mutex_ (controller_server may call isGoalReached
  // from one thread while the topic callback fires on another).
  std::mutex mutex_;
  std::vector<geometry_msgs::msg::PoseStamped> path_poses_;
  // Arc length from the first pose to each pose of path_poses_ (same size,
  // element 0 = 0). Rebuilt with path_poses_ in onPath().
  std::vector<double> path_arc_m_;
  size_t max_reached_index_{0};
  // An artificial search boundary that remains nearest may be reached after a
  // localization correction or before the first meaningful query. Keep the
  // first local path coordinate there so small subsequent forward samples can
  // accumulate enough evidence to release the bounded window.
  std::optional<size_t> pending_progress_boundary_;
  std::optional<double> pending_progress_boundary_origin_offset_m_;
  std::optional<double> pending_progress_boundary_high_water_offset_m_;
  // Accumulate signed displacement only when the query follows an eligible
  // local path tangent, so rejected lateral motion cannot become evidence.
  double pending_progress_boundary_origin_tangent_x_{0.0};
  double pending_progress_boundary_origin_tangent_y_{0.0};
  double pending_progress_boundary_forward_motion_m_{0.0};
  double pending_progress_boundary_radius_m_{0.0};
  double pending_progress_boundary_minimum_motion_m_{0.0};
  // A controller may ask isGoalReached repeatedly without moving. Do not let
  // those callback ticks consume the bounded forward-search window as fake
  // path progress.
  std::optional<geometry_msgs::msg::Point> last_progress_query_;
  static constexpr double kMinProgressQueryMotionM = 0.005;
  // Detect a fresh path so we can reset the max-reached index. Use the
  // pose count + first-pose XY as a cheap fingerprint (header.stamp is
  // unreliable when controller_server forwards a stale plan).
  size_t last_path_size_{0};
  double last_path_first_x_{0.0};
  double last_path_first_y_{0.0};

  // Watchdog: time-of-first isGoalReached call when path_poses_ is
  // still empty. If FTC's global_plan never publishes (DDS race,
  // plugin name mismatch, transient hiccup), the goal-checker would
  // otherwise never fire and the action would only abort on
  // controller goal_timeout (10 s). After fallback_timeout_s_ of
  // empty-path isGoalReached calls we drop to SimpleGoalChecker
  // semantics: assert as soon as the robot is within xy/yaw
  // tolerance of the goal pose. Reset on reset() and on any path
  // arrival.
  std::optional<rclcpp::Time> empty_path_first_call_;
  double fallback_timeout_s_{5.0};
};

}  // namespace mowgli_nav2_plugins

#endif  // MOWGLI_NAV2_PLUGINS__PATH_PROGRESS_GOAL_CHECKER_HPP_
