// Copyright 2026 Mowgli Project
// SPDX-License-Identifier: GPL-3.0-or-later
//
// FusionGraphNode — input callbacks: wheel/imu/gnss. (The node implementation is split across
// several translation units to keep each file within the project's 600-line budget; all share
// fusion_graph_node.hpp + fusion_graph_node_util.hpp.)

#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/exceptions.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "fusion_graph/dock_gps_consistency.hpp"
#include "fusion_graph/dr_slip_veto.hpp"
#include "fusion_graph/fusion_graph_node.hpp"
#include "fusion_graph/fusion_graph_node_util.hpp"
#include "fusion_graph/gps_stuck_gate.hpp"
#include "fusion_graph/rtk_wrongfix_gate.hpp"

namespace fusion_graph
{
 void FusionGraphNode::OnWheelOdom(nav_msgs::msg::Odometry::ConstSharedPtr msg)
{
  ObserveMotionClockEpoch();
  if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000u ||
      !std::isfinite(msg->twist.twist.linear.x) || !std::isfinite(msg->twist.twist.linear.y) ||
      !std::isfinite(msg->twist.twist.angular.z))
    return;
  const rclcpp::Time stamp(msg->header.stamp);
  if (last_wheel_stamp_ && stamp <= *last_wheel_stamp_)
    return;
  {
    std::lock_guard<std::mutex> lock(tf_state_mu_);
    const auto now_ns = this->now().nanoseconds();
    motion_support_.Accept(true,
                           stamp.nanoseconds(),
                           now_ns,
                           motion_clock_epoch_.load(std::memory_order_acquire));
    MotionPublicationAllowedLocked(now_ns, now_ns);
  }
  // Latest forward velocity for the local-frame DR integration in OnImu.
  // twist.linear.y is non-holonomically locked to 0 by hardware_bridge
  // (tight vy covariance) — we mirror that by only integrating vx.
    const double now_s = stamp.seconds();
  const double vx = msg->twist.twist.linear.x;
  const double wz = msg->twist.twist.angular.z;

 
  wheel_vx_ = msg->twist.twist.linear.x;
  //  if (fabs(wheel_vx_)>1E-80) //Renaud
   //         wheel_vx_ =0;
 wheel_wz_ = msg->twist.twist.angular.z;
  // if (fabs(wheel_wz_)>1E-80) //Renaud
    //        wheel_wz_ =0;
  if (last_wheel_stamp_)
  {
    double dt = (stamp - *last_wheel_stamp_).seconds();
    if (dt > 0.0 && dt < kMotionIntegrationGapS)
    {
      graph_->AddWheelTwist(msg->twist.twist.linear.x,
                            msg->twist.twist.linear.y,
                            msg->twist.twist.angular.z,
                            dt);
      // Track wheel-derived distance since the last GPS fix for the
      // RTK wrong-fix sanity gate in OnGnss. Speed-magnitude × dt is
      // the right scalar — direction doesn't matter for the threshold
      // test, only how far the chassis travelled.
      const double speed = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
      wheel_dist_since_last_gps_m_ += speed * dt;
      // Parallel accumulator for the stuck-receiver gate (mowglinext#694) —
      // see gps_stuck_gate.hpp. Independent of wheel_dist_since_last_gps_m_
      // above: that one resets on every fix (accept or reject); this one
      // resets only when the reported GPS VALUE actually changes.
      wheel_dist_since_gps_value_changed_m_ += speed * dt;
    }
  }
  last_wheel_stamp_ = stamp;
}

void FusionGraphNode::OnImu(sensor_msgs::msg::Imu::ConstSharedPtr msg)
{
  ObserveMotionClockEpoch();
  if (msg->header.stamp.sec < 0 || msg->header.stamp.nanosec >= 1000000000u ||
      !std::isfinite(msg->angular_velocity.z))
    return;
  const rclcpp::Time stamp(msg->header.stamp);
  if (last_imu_stamp_ && stamp == *last_imu_stamp_)
    return;
  if (last_imu_stamp_)
  {
    double dt = (stamp - *last_imu_stamp_).seconds();
    if (dt > 0.0 && dt < kMotionIntegrationGapS)
    {
      graph_->AddGyroDelta(msg->angular_velocity.z, dt);
      // Local-frame dead reckoning. Yaw integrates the bias-corrected
      // gyro_z (hardware_bridge subtracts the dock-time IMU bias);
      // position uses the latest wheel vx with the just-updated yaw.
      // Sub-cm/sub-° accuracy per IMU sample at typical 91 Hz / 0.5 m/s.
      //const Renaud 
      double gz = msg->angular_velocity.z;
      // Slip veto (see header): if the wheels claim a yaw rate the
      // gyro doesn't see, the chassis is being skated, not driven —
      // its forward velocity is phantom. Drop the traenedisnslation for
      // this sample; yaw still integrates from the gyro, which is the
      // honest source during a slipping pivot. Without this the odom
      // frame accumulates the fictitious forward motion unbounded.
 if (!std::isfinite(gz) || !std::isfinite(dt) || dt <= 0.0)//Renaud
    return;
         const bool dr_slip =
          DrSlipVetoed(wheel_wz_, gz, dr_slip_wheel_min_rad_per_s_, dr_slip_gyro_max_rad_per_s_);
          const double vx_eff = dr_slip ? 0.0 : wheel_vx_;
      {
  //  if (fabs(wheel_vx_)>1E-80) //Renaud
  //          wheel_vx_ =0;

        // tf_state_mu_: dr_* is read concurrently by TfBroadcastLoop.
        std::lock_guard<std::mutex> lock(tf_state_mu_);
        dr_yaw_ += gz * dt;
        dr_x_ += vx_eff * std::cos(dr_yaw_) * dt;
        dr_y_ += vx_eff * std::sin(dr_yaw_) * dt;
        if (!std::isfinite(dr_yaw_) || !std::isfinite(dr_x_) || !std::isfinite(dr_y_))//Renaud
{
    dr_x_ = 0.0;
    dr_y_ = 0.0;
    dr_yaw_ = 0.0;
    return;
}
        // Cache the velocities that produced this step so the TF broadcast can
        // honestly forward-propagate the pose by tf_publish_lead_s_.
        dr_last_gz_ = gz;
        dr_last_vx_eff_ = vx_eff;
      }
      // Accumulate |Δθ| since the last accepted GPS for the wrong-fix
      // gate. A stationary pivot sweeps the GPS antenna by lever_arm
      // × Δθ in the map frame; without this term the gate sees a
      // pure-sweep jump as if it were a phantom translation and
      // rejects every legitimate fix.
      abs_dtheta_since_last_gps_rad_ += std::abs(gz) * dt;
      // Parallel accumulator for the stuck-receiver gate's stand-down check
      // — see fusion_graph_node.hpp for why this one resets every GPS
      // message (bounded) while the gate's distance accumulator does not.
      abs_dtheta_since_last_gps_sample_rad_ += std::abs(gz) * dt;
    }
  }
  
  if (last_imu_stamp_ && stamp <= *last_imu_stamp_)
    ResetLidarTiming();
  const auto odom =
      lidar_anchor_odom_.Advance(Sophus::SE2d(dr_yaw_, Eigen::Vector2d(dr_x_, dr_y_)));
  lidar_scan_history_.Push(stamp.seconds(),
                           gtsam::Pose2(odom.translation().x(),
                                        odom.translation().y(),
                                        odom.so2().log()));
  last_imu_stamp_ = stamp;
  // Feed the high-rate extrapolator (item #15) too. Safe even when
  // fast_pose_timer_ is null — the extrapolator is just a value
  // cache.
  pose_extrap_.OnImuGyro(stamp.seconds(), msg->angular_velocity.z);
}

double last_mx_ = std::numeric_limits<double>::quiet_NaN();
double last_my_ = std::numeric_limits<double>::quiet_NaN(); 
rclcpp::Time DerT  =rclcpp::Time(0,0,RCL_ROS_TIME);
void FusionGraphNode::OnGnss(sensor_msgs::msg::NavSatFix::ConstSharedPtr msg)
{
 /* sensor_msgs::msg::NavSatFix msgBuf  ;
  sensor_msgs::msg::NavSatFix * msg = &msgBuf ;
  msgBuf= *msg1;
  int Status = msg->status.status;
 if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
 {
 msg->status.status  = sensor_msgs::msg::NavSatStatus::STATUS_FIX; //#Renaud

 rtk_autoload_override_done_ = true;
 }*/
  
  if (msg->status.status < sensor_msgs::msg::NavSatStatus::STATUS_FIX)
    return;
if ((!std::isfinite(msg->latitude)) ||  (!std::isfinite(msg->longitude)))
  {
    RCLCPP_WARN(get_logger(),
                "fusion_graph: GPS fix with non-finite coordinates "
                "(lat=%.9f, lon=%.9f) — sample dropped",
                msg->latitude,
                msg->longitude);
    return;
  } 
if (((msg->latitude-10)<1E-2) &&  ((msg->longitude-10)<1E-2))
  {
    RCLCPP_WARN(get_logger(),
                "fusion_graph: GPS fix forcé  "
                "(lat=%.9f, lon=%.9f) — sample dropped",
                msg->latitude,
                msg->longitude);
    return;
  }

  // The pinned Universal GNSS adapter stamps NavSatFix with the local receiver
  // acceptance/receipt time and preservewebotss that same stamp for timer-driven
  // republications. It is therefore the strongest identity available on
  // /gps/fix itself: compare provenance, never coordinates or callback time.
  //
  // sequence=0 deliberately selects the tracker's receipt-only compatibility
  // mode. The stronger position_observation_sequence now crosses /gps/status
  // for consumers that subscribe to the typed contract, but associating two
  // independently delivered topics here would reintroduce the asynchronous
  // pairing defect deferred to MGNSS-002.
  const rclcpp::Time ros_now = this->now();
  const rclcpp::Time receipt_stamp(msg->header.stamp, get_clock()->get_clock_type());
  const auto steady_now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::steady_clock::now().time_since_epoch())
                                 .count();
  const auto observation_update = gnss_observation_tracker_.Observe(0,
                                                                    receipt_stamp.nanoseconds(),
                                                                    ros_now.nanoseconds(),
                                                                    steady_now_ns);
  using mowgli_interfaces::gnss_observation_freshness::ObservationUpdate;
  if (observation_update == ObservationUpdate::kRosTimeDiscontinuity)
  {
    graph_->InvalidateGnssSupport();
    SynchronizeSupportEpoch();
    last_rtk_fixed_stamp_.reset();
    last_usable_gnss_stamp_.reset();
    last_gps_map_xy_.reset();
    last_gps_sigma_m_.reset();
    ResetRtkWrongFixAccumulators(wheel_dist_since_last_gps_m_, abs_dtheta_since_last_gps_rad_);
    RCLCPP_WARN(get_logger(), "fusion_graph: ROS time moved backward; GNSS evidence epoch reset");
    return;
  }
  if (observation_update != ObservationUpdate::kNewObservation &&
      observation_update != ObservationUpdate::kSourceRestart)
  {
    if (observation_update == ObservationUpdate::kInvalidProvenance)
    {
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           5000,
                           "fusion_graph: GNSS receipt stamp is zero/future; sample dropped");
    }
    return;
  }

  // Stuck-gate stand-down input: rotation since the PREVIOUS GNSS observation.
  // Captured and reset here, before any gate below can return, so it resets on
  // every new observation whatever its verdict (see fusion_graph_node.hpp —
  // it must answer "are we turning right now").
  const double abs_dtheta_since_prev_sample_rad = abs_dtheta_since_last_gps_sample_rad_;
  abs_dtheta_since_last_gps_sample_rad_ = 0.0;

  // First valid fix gates the dock-arrival pose seed below. Without
  // this, a robot that boots already docked could anchor on the dock
  // before GPS is ready and walk the graph over once GPS arrives.
  gps_seen_once_ = true;
  if (datum_lat_ == 0.0 && datum_lon_ == 0.0)
  {
    // Self-seed datum from first valid fix. Not ideal — operator should
    // set datum in mowgli_robot.yaml — but keeps the node from refusing
    // to start during sim/dev.
    datum_lat_ = msg->latitude;
    datum_lon_ = msg->longitude;
    datum_cos_lat_ = std::cos(datum_lat_ * M_PI / 180.0);
    RCLCPP_WARN(get_logger(),
                "fusion_graph: datum self-seeded from first fix "
                "(%.9f, %.9f) — set datum_lat/lon explicitly",
                datum_lat_,
                datum_lon_);
  }

  double mx, my;
  LatLonToMap(msg->latitude, msg->longitude, mx, my);
if ((std::isfinite(mx))&&(std::isfinite(my))&&(std::isfinite(msg->latitude)) && (std::isfinite(msg->longitude)))
  {
    if ((std::isfinite(last_mx_)))
    {
      if ((fabs(wheel_vx_)<1E-2)&& (fabs(wheel_wz_)<1E-2))
    {
      double  dist = (last_mx_ - mx) * (last_mx_ - mx) + (last_my_ - my) * (last_my_ - my)  ;
      dist = sqrt(dist);
      if (dist > 0.01)
      {
        RCLCPP_WARN(get_logger(),
                    "fusion_graph: GPS jump %.3f m while stationary — sample dropped x %.2f  %.2f y %.2f  %.2f vit x %.2f  wz %.2f",
                    dist,
                    mx,last_mx_,
                    my,last_my_,wheel_vx_,wheel_wz_ );
      }
    }

    if ((ros_now.seconds() - DerT.seconds()) > 4.0)
    {
      RCLCPP_WARN(get_logger(),
                   "fusion_graph: Plus d'1 seconde vx =%.4f vy =%.4f → map (%.3f, %.3f)",
                   wheel_vx_,
                   wheel_wz_,
                   mx,
                   my);
    
    }
       DerT = ros_now;
   
  }
    last_mx_ = mx;
    last_my_ = my;
  }
  else
  {
    RCLCPP_WARN(get_logger(),
                "fusion_graph: Donnée infinie x %.2f  %.2f y %.2f  %.2f ",
                mx, my,msg->latitude,msg->longitude);
                last_my_=0;
  }
 

 if ((std::isfinite(last_mx_)) && (fabs(wheel_vx_)<1E-2)&& (fabs(wheel_wz_)<1E-2))
  {
    double  dist = (last_mx_ - mx) * (last_mx_ - mx) + (last_my_ - my) * (last_my_ - my)  ;
    dist = sqrt(dist);
    if (dist > 0.01)
    {
      RCLCPP_WARN(get_logger(),
                  "fusion_graph: GPS jump %.3f m while stationary — sample dropped x %.2f  %.2f y %.2f  %.2f vit x %.2f  wz %.2f",
                  dist,
                  mx,last_mx_,
                  my,last_my_,wheel_vx_,wheel_wz_ );

    }
  }
  last_mx_ = mx;
  last_my_ = my;
  // Payload-value change tracking for the stuck-receiver gate further below
  // (mowglinext#694 — see gps_stuck_gate.hpp). Runs here, unconditionally,
  // for every sample that reached this point — i.e. since the reported GPS
  // VALUE last changed — so the distance accumulator stays correct even
  // though the wrong-fix/sigma/docking gates below can each return before
  // reaching the stuck check itself. NaN-initialized last_gps_lat_/lon_
  // always count the first real fix as a change. Only the DISTANCE
  // accumulator resets here — the rotation stand-down accumulator resets
  // unconditionally further down (every message, not just on a value
  // change); see fusion_graph_node.hpp for why the two differ.
  if (GpsValueChanged(msg->latitude, msg->longitude, last_gps_lat_, last_gps_lon_))
  {
    wheel_dist_since_gps_value_changed_m_ = 0.0;
  }
  last_gps_lat_ = msg->latitude;
  last_gps_lon_ = msg->longitude;

  // Payload-value change tracking for the stuck-receiver gate further below
  // (mowglinext#694 — see gps_stuck_gate.hpp). Runs here, unconditionally,
  // for every sample that reached this point — i.e. since the reported GPS
  // VALUE last changed — so the distance accumulator stays correct even
  // though the wrong-fix/sigma/docking gates below can each return before
  // reaching the stuck check itself. NaN-initialized last_gps_lat_/lon_
  // always count the first real fix as a change. Only the DISTANCE
  // accumulator resets here — the rotation stand-down accumulator was reset
  // at the top for every new observation (not just on a value change); see
  // fusion_graph_node.hpp for why the two differ.
  if (GpsValueChanged(msg->latitude, msg->longitude, last_gps_lat_, last_gps_lon_))
  {
    const double jump = std::hypot(mx - (*last_gps_map_xy_).x(), my - (*last_gps_map_xy_).y());
    // Motion-consistent gate: the GPS step must be explainable by how far the
    // chassis ACTUALLY travelled since the last fix (wheel arc + lever-arm
    // sweep from in-place rotation) plus a fixed slack budget. The motion-
    // consistent gate compares the jump against actual wheel travel at any
    // speed and reduces to the old fixed budget when stationary (wheel_dist≈0).
    // rtk_wrongfix_max_jump_m is the slack on top of travel — size it to a
    // few × the raw GNSS jitter σ. See rtk_wrongfix_gate.hpp for the pure
    // decision function + unit tests (test_rtk_wrongfix_gate.cpp).
    if (GpsJumpImplausible(jump,
                           rtk_wrongfix_max_jump_m_,
                           lever_arm_radius_m_,
                           abs_dtheta_since_last_gps_rad_,
                           wheel_dist_since_last_gps_m_))
    {
      graph_->RecordGpsRejectWrongFix();
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           2000,
                           "fusion_graph: RTK wrong-fix? jump=%.3f m, wheel=%.3f m, "
                           "sweep_budget=%.3f m — sample dropped mx %.2f my %.2f jump %.2f",
                           jump,
                           wheel_dist_since_last_gps_m_,
                           lever_arm_radius_m_ * abs_dtheta_since_last_gps_rad_,mx,my,jump);
      // Reset accumulators + cache so a repeated wrong-fix doesn't
      // permanently lock us out — once two consecutive samples agree,
      // last_gps_map_xy_ updates and we resume normal flow. See
      // rtk_wrongfix_gate.hpp's header comment: this reset MUST happen on
      // reject as well as accept, or the gate becomes the reverted
      // GnssMobileGate's reject-forever failure mode.
      last_gps_map_xy_ = gtsam::Vector2(mx, my);
      ResetRtkWrongFixAccumulators(wheel_dist_since_last_gps_m_, abs_dtheta_since_last_gps_rad_);
      return;
    }
  }
  last_gps_lat_ = msg->latitude;
  last_gps_lon_ = msg->longitude;

  // covariance[0] is variance of east; take sqrt for sigma. Use the
  // diagonal mean for a single sigma_xy (factor model is isotropic).
  const double var_x = msg->position_covariance[0];
  const double var_y = msg->position_covariance[4];
  const double receiver_sigma = std::sqrt(0.5 * (var_x + var_y));
  double sigma = receiver_sigma;
  // Both precision rejects run BEFORE the wrong-fix gate below, so a fix with no
  // trustworthy accuracy never becomes that gate's reference position (it used
  // to, and the good fix after it then looked like a jump and was dropped).
  // They leave the gate's reference and accumulators untouched: the next valid
  // fix is compared with the last valid one against the travel since then.
  //
  // SAFETY: a fix with UNKNOWN covariance, or a zero/non-finite reported σ, has
  // NO trustworthy accuracy. The old code set σ=-1.0 here as a "floor" sentinel,
  // but graph_manager then clamps σ UP to gps_sigma_floor (3 mm) — so a fix with
  // no known accuracy (e.g. a standalone/SBAS position when the driver leaves
  // covariance UNKNOWN) was fused as a GnssLeverArmFactor at RTK-Fixed precision,
  // yanking map→odom by metres toward a garbage position (the next good fix then
  // looks like a jump and the wrong-fix gate drops it, locking GPS out). Reject
  // such fixes outright — wheel/gyro/COG keep localising — instead of trusting
  // them. (navsat_to_absolute_pose_node guards covariance_type the same way, but
  // it no longer feeds the localizer.)
  if (msg->position_covariance_type == sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN ||
      !std::isfinite(sigma) || sigma <= 0.0)
  {
    graph_->RecordGpsRejectWrongFix();
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         5000,
                         "fusion_graph: GPS fix with unknown/zero covariance "
                         "(cov_type=%u, var_x=%.4g, var_y=%.4g) — rejected (would "
                         "otherwise be trusted as 3 mm RTK precision)",
                         msg->position_covariance_type,
                         var_x,
                         var_y);
    return;
  }
  if (gps_sigma_speed_coeff_ > 0.0)
  {
    // Inflate the GPS σ with chassis speed. The receiver covariance reports
    // the instantaneous fix precision but ignores motion-induced position
    // error: GPS measurement latency × velocity, plus lever-arm sweep while
    // moving, both displace the reported antenna position from where the robot
    // actually is at fuse time. σ_eff = sqrt(σ_msg² + (coeff·v)²); coeff has
    // units of seconds (≈ effective GPS latency). 0 disables (raw receiver σ).
    const double v = std::abs(wheel_vx_);
    const double speed_term = gps_sigma_speed_coeff_ * v;
    sigma = std::sqrt(sigma * sigma + speed_term * speed_term);
  }
  // SAFETY: max-σ reject. A fix this imprecise is a garbage / standalone
  // position; fusing it (even at its honest large σ) is not worth the risk of a
  // wrong-fix step. Disabled at 0 (default) so genuine RTK-Float — which the
  // multi-minute ride-through depends on — is never rejected; operators size it
  // generously above their worst Float σ when they want the extra guard.
  if (gps_max_sigma_reject_m_ > 0.0 && sigma > gps_max_sigma_reject_m_)
  {
    graph_->RecordGpsRejectWrongFix();
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         5000,
                         "fusion_graph: GPS σ=%.3f m > reject threshold %.3f m — "
                         "sample dropped",
                         sigma,
                         gps_max_sigma_reject_m_);
    return;
  }

  // RTK wrong-fix detection — fires before any QueueGnss so a bad
  // sample never reaches iSAM2. F9P can re-solve the carrier-phase
  // ambiguity on a different integer set after a brief signal drop
  // (vegetation, multipath spike) and the new solution jumps by
  // 3-10 cm while still reporting status=GBAS_FIX with sub-cm
  // covariance. If the wheel says we didn't move, the jump is not
  // real motion — drop the sample.
  if (last_gps_map_xy_)
  {
    const double jump = std::hypot(mx - (*last_gps_map_xy_).x(), my - (*last_gps_map_xy_).y());
    // Motion-consistent gate: the GPS step must be explainable by how far the
    // chassis ACTUALLY travelled since the last fix (wheel arc + lever-arm
    // sweep from in-place rotation) plus a fixed slack budget. The motion-
    // consistent gate compares the jump against actual wheel travel at any
    // speed and reduces to the old fixed budget when stationary (wheel_dist≈0).
    // rtk_wrongfix_max_jump_m is the slack on top of travel — size it to a
    // few × the raw GNSS jitter σ. See rtk_wrongfix_gate.hpp for the pure
    // decision function + unit tests (test_rtk_wrongfix_gate.cpp).
    // The slack grows with the reported σ of the two fixes compared, so RTK
    // Float jitter on a parked robot is not read as a wrong-fix
    // (WrongFixSlackM; unchanged under RTK-Fixed).
    const double slack_m = WrongFixSlackM(rtk_wrongfix_max_jump_m_,
                                          rtk_wrongfix_sigma_k_,
                                          last_gps_sigma_m_.value_or(receiver_sigma),
                                          receiver_sigma);
    if (GpsJumpImplausible(jump,
                           slack_m,
                           lever_arm_radius_m_,
                           abs_dtheta_since_last_gps_rad_,
                           wheel_dist_since_last_gps_m_))
    {
      graph_->RecordGpsRejectWrongFix();
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           2000,
                           "fusion_graph: RTK wrong-fix? jump=%.3f m, wheel=%.3f m, "
                           "sweep_budget=%.3f m, slack=%.3f m — sample dropped",
                           jump,
                           wheel_dist_since_last_gps_m_,
                           lever_arm_radius_m_ * abs_dtheta_since_last_gps_rad_,
                           slack_m);
      // Reset accumulators + cache so a repeated wrong-fix doesn't
      // permanently lock us out — once two consecutive samples agree,
      // last_gps_map_xy_ updates and we resume normal flow. See
      // rtk_wrongfix_gate.hpp's header comment: this reset MUST happen on
      // reject as well as accept, or the gate becomes the reverted
      // GnssMobileGate's reject-forever failure mode.
      last_gps_map_xy_ = gtsam::Vector2(mx, my);
      last_gps_sigma_m_ = receiver_sigma;
      ResetRtkWrongFixAccumulators(wheel_dist_since_last_gps_m_, abs_dtheta_since_last_gps_rad_);
      return;
    }
  }
  last_gps_map_xy_ = gtsam::Vector2(mx, my);
  last_gps_sigma_m_ = receiver_sigma;
  ResetRtkWrongFixAccumulators(wheel_dist_since_last_gps_m_, abs_dtheta_since_last_gps_rad_);

  // Robust noise model on GPS — applied unconditionally now (was
  // RTK-Float only). Field measurement 2026-05-17 (gps_stability.py,
  // 10 min stationary on RTK-Fixed 100 %) showed even Fixed solutions
  // carry σ ≈ 8-12 mm of multipath/constellation noise and the
  // occasional ~3 cm wrong-fix outlier — well above the 3 mm σ_floor.
  // Huber at k=1.345 σ keeps Gaussian inliers fully efficient and
  // smoothly downweights the rare wrong-fix outlier even if the
  // pre-graph gate above doesn't catch it (e.g. first sample of a
  // session, or a slow drift that builds up to >5 cm without a
  // detectable wheel discrepancy).
  const bool rtk_fixed = msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;

  // Resolve the receipt provenance against the live graph window BEFORE any
  // current-RTK latch is committed below. This is the same lookup the factor
  // path performs further down (measurement_stamp is this same stamp); it is
  // hoisted here because the docking and on-dock branches return early, and an
  // observation too old to still have a live graph node must not refresh their
  // freshness latches either. Stateless per sample — it cannot latch GPS out.
  if (graph_->IsInitialized() && !graph_->FindNodeAtOrBefore(receipt_stamp.seconds()))
  {
    RCLCPP_WARN_THROTTLE(
        get_logger(),
        *get_clock(),
        5000,
        "fusion_graph: no live graph node at/before GNSS receipt time; sample dropped");
    return;
  }

  const auto commit_current_gnss_evidence = [this, rtk_fixed, receipt_stamp]()
  {
    // Receipt time, not callback time, is the freshness basis. Downstream gates
    // additionally reject negative age via IsReceiptFresh.
    last_usable_gnss_stamp_ = receipt_stamp;
    if (rtk_fixed)
    {
      last_rtk_fixed_stamp_ = receipt_stamp;
    }
  };
  // During the dock approach, hold position through the RTK fixed↔float
  // per-epoch flicker: drop non-Fixed epochs entirely so the dock controller's
  // target doesn't jump between cm-accurate Fixed and dm-noisy Float (the
  // flicker, not the controller, was the 2026-06-10 divergence trigger). Fixed
  // epochs update the graph normally below; the is_charging suppression takes
  // over once docked.
  // ...but never starve a yet-uninitialized graph of its bootstrap GPS seed.
  if (gate_float_gps_during_docking_ && !rtk_fixed && DockingApproachActive() &&
      graph_->IsInitialized())
  {
    commit_current_gnss_evidence();
    return;
  }
  // Suppress GPS factors while the robot is on the dock.
  //
  // When `is_charging=true`, the operator-calibrated dock_pose (anchored
  // by SeedFromDockPose with σ≈10 cm) is the authoritative ground truth
  // on the robot's position. Even RTK-Fixed GPS only matches the dock
  // pose to 1-3 cm at best — and routinely shifts 5-30 cm across F9P
  // re-acquisitions on different ambiguity sets between sessions. Every
  // GnssLeverArmFactor (σ≈5 mm, ~7 Hz) accumulated while docked pulls
  // the trajectory toward the live GPS measurement and away from
  // dock_pose, so after a minute or two the EKF has walked off the
  // anchor by 10-30 cm.
  //
  // Robot on dock = stationary chassis with known position; we don't
  // need GPS to know where it is. Skipping QueueGnss preserves the
  // dock_pose anchor exactly. When the robot undocks, the next OnGnss
  // (now with is_charging=false) resumes injecting GPS factors and the
  // trajectory transitions back to GPS-tracking. seed_xy_ is also
  // skipped because TrySeedInitialPose should use dock_pose, not GPS,
  // to bootstrap if the graph somehow becomes uninitialised.
  if (last_is_charging_valid_ && last_is_charging_)
  {
    commit_current_gnss_evidence();
    // On the dock the dock_pose is authoritative ground truth — the dock does
    // not move. The previous approach injected a WEAK live-GPS factor here for
    // well-posedness, but a ~7 Hz stream of σ≈0.5 m factors at the live RTK
    // position (5-30 cm off dock_pose, and drifting yaw with nothing holding it)
    // out-votes the single one-shot dock prior and WALKS the docked pose off the
    // anchor over the charge dwell (field 2026-06-10: 11.5 cm + 53° walk, which
    // then made re-docking aim at the wrong target — the "never dock twice"
    // symptom). Instead, periodically re-assert a firm absolute anchor at the
    // FULL dock_pose (x, y, AND yaw). With no live GPS to drag it, the
    // accumulated dock priors keep iSAM2 well-posed AND pin the docked pose
    // exactly where the operator calibrated it, holding both position and yaw.
    // seed_xy_ is still NOT updated (TrySeedInitialPose bootstraps from dock_pose).
    //
    // Issue #512 — the prior is NOT unconditional. This sample has already
    // passed the wrong-fix / unknown-covariance / max-σ gates above, so it is
    // the most recent ACCEPTED fix; compare it, antenna-to-antenna, with where
    // dock_pose says the antenna is. A fresh RTK-Fixed sample with a small σ
    // that still lands metres away (2026-09-02: 1.88-2.45 m at "Fixed 14-20 mm"
    // for ~45 min after a receiver power cycle) is a confident contradiction
    // the 3 cm prior must not silently override: skip the prior for this node
    // and let the sample through to QueueGnss below instead. No fix / Float /
    // large σ — the terrace dock — keeps pinning exactly as before; see
    // dock_gps_consistency.hpp.
    const auto dock_antenna = DockAntennaMapXY(
        dock_pose_x_, dock_pose_y_, dock_pose_yaw_, lever_arm_x_m_, lever_arm_y_m_);
    dock_gps_disagreement_m_ = DockGpsDisagreementM(dock_antenna.x, dock_antenna.y, mx, my);
    const bool dock_prior_yields = DockPriorShouldYield(rtk_fixed,
                                                        sigma,
                                                        dock_gps_disagreement_m_,
                                                        dock_prior_max_gps_disagreement_m_,
                                                        dock_prior_max_gps_sigma_m_);
    if (graph_->IsInitialized())
    {
      if (auto snap = graph_->LatestSnapshot())
      {
        // Re-anchor each NEW node exactly once (nodes appear ~1/5 s while
        // stationary), so the prior count tracks the node count and stays
        // bounded by the sliding window rather than piling several priors onto
        // the same stationary node. A yielded node is marked the same way so
        // it is counted once and never gets the prior later in its lifetime.
        if (snap->node_index != last_dock_reanchor_node_)
        {
          if (dock_prior_yields)
          {
            ++dock_prior_yielded_;
            RCLCPP_ERROR_THROTTLE(get_logger(),
                                  *get_clock(),
                                  10000,
                                  "fusion_graph: dock prior vs RTK-Fixed GPS disagree by %.2f m "
                                  "(σ=%.3f m, threshold %.2f m) — skipping dock prior, GPS wins; "
                                  "check dock_pose / receiver",
                                  dock_gps_disagreement_m_,
                                  sigma,
                                  dock_prior_max_gps_disagreement_m_);
          }
          else
          {
            const gtsam::Pose2 dock(dock_pose_x_, dock_pose_y_, dock_pose_yaw_);
            graph_->ForceAnchor(snap->node_index,
                                dock,
                                dock_reanchor_sigma_xy_m_,
                                std::max(dock_pose_yaw_sigma_rad_, 0.035));
            SynchronizeSupportEpoch();
          }
          last_dock_reanchor_node_ = snap->node_index;
        }
      }
    }
    if (!dock_prior_yields || !graph_->IsInitialized())
    {
      TrySeedInitialPose();
      return;
    }
    // Yielding: fall through and fuse this sample like an off-dock fix.
  }
  else
  {
    dock_gps_disagreement_m_ = 0.0;
  }
  const bool docked_gps_override = last_is_charging_valid_ && last_is_charging_;

  // Payload-staleness backstops (mowglinext#694). gnss_observation_tracker_
  // above only rejects a REPUBLISHED sample (identical receipt stamp); it
  // cannot see a receiver whose receipt stamp keeps genuinely advancing while
  // the position it reports has stopped moving.
  //
  // Two independent checks, in order, because field data (two full sessions,
  // 2026-09-20) DISPROVED the assumption that the first one alone would
  // catch this: LocalizationMonitorNode's DEAD_RECKONING verdict was meant
  // to cover it (it pairs /gps/fix with /gps/status's typed
  // position_observation_sequence, a check deliberately not duplicated
  // inside this node — see the MGNSS-002 comment above), but in both
  // recorded sessions /gps/fix stayed bit-for-bit frozen at one lat/lon for
  // the ENTIRE session (49 s and 70 s) while the robot demonstrably moved,
  // and LocalizationMonitorNode never once reported DEAD_RECKONING —
  // apparently the receiver's own position_observation_sequence advances on
  // its internal acceptance cadence, not on the solved position actually
  // changing, so sequence-based pairing is blind to this specific failure.
  // Kept anyway (cheap, and catches genuine cached-republication cases);
  // the second check is what actually catches the observed bug.
  //
  // Placed AFTER the docking block on purpose: while genuinely docked (not
  // yielding), dock_pose is authoritative regardless of receiver health —
  // Invariant 6 — so that branch's periodic re-anchor must not be gated on
  // GPS trust it does not need. Both DO apply to the "yielding" docked case
  // just below (a confident RTK-Fixed sample overriding the dock prior),
  // where a stuck receiver must not be allowed to win that override.
  if (last_position_dead_reckoning_valid_ && last_position_dead_reckoning_)
  {
    graph_->RecordGpsRejectDeadReckoning();
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         5000,
                         "fusion_graph: LocalizationMonitorNode reports DEAD_RECKONING "
                         "(position payload stale under a live receipt stamp) — "
                         "GNSS sample withheld");
    return;
  }
  // Direct payload-value comparison — see gps_stuck_gate.hpp. Tracks how far
  // the chassis has travelled since msg->latitude/longitude last actually
  // differed from the previous sample; the distance accumulator is updated
  // unconditionally above (search "since the reported GPS VALUE last
  // changed") so it stays correct across every earlier return in this
  // function too. The rotation stand-down accumulator, by contrast, resets
  // right below regardless of this gate's verdict — see fusion_graph_node.hpp
  // for why: it must answer "are we turning right now", not "has there been
  // any turn since the receiver got stuck" (the latter is what silently
  // disabled this gate for the rest of a real drive in the field, 2026-09-21
  // — a single transit turn exceeded the stand-down budget within seconds
  // and it never got the chance to reset again while /gps/fix stayed stuck).
  const bool gps_stuck = GpsStuckImplausible(wheel_dist_since_gps_value_changed_m_,
                                             abs_dtheta_since_last_gps_sample_rad_,
                                             gps_stuck_min_wheel_dist_m_,
                                             gps_stuck_max_yaw_rad_);
  abs_dtheta_since_last_gps_sample_rad_ = 0.0;
  if (gps_stuck)
  {
    graph_->RecordGpsRejectStuckValue();
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         5000,
                         "fusion_graph: /gps/fix value unchanged for %.2f m of wheel travel "
                         "(receipt stamp still advancing) — sample dropped as stuck",
                         wheel_dist_since_gps_value_changed_m_);
    return;
  }
  // GNSS bridges preserve the receiver measurement epoch in header.stamp,
  // which may precede callback delivery by hundreds of milliseconds or more.
  // Resolve that epoch only after the quality/docking gates above so the
  // factor constrains the state that was actually observed instead of the
  // state at callback-delivery time.
  const rclcpp::Time measurement_stamp(msg->header.stamp, get_clock()->get_clock_type());
  std::optional<uint64_t> measurement_node;
  std::optional<gtsam::Vector2> antenna_in_node;
  if (graph_->IsInitialized() && measurement_stamp.nanoseconds() != 0)
  {
    constexpr double kFutureStampToleranceS = 0.5;
    const double future_offset_s = (measurement_stamp - this->now()).seconds();
    if (future_offset_s > kFutureStampToleranceS)
    {
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           5000,
                           "fusion_graph: GNSS stamp is %.3f s in the future; sample dropped",
                           future_offset_s);
      return;
    }
    measurement_node = graph_->FindNodeAtOrBefore(measurement_stamp.seconds());
    if (!measurement_node)
    {
      RCLCPP_WARN_THROTTLE(get_logger(),
                           *get_clock(),
                           5000,
                           "fusion_graph: no live graph node at/before GNSS epoch; sample dropped");
      return;
    }
    // Retime to the acquisition instant. The node is up to one node period
    // (more when stationary-throttled) before the fix; at mowing speed that is
    // ~1 cm of travel the factor used to attribute to the node itself. The
    // continuous odometry history (also used by the LiDAR anchor) gives the
    // node→acquisition displacement; the antenna at that instant, expressed in
    // the node's body frame, replaces the lever arm. No history match (just
    // re-seeded, stamp newer than the last IMU sample) = previous behaviour.
    if (const auto at = lidar_scan_history_.At(measurement_stamp.seconds(),
                                               this->now().seconds(),
                                               kGnssRetimeMaxAgeS);
        at && graph_->GetPose(at->index))
    {
      measurement_node = at->index;
      const gtsam::Point2 antenna =
          at->offset.transformFrom(gtsam::Point2(lever_arm_x_m_, lever_arm_y_m_));
      antenna_in_node = gtsam::Vector2(antenna.x(), antenna.y());
    }
  }
//#ifdef AvecQueueGnss
  if (!graph_->QueueGnss(mx, my, sigma, /*robust=*/true, measurement_node))
  {
    RCLCPP_WARN_THROTTLE(get_logger(),
                         *get_clock(),
                         5000,
                         "fusion_graph: GNSS epoch node left the live graph; sample dropped");
    return;
  }

  //#endif
  commit_current_gnss_evidence();
  // Latch whether the most recent seed came from RTK-Fixed so the next
  // graph initialization can use a tight prior matching that quality.
  // Stale once seeded but TrySeedInitialPose only fires once per
  // (re)initialization, so the freshness window is the same as the
  // seed itself. NOT latched on the docked #512 override path: on the dock
  // a (re)initialization must still bootstrap from dock_pose, not GPS.
  if (!docked_gps_override)
  {
    seed_xy_ = gtsam::Vector2(mx, my);
    seed_xy_rtk_fixed_ = rtk_fixed;
    if (!((std::isfinite(mx))&&(std::isfinite(my))&&(std::isfinite(msg->latitude)) && (std::isfinite(msg->longitude))))
    {
      RCLCPP_WARN(get_logger(),
                  "fusion_graph: Invalid GPS data — sample dropped");
      return;
    }
    else
    {
     }


  }

  // RTK-Fixed override of an autoloaded init: the persisted graph's last
  // node is almost always the dock (auto-save fires on dock arrival), so
  // booting away from the dock leaves IsInitialized()=true at the wrong
  // pose and TrySeedInitialPose() short-circuits — GPS observations then
  // fight the dock prior for many seconds before the trajectory walks
  // over. RTK-Fixed is sub-cm and trustworthy: re-anchor the latest
  // loaded node at the GPS pose with a tight prior. One-shot per boot.
  //
  // BUT — if the robot is physically on the dock at boot (is_charging),
  // SeedFromDockPose owns the anchor — it's the operator-calibrated
  // ground truth on the robot's position, independent of how the F9P's
  // RTK integer ambiguities happened to land this session. The tight
  // RTK override (σ=5mm) would dominate the looser dock seed
  // (σ=10cm) and pull the trajectory to the live GPS, defeating the
  // whole point of having a persisted dock_pose. So:
  //   * If /hardware_bridge/status hasn't been seen yet
  //     (!last_is_charging_valid_) — defer; the next /gps/fix tick
  //     will re-check once we know whether we're docked.
  //   * If docked, suppress this override entirely (latch one-shot
  //     done) and let SeedFromDockPose anchor the graph.
  //   * Otherwise (off-dock, status valid) proceed as before.
  if (rtk_fixed && autoload_succeeded_ && !rtk_autoload_override_done_ && graph_->IsInitialized() &&
      last_is_charging_valid_ && !last_is_charging_)
  {
    auto snap = graph_->LatestSnapshot();
    if (snap)
    {
      // Use the freshest yaw seed if we have one (COG/mag have already
      // populated seed_yaw_ if they're alive); otherwise keep the
      // autoloaded yaw — it's better than nothing and the next COG
      // sample will pull it.
      const double yaw = seed_yaw_.value_or(snap->pose.theta());
      // mx/my is the ANTENNA; the graph pose is base_footprint. Remove the
      // lever arm rotated by the heading being anchored.
      const gtsam::Pose2 anchor =
          gtsam::Pose2(mx, my, yaw) * gtsam::Pose2(-lever_arm_x_m_, -lever_arm_y_m_, 0.0);
      const double dx = anchor.x() - snap->pose.x();
      const double dy = anchor.y() - snap->pose.y();
      const double dist = std::hypot(dx, dy);
      if (dist > rtk_autoload_override_threshold_m_)
      {
        // Use the freshest yaw seed if we have one (COG/mag have already
        // populated seed_yaw_ if they're alive); otherwise keep the
        // autoloaded yaw — it's better than nothing and the next COG
        // sample will pull it.
        const double yaw = seed_yaw_.value_or(snap->pose.theta());
        const gtsam::Pose2 anchor(mx, my, yaw);
        // σ=5mm matches RTK-Fixed reported precision; σ_yaw 5° is loose
        // enough to let COG correct it without fighting if the
        // autoloaded yaw is wrong.
        graph_->ForceAnchor(snap->node_index, anchor, 0.005, 5.0 * M_PI / 180.0);
        ResetLidarTiming();
        // ForceAnchor shifts latest_.pose without bumping node_index;
        // OnTimer's "node_index changed" check would miss it, leaving
        // map→odom anchored at the pre-override correction. Force a
        // refresh so the next OnTimer recomputes against fresh dr_*.
        t_map_odom_anchor_valid_ = false;
        rtk_autoload_override_done_ = true;
        RCLCPP_WARN(get_logger(),
                    "fusion_graph: RTK-Fixed override of autoloaded pose — "
                    "re-anchored node %lu (%.2f, %.2f) → (%.2f, %.2f), Δ=%.2f m",
                    static_cast<unsigned long>(snap->node_index),
                    snap->pose.x(),
                    snap->pose.y(),
                    anchor.x(),
                    anchor.y(),
                    dist);
      }
      else
      {
        // Within threshold — autoload is consistent with RTK, no
        // override needed. Latch so we don't keep checking.
        rtk_autoload_override_done_ = true;
      }
    }
  }

  TrySeedInitialPose();
}

}  // namespace fusion_graph
