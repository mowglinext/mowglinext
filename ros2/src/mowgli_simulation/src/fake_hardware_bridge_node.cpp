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

/**
 * @file fake_hardware_bridge_node.cpp
 * @brief Fake hardware bridge for simulation.
 *
 * Provides stub services and topics that the behavior tree expects from the
 * real hardware_bridge_node, so simulation runs without "service unavailable"
 * warnings.
 *
 * Services:
 *   - /hardware_bridge/mower_control (MowerControl) — always succeeds
 *
 * Publishers:
 *   - /hardware_bridge/status   (mowgli_interfaces/Status)   — simulated idle
 *   - /hardware_bridge/power    (mowgli_interfaces/Power)     — simulated full battery
 *   - /hardware_bridge/emergency (mowgli_interfaces/Emergency) — no emergency
 */

#include <cmath>
#include <memory>
#include <mutex>
#include <cstdint>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "mowgli_interfaces/msg/emergency.hpp"
#include "mowgli_interfaces/msg/power.hpp"
#include "mowgli_interfaces/msg/status.hpp"
#include "mowgli_interfaces/srv/emergency_stop.hpp"
#include "mowgli_interfaces/srv/mower_control.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
geometry_msgs::msg::Twist cmd_vel;
class FakeHardwareBridgeNode : public rclcpp::Node
{
public:

 double DerTV = 0.0;
  double DerTV1 = 0.0;
  double LinearX = 0.0;
  double AngularZ = 0.0;
  double MemX,MemY;
void Gere_Cmd_vel(geometry_msgs::msg::TwistStamped::SharedPtr msg)
 {
      cmd_vel = msg->twist;
        const double now_s = msg->header.stamp.sec + msg->header.stamp.nanosec * 1e-9;
   //   RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,"cmd_vel reçu: linear.x=%.3f, angular.z=%.3f",msg->linear.x, msg->angular.z);

            if (std::abs(cmd_vel.linear.x) > std::abs(LinearX))
    LinearX = cmd_vel.linear.x;
  if (std::abs(cmd_vel.angular.z) > std::abs(AngularZ))
    AngularZ = cmd_vel.angular.z;

   if (((std::abs(cmd_vel.linear.x) < 4e-3) && (std::abs(cmd_vel.linear.x) > 1e-8)) || ((std::abs(cmd_vel.angular.z) < 4e-3) &&(std::abs(cmd_vel.angular.z) > 1e-8) ) )
  {
  if ((now_s - DerTV >= 10.0))
  {
/*   RCLCPP_WARN(get_logger(), "OnWheelOdom max sur 1 s: vx=%+.3f m/s, wz=%+.3f rad/s",LinearX,AngularZ);*/
  //  DerTV = now_s;
  }
   // LinearX = 0.0;
   // AngularZ = 0.0;
  }
  if ((now_s - DerTV1 >= 1.0))
  {
  if ((std::abs(LinearX) > 0.5) || (std::abs(AngularZ) > 0.5)  )
  {
    RCLCPP_WARN(get_logger(),
                "OnWheelOdom Trop Grand : vx=%+.3f m/s, wz=%+.3f rad/s",
                LinearX,
                AngularZ);
                
    DerTV1 = now_s;
    LinearX = 0.0;
    AngularZ = 0.0;
  }
}
    double Difx = MemX - robot_x_;
    double Dify = MemY - robot_y_;
    double D= sqrt(Difx*Difx+Dify*Dify);
    int Fait=0;
    if ((fabs(Difx)>0.01) || (fabs(Dify)>0.01))
  {
     if ((fabs(cmd_vel.linear.x) > 0.001) || (fabs(cmd_vel.angular.z) > 0.001))
    {
    RCLCPP_WARN(get_logger(),"FakeBouge : x=%+.3f y=%+.3f Vit %3f m/s %3f rad/s D %f",
                robot_x_,
                robot_y_,cmd_vel.linear.x,cmd_vel.angular.z,D);
                Fait=1;
    }
    else
    {
    RCLCPP_WARN(get_logger(),"FakeBouge Et Pasvitesse: x=%+.3f y=%+.3f Vit %3f m/s %3f rad/s D %f",
                robot_x_,
                robot_y_,cmd_vel.linear.x,cmd_vel.angular.z,D);
                Fait=1;
              }

                   if (!Fait)
    {
   if ((now_s - DerTV >= 10.0))
  {
   RCLCPP_WARN(get_logger(),"FakeBouge Point  : x=%+.3f y=%+.3f Vit %3f m/s %3f rad/s D %f",
                robot_x_,
                 robot_y_,cmd_vel.linear.x,cmd_vel.angular.z,D);
    DerTV = now_s;  
    }
   
 }
    else
      DerTV= now_s;

 MemX = robot_x_;
  MemY = robot_y_;
    }
    else
    {
    if ((fabs(cmd_vel.linear.x) > 0.001) || (fabs(cmd_vel.angular.z) > 0.001))
    {
    RCLCPP_WARN(get_logger(),"FakeBouge Vit Et PasDeplacement: x=%+.3f y=%+.3f Vit %3f m/s %3f rad/s D %f",
                robot_x_,
                 robot_y_,cmd_vel.linear.x,cmd_vel.angular.z,D);
                                 Fait=1;  
    }
 

  }    

  }
    FakeHardwareBridgeNode() : Node("fake_hardware_bridge")
  {
    // Service: mower_control
    mower_control_srv_ = create_service<mowgli_interfaces::srv::MowerControl>(
        "/hardware_bridge/mower_control",
        [this](const std::shared_ptr<mowgli_interfaces::srv::MowerControl::Request> req,
               std::shared_ptr<mowgli_interfaces::srv::MowerControl::Response> res)
        {
          res->success = true;
        if (mow_enabled_ != (req->mow_enabled != 0))
           RCLCPP_INFO(get_logger(), "Fake mower_control: mow_enabled=%u", req->mow_enabled);
         mow_enabled_ = (req->mow_enabled != 0);
        });

    // Service: emergency_stop
    emergency_stop_srv_ = create_service<mowgli_interfaces::srv::EmergencyStop>(
        "/hardware_bridge/emergency_stop",
        [this](const std::shared_ptr<mowgli_interfaces::srv::EmergencyStop::Request> req,
               std::shared_ptr<mowgli_interfaces::srv::EmergencyStop::Response> res)
        {
          if (req->emergency != 0u)
          {
            RCLCPP_INFO(get_logger(), "Fake emergency_stop: emergency activated");
            sim_emergency_active_ = true;
          }
          else
          {
            RCLCPP_INFO(get_logger(), "Fake emergency_stop: emergency released");
            sim_emergency_active_ = false;
          }
          res->success = true;
        });
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10,std::bind(&FakeHardwareBridgeNode::Gere_Cmd_vel, this, std::placeholders::_1));
    // Dock position (origin) and proximity threshold
    declare_parameter<double>("dock_pose_x", 0.0);
    declare_parameter<double>("dock_pose_y", 0.0);
    declare_parameter<double>("dock_pose_yaw", 0.0);
    declare_parameter<double>("dock_proximity", 0.3);
    dock_x_ = get_parameter("dock_pose_x").as_double();
    dock_y_ = get_parameter("dock_pose_y").as_double();
    dock_yaw_ = get_parameter("dock_pose_yaw").as_double();
    dock_proximity_ = get_parameter("dock_proximity").as_double();

    // Publishers
    status_pub_ = create_publisher<mowgli_interfaces::msg::Status>("/hardware_bridge/status",
                                                                   rclcpp::QoS(10));
    power_pub_ =
        create_publisher<mowgli_interfaces::msg::Power>("/hardware_bridge/power", rclcpp::QoS(10));
    emergency_pub_ =
        create_publisher<mowgli_interfaces::msg::Emergency>("/hardware_bridge/emergency",
                                                            rclcpp::QoS(10));
    battery_state_pub_ =
        create_publisher<sensor_msgs::msg::BatteryState>("/battery_state", rclcpp::QoS(10));
    // Real hardware_bridge publishes ~/dock_heading at 1 Hz while charging
    // (remapped via mowgli.launch.py to /gnss/heading). Mirror that here so
    // calibrate_imu_yaw_node and dock_yaw_to_set_pose see the same data
    // path in sim as on real hardware.
    dock_heading_pub_ = create_publisher<sensor_msgs::msg::Imu>("/gnss/heading", rclcpp::QoS(10));

    // Subscribe to the sim's GROUND-TRUTH chassis pose, published by
    // kinematic_drive on /sim/ground_truth_pose. On the real robot
    // charging is a physical contact signal — true regardless of how
    // confused the localizer is. We mirror that here: the previous
    // /odometry/filtered_map subscription gated charging on
    // fusion_graph's BELIEF of the robot's pose, so when sensor noise
    // or motor-model deadband caused the graph to drift, fake_hardware
    // would see the robot "near the dock" mid-session, fire a spurious
    // rising-edge is_charging, and SeedFromDockPose would re-anchor
    // the graph at the dock — driving the localizer further off truth.
    // The ground-truth topic is the kinematic teleport pose, untouched
    // by anything downstream of the sim itself.
    odom_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/sim/ground_truth_pose",
        rclcpp::SensorDataQoS(),
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
          std::lock_guard<std::mutex> lock(odom_mutex_);
          robot_x_ = msg->pose.position.x;
          robot_y_ = msg->pose.position.y;
          odom_received_ = true;
        });

    // Publish at 10 Hz to match the real bridge's effective Status emission
    // rate (firmware aggregates LL packets at ~47 Hz, the BT consumes
    // Status at its tick_rate=10 Hz). 1 Hz was too slow — the rising
    // edge of is_charging (which gates the EKF dock-yaw seed,
    // costmap_scan_filter, calibrate_imu_yaw, etc.) was detected with
    // up to 1 s latency, racing other startup nodes.
    timer_ = create_wall_timer(std::chrono::milliseconds(100),
                               [this]()
                               {
                                 publish_fake_data();
                               });

    RCLCPP_INFO(get_logger(), "Fake hardware bridge started (simulation mode)");
  }
private:

double Memrobot_x;
double Memrobot_y;
double DerPub = 0;
double DerDist = 0;
bool near ;
  void publish_fake_data()
  {
    auto now = this->now();

    // Determine if robot is near the dock
    bool near_dock = false;
    {
      std::lock_guard<std::mutex> lock(odom_mutex_);
 /*    double dx = robot_x_ - dock_x_;
        double dy = robot_y_ - dock_y_;
          double Dist  = std::sqrt(dx * dx + dy * dy) ;
if (now.seconds() - DerPub > 3.0)
 {
   RCLCPP_WARN(
      get_logger(),
      "FAKE DOCK: %d Dist %.3f x %.3f y %.3f",odom_received_,
      Dist,robot_x_,robot_y_);
    DerPub = now.seconds();
  }*/
     if (odom_received_)
      {
          double dx = robot_x_ - dock_x_;
        double dy = robot_y_ - dock_y_;
        double Dist  = std::sqrt(dx * dx + dy * dy) ;
        near_dock = Dist < dock_proximity_;
 if (fabs(DerDist-Dist) > 0.01)
 {
  RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 3000,
      "FAKE DOCK: Near / Dist  %d %d Dist %.3f x %.3f y %.3f %.3f %.3f",
      near,near_dock,Dist,robot_x_,robot_y_,dock_x_,dock_y_ );
      DerDist=Dist;
   }
 if (near_dock != near)
 {
  RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "FAKE DOCK: Near  %d %d Dist %.3f x %.3f y %.3f %.3f %.3f",
      near,near_dock,Dist,robot_x_,robot_y_,dock_x_,dock_y_ );

   }
   near = near_dock ;

   /*     if (near_dock)
        {
      double dx1 = robot_x_ - Memrobot_x;
      double dy1 = robot_y_ - Memrobot_y;
       Dist  = std::sqrt(dx1 * dx1 + dy1 * dy1) ;
       if (Dist > 5e-3)
{
  RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "FAKE DOCK: near_dock= Dist %.3f x %.3f y %.3f",
      Dist,robot_x_,robot_y_);
       Memrobot_x = robot_x_;
      Memrobot_y = robot_y_;
    
}
      }*/
    }
      else
      {
        // Before first odom, assume docked (robot starts at dock)
         //  near_dock = true;
      }
    }

    mowgli_interfaces::msg::Status status;
    status.stamp = now;
    // Field parity with the real hardware_bridge_node so downstream
    // diagnostics, MQTT bridge, and BT logic see the same picture in sim.
    status.mower_status = mowgli_interfaces::msg::Status::MOWER_STATUS_OK;
    status.reset_cause = mowgli_interfaces::msg::Status::RESET_CAUSE_UNKNOWN;
    status.reset_cause_name = "UNKNOWN";
    status.raspberry_pi_power = true;
    // Legacy parity with real hardware_bridge: blade-related controller power,
    // not traction enable state.
    status.esc_power = mow_enabled_;
    status.rain_detected = false;
    status.sound_module_available = false;
    status.sound_module_busy = false;
    status.ui_board_available = true;
    status.mow_enabled = mow_enabled_;
    status.firmware_debug_enabled = false;
    // Report a compatible firmware handshake so the BT's PreFlightCheck
    // firmware gate passes in sim (there is no STM32 to handshake). Without
    // this, firmware_compatible defaults false and undock/mow is blocked with
    // "firmware-incompatible (proto=0 — reflash)".
    status.firmware_compatible = true;
    status.firmware_version = "sim";
    status.mower_esc_status = mow_enabled_ ? 1u : 0u;
    status.mower_esc_temperature = 25.0f;
    status.mower_esc_current = mow_enabled_ ? 0.5f : 0.0f;
    status.mower_motor_temperature = mow_enabled_ ? 30.0f : 25.0f;
    status.mower_motor_rpm = mow_enabled_ ? 3000.0f : 0.0f;
    status.blade_status_stamp = now;
    // is_charging mirrors near_dock — opennav_docking, dock_yaw_to_set_pose,
    // BoundaryGuard, calibrate_imu_yaw, and the BT all gate on this.
    status.is_charging = near_dock;
    status_pub_->publish(status);

    // Dock heading: synthetic Imu with quaternion encoding dock_pose_yaw.
    // The real hardware_bridge publishes this at 1 Hz while charging from
    // the GPS COG snapshot at the moment of docking. We can publish it
    // continuously while near_dock — consumers (calibrate_imu_yaw,
    // dock_yaw_to_set_pose) only read while charging anyway.
    if (near_dock)
    {
      sensor_msgs::msg::Imu heading;
      heading.header.stamp = now;
      heading.header.frame_id = "base_link";
      heading.orientation.w = std::cos(dock_yaw_ / 2.0);
      heading.orientation.x = 0.0;
      heading.orientation.y = 0.0;
      heading.orientation.z = std::sin(dock_yaw_ / 2.0);
      heading.orientation_covariance[0] = -1.0;  // signal: only orientation valid
      heading.orientation_covariance[8] = 0.001;
      dock_heading_pub_->publish(heading);
    }

    mowgli_interfaces::msg::Power power;
    power.stamp = now;
    power.v_battery = 28.0;
    power.v_charge = near_dock ? 28.5 : 0.0;
    power.charge_current = near_dock ? 1.5 : 0.0;
    power.charger_enabled = near_dock;
    power_pub_->publish(power);

    // BatteryState for opennav_docking charge detection
    sensor_msgs::msg::BatteryState battery;
    battery.header.stamp = now;
    battery.header.frame_id = "base_link";
    battery.voltage = 28.0f;
    battery.current = near_dock ? 1.5f : 0.0f;
    battery.percentage = 1.0f;
    battery.power_supply_status =
        near_dock ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING
                  : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_NOT_CHARGING;
    battery.present = true;
    battery_state_pub_->publish(battery);

    mowgli_interfaces::msg::Emergency emergency;
    //    ++emergency_tx_count_; //Renaud
    emergency.stamp = now;
    emergency.active_emergency = sim_emergency_active_;
    emergency.latched_emergency = sim_emergency_active_;
    emergency_pub_->publish(emergency);
  }

 // uint64_t emergency_tx_count_{0};
  bool mow_enabled_{false};
  bool sim_emergency_active_{false};
  rclcpp::Service<mowgli_interfaces::srv::MowerControl>::SharedPtr mower_control_srv_;
  rclcpp::Service<mowgli_interfaces::srv::EmergencyStop>::SharedPtr emergency_stop_srv_;
  rclcpp::Publisher<mowgli_interfaces::msg::Status>::SharedPtr status_pub_;
  rclcpp::Publisher<mowgli_interfaces::msg::Power>::SharedPtr power_pub_;
  rclcpp::Publisher<mowgli_interfaces::msg::Emergency>::SharedPtr emergency_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr dock_heading_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
  // Robot position from odometry
  std::mutex odom_mutex_;
  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  bool odom_received_ = false;

  // Dock position and proximity threshold
  double dock_x_ = 0.0;
  double dock_y_ = 0.0;
  double dock_yaw_ = 0.0;
  double dock_proximity_ = 0.3;
};

int main(int argc, char** argv)
{
     std::this_thread::sleep_for(std::chrono::seconds(60));//Renaud


   rclcpp::init(argc, argv);
     volatile int wait = 1;
     int Nb=0;
     // Création d'un logger dédié nommé
  auto logger = rclcpp::get_logger("fake_hardware_bridge");
  //   for (int i = 0; i < argc; i++) {
   //    RCLCPP_WARN(logger, "i %d \"%s\"\n", i, argv[i]);
while (wait) {
  Nb++;
  if (Nb>0)
  {
   wait = 0;
  }
  if (Nb<argc)
  {
      RCLCPP_WARN(logger, "i % d \"%s\"\n", Nb, argv[Nb]);
  rclcpp::sleep_for(std::chrono::milliseconds(2000));
 }
      else
      {
         RCLCPP_WARN(logger, "Attente Demarre=%d", Nb);
   wait = 0;
         //Nb=100;
    }
 
  }

  rclcpp::spin(std::make_shared<FakeHardwareBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
