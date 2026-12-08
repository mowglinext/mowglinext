# Copyright 2026 Mowgli Project
#
# Licensed under the GNU GPL v3.

"""
Observe completed native body intervals (legacy plugin name retained).

Native motors driven by ros2_control and sim_actuation_node are the sole plant
actuation path. No Supervisor body writes, encoder integration or second motor
writer belongs here. Native slip/contact response can differ from wheel odom.

Truth is the Solid origin and full world-from-body orientation in the garden's
ENU/map frame (body axes forward/left/up). When level, this origin coincides
with base_footprint. Applied twist is the SE(2) logarithm of consecutive XY and
projected body-X yaw observations, divided by their native interval. Its x/y
components are in the moving yaw-only base_footprint frame, including lateral
slip; angular.z is the shortest signed yaw increment per second. This constant
interval twist reconstructs the observed planar displacement. It is neither
an endpoint instantaneous velocity nor a full 3D IMU model. In particular,
getVelocity() reports ODE COM velocity, not Solid-origin velocity, and is unused.

Both packets use the native epoch ending that interval. First acquisition,
rewind and recovery after invalid data need a finite pose baseline then a new
positive interval; duplicates cannot replace an observation. Invalid data emits
no packets and never changes the plant. No physical stop evidence is implied.
"""

from __future__ import annotations

import math

from geometry_msgs.msg import PoseStamped, TwistStamped
import rclpy
from nav_msgs.msg import Odometry

def _quaternion(r):
    """Convert a native row-major world-from-body rotation to ROS x/y/z/w."""
    # Reject malformed rotations instead of manufacturing a plausible attitude.
    # Native rotation roundoff is allowed; this is numeric validity, not a
    # motion/tilt limit. Reflections and degenerate matrices are not rotations.
    for i in range(3):
        for j in range(i, 3):
            dot = sum(r[3*i+k] * r[3*j+k] for k in range(3))
            if not math.isclose(dot, float(i == j), rel_tol=0.0, abs_tol=1e-9):
                raise ValueError('non-orthonormal native orientation')
    determinant = (r[0]*(r[4]*r[8]-r[5]*r[7]) - r[1]*(r[3]*r[8]-r[5]*r[6])
                   + r[2]*(r[3]*r[7]-r[4]*r[6]))
    if determinant <= 0.0:
        raise ValueError('reflected native orientation')

    # Choose the largest quaternion component to avoid cancellation near pi.
    trace = r[0] + r[4] + r[8]
    if trace > 0.0:
        s = 2.0 * math.sqrt(1.0 + trace)
        q = ((r[7]-r[5])/s, (r[2]-r[6])/s, (r[3]-r[1])/s, s/4.0)
    else:
        i = max(range(3), key=lambda k: r[4*k])
        j, k = (i+1) % 3, (i+2) % 3
        s = 2.0 * math.sqrt(1.0 + r[4*i] - r[4*j] - r[4*k])
        q = [0.0] * 4
        q[i] = s / 4.0
        q[j] = (r[3*j+i] + r[3*i+j]) / s
        q[k] = (r[3*k+i] + r[3*i+k]) / s
        q[3] = (r[3*k+j] - r[3*j+k]) / s
    norm = math.hypot(*q)
    return tuple(value / norm for value in q)


class KinematicDrive:
    """Publish native body observations without actuating the simulated plant."""

    # ── Robot geometry (must match config_webots/ros2_control.yaml + PROTO) ──
    # WHEEL_SEPARATION / WHEEL_RADIUS are kept as constants for
    # documentation only — they are NOT used to drive the wheel motors
    # any more (see the long comment in init() about why we leave the
    # motors to the diff_drive_controller). They appear in the boot log
    # so the operator can sanity-check the geometry against the YAML.
    WHEEL_SEPARATION = 0.325  # m, track between left and right wheels
    WHEEL_RADIUS = 0.093      # m

    # ── Firmware motor-model constraints ───────────────────────────────
    # The real firmware turns cmd_vel into per-wheel PWM via diff-drive
    # kinematics, runs a wheel-level PI to bridge the static-friction
    # deadband, and saturates to a ±255 PAC5210 magnitude. Without
    # mirroring the same model here, the sim accepts ANY sub-deadband
    # cmd_vel as instantly-tracked motion — useful early on but
    # actively misleading once controllers + planners are tuned
    # against the firmware's actual response. Mirror the firmware so
    # PRE_ROTATE pivots, fine heading corrections, sub-0.15 m/s
    # approaches, and the PI integrator's deadband breakthrough all
    # behave in the sim the way they would on the real chassis.
    #
    # Values mirror firmware/stm32/ros_usbnode/{include/board.h,
    # src/ros/ros_custom/cpp_main.cpp}. Keep them in lockstep — if
    # the firmware gains change, change them here too.
    FIRMWARE_MAX_MPS = 0.5
    FIRMWARE_PWM_PER_MPS = 300.0
    FIRMWARE_PWM_MAX = 255.0
    FIRMWARE_DEADBAND_PWM_STATIC = 40.0   # PWM needed to break static friction from rest
    FIRMWARE_DEADBAND_PWM_KINETIC = 30.0   # lower threshold once moving (hysteresis)
    FIRMWARE_PI_KP_PWM_PER_MPS = 30.0
    FIRMWARE_PI_KI_PWM_PER_MPS_S = 5000.0
    FIRMWARE_PI_INT_MAX_PWM = 100.0
    FIRMWARE_PI_HOLD_THRESH_MPS = 0.02   # actual<this AND target==0 → force PWM=0

    # Topic the rest of the stack uses for the post-mux velocity command.
    DEFAULT_CMD_VEL_TOPIC = '/cmd_vel'

    # If we receive no fresh cmd_vel within this **wall-clock** window,
    # command zero velocity. Wall-clock (not sim-time) is critical
    # because in ``mode:=fast`` Webots advances sim time at e.g. 50–100x
    # realtime, but most cmd_vel publishers (Nav2 controller_server,
    # behavior_server, collision_monitor, twist_mux) cycle at a
    # *wall-rate* (typically 10–20 Hz wall). A sim-time timeout would
    # therefore trip every cycle, causing the robot to repeatedly stop
    # and stutter through coverage paths. 0.5 s wall is generous enough
    # for any sane publisher cadence and tight enough that a true
    # publisher hang is caught quickly.
    CMD_VEL_TIMEOUT_S = 0.5

    # ──────────────────────────────────────────────────────────────────────
    # Plugin lifecycle
    # ──────────────────────────────────────────────────────────────────────


    def __map_pose_callback(self, msg: Odometry) -> None:  #Renaud
        if self.__initial_map_pose_received:
            return

        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

        if not all(math.isfinite(value) for value in (p.x, p.y, yaw)):
            self.__node.get_logger().warning(
                'Pose initiale invalide reçue sur /odometry/filtered_map'
            )
            return

        self.__pending_map_pose = (p.x, p.y, yaw)
        self.__initial_map_pose_received = True
        self.__node.get_logger().info(
            f'Pose initiale reçue sur /odometry/filtered_map : '
            f'x={p.x:.3f} m, y={p.y:.3f} m, yaw={yaw:.3f} rad '
            f'(frame={msg.header.frame_id})'
        )




    def init(self, webots_node, properties):
        self.__supervisor = webots_node.robot
        self.__robot_node = self.__supervisor.getSelf()
        if self.__robot_node is None or self.__robot_node._ref is None:
            raise RuntimeError(
                'KinematicDrive: Supervisor.getSelf() returned a NULL node. '
                'The Robot must be supervisor=TRUE in both the PROTO and the '
                'world instantiation.'
            )
        self.__pose_baseline = None
        self.__native_epoch = None
        self.__pose_fault = False

        # Pose fields: we set translation + rotation directly each step.
        self.__translation_field = self.__robot_node.getField('translation')
        self.__rotation_field = self.__robot_node.getField('rotation')
        if self.__translation_field is None or self.__rotation_field is None:
            raise RuntimeError(
                'KinematicDrive: failed to resolve translation/rotation '
                'fields on the Robot node.'
            )

        # Seed the integrated pose from whatever the world placed the
        # Robot at — so a non-zero initial pose in the .wbt is honoured.
        init_xyz = self.__translation_field.getSFVec3f()
        init_axis_angle = self.__rotation_field.getSFRotation()
        # Webots SFRotation is (axis_x, axis_y, axis_z, angle). For a
        # flat-ground robot we expect axis ≈ (0, 0, ±1) and treat the
        # angle as yaw. If the axis is flipped we negate the angle so
        # downstream math stays consistent.
        ax_z = init_axis_angle[2]
        #sign = 1.0 if ax_z >= 0 else -1.0  Renaud
        #self.__x = init_xyz[0]
        #self.__y = init_xyz[1]
        #self.__z = init_xyz[2]
        #self.__yaw = sign * init_axis_angle[3]

        init_xyz = self.__translation_field.getSFVec3f()
        self.__x = math.nan
        self.__y = math.nan
        self.__z = init_xyz[2]
        self.__yaw = math.nan

        self.__pending_map_pose: tuple[float, float, float] | None = None
        self.__pose_wait_started = time.monotonic()
        self.__pose_wait_last_log = self.__pose_wait_started

        # We intentionally do NOT touch the wheel motors here. The
        # diff_drive_controller (instantiated by ros2_control via
        # webots_ros2_control) initialises the motors into velocity-
        # control mode (position=+inf) and writes setVelocity setpoints
        # every controller cycle. Earlier revisions of this plugin
        # called motor.setPosition(inf) + motor.setVelocity(0) here as
        # an "idempotent re-init", but in practice that race-condition'd
        # with the controller's own init and left the motors stuck at
        # zero velocity — wheels never spun, /joint_states reported 0,
        # /wheel_odom_raw integrated to 0, ekf_odom_node could not
        # advance odom→base_footprint, and Nav2 BackUp/DriveOnHeading
        # timed out thinking the robot had not moved.

        # ROS interface. webots_ros2_driver loads each plugin in the
        # SAME process as the driver, so rclpy may already be initialised
        # by the driver itself — guard with rclpy.ok().
        if not rclpy.ok():
            rclpy.init(args=None)

        # Use a unique node name per Robot — supports multi-robot worlds.
        node_name = f'{self.__supervisor.getName()}_kinematic_drive'
        node_name = node_name.replace(' ', '_').replace('-', '_')
        self.__node = rclpy.create_node(node_name)

        self.__initial_map_pose_received = False   #Renaud
        self.__map_pose_sub = self.__node.create_subscription(
           Odometry,
           '/odometry/filtered_map',
           self.__map_pose_callback,
           10,
      )

        topic = properties.get('cmdVelTopic', self.DEFAULT_CMD_VEL_TOPIC)
        # TwistStamped to match twist_mux output and the diff_drive
        # controller's use_stamped_vel: true.
        self.__node.create_subscription(
            TwistStamped, topic, self.__cmd_vel_callback, 1
        )

        # Ground-truth pose publisher. The kinematic teleport pose
        # (self.__x, self.__y, self.__yaw) is the sim's authoritative
        # chassis location — untouched by sensor noise, fusion_graph
        # belief drift, or RTK wrong-fix gating. fake_hardware reads
        # this for charging detection (mirrors the real robot's
        # physical-contact charging signal — not a pose-estimate
        # derivation that could lie when the localizer is wobbling).
        self.__gt_pose_pub = self.__node.create_publisher(
            PoseStamped, '/sim/ground_truth_pose', 10
        )
        self.__applied_twist_pub = self.__node.create_publisher(
            TwistStamped, '/sim/applied_twist', 10
        )
        self.__node.get_logger().info(
            f"KinematicDrive observing native body. Robot='{self.__supervisor.getName()}'."
        )



    def __cmd_vel_callback(self, msg: TwistStamped) -> None:
        self.__target_vx = float(msg.twist.linear.x)
        self.__target_wz = float(msg.twist.angular.z)
        if (abs(self.__target_vx) < 1e-3) and (abs(self.__target_wz) < 1e-3):
            if time.monotonic() - self.__last_cmd_time_s > 1:
              self.__node.get_logger().warning(
                f"TEST ROTATION 1s: RAZ vx={self.__target_vx:.5f} m/s, "
                f"wz={self.__target_wz:.5f} rad/s"
       )  
            self.__target_vx = 0.0
            self.__target_wz = 0.0
   
            # Wall-clock timestamp — see CMD_VEL_TIMEOUT_S docstring for why.
        self.__last_cmd_time_s = time.monotonic()

    def __publish(self, publisher, message):
        try:
            publisher.publish(message)
        except RuntimeError:
            # rclpy RCLError and InvalidHandle both derive from RuntimeError.
            # Context shutdown can race either publish after step's entry check.
            if self.__node.context.ok():
                raise
            return False
        return True

    def step(self):
        if not self.__node.context.ok():
            return
        # robot.step() has completed. Controller motor writes affect the next
        # interval; neither their command nor wheel history defines body truth.
        native_s = self.__supervisor.getTime()
        if not math.isfinite(native_s) or native_s < 0 or not math.isfinite(native_s * 1e9):
            self.__invalid_acquisition()
            return
        native_ns = round(native_s * 1_000_000_000)
        if native_ns == self.__native_epoch:
            return
        if self.__native_epoch is not None and native_ns < self.__native_epoch:
            self.__pose_baseline = None
        self.__native_epoch = native_ns

        if not math.isfinite(self.__x) or not math.isfinite(self.__y):
          if self.__pending_map_pose is None:
            # Journaliser une attente par minute.
           # Après 30 minutes sans pose, signaler une erreur explicite.
            return

          self.__x, self.__y, self.__yaw = self.__pending_map_pose
          self.__pending_map_pose = None

          self.__translation_field.setSFVec3f([self.__x, self.__y, self.__z])
          self.__rotation_field.setSFRotation([0.0, 0.0, 1.0, self.__yaw])
          return

        # Apply cmd_vel timeout — wall-clock so fast-mode does not
        # spuriously stop us between widely-spaced cmd_vel cycles. See
        # CMD_VEL_TIMEOUT_S docstring.
        wall_now = time.monotonic()
        if (
            self.__last_cmd_time_s < 0
            or (wall_now - self.__last_cmd_time_s) > self.CMD_VEL_TIMEOUT_S
        ):
            cmd_vx = 0.0
            cmd_wz = 0.0
        else:
            cmd_vx = self.__target_vx
            cmd_wz = self.__target_wz

        dt = (native_ns - previous[2]) / 1_000_000_000
        dx, dy = position[0] - previous[0][0], position[1] - previous[0][1]
        c, s = math.cos(previous[1]), math.sin(previous[1])
        local_x, local_y = c*dx + s*dy, -s*dx + c*dy
        turn = math.atan2(math.sin(yaw - previous[1]), math.cos(yaw - previous[1]))
        half = 0.5 * turn
        # Inverse SE(2) left Jacobian, continuous at zero turn. Retain native
        # lateral motion instead of imposing the wheel model's no-slip rule.
        a = half / math.tan(half) if half else 1.0
        vx, vy = (a*local_x + half*local_y) / dt, (-half*local_x + a*local_y) / dt
        wz = turn / dt
        if not all(math.isfinite(value) for value in (vx, vy, wz)):
            self.__invalid_acquisition()
            return

        gt = PoseStamped()
        gt.header.stamp.sec = native_ns // 1_000_000_000
        gt.header.stamp.nanosec = native_ns % 1_000_000_000
        gt.header.frame_id = 'map'
        gt.pose.position.x, gt.pose.position.y, gt.pose.position.z = position
        (gt.pose.orientation.x, gt.pose.orientation.y,
         gt.pose.orientation.z, gt.pose.orientation.w) = quaternion
        if not self.__publish(self.__gt_pose_pub, gt):
            return

        applied = TwistStamped()
        applied.header.stamp = gt.header.stamp
        applied.header.frame_id = 'base_footprint'
        applied.twist.linear.x, applied.twist.linear.y = vx, vy
        applied.twist.angular.z = wz
        self.__publish(self.__applied_twist_pub, applied)
