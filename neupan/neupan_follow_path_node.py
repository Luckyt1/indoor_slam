#!/opt/bxi/bxi_rc_slam/neupan/venv/bin/python3
"""Nav2 FollowPath Action Server wrapping NeuPAN (analytical DUNE + SCS MPC).

Replaces Nav2 controller_server (MPPIForward) transparently so bt_navigator,
SmacPlanner, indoor_nav_goal, collision_monitor, and the mobile App gateway
continue working without modification.

Topics:
  Subscribes: /scan_merged, /nav/odom, /tf, /tf_static (via neupan_core)
  Publishes:  /cmd_vel (gated strictly to active FollowPath goals)
              /debug/local_plan (optimized NeuPAN MPC trajectory for App)
              /local_costmap/footprint (0.60 x 0.52 m robot polygon for App)
              /neupan_plan, /neupan/arrive, /neupan/replan
  Action:     /follow_path (nav2_msgs/action/FollowPath)
"""

import os
import signal
import sys
import threading
import time
import traceback
from math import atan2, cos, hypot, pi, sin

os.environ["ROS_VERSION"] = "2"
os.environ.setdefault(
    "NEUPAN_ROS_CONFIG",
    "/opt/bxi/bxi_rc_slam/neupan/config/config.yaml",
)

import numpy as np
import rclpy
import rclpy.node
from geometry_msgs.msg import Point32, PolygonStamped, Twist
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Empty

from neupan.ros import ros2_shim
from neupan.ros.neupan_ros import neupan_core as UpstreamNeupanCore


def _wrap_to_pi(angle: float) -> float:
    return (angle + pi) % (2.0 * pi) - pi


class _MirrorPublisher:
    """Forwards every publish() to primary and secondary publishers."""

    def __init__(self, primary, secondary):
        self._primary = primary
        self._secondary = secondary

    def publish(self, msg):
        self._primary.publish(msg)
        self._secondary.publish(msg)


class _HookedPublisher:
    """Invokes callback whenever publish() is called."""

    def __init__(self, primary, on_publish):
        self._primary = primary
        self._on_publish = on_publish

    def publish(self, msg):
        self._primary.publish(msg)
        self._on_publish()


class NeupanFollowPathNode(UpstreamNeupanCore, rclpy.node.Node):
    """Embedded NeuPAN core exposing Nav2's /follow_path action interface."""

    # Match nav2_smac_mppi_params.yaml tolerances & elf3-59 physical dimensions
    XY_GOAL_TOLERANCE = 0.15
    YAW_GOAL_TOLERANCE = 0.30
    YAW_ALIGN_CLEARANCE_M = 0.44  # R_circ=0.40m + 0.04m safety margin
    YAW_ALIGN_TIMEOUT_SEC = 4.5
    FOOTPRINT_HALF_L = 0.30
    FOOTPRINT_HALF_W = 0.26

    def __init__(self):
        rclpy.node.Node.__init__(self, "neupan_controller")
        self._default_callback_group = ReentrantCallbackGroup()
        ros2_shim.bind_node(self)

        self._lock = threading.RLock()
        self._control_enabled = False
        self._control_generation = 0
        self._path_preempt = threading.Event()
        self._replan_requested = False
        self._planner_abort_reason = None
        self._active_path_handle = None
        self._pending_path_handle = None
        self._goal_yaw = None

        # Initialize upstream NeuPAN core (loads config.yaml + planner.yaml,
        # builds analytical DUNE + SCS NRMP + AdaptiveDMax + StuckEscape).
        UpstreamNeupanCore.__init__(self)

        self.goal = None
        self.arrive = False
        self.last_arrive_flag = False

        # Mirror /neupan_plan -> /debug/local_plan so the mobile App renders
        # NeuPAN's local obstacle-avoidance trajectory.
        self._local_plan_pub = ros2_shim.rospy.Publisher(
            "/debug/local_plan", Path, queue_size=5
        )
        self.plan_pub = _MirrorPublisher(self.plan_pub, self._local_plan_pub)

        # Hook replan_pub so stuck_escape replan requests abort FollowPath cleanly,
        # triggering bt_navigator -> SmacPlanner global replanning.
        self.replan_pub = _HookedPublisher(self.replan_pub, self._on_replan_requested)

        # Publish robot footprint polygon for the mobile App and keep TF/scan warm
        # while idle.
        self._footprint_pub = self.create_publisher(
            PolygonStamped, "/local_costmap/footprint", 5
        )
        self._housekeeping_timer = self.create_timer(
            0.25, self._housekeeping_tick
        )

        self._follow_path_server = ActionServer(
            self,
            FollowPath,
            "/follow_path",
            execute_callback=self._execute_follow_path,
            goal_callback=self._goal_callback,
            handle_accepted_callback=self._handle_accepted,
            cancel_callback=self._cancel_callback,
        )
        self.get_logger().info(
            "[neupan_controller] FollowPath action server ready on /follow_path "
            "(local_plan -> /debug/local_plan, cmd_vel -> %s)"
            % self.config["topic"]["cmd_vel"]
        )

    # ------------------------------------------------------------------
    # Housekeeping: keep robot_state warm while idle & publish footprint
    # ------------------------------------------------------------------
    def _housekeeping_tick(self):
        try:
            if not self._control_enabled:
                (trans, rot) = self.listener.lookupTransform(
                    self.config["frame"]["map"],
                    self.config["frame"]["base"],
                    ros2_shim.rospy.Time(0),
                )
                yaw = self.quat_to_yaw_list(rot)
                self.robot_state = np.array(
                    [trans[0], trans[1], yaw], dtype=float
                ).reshape(3, 1)

            state = self.robot_state
            if state is not None:
                self._publish_footprint(
                    float(state[0, 0]), float(state[1, 0]), float(state[2, 0])
                )
        except Exception:
            pass

    def _publish_footprint(self, rx: float, ry: float, ryaw: float):
        msg = PolygonStamped()
        msg.header.frame_id = self.config["frame"]["map"]
        msg.header.stamp = self.get_clock().now().to_msg()
        c, s = cos(ryaw), sin(ryaw)
        hl, hw = self.FOOTPRINT_HALF_L, self.FOOTPRINT_HALF_W
        corners = ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))
        msg.polygon.points = [
            Point32(x=float(rx + c * lx - s * ly), y=float(ry + s * lx + c * ly), z=0.0)
            for lx, ly in corners
        ]
        self._footprint_pub.publish(msg)

    # ------------------------------------------------------------------
    # UpstreamNeupanCore gating hooks
    # ------------------------------------------------------------------
    def _control_cycle_token(self):
        with self._lock:
            if not self._control_enabled:
                return None
            gh = self._active_path_handle
            if gh is not None and gh.is_cancel_requested:
                return None
            return self._control_generation

    def _publish_control_velocity(self, action, token):
        with self._lock:
            if token is None or token != self._control_cycle_token():
                return False
            self.vel_pub.publish(self.generate_twist_msg(action))
            return True

    def _on_navigation_path_installed(self):
        with self._lock:
            self._control_generation += 1
            self._control_enabled = True

    def _on_replan_requested(self):
        with self._lock:
            if self._active_path_handle is not None:
                self._replan_requested = True
                self._path_preempt.set()

    def _handle_planner_exception(self, source, exc):
        self.get_logger().error(
            "[neupan_controller] planner exception in %s: %s\n%s"
            % (source, exc, traceback.format_exc())
        )
        with self._lock:
            try:
                self._clear_navigation(f"planner exception in {source}")
            except Exception:
                self.vel_pub.publish(Twist())
            self._planner_abort_reason = f"NeuPAN exception: {exc}"
            if self._active_path_handle is not None:
                self._path_preempt.set()

    # Block stray topic-based path/goal injection so only FollowPath moves robot
    def path_callback(self, path):
        pass

    def waypoints_callback(self, path):
        pass

    def goal_callback(self, goal):
        pass

    def _clear_navigation(self, reason: str, publish_empty_local_plan: bool = False):
        self.get_logger().info(f"[neupan_controller] clear navigation: {reason}")
        with self._lock:
            self._control_enabled = False
            self._control_generation += 1
            self.vel_pub.publish(Twist())
            try:
                self.neupan_planner.reset(reset_velocity=True, clear_path=True)
            except Exception as exc:
                self.get_logger().warn(f"[neupan_controller] reset warning: {exc}")
            self.goal = None
            self._goal_yaw = None
            self.arrive = False
            self.last_arrive_flag = False
            self._replan_requested = False
            if publish_empty_local_plan:
                empty_path = Path()
                empty_path.header.frame_id = self.config["frame"]["map"]
                empty_path.header.stamp = ros2_shim.rospy.Time.now()
                self._local_plan_pub.publish(empty_path)

    # ------------------------------------------------------------------
    # FollowPath Action Server callbacks
    # ------------------------------------------------------------------
    def _goal_callback(self, goal_request):
        if not goal_request.path.poses:
            self.get_logger().warn("[neupan_controller] rejecting empty FollowPath goal")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle):
        self._path_preempt.set()
        return CancelResponse.ACCEPT

    def _handle_accepted(self, goal_handle):
        with self._lock:
            if self._active_path_handle is None:
                self._active_path_handle = goal_handle
                goal_handle.execute()
            else:
                # Replace any earlier queued pending goal
                old_pending = self._pending_path_handle
                self._pending_path_handle = goal_handle
                self._path_preempt.set()
                if old_pending is not None and old_pending.is_active:
                    old_pending.execute(self._discard_goal)

    def _discard_goal(self, goal_handle):
        result = FollowPath.Result()
        if goal_handle.is_active:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
        return result

    def _install_follow_path(self, path: Path) -> bool:
        poses = path.poses
        if not poses:
            return False

        # Ensure at least 2 points for NeuPAN's InitialPath spline/segments
        raw_pts = [(p.pose.position.x, p.pose.position.y) for p in poses]
        if len(raw_pts) == 1 and self.robot_state is not None:
            rx, ry = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
            if hypot(raw_pts[0][0] - rx, raw_pts[0][1] - ry) > 0.02:
                raw_pts.insert(0, (rx, ry))

        initial_point_list = []
        for idx, (x, y) in enumerate(raw_pts):
            if idx + 1 < len(raw_pts):
                nx, ny = raw_pts[idx + 1]
                theta = atan2(ny - y, nx - x)
            elif initial_point_list:
                theta = initial_point_list[-1][2, 0]
            else:
                q = poses[-1].pose.orientation
                theta = self.quat_to_yaw(q) if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5 else 0.0
            initial_point_list.append(np.array([x, y, theta, 1.0], dtype=float).reshape(4, 1))

        self.neupan_planner.set_initial_path(initial_point_list)
        self.neupan_planner.ipath.waypoints = [pt[0:3].copy() for pt in initial_point_list]
        self._global_path_xy = np.array([[x, y] for x, y in raw_pts], dtype=float)
        if getattr(self, "_curv", None) is not None:
            self._curv.set_path(self._global_path_xy)
        self.neupan_planner.reset(reset_velocity=True)

        last_pose = poses[-1].pose
        self.goal = np.array(
            [[last_pose.position.x], [last_pose.position.y], [0.0]], dtype=float
        )
        q = last_pose.orientation
        if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5:
            self._goal_yaw = float(self.quat_to_yaw(q))
        else:
            self._goal_yaw = None

        self.arrive = False
        self.last_arrive_flag = False
        self._replan_requested = False
        self._planner_abort_reason = None
        self._on_navigation_path_installed()
        self.get_logger().info(
            "[neupan_controller] tracking FollowPath: poses=%d goal=(%.2f, %.2f)"
            % (len(poses), last_pose.position.x, last_pose.position.y)
        )
        return True

    def _has_rotation_clearance(self) -> bool:
        if self.robot_state is None or self.obstacle_points is None:
            return True
        if self.obstacle_points.size == 0:
            return True
        rx, ry = float(self.robot_state[0, 0]), float(self.robot_state[1, 0])
        dx = self.obstacle_points[0, :] - rx
        dy = self.obstacle_points[1, :] - ry
        min_r = float(np.min(np.hypot(dx, dy)))
        return min_r >= self.YAW_ALIGN_CLEARANCE_M

    def _align_final_yaw(self, goal_handle) -> bool:
        """Safety-gated in-place final yaw alignment. Returns False if preempted/canceled."""
        target_yaw = self._goal_yaw
        if target_yaw is None or self.robot_state is None:
            return True

        # Disable NeuPAN MPC while we control rotation directly
        with self._lock:
            self._control_enabled = False
            self._control_generation += 1
        self.vel_pub.publish(Twist())

        err = _wrap_to_pi(target_yaw - float(self.robot_state[2, 0]))
        if abs(err) <= self.YAW_GOAL_TOLERANCE:
            return True

        if not self._has_rotation_clearance():
            self.get_logger().info(
                "[neupan_controller] skipping final yaw align (tight clearance < %.2fm)"
                % self.YAW_ALIGN_CLEARANCE_M
            )
            return True

        deadline = time.monotonic() + self.YAW_ALIGN_TIMEOUT_SEC
        while rclpy.ok() and time.monotonic() < deadline:
            if goal_handle.is_cancel_requested or self._path_preempt.is_set():
                self.vel_pub.publish(Twist())
                return False
            try:
                (trans, rot) = self.listener.lookupTransform(
                    self.config["frame"]["map"],
                    self.config["frame"]["base"],
                    ros2_shim.rospy.Time(0),
                )
                yaw = self.quat_to_yaw_list(rot)
                self.robot_state = np.array([trans[0], trans[1], yaw], dtype=float).reshape(3, 1)
            except Exception:
                pass
            if not self._has_rotation_clearance():
                self.get_logger().info("[neupan_controller] stopping yaw align (obstacle close)")
                break
            err = _wrap_to_pi(target_yaw - float(self.robot_state[2, 0]))
            if abs(err) <= self.YAW_GOAL_TOLERANCE * 0.85:
                break
            wz = float(np.clip(1.2 * err, -0.50, 0.50))
            if abs(wz) < 0.18:
                wz = 0.18 if err > 0.0 else -0.18
            cmd = Twist()
            cmd.angular.z = wz
            self.vel_pub.publish(cmd)
            time.sleep(0.05)

        self.vel_pub.publish(Twist())
        return True

    def _execute_follow_path(self, goal_handle):
        result = FollowPath.Result()
        feedback = FollowPath.Feedback()
        try:
            with self._lock:
                self._path_preempt.clear()
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return result

                # Check if already within XY goal tolerance
                last_pose = goal_handle.request.path.poses[-1].pose
                already_there = False
                if self.robot_state is not None:
                    d0 = hypot(
                        last_pose.position.x - float(self.robot_state[0, 0]),
                        last_pose.position.y - float(self.robot_state[1, 0]),
                    )
                    if d0 <= self.XY_GOAL_TOLERANCE:
                        already_there = True
                        q = last_pose.orientation
                        self._goal_yaw = (
                            float(self.quat_to_yaw(q))
                            if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.5
                            else None
                        )

                if not already_there:
                    if not self._install_follow_path(goal_handle.request.path):
                        goal_handle.abort()
                        return result

            if already_there:
                ok = self._align_final_yaw(goal_handle)
                self._clear_navigation("already at goal", publish_empty_local_plan=True)
                if not ok:
                    if goal_handle.is_cancel_requested:
                        goal_handle.canceled()
                    else:
                        goal_handle.abort()
                else:
                    goal_handle.succeed()
                return result

            while rclpy.ok():
                with self._lock:
                    if goal_handle.is_cancel_requested:
                        self._clear_navigation("canceled by client", publish_empty_local_plan=True)
                        goal_handle.canceled()
                        return result

                    if self._replan_requested:
                        self._clear_navigation("replan requested by NeuPAN stuck_escape", publish_empty_local_plan=True)
                        goal_handle.abort()
                        return result

                    if self._planner_abort_reason is not None:
                        self._clear_navigation(self._planner_abort_reason, publish_empty_local_plan=True)
                        goal_handle.abort()
                        return result

                    if self._path_preempt.is_set():
                        self._clear_navigation("preempted by newer FollowPath goal")
                        goal_handle.abort()
                        return result

                    arrived = bool(self.arrive)
                    if not arrived and self.robot_state is not None and self.goal is not None:
                        dist = hypot(
                            float(self.goal[0, 0]) - float(self.robot_state[0, 0]),
                            float(self.goal[1, 0]) - float(self.robot_state[1, 0]),
                        )
                        if dist <= self.XY_GOAL_TOLERANCE:
                            arrived = True

                if arrived:
                    ok = self._align_final_yaw(goal_handle)
                    self._clear_navigation("goal reached", publish_empty_local_plan=True)
                    if not ok:
                        if goal_handle.is_cancel_requested:
                            goal_handle.canceled()
                        else:
                            goal_handle.abort()
                    else:
                        goal_handle.succeed()
                    return result

                # Publish FollowPath feedback
                if self.robot_state is not None and self.goal is not None:
                    feedback.distance_to_goal = float(
                        hypot(
                            float(self.goal[0, 0]) - float(self.robot_state[0, 0]),
                            float(self.goal[1, 0]) - float(self.robot_state[1, 0]),
                        )
                    )
                    feedback.speed = float(abs(getattr(self, "_last_odom_v", 0.0)))
                    goal_handle.publish_feedback(feedback)

                self._path_preempt.wait(timeout=0.05)

            self._clear_navigation("node shutdown", publish_empty_local_plan=True)
            goal_handle.abort()
            return result
        except Exception as exc:
            self._handle_planner_exception("follow_path_action", exc)
            if goal_handle.is_active:
                goal_handle.abort()
            return result
        finally:
            self._release_and_promote(goal_handle)

    def _release_and_promote(self, finished_handle):
        with self._lock:
            if self._active_path_handle is not finished_handle:
                return
            self._active_path_handle = None
            self._path_preempt.clear()
            self._planner_abort_reason = None
            self._replan_requested = False
            nxt = self._pending_path_handle
            self._pending_path_handle = None
            if nxt is not None and rclpy.ok():
                self._active_path_handle = nxt
                nxt.execute()


def main():
    rclpy.init()
    node = NeupanFollowPathNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def _sig_handler(_signum, _frame):
        try:
            node._clear_navigation("signal shutdown")
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _sig_handler)
    signal.signal(signal.SIGINT, _sig_handler)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node._clear_navigation("finally shutdown")
        except Exception:
            pass
        try:
            executor.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
