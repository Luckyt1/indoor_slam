#!/usr/bin/env python3
"""App Navigation Gateway bridging bxi_nav_interfaces (Mobile App) to ONS2 mission_manager.

Replaces Nav2's indoor_nav_goal cleanly so the BXI mobile App (nav_gateway_node /
TourRunner) works with zero changes on top of the full Odin-Nav-Stack2 stack
(sliding_map + map_planner + mission_manager + NeuPAN + atomic_move).
"""

import math
import signal
import threading
import time

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty
from nav2_msgs.srv import ClearEntireCostmap
from std_srvs.srv import SetBool, Trigger
import tf2_ros

from bxi_nav_interfaces.action import FollowWaypoints, NavGoto
from bxi_nav_interfaces.msg import NavPose, NavStatus
from bxi_nav_interfaces.srv import SetInitialPose
from nav_interfaces.msg import MissionEvent, MissionStatus, Waypoint
from nav_interfaces.srv import StartMission


def _quat_to_yaw(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class Ons2AppGatewayNode(Node):
    FOOTPRINT_HALF_L = 0.30
    FOOTPRINT_HALF_W = 0.26

    def __init__(self):
        super().__init__("app_nav_gateway")
        self._cb_group = ReentrantCallbackGroup()
        self._lock = threading.RLock()

        self.declare_parameter("frame_id", "map")
        self.declare_parameter("odom_topic", "/nav/odom")
        self.declare_parameter("robot_base_frame", "base_link")

        self._map_frame = str(self.get_parameter("frame_id").value)
        self._odom_topic = str(self.get_parameter("odom_topic").value)
        self._base_frame = str(self.get_parameter("robot_base_frame").value)

        # TF2 listener (best-effort matches dynamic /tf broadcasters cleanly)
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer,
            self,
            qos=QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT),
        )

        # State tracking
        self._latest_twist = Twist()
        self._latest_pose = None  # (x, y, yaw)
        self._latest_status = None  # MissionStatus
        self._status_event = threading.Event()
        self._last_event_msg = ""
        self._recovery_count = 0
        self._nav_start_mono = None
        self._active_mission_id = None
        self._active_goal_lock = threading.Lock()
        self._preempt_seq = 0
        self._last_nav_state = "idle"

        # Clients to ONS2 mission_manager
        self._start_mission_cli = self.create_client(
            StartMission, "/waypoint_manager/start_mission", callback_group=self._cb_group
        )
        self._pause_cli = self.create_client(
            Trigger, "/waypoint_manager/pause", callback_group=self._cb_group
        )
        self._resume_cli = self.create_client(
            Trigger, "/waypoint_manager/resume", callback_group=self._cb_group
        )
        self._cancel_cli = self.create_client(
            Trigger, "/waypoint_manager/cancel", callback_group=self._cb_group
        )

        # Publishers expected by bxi_nav_gateway / mobile App
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._nav_pose_pub = self.create_publisher(NavPose, "/nav/pose", latched_qos)
        self._nav_status_pub = self.create_publisher(NavStatus, "/nav/status", latched_qos)
        self._initialpose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self._debug_plan_pub = self.create_publisher(Path, "/debug/plan", latched_qos)
        self._debug_local_plan_pub = self.create_publisher(Path, "/debug/local_plan", 5)
        self._global_costmap_pub = self.create_publisher(
            OccupancyGrid, "/global_costmap/costmap", latched_qos
        )
        self._local_costmap_pub = self.create_publisher(
            OccupancyGrid, "/local_costmap/costmap", latched_qos
        )
        self._footprint_pub = self.create_publisher(
            PolygonStamped, "/local_costmap/footprint", 5
        )
        self._neupan_stop_pub = self.create_publisher(Empty, "/neupan/stop", 1)

        # Subscriptions from robot & ONS2 stack
        self.create_subscription(
            Odometry, self._odom_topic, self._on_odom, 20, callback_group=self._cb_group
        )
        self.create_subscription(
            MissionStatus,
            "/waypoint_manager/status",
            self._on_mission_status,
            latched_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            MissionEvent,
            "/waypoint_manager/mission_feedback",
            self._on_mission_event,
            20,
            callback_group=self._cb_group,
        )
        # Visualization mirrors -> App topics
        self.create_subscription(
            Path,
            "/waypoint_mission/global_path_vis",
            self._on_global_path,
            latched_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Path,
            "/initial_path",
            self._on_global_path,
            latched_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Path,
            "/neupan_plan",
            self._on_local_plan,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            OccupancyGrid,
            "/inflated_map",
            self._on_inflated_map,
            latched_qos,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            OccupancyGrid,
            "/sliding_map",
            self._on_sliding_map,
            latched_qos,
            callback_group=self._cb_group,
        )

        # Services expected by mobile App / TourRunner
        self._pause_srv = self.create_service(
            SetBool, "/nav/pause", self._handle_pause, callback_group=self._cb_group
        )
        self._init_srv = self.create_service(
            SetInitialPose, "/nav/init", self._handle_set_initial_pose, callback_group=self._cb_group
        )
        self._clear_local_srv = self.create_service(
            ClearEntireCostmap,
            "/local_costmap/clear_entirely_local_costmap",
            lambda _req, resp: resp,
            callback_group=self._cb_group,
        )
        self._clear_global_srv = self.create_service(
            ClearEntireCostmap,
            "/global_costmap/clear_entirely_global_costmap",
            lambda _req, resp: resp,
            callback_group=self._cb_group,
        )

        # Action servers expected by mobile App / TourRunner
        self._goto_server = ActionServer(
            self,
            NavGoto,
            "/nav/goto",
            execute_callback=self._execute_goto,
            goal_callback=lambda _req: GoalResponse.ACCEPT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )
        self._waypoints_server = ActionServer(
            self,
            FollowWaypoints,
            "/nav/follow_waypoints",
            execute_callback=self._execute_follow_waypoints,
            goal_callback=lambda req: GoalResponse.ACCEPT if req.waypoints else GoalResponse.REJECT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=self._cb_group,
        )

        # Periodic pose (20 Hz), footprint (4 Hz), and status (5 Hz) timers
        self._pose_timer = self.create_timer(0.05, self._publish_pose_tick, callback_group=self._cb_group)
        self._footprint_timer = self.create_timer(0.25, self._publish_footprint_tick, callback_group=self._cb_group)
        self._status_timer = self.create_timer(0.20, self._publish_status_tick, callback_group=self._cb_group)

        self.get_logger().info(
            "[ons2_app_gateway] ready: /nav/goto, /nav/follow_waypoints, /nav/pause, /nav/init -> ONS2 mission_manager"
        )

    # ------------------------------------------------------------------
    # Subscriptions & mirrors
    # ------------------------------------------------------------------
    def _on_odom(self, msg: Odometry):
        self._latest_twist = msg.twist.twist

    def _on_global_path(self, msg: Path):
        if msg.poses:
            self._debug_plan_pub.publish(msg)

    def _on_local_plan(self, msg: Path):
        self._debug_local_plan_pub.publish(msg)

    def _on_inflated_map(self, msg: OccupancyGrid):
        self._global_costmap_pub.publish(msg)

    def _on_sliding_map(self, msg: OccupancyGrid):
        self._local_costmap_pub.publish(msg)

    def _on_mission_status(self, msg: MissionStatus):
        changed = False
        with self._lock:
            prev = self._latest_status.state if self._latest_status is not None else None
            self._latest_status = msg
            changed = (msg.state != prev)
        self._status_event.set()
        if changed:
            self._publish_status_tick()

    def _on_mission_event(self, msg: MissionEvent):
        with self._lock:
            if msg.message:
                self._last_event_msg = f"{msg.event}: {msg.message}"
            else:
                self._last_event_msg = msg.event
            if msg.event in ("REPLANNING", "RECOVERY_COMMIT", "PLANNING_RETRY"):
                self._recovery_count += 1
        self._status_event.set()

    # ------------------------------------------------------------------
    # Periodic pose, footprint, status publishers
    # ------------------------------------------------------------------
    def _publish_pose_tick(self):
        try:
            ts = self._tf_buffer.lookup_transform(
                self._map_frame, self._base_frame, rclpy.time.Time()
            )
        except Exception:
            return
        x = float(ts.transform.translation.x)
        y = float(ts.transform.translation.y)
        yaw = float(_quat_to_yaw(ts.transform.rotation))
        self._latest_pose = (x, y, yaw)

        msg = NavPose()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.x = x
        msg.y = y
        msg.yaw = yaw
        msg.twist = self._latest_twist
        self._nav_pose_pub.publish(msg)

    def _publish_footprint_tick(self):
        pose = self._latest_pose
        if pose is None:
            return
        rx, ry, ryaw = pose
        c, s = math.cos(ryaw), math.sin(ryaw)
        hl, hw = self.FOOTPRINT_HALF_L, self.FOOTPRINT_HALF_W
        corners = ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))
        poly = PolygonStamped()
        poly.header.frame_id = self._map_frame
        poly.header.stamp = self.get_clock().now().to_msg()
        poly.polygon.points = [
            Point32(x=float(rx + c * lx - s * ly), y=float(ry + s * lx + c * ly), z=0.0)
            for lx, ly in corners
        ]
        self._footprint_pub.publish(poly)

    def _map_mission_state(self, st: str) -> str:
        if st in ("NAVIGATING", "ARRIVED", "ALIGNING", "DWELLING", "RETURNING_HOME", "DYNAMIC", "DYNAMIC_SEARCHING"):
            return "pursuing"
        if st == "PAUSED":
            return "paused"
        if st == "COMPLETED":
            return "succeeded"
        if st == "CANCELLED":
            return "canceled"
        if st == "FAILED":
            return "failed"
        return "idle"

    def _publish_status_tick(self):
        with self._lock:
            ms = self._latest_status
            rec = self._recovery_count
            start_t = self._nav_start_mono

        msg = NavStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        if ms is None:
            msg.state = "idle"
            msg.distance_remaining = 0.0
            msg.estimated_time_remaining = 0.0
            msg.navigation_time = 0.0
            msg.number_of_recoveries = 0
        else:
            state = self._map_mission_state(ms.state)
            msg.state = state
            dist = float(max(0.0, ms.distance_to_target_m))
            msg.distance_remaining = dist if state in ("starting", "pursuing", "paused") else 0.0
            msg.estimated_time_remaining = (dist / 0.35) if state == "pursuing" else 0.0
            msg.navigation_time = (
                float(time.monotonic() - start_t)
                if (start_t is not None and state in ("starting", "pursuing", "paused"))
                else 0.0
            )
            msg.number_of_recoveries = int(rec)
            self._last_nav_state = state
        self._nav_status_pub.publish(msg)

    # ------------------------------------------------------------------
    # Sync service helper (safe inside ReentrantCallbackGroup)
    # ------------------------------------------------------------------
    def _call_service_sync(self, client, req, timeout_sec: float = 5.0):
        if not client.wait_for_service(timeout_sec=min(timeout_sec, 3.0)):
            return None
        fut = client.call_async(req)
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not fut.done():
            return None
        return fut.result()

    def _cancel_active_mission(self):
        self._neupan_stop_pub.publish(Empty())
        self._call_service_sync(self._cancel_cli, Trigger.Request(), timeout_sec=3.0)
        empty = Path()
        empty.header.frame_id = self._map_frame
        empty.header.stamp = self.get_clock().now().to_msg()
        self._debug_local_plan_pub.publish(empty)

    # ------------------------------------------------------------------
    # Services: /nav/pause & /nav/init
    # ------------------------------------------------------------------
    def _handle_pause(self, request: SetBool.Request, response: SetBool.Response):
        cli = self._pause_cli if request.data else self._resume_cli
        res = self._call_service_sync(cli, Trigger.Request(), timeout_sec=3.0)
        if res is None:
            response.success = False
            response.message = "mission_manager pause/resume service unavailable"
        else:
            response.success = bool(res.success)
            response.message = str(res.message)
        return response

    def _handle_set_initial_pose(
        self, request: SetInitialPose.Request, response: SetInitialPose.Response
    ):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._map_frame
        msg.pose.pose.position.x = float(request.x)
        msg.pose.pose.position.y = float(request.y)
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = float(math.sin(request.yaw / 2.0))
        msg.pose.pose.orientation.w = float(math.cos(request.yaw / 2.0))
        if len(request.covariance) == 36:
            msg.pose.covariance = [float(v) for v in request.covariance]
        else:
            cov = [0.0] * 36
            cov[0] = 0.25
            cov[7] = 0.25
            cov[35] = 0.0685
            msg.pose.covariance = cov
        self._initialpose_pub.publish(msg)
        response.success = True
        response.message = "initial pose published"
        return response

    # ------------------------------------------------------------------
    # Shared mission runner for /nav/goto & /nav/follow_waypoints
    # ------------------------------------------------------------------
    def _run_mission(self, goal_handle, waypoints, temporary: bool, publish_fb):
        with self._lock:
            self._preempt_seq += 1
            my_seq = self._preempt_seq
        self._status_event.set()
        with self._active_goal_lock:
            with self._lock:
                if my_seq != self._preempt_seq:
                    return "CANCELLED", "preempted before start", 0, 0.0, 0
            # Cancel any lingering mission cleanly before starting a new one
            with self._lock:
                st = self._latest_status.state if self._latest_status else "IDLE"
            if st not in ("IDLE", "COMPLETED", "CANCELLED", "FAILED"):
                self._cancel_active_mission()
                time.sleep(0.15)

            req = StartMission.Request()
            req.waypoints = waypoints
            req.loop = False
            req.temporary = temporary

            res = self._call_service_sync(self._start_mission_cli, req, timeout_sec=6.0)
            if res is None or not res.success:
                err = res.message if res is not None else "mission_manager start_mission unavailable"
                self.get_logger().error(f"[ons2_app_gateway] start_mission failed: {err}")
                return "FAILED", err, 0, 0.0, 0

            mission_id = str(res.mission_id)
            start_mono = time.monotonic()
            with self._lock:
                self._active_mission_id = mission_id
                self._recovery_count = 0
                self._last_event_msg = ""
                self._nav_start_mono = start_mono

            start_msg = NavStatus()
            start_msg.header.stamp = self.get_clock().now().to_msg()
            start_msg.header.frame_id = self._map_frame
            start_msg.state = "starting"
            self._nav_status_pub.publish(start_msg)
            self.get_logger().info(
                f"[ons2_app_gateway] mission started id={mission_id} waypoints={len(waypoints)}"
            )

            seen_running = False
            while rclpy.ok():
                with self._lock:
                    preempted = (my_seq != self._preempt_seq)
                if preempted:
                    self._cancel_active_mission()
                    return "CANCELLED", "preempted by newer goal", self._recovery_count, time.monotonic() - start_mono, 0
                if goal_handle.is_cancel_requested:
                    self._cancel_active_mission()
                    elapsed = time.monotonic() - start_mono
                    with self._lock:
                        rec = self._recovery_count
                        idx = int(self._latest_status.current_waypoint_idx) if self._latest_status else 0
                    return "CANCELLED", "canceled", rec, elapsed, idx

                self._status_event.clear()
                with self._lock:
                    ms = self._latest_status
                    rec = self._recovery_count
                    ev_msg = self._last_event_msg

                elapsed = time.monotonic() - start_mono
                if ms is not None and ms.mission_id == mission_id:
                    st = ms.state
                    if st in ("NAVIGATING", "ARRIVED", "ALIGNING", "DWELLING", "PAUSED"):
                        seen_running = True
                    publish_fb(ms, elapsed, rec)

                    if st == "COMPLETED":
                        return "COMPLETED", "reached", rec, elapsed, len(waypoints)
                    if st == "FAILED":
                        return "FAILED", (ev_msg or "planning_failed"), rec, elapsed, int(ms.current_waypoint_idx)
                    if st == "CANCELLED":
                        return "CANCELLED", (ev_msg or "canceled"), rec, elapsed, int(ms.current_waypoint_idx)
                    if st == "IDLE" and seen_running:
                        return "COMPLETED", "completed", rec, elapsed, len(waypoints)
                elif ms is not None and seen_running and ms.mission_id != mission_id:
                    return "CANCELLED", "preempted by another mission", rec, elapsed, 0

                self._status_event.wait(timeout=0.1)

            self._cancel_active_mission()
            return "FAILED", "shutdown", 0, time.monotonic() - start_mono, 0

    def _execute_goto(self, goal_handle):
        g = goal_handle.request
        wp = Waypoint()
        wp.x = float(g.x)
        wp.y = float(g.y)
        wp.yaw = float(g.yaw)
        wp.dwell_sec = 0.0
        wp.name = "app_goto"

        fb = NavGoto.Feedback()
        def _pub_fb(ms: MissionStatus, elapsed: float, rec: int):
            dist = float(max(0.0, ms.distance_to_target_m))
            fb.distance_remaining = dist
            fb.estimated_time_remaining = dist / 0.35
            fb.navigation_time = float(elapsed)
            fb.number_of_recoveries = int(rec)
            goal_handle.publish_feedback(fb)

        outcome, msg, rec, elapsed, _ = self._run_mission(
            goal_handle, [wp], temporary=False, publish_fb=_pub_fb
        )
        result = NavGoto.Result()
        result.number_of_recoveries = int(rec)
        result.total_time = float(elapsed)
        result.message = str(msg)
        # Guarantee TourRunner receives the terminal /nav/status before Action result
        term_msg = NavStatus()
        term_msg.header.stamp = self.get_clock().now().to_msg()
        term_msg.header.frame_id = self._map_frame
        term_msg.number_of_recoveries = int(rec)
        if outcome == "COMPLETED":
            term_msg.state = "succeeded"
            self._nav_status_pub.publish(term_msg)
            result.success = True
            goal_handle.succeed()
        elif outcome == "CANCELLED":
            term_msg.state = "canceled"
            self._nav_status_pub.publish(term_msg)
            result.success = False
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
        else:
            term_msg.state = "failed"
            self._nav_status_pub.publish(term_msg)
            result.success = False
            goal_handle.abort()
        return result

    def _execute_follow_waypoints(self, goal_handle):
        wps = []
        for idx, p in enumerate(goal_handle.request.waypoints):
            wp = Waypoint()
            wp.x = float(p.x)
            wp.y = float(p.y)
            wp.yaw = float(p.theta)
            wp.dwell_sec = 0.0
            wp.name = f"wp_{idx}"
            wps.append(wp)

        fb = FollowWaypoints.Feedback()
        def _pub_fb(ms: MissionStatus, _elapsed: float, _rec: int):
            dist = float(max(0.0, ms.distance_to_target_m))
            fb.current_index = int(ms.current_waypoint_idx)
            fb.distance_remaining = dist
            fb.estimated_time_remaining = dist / 0.35
            goal_handle.publish_feedback(fb)

        outcome, msg, _rec, _elapsed, idx = self._run_mission(
            goal_handle, wps, temporary=False, publish_fb=_pub_fb
        )
        result = FollowWaypoints.Result()
        result.message = str(msg)
        if outcome == "COMPLETED":
            result.success = True
            result.completed_count = len(wps)
            result.failed_index = 0
            goal_handle.succeed()
        elif outcome == "CANCELLED":
            result.success = False
            result.completed_count = int(idx)
            result.failed_index = int(idx)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.abort()
        else:
            result.success = False
            result.completed_count = int(idx)
            result.failed_index = int(idx)
            goal_handle.abort()
        return result


def main():
    rclpy.init()
    node = Ons2AppGatewayNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def _sig(_signum, _frame):
        try:
            node._cancel_active_mission()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()

    signal.signal(signal.SIGTERM, _sig)
    signal.signal(signal.SIGINT, _sig)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            executor.shutdown()
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
