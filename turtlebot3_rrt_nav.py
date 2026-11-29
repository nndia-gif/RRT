#!/usr/bin/env python3
"""
Implementasi RRT & RRT* sebagai Global Path Planner pada ROS 2 Jazzy (TurtleBot3 Burger)
Dilengkapi kompatibilitas otomatis ROS 2 Jazzy:
- QoS SensorData (BEST_EFFORT) untuk topic /scan dari Gazebo Bridge
- Deteksi otomatis tipe pesan /cmd_vel (TwistStamped vs Twist pada ROS 2 Jazzy)
- Diagnostic log agar mudah melacak status sensor, goal, RRT, dan kecepatan roda
"""

import math
import random
import time
from typing import List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan


class DifferentialDriveKinematics:
    """Model kinematika roda diferensial untuk TurtleBot3 Burger."""

    def __init__(self, wheel_separation: float = 0.160, wheel_radius: float = 0.033):
        self.L = wheel_separation
        self.R = wheel_radius

    @staticmethod
    def update_odometry(
        x: float, y: float, theta: float, v: float, omega: float, dt: float
    ) -> Tuple[float, float, float]:
        delta_s = v * dt
        delta_theta = omega * dt
        new_x = x + delta_s * math.cos(theta + delta_theta / 2.0)
        new_y = y + delta_s * math.sin(theta + delta_theta / 2.0)
        new_theta = math.atan2(
            math.sin(theta + delta_theta), math.cos(theta + delta_theta)
        )
        return new_x, new_y, new_theta


class Costmap2D:
    """Peta okupansi 2D dengan inflation radius sebagai area terlarang bagi RRT."""

    FREE = 0
    INFLATION = 50
    LETHAL_OBSTACLE = 100

    def __init__(
        self,
        size_meters: float = 8.0,
        resolution: float = 0.08,
        robot_radius: float = 0.105,
        inflation_radius: float = 0.20,
    ):
        self.size_meters = size_meters
        self.resolution = resolution
        self.grid_dim = int(size_meters / resolution)
        self.robot_radius = robot_radius
        self.inflation_radius = inflation_radius
        self.origin_x = -size_meters / 2.0
        self.origin_y = -size_meters / 2.0
        self.grid = [[self.FREE for _ in range(self.grid_dim)] for _ in range(self.grid_dim)]

    def world_to_grid(self, wx: float, wy: float) -> Optional[Tuple[int, int]]:
        gx = int((wx - self.origin_x) / self.resolution)
        gy = int((wy - self.origin_y) / self.resolution)
        if 0 <= gx < self.grid_dim and 0 <= gy < self.grid_dim:
            return gx, gy
        return None

    def is_point_free(self, wx: float, wy: float) -> bool:
        cell = self.world_to_grid(wx, wy)
        if cell is None:
            return False
        return self.grid[cell[1]][cell[0]] < self.LETHAL_OBSTACLE

    def update_from_lidar(
        self,
        robot_x: float,
        robot_y: float,
        robot_theta: float,
        ranges: List[float],
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
    ):
        self.origin_x = robot_x - self.size_meters / 2.0
        self.origin_y = robot_y - self.size_meters / 2.0
        self.grid = [[self.FREE for _ in range(self.grid_dim)] for _ in range(self.grid_dim)]

        lethal_cells = []
        for idx, dist in enumerate(ranges):
            if math.isinf(dist) or math.isnan(dist) or not (range_min < dist < range_max):
                continue
            beam_angle = robot_theta + angle_min + idx * angle_increment
            ox = robot_x + dist * math.cos(beam_angle)
            oy = robot_y + dist * math.sin(beam_angle)
            cell = self.world_to_grid(ox, oy)
            if cell is not None:
                gx, gy = cell
                self.grid[gy][gx] = self.LETHAL_OBSTACLE
                lethal_cells.append((gx, gy))

        inflate_cells = int(math.ceil(self.inflation_radius / self.resolution))
        for lx, ly in lethal_cells:
            for dy in range(-inflate_cells, inflate_cells + 1):
                for dx in range(-inflate_cells, inflate_cells + 1):
                    nx, ny = lx + dx, ly + dy
                    if 0 <= nx < self.grid_dim and 0 <= ny < self.grid_dim:
                        if self.grid[ny][nx] == self.LETHAL_OBSTACLE:
                            continue
                        dist_m = math.hypot(dx, dy) * self.resolution
                        if dist_m <= self.robot_radius:
                            self.grid[ny][nx] = self.LETHAL_OBSTACLE
                        elif dist_m <= self.inflation_radius:
                            cost = int(
                                self.INFLATION
                                * (
                                    1.0
                                    - (dist_m - self.robot_radius)
                                    / (self.inflation_radius - self.robot_radius + 1e-6)
                                )
                            )
                            self.grid[ny][nx] = max(self.grid[ny][nx], max(10, cost))

        # Pastikan posisi pusat robot sendiri tidak terkunci oleh noise sensor jarak sangat dekat
        robot_cell = self.world_to_grid(robot_x, robot_y)
        if robot_cell is not None:
            self.grid[robot_cell[1]][robot_cell[0]] = self.FREE


class RRTNode:
    def __init__(self, x: float, y: float):
        self.x = x
        self.y = y
        self.parent: Optional["RRTNode"] = None
        self.cost: float = 0.0


class RRTGlobalPlanner:
    """Global Planner berbasis RRT / RRT* + Path Query."""

    def __init__(
        self,
        step_size: float = 0.30,
        goal_bias: float = 0.12,
        goal_threshold: float = 0.25,
        max_iter: int = 700,
        use_rrt_star: bool = True,
        gamma_rrt_star: float = 1.5,
        apply_path_query: bool = True,
    ):
        self.eta = step_size
        self.goal_bias = goal_bias
        self.goal_threshold = goal_threshold
        self.max_iter = max_iter
        self.use_rrt_star = use_rrt_star
        self.gamma = gamma_rrt_star
        self.apply_path_query = apply_path_query
        self.last_stats = {
            "iterations": 0,
            "accepted_nodes": 0,
            "rejected_nodes": 0,
            "path_length": 0.0,
        }

    @staticmethod
    def _dist(n1: RRTNode, n2: RRTNode) -> float:
        return math.hypot(n2.x - n1.x, n2.y - n1.y)

    def _sample(
        self, goal: RRTNode, min_x: float, max_x: float, min_y: float, max_y: float
    ) -> RRTNode:
        if random.random() < self.goal_bias:
            return RRTNode(goal.x, goal.y)
        return RRTNode(random.uniform(min_x, max_x), random.uniform(min_y, max_y))

    def _nearest(self, nodes: List[RRTNode], rand_node: RRTNode) -> RRTNode:
        return min(nodes, key=lambda n: self._dist(n, rand_node))

    def _steer(self, from_node: RRTNode, to_node: RRTNode) -> RRTNode:
        d = self._dist(from_node, to_node)
        if d == 0.0:
            return RRTNode(from_node.x, from_node.y)
        step = min(self.eta, d)
        theta = math.atan2(to_node.y - from_node.y, to_node.x - from_node.x)
        new_node = RRTNode(
            from_node.x + step * math.cos(theta),
            from_node.y + step * math.sin(theta),
        )
        new_node.parent = from_node
        new_node.cost = from_node.cost + step
        return new_node

    @staticmethod
    def _is_segment_free(costmap: Costmap2D, n1: RRTNode, n2: RRTNode) -> bool:
        dist = math.hypot(n2.x - n1.x, n2.y - n1.y)
        steps = max(2, int(math.ceil(dist / (costmap.resolution * 0.5))))
        for i in range(1, steps + 1):
            t = i / float(steps)
            px = n1.x + t * (n2.x - n1.x)
            py = n1.y + t * (n2.y - n1.y)
            if not costmap.is_point_free(px, py):
                return False
        return True

    def _near_nodes(self, nodes: List[RRTNode], new_node: RRTNode) -> List[RRTNode]:
        n = len(nodes) + 1
        radius = min(self.gamma * math.sqrt(math.log(n) / n), self.eta * 2.5)
        return [node for node in nodes if self._dist(node, new_node) <= radius]

    def _propagate_cost(self, nodes: List[RRTNode], parent: RRTNode):
        for node in nodes:
            if node.parent is parent:
                node.cost = parent.cost + self._dist(parent, node)
                self._propagate_cost(nodes, node)

    def _smooth_path(self, costmap: Costmap2D, path: List[RRTNode]) -> List[RRTNode]:
        if len(path) <= 2:
            return path
        smoothed = [path[0]]
        idx = 0
        while idx < len(path) - 1:
            next_idx = len(path) - 1
            while next_idx > idx + 1:
                if self._is_segment_free(costmap, path[idx], path[next_idx]):
                    break
                next_idx -= 1
            smoothed.append(path[next_idx])
            idx = next_idx
        return smoothed

    def plan(
        self,
        costmap: Costmap2D,
        start_world: Tuple[float, float],
        goal_world: Tuple[float, float],
    ) -> List[Tuple[float, float]]:
        start_node = RRTNode(*start_world)
        goal_node = RRTNode(*goal_world)

        min_x = costmap.origin_x
        max_x = costmap.origin_x + costmap.size_meters
        min_y = costmap.origin_y
        max_y = costmap.origin_y + costmap.size_meters

        clamped_gx = max(min_x + 0.1, min(max_x - 0.1, goal_node.x))
        clamped_gy = max(min_y + 0.1, min(max_y - 0.1, goal_node.y))
        local_goal = RRTNode(clamped_gx, clamped_gy)

        nodes: List[RRTNode] = [start_node]
        rejected_count = 0
        goal_candidates: List[RRTNode] = []
        iters_used = 0

        for i in range(1, self.max_iter + 1):
            iters_used = i
            x_rand = self._sample(local_goal, min_x, max_x, min_y, max_y)
            x_near = self._nearest(nodes, x_rand)
            x_new = self._steer(x_near, x_rand)

            if not self._is_segment_free(costmap, x_near, x_new):
                rejected_count += 1
                continue

            if self.use_rrt_star:
                near_list = self._near_nodes(nodes, x_new)
                best_parent = x_near
                min_cost = x_near.cost + self._dist(x_near, x_new)

                for near in near_list:
                    c = near.cost + self._dist(near, x_new)
                    if c < min_cost and self._is_segment_free(costmap, near, x_new):
                        best_parent = near
                        min_cost = c

                x_new.parent = best_parent
                x_new.cost = min_cost
                nodes.append(x_new)

                for near in near_list:
                    if near is best_parent:
                        continue
                    new_cost = x_new.cost + self._dist(x_new, near)
                    if new_cost < near.cost and self._is_segment_free(costmap, x_new, near):
                        near.parent = x_new
                        near.cost = new_cost
                        self._propagate_cost(nodes, near)
            else:
                nodes.append(x_new)

            if self._dist(x_new, local_goal) <= self.goal_threshold:
                if self._is_segment_free(costmap, x_new, local_goal):
                    goal_candidates.append(x_new)
                    if not self.use_rrt_star:
                        break

        best_end: Optional[RRTNode] = None
        if goal_candidates:
            best_last = min(
                goal_candidates, key=lambda n: n.cost + self._dist(n, local_goal)
            )
            best_end = RRTNode(local_goal.x, local_goal.y)
            best_end.parent = best_last
            best_end.cost = best_last.cost + self._dist(best_last, best_end)
            nodes.append(best_end)
        elif len(nodes) > 1:
            best_end = min(nodes, key=lambda n: self._dist(n, local_goal))

        raw_path: List[RRTNode] = []
        curr = best_end
        while curr is not None:
            raw_path.append(curr)
            curr = curr.parent
        raw_path.reverse()

        final_nodes = (
            self._smooth_path(costmap, raw_path)
            if (self.apply_path_query and len(raw_path) > 2)
            else raw_path
        )

        waypoints = [(n.x, n.y) for n in final_nodes]
        if len(waypoints) < 2:
            waypoints = [start_world, (local_goal.x, local_goal.y)]

        path_len = sum(
            math.hypot(waypoints[k + 1][0] - waypoints[k][0], waypoints[k + 1][1] - waypoints[k][1])
            for k in range(len(waypoints) - 1)
        )
        self.last_stats = {
            "iterations": iters_used,
            "accepted_nodes": len(nodes),
            "rejected_nodes": rejected_count,
            "path_length": path_len,
        }
        return waypoints


class DWAController:
    """Local Controller DWA untuk mengikuti waypoint RRT/RRT*."""

    def __init__(
        self,
        max_v: float = 0.22,
        max_omega: float = 2.0,
        predict_time: float = 0.9,
        dt: float = 0.1,
    ):
        self.max_v = max_v
        self.max_omega = max_omega
        self.predict_time = predict_time
        self.dt = dt

    def compute_velocity(
        self,
        pose: Tuple[float, float, float],
        waypoint: Tuple[float, float],
        costmap: Costmap2D,
    ) -> Tuple[float, float]:
        x, y, theta = pose
        wx, wy = waypoint

        target_angle = math.atan2(wy - y, wx - x)
        angle_diff = math.atan2(
            math.sin(target_angle - theta), math.cos(target_angle - theta)
        )

        # Putar di tempat jika arah menghadap melenceng > 40 derajat
        if abs(angle_diff) > 0.70:
            omega = max(-self.max_omega, min(self.max_omega, 1.5 * angle_diff))
            return 0.0, omega

        best_score = -float("inf")
        best_cmd = (0.0, 0.0)

        v_samples = [0.04, 0.10, 0.16, self.max_v]
        omega_samples = [-1.6, -1.0, -0.5, -0.2, 0.0, 0.2, 0.5, 1.0, 1.6]

        for v in v_samples:
            for omega in omega_samples:
                sim_x, sim_y, sim_theta = x, y, theta
                collision = False
                clearance_penalty = 0.0
                steps = int(self.predict_time / self.dt)

                for _ in range(steps):
                    sim_x, sim_y, sim_theta = DifferentialDriveKinematics.update_odometry(
                        sim_x, sim_y, sim_theta, v, omega, self.dt
                    )
                    cell = costmap.world_to_grid(sim_x, sim_y)
                    if cell is not None:
                        c_val = costmap.grid[cell[1]][cell[0]]
                        if c_val >= costmap.LETHAL_OBSTACLE:
                            collision = True
                            break
                        clearance_penalty = max(clearance_penalty, c_val / 100.0)

                if collision:
                    continue

                dist_to_wp = math.hypot(wx - sim_x, wy - sim_y)
                heading_err = abs(
                    math.atan2(
                        math.sin(math.atan2(wy - sim_y, wx - sim_x) - sim_theta),
                        math.cos(math.atan2(wy - sim_y, wx - sim_x) - sim_theta),
                    )
                )

                score = (
                    -2.5 * dist_to_wp
                    - 1.2 * heading_err
                    + 1.0 * (v / self.max_v)
                    - 2.5 * clearance_penalty
                )
                if score > best_score:
                    best_score = score
                    best_cmd = (v, omega)

        return best_cmd


class TurtleBot3RRTNavigator(Node):
    """Node ROS 2 Jazzy dengan dukungan otomatis TwistStamped / Twist & QoS LiDAR."""

    def __init__(self):
        super().__init__("turtlebot3_rrt_navigator")

        self.declare_parameter("goal_x", 1.5)
        self.declare_parameter("goal_y", 0.0)
        self.declare_parameter("goal_tolerance", 0.15)
        self.declare_parameter("use_rrt_star", True)
        self.declare_parameter("step_size", 0.30)
        self.declare_parameter("goal_bias", 0.12)
        self.declare_parameter("max_iter", 600)
        self.declare_parameter("replan_interval", 1.0)
        # Mode cmd_vel: "auto" (deteksi otomatis), "stamped" (TwistStamped), atau "twist" (Twist)
        self.declare_parameter("cmd_vel_type", "auto")

        self.goal: Optional[Tuple[float, float]] = None
        self.goal_tolerance: float = self.get_parameter("goal_tolerance").value
        self.replan_interval: float = self.get_parameter("replan_interval").value

        use_star = self.get_parameter("use_rrt_star").value
        self.rrt_planner = RRTGlobalPlanner(
            step_size=self.get_parameter("step_size").value,
            goal_bias=self.get_parameter("goal_bias").value,
            max_iter=self.get_parameter("max_iter").value,
            use_rrt_star=use_star,
            apply_path_query=True,
        )
        self.costmap = Costmap2D(size_meters=8.0, resolution=0.08)
        self.local_controller = DWAController()

        self.pose: Optional[Tuple[float, float, float]] = None
        self.prev_pose: Optional[Tuple[float, float]] = None
        self.latest_scan: Optional[LaserScan] = None
        self.current_path: List[Tuple[float, float]] = []
        self.last_plan_time: float = 0.0
        self.last_diag_time: float = 0.0

        self.start_time: Optional[float] = None
        self.traveled_distance: float = 0.0
        self.min_obstacle_dist: float = float("inf")
        self.goal_reached_logged: bool = False

        # PENTING: Gunakan qos_profile_sensor_data (BEST_EFFORT) agar cocok dengan Gazebo ROS 2 Jazzy
        self.create_subscription(
            LaserScan, "/scan", self.scan_callback, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, "/odom", self.odom_callback, qos_profile_sensor_data
        )
        self.create_subscription(PoseStamped, "/goal_pose", self.goal_callback, 10)

        # Deteksi tipe pesan /cmd_vel di ROS 2 Jazzy (TwistStamped vs Twist)
        cmd_type_param = str(self.get_parameter("cmd_vel_type").value).lower()
        self.use_twist_stamped = self._detect_twist_stamped(cmd_type_param)

        if self.use_twist_stamped:
            self.cmd_vel_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        else:
            self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        self.path_pub = self.create_publisher(Path, "/planned_path", 10)
        self.timer = self.create_timer(0.1, self.control_loop)

        algo_name = "RRT*" if use_star else "RRT Standar"
        msg_type_name = "TwistStamped" if self.use_twist_stamped else "Twist"
        self.get_logger().info(
            f"Node {algo_name} aktif | /cmd_vel mode: {msg_type_name}. "
            "Silakan klik '2D Goal Pose' di RViz2 untuk menggerakkan robot..."
        )

    def _detect_twist_stamped(self, mode: str) -> bool:
        if mode == "stamped":
            return True
        if mode == "twist":
            return False
        # Cek info subscriber pada topic /cmd_vel yang sedang berjalan (Gazebo bridge)
        subs_info = self.get_subscriptions_info_by_topic("/cmd_vel")
        for info in subs_info:
            if "TwistStamped" in info.topic_type:
                return True
            if "Twist" in info.topic_type:
                return False
        # Default ROS 2 Jazzy turtlebot3_gazebo menggunakan TwistStamped
        return True

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg
        valid = [
            r for r in msg.ranges if not math.isinf(r) and not math.isnan(r) and r > msg.range_min
        ]
        if valid:
            self.min_obstacle_dist = min(self.min_obstacle_dist, min(valid))

    def odom_callback(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        theta = math.atan2(siny_cosp, cosy_cosp)

        if self.prev_pose is not None and not self.goal_reached_logged:
            self.traveled_distance += math.hypot(
                px - self.prev_pose[0], py - self.prev_pose[1]
            )
        self.prev_pose = (px, py)
        self.pose = (px, py, theta)

    def goal_callback(self, msg: PoseStamped):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.start_time = time.time()
        self.traveled_distance = 0.0
        self.current_path = []
        self.last_plan_time = 0.0
        self.goal_reached_logged = False
        self.get_logger().info(
            f"[GOAL DITERIMA] Target baru dari RViz2: x={self.goal[0]:.2f}, y={self.goal[1]:.2f}"
        )

    def publish_cmd_vel(self, v: float, omega: float):
        if self.use_twist_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "base_link"
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(omega)
            self.cmd_vel_pub.publish(msg)
        else:
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(omega)
            self.cmd_vel_pub.publish(msg)

    def publish_stop(self):
        self.publish_cmd_vel(0.0, 0.0)

    def publish_path(self, waypoints: List[Tuple[float, float]]):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "odom"
        for wx, wy in waypoints:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            path_msg.poses.append(ps)
        self.path_pub.publish(path_msg)

    def control_loop(self):
        now = time.time()

        # Log diagnostik setiap 2 detik jika belum ada sensor/odom/goal
        if self.pose is None or self.latest_scan is None or self.goal is None:
            if now - self.last_diag_time >= 2.0:
                self.last_diag_time = now
                self.get_logger().info(
                    f"[STATUS] /odom={'OK' if self.pose else 'MENUNGGU'} | "
                    f"/scan={'OK' if self.latest_scan else 'MENUNGGU'} | "
                    f"/goal_pose={'OK' if self.goal else 'MENUNGGU KLIK 2D GOAL POSE'}"
                )
            return

        if self.start_time is None:
            self.start_time = now

        rx, ry, rtheta = self.pose
        gx, gy = self.goal
        dist_to_goal = math.hypot(gx - rx, gy - ry)

        if dist_to_goal <= self.goal_tolerance:
            self.publish_stop()
            if not self.goal_reached_logged:
                elapsed = now - self.start_time
                stats = self.rrt_planner.last_stats
                self.get_logger().info(
                    "=== EVALUASI NAVIGASI RRT/RRT* (TURTLEBOT3) ===\n"
                    f"  Status           : GOAL TERCAPAI\n"
                    f"  Time to Goal     : {elapsed:.2f} detik\n"
                    f"  Jarak Tempuh     : {self.traveled_distance:.2f} meter\n"
                    f"  Min Clearance    : {self.min_obstacle_dist:.2f} meter\n"
                    f"  Iterasi RRT      : {stats['iterations']} "
                    f"(Diterima: {stats['accepted_nodes']}, Ditolak: {stats['rejected_nodes']})"
                )
                self.goal_reached_logged = True
            return

        self.costmap.update_from_lidar(
            robot_x=rx,
            robot_y=ry,
            robot_theta=rtheta,
            ranges=list(self.latest_scan.ranges),
            angle_min=self.latest_scan.angle_min,
            angle_increment=self.latest_scan.angle_increment,
            range_min=self.latest_scan.range_min,
            range_max=self.latest_scan.range_max,
        )

        path_blocked = any(
            not self.costmap.is_point_free(wx, wy) for wx, wy in self.current_path
        )
        if not self.current_path or path_blocked or (now - self.last_plan_time) >= self.replan_interval:
            self.current_path = self.rrt_planner.plan(self.costmap, (rx, ry), (gx, gy))
            self.last_plan_time = now
            self.publish_path(self.current_path)

        lookahead_wp = self.current_path[-1]
        for wp in self.current_path:
            if math.hypot(wp[0] - rx, wp[1] - ry) >= 0.35:
                lookahead_wp = wp
                break

        v_cmd, omega_cmd = self.local_controller.compute_velocity(
            self.pose, lookahead_wp, self.costmap
        )
        self.publish_cmd_vel(v_cmd, omega_cmd)


def main(args=None):
    rclpy.init(args=args)
    node = TurtleBot3RRTNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish_stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
