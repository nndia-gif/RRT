import math
import random
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan


class TurtleBot3RRT(Node):
    def __init__(self):
        super().__init__('turtlebot3_rrt')

        # Parameter dasar RRT (bisa diubah saat ros2 run)
        self.declare_parameter('use_rrt_star', True)
        self.declare_parameter('eta', 0.30)          # Panjang langkah pohon (m)
        self.declare_parameter('goal_bias', 0.15)    # Peluang sampling ke arah goal
        self.declare_parameter('max_iter', 500)
        self.declare_parameter('safe_radius', 0.22)  # Radius aman dari obstacle (m)

        self.use_rrt_star = self.get_parameter('use_rrt_star').value
        self.eta = self.get_parameter('eta').value
        self.goal_bias = self.get_parameter('goal_bias').value
        self.max_iter = self.get_parameter('max_iter').value
        self.safe_radius = self.get_parameter('safe_radius').value

        self.pose = None          # (x, y, theta)
        self.goal = None          # (gx, gy)
        self.obstacles = []       # Daftar titik rintangan (ox, oy) dari LiDAR
        self.path = []            # Daftar waypoint hasil RRT [(x, y), ...]
        self.wp_index = 0

        # Subscriber sensor & goal dari RViz2
        self.create_subscription(Odometry, '/odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)

        # Deteksi tipe /cmd_vel di ROS 2 Jazzy (TwistStamped atau Twist)
        subs = self.get_subscriptions_info_by_topic('/cmd_vel')
        self.use_stamped = any('TwistStamped' in s.topic_type for s in subs) or not subs
        msg_cls = TwistStamped if self.use_stamped else Twist
        self.cmd_pub = self.create_publisher(msg_cls, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)

        self.create_timer(0.1, self.control_loop)
        self.send_vel(0.0, 0.0) 
        self.get_logger().info('RRT Navigator siap. Pilih target lewat "2D Goal Pose" di RViz2.')

    def odom_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (x, y, yaw)

    def scan_cb(self, msg):
        if self.pose is None:
            return
        rx, ry, rtheta = self.pose
        obs = []
        # Ambil tiap 3 beam LiDAR agar komputasi ringan
        for i in range(0, len(msg.ranges), 3):
            r = msg.ranges[i]
            if msg.range_min < r < min(msg.range_max, 3.5):
                angle = rtheta + msg.angle_min + i * msg.angle_increment
                obs.append((rx + r * math.cos(angle), ry + r * math.sin(angle)))
        self.obstacles = obs

    def goal_cb(self, msg):
        self.goal = (msg.pose.position.x, msg.pose.position.y)
        self.send_vel(0.0, 0.0)
        self.get_logger().info(f'Goal diterima: ({self.goal[0]:.2f}, {self.goal[1]:.2f})')
        self.plan_rrt()

    def is_collision_free(self, p1, p2):
        dx, dy = p2[0] - p1[0], p2[1] - p1[1]
        seg_len_sq = dx * dx + dy * dy
        for ox, oy in self.obstacles:
            if seg_len_sq == 0:
                d = math.hypot(ox - p1[0], oy - p1[1])
            else:
                t = max(0.0, min(1.0, ((ox - p1[0]) * dx + (oy - p1[1]) * dy) / seg_len_sq))
                d = math.hypot(ox - (p1[0] + t * dx), oy - (p1[1] + t * dy))
            if d < self.safe_radius:
                return False
        return True

    def plan_rrt(self):
        if self.pose is None or self.goal is None:
            return

        start = (self.pose[0], self.pose[1])
        goal = self.goal
        # Setiap simpul disimpan sebagai dict: {'pos': (x, y), 'parent': idx, 'cost': float}
        tree = [{'pos': start, 'parent': None, 'cost': 0.0}]

        min_x, max_x = min(start[0], goal[0]) - 2.0, max(start[0], goal[0]) + 2.0
        min_y, max_y = min(start[1], goal[1]) - 2.0, max(start[1], goal[1]) + 2.0
        goal_idx = None

        for _ in range(self.max_iter):
            # 1. Random sampling + goal bias
            if random.random() < self.goal_bias:
                x_rand = goal
            else:
                x_rand = (random.uniform(min_x, max_x), random.uniform(min_y, max_y))

            # 2. Nearest neighbor
            near_idx = min(
                range(len(tree)),
                key=lambda i: math.hypot(tree[i]['pos'][0] - x_rand[0], tree[i]['pos'][1] - x_rand[1])
            )
            x_near = tree[near_idx]['pos']

            # 3. Steering sejauh eta
            dist = math.hypot(x_rand[0] - x_near[0], x_rand[1] - x_near[1])
            if dist == 0:
                continue
            step = min(self.eta, dist)
            theta = math.atan2(x_rand[1] - x_near[1], x_rand[0] - x_near[0])
            x_new = (x_near[0] + step * math.cos(theta), x_near[1] + step * math.sin(theta))

            # 4. Collision checking
            if not self.is_collision_free(x_near, x_new):
                continue

            best_parent = near_idx
            best_cost = tree[near_idx]['cost'] + step

            # Optimasi RRT* (pilih parent terbaik & rewiring)
            if self.use_rrt_star:
                radius = self.eta * 2.2
                neighbors = [
                    i for i, n in enumerate(tree)
                    if math.hypot(n['pos'][0] - x_new[0], n['pos'][1] - x_new[1]) <= radius
                ]
                for i in neighbors:
                    c = tree[i]['cost'] + math.hypot(tree[i]['pos'][0] - x_new[0], tree[i]['pos'][1] - x_new[1])
                    if c < best_cost and self.is_collision_free(tree[i]['pos'], x_new):
                        best_parent = i
                        best_cost = c

                new_idx = len(tree)
                tree.append({'pos': x_new, 'parent': best_parent, 'cost': best_cost})

                for i in neighbors:
                    if i == best_parent:
                        continue
                    new_c = best_cost + math.hypot(x_new[0] - tree[i]['pos'][0], x_new[1] - tree[i]['pos'][1])
                    if new_c < tree[i]['cost'] and self.is_collision_free(x_new, tree[i]['pos']):
                        tree[i]['parent'] = new_idx
                        tree[i]['cost'] = new_c
            else:
                new_idx = len(tree)
                tree.append({'pos': x_new, 'parent': best_parent, 'cost': best_cost})

            # Cek apakah sudah dekat dengan goal
            if math.hypot(x_new[0] - goal[0], x_new[1] - goal[1]) <= self.eta:
                if self.is_collision_free(x_new, goal):
                    goal_idx = len(tree)
                    tree.append({'pos': goal, 'parent': new_idx, 'cost': best_cost})
                    if not self.use_rrt_star:
                        break

        # Telusuri jalur dari goal ke start (atau node terdekat jika belum sampai)
        if goal_idx is None:
            goal_idx = min(
                range(len(tree)),
                key=lambda i: math.hypot(tree[i]['pos'][0] - goal[0], tree[i]['pos'][1] - goal[1])
            )

        raw_path = []
        curr = goal_idx
        while curr is not None:
            raw_path.append(tree[curr]['pos'])
            curr = tree[curr]['parent']
        raw_path.reverse()

        # Path Query (hapus waypoint berlebih yang lurus & aman)
        self.path = self.prune_path(raw_path)
        self.wp_index = 1 if len(self.path) > 1 else 0
        self.publish_path()
        self.get_logger().info(f'Jalur ditemukan ({len(self.path)} waypoint, {len(tree)} node).')

    def prune_path(self, path):
        if len(path) <= 2:
            return path
        pruned = [path[0]]
        i = 0
        while i < len(path) - 1:
            j = len(path) - 1
            while j > i + 1 and not self.is_collision_free(path[i], path[j]):
                j -= 1
            pruned.append(path[j])
            i = j
        return pruned

    def publish_path(self):
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        for wx, wy in self.path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def send_vel(self, v, omega):
        if self.use_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x = float(v)
            msg.twist.angular.z = float(omega)
        else:
            msg = Twist()
            msg.linear.x = float(v)
            msg.angular.z = float(omega)
        self.cmd_pub.publish(msg)

    def control_loop(self):
        if self.pose is None or self.goal is None or not self.path:
            return

        rx, ry, rtheta = self.pose

        # Berhenti jika sudah sampai goal akhir
        if math.hypot(self.goal[0] - rx, self.goal[1] - ry) < 0.15:
            self.send_vel(0.0, 0.0)
            self.get_logger().info('Goal tercapai!', once=True)
            return

        # Replan otomatis jika segmen menuju waypoint terhalang obstacle baru
        target = self.path[self.wp_index]
        if not self.is_collision_free((rx, ry), target):
            self.plan_rrt()
            return

        # Pindah ke waypoint berikutnya jika sudah dekat
        if math.hypot(target[0] - rx, target[1] - ry) < 0.18 and self.wp_index < len(self.path) - 1:
            self.wp_index += 1
            target = self.path[self.wp_index]

        # Kontrol proporsional sederhana menuju waypoint (v & omega)
        angle_to_target = math.atan2(target[1] - ry, target[0] - rx)
        err_theta = math.atan2(math.sin(angle_to_target - rtheta), math.cos(angle_to_target - rtheta))

        if abs(err_theta) > 0.45:
            # Putar di tempat dulu agar menghadap waypoint
            self.send_vel(0.0, max(-1.2, min(1.2, 1.5 * err_theta)))
        else:
            dist = math.hypot(target[0] - rx, target[1] - ry)
            v = min(0.18, 0.5 * dist + 0.05)
            omega = max(-1.2, min(1.2, 1.8 * err_theta))
            self.send_vel(v, omega)


def main():
    rclpy.init()
    node = TurtleBot3RRT()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_vel(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
