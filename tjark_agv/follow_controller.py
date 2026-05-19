import math
import time

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from tjark_agv.detection import deserialize_persons
from tjark_agv.geometry_utils import normalize_angle, clamp


class PIDController:
    def __init__(self, kp, ki, kd, max_integral):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.max_integral = max_integral
        self.integral = 0.0
        self.prev_error = 0.0
        self.output = 0.0

    def update(self, error, dt):
        if dt <= 0:
            return self.output
        self.integral += error * dt
        self.integral = clamp(self.integral, -self.max_integral, self.max_integral)
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        self.output = self.kp * error + self.ki * self.integral + self.kd * derivative
        return self.output

    def reset(self):
        self.integral = 0.0
        self.prev_error = 0.0


class FollowController(Node):
    STATE_SEARCH = 'SEARCH'
    STATE_TRACK = 'TRACK'
    STATE_AVOID = 'AVOID'
    STATE_REACQUIRE = 'REACQUIRE'

    def __init__(self):
        super().__init__('follow_controller')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('controller.update_rate', 20.0)
        self.declare_parameter('controller.desired_distance', 1.2)
        self.declare_parameter('controller.distance_deadband', 0.15)
        self.declare_parameter('controller.max_linear_vel', 0.5)
        self.declare_parameter('controller.max_angular_vel', 0.8)
        self.declare_parameter('controller.search_rotation_vel', 0.3)
        self.declare_parameter('controller.pid_distance.kp', 0.8)
        self.declare_parameter('controller.pid_distance.ki', 0.05)
        self.declare_parameter('controller.pid_distance.kd', 0.3)
        self.declare_parameter('controller.pid_distance.max_integral', 0.5)
        self.declare_parameter('controller.pid_angle.kp', 1.2)
        self.declare_parameter('controller.pid_angle.ki', 0.1)
        self.declare_parameter('controller.pid_angle.kd', 0.2)
        self.declare_parameter('controller.pid_angle.max_integral', 0.5)
        self.declare_parameter('controller.avoidance.safety_radius', 0.5)
        self.declare_parameter('controller.avoidance.robot_width', 0.4)
        self.declare_parameter('controller.avoidance.min_gap_width', 0.6)
        self.declare_parameter('controller.avoidance.max_avoid_linear_vel', 0.25)
        self.declare_parameter('controller.avoidance.gap_angle_weight', 0.7)
        self.declare_parameter('controller.reacquire_timeout', 3.0)

        self.update_rate = self.get_parameter('controller.update_rate').value
        self.desired_dist = self.get_parameter('controller.desired_distance').value
        self.deadband = self.get_parameter('controller.distance_deadband').value
        self.max_lin = self.get_parameter('controller.max_linear_vel').value
        self.max_ang = self.get_parameter('controller.max_angular_vel').value
        self.search_rot = self.get_parameter('controller.search_rotation_vel').value
        self.safety_radius = self.get_parameter('controller.avoidance.safety_radius').value
        self.robot_width = self.get_parameter('controller.avoidance.robot_width').value
        self.min_gap_width = self.get_parameter('controller.avoidance.min_gap_width').value
        self.max_avoid_lin = self.get_parameter('controller.avoidance.max_avoid_linear_vel').value
        self.gap_weight = self.get_parameter('controller.avoidance.gap_angle_weight').value
        self.reacquire_timeout = self.get_parameter('controller.reacquire_timeout').value

        kp_d = self.get_parameter('controller.pid_distance.kp').value
        ki_d = self.get_parameter('controller.pid_distance.ki').value
        kd_d = self.get_parameter('controller.pid_distance.kd').value
        mi_d = self.get_parameter('controller.pid_distance.max_integral').value
        self.pid_dist = PIDController(kp_d, ki_d, kd_d, mi_d)

        kp_a = self.get_parameter('controller.pid_angle.kp').value
        ki_a = self.get_parameter('controller.pid_angle.ki').value
        kd_a = self.get_parameter('controller.pid_angle.kd').value
        mi_a = self.get_parameter('controller.pid_angle.max_integral').value
        self.pid_angle_ctrl = PIDController(kp_a, ki_a, kd_a, mi_a)

        self.state = self.STATE_SEARCH
        self.target_id = -1
        self.last_target_pos = (0.0, 0.0)
        self.last_target_vel = (0.0, 0.0)
        self.reacquire_start = 0.0
        self.lost_frames = 0

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        self._latest_tracked = None
        self._latest_scan = None
        self._obstacle_clear_frames = 0

        self.create_subscription(String, '/pedestrians/tracked', self.on_tracked, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(1.0 / self.update_rate, self.tick)

        self.get_logger().info(f'FollowController started (state={self.state})')

    def on_tracked(self, msg):
        self._latest_tracked = deserialize_persons(msg.data)

    def on_scan(self, msg):
        self._latest_scan = msg

    def on_odom(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def tick(self):
        if self._latest_scan is None:
            return
        {
            self.STATE_SEARCH: self._tick_search,
            self.STATE_TRACK: self._tick_track,
            self.STATE_AVOID: self._tick_avoid,
            self.STATE_REACQUIRE: self._tick_reacquire,
        }[self.state]()

    def _find_target(self):
        if self._latest_tracked is None:
            return None
        persons = self._latest_tracked.persons
        if not persons:
            return None
        if self.target_id >= 0:
            for p in persons:
                if p.id == self.target_id:
                    return p
        best = None
        best_dist = float('inf')
        for p in persons:
            d = math.hypot(p.x - self.robot_x, p.y - self.robot_y)
            if d < best_dist:
                best_dist = d
                best = p
        return best

    def _robot_frame(self, tx, ty):
        dx = tx - self.robot_x
        dy = ty - self.robot_y
        dist = math.hypot(dx, dy)
        angle = normalize_angle(math.atan2(dy, dx) - self.robot_yaw)
        return dist, angle

    def _obstacle_in_path(self):
        if self._latest_scan is None:
            return False
        scan = self._latest_scan
        for i, r in enumerate(scan.ranges):
            if r < scan.range_min or r > scan.range_max:
                continue
            angle = scan.angle_min + i * scan.angle_increment
            if -1.047 <= angle <= 1.047 and r < self.safety_radius:
                return True
        return False

    def _find_best_gap(self):
        if self._latest_scan is None:
            return 0.0, 0.0
        scan = self._latest_scan
        n = len(scan.ranges)
        angle_step = scan.angle_increment

        obstacle = [False] * n
        for i in range(n):
            r = scan.ranges[i]
            if r < scan.range_min or r > scan.range_max:
                obstacle[i] = True
            elif r < self.safety_radius:
                obstacle[i] = True

        dilation = max(1, int(math.atan(self.robot_width / self.safety_radius) / angle_step))
        dilated = obstacle[:]
        for i in range(n):
            if obstacle[i]:
                for j in range(max(0, i - dilation), min(n, i + dilation + 1)):
                    dilated[j] = True

        gaps = []
        in_gap = False
        gs = 0
        for i in range(n):
            if not dilated[i] and not in_gap:
                gs = i
                in_gap = True
            elif dilated[i] and in_gap:
                gw = (i - 1 - gs) * angle_step
                ga = scan.angle_min + (gs + i - 1) / 2.0 * angle_step
                if gw >= self.min_gap_width:
                    gaps.append((ga, gw))
                in_gap = False
        if in_gap:
            gw = (n - 1 - gs) * angle_step
            ga = scan.angle_min + (gs + n - 1) / 2.0 * angle_step
            if gw >= self.min_gap_width:
                gaps.append((ga, gw))

        if not gaps:
            return 0.0, 0.0

        target_angle = 0.0
        if self.target_id >= 0:
            _, target_angle = self._robot_frame(
                self.last_target_pos[0], self.last_target_pos[1])

        best = gaps[0]
        best_score = float('inf')
        for ga, gw in gaps:
            score = self.gap_weight * abs(normalize_angle(ga - target_angle)) / math.pi \
                    - (1.0 - self.gap_weight) * gw / math.pi
            if score < best_score:
                best_score = score
                best = (ga, gw)
        return best

    def _tick_search(self):
        cmd = Twist()
        target = self._find_target()
        if target is not None:
            self.target_id = target.id
            self.last_target_pos = (target.x, target.y)
            self.last_target_vel = (target.vx, target.vy)
            self.pid_dist.reset()
            self.pid_angle_ctrl.reset()
            self.state = self.STATE_TRACK
            self.get_logger().info(f'TRACK: found target id={target.id}')
            self._tick_track()
            return
        cmd.angular.z = self.search_rot
        self.cmd_pub.publish(cmd)

    def _tick_track(self):
        target = self._find_target()
        if target is None:
            self.lost_frames += 1
            if self.lost_frames >= 5:
                self.state = self.STATE_REACQUIRE
                self.reacquire_start = time.monotonic()
                self._tick_reacquire()
                return
        else:
            self.lost_frames = 0
            self.last_target_pos = (target.x, target.y)
            self.last_target_vel = (target.vx, target.vy)

        if self._obstacle_in_path():
            self.state = self.STATE_AVOID
            self._tick_avoid()
            return

        dist, angle_error = self._robot_frame(
            self.last_target_pos[0], self.last_target_pos[1])
        dist_error = max(0.0, dist - self.desired_dist - self.deadband)
        lin_x = clamp(self.pid_dist.update(dist_error, 1.0 / self.update_rate),
                      -self.max_lin, self.max_lin)
        ang_z = clamp(self.pid_angle_ctrl.update(angle_error, 1.0 / self.update_rate),
                      -self.max_ang, self.max_ang)
        lin_x *= max(0.3, 1.0 - abs(angle_error) / (math.pi / 2.0))

        cmd = Twist()
        cmd.linear.x = lin_x
        cmd.angular.z = ang_z
        self.cmd_pub.publish(cmd)

    def _tick_avoid(self):
        gap = self._find_best_gap()

        if not self._obstacle_in_path():
            self._obstacle_clear_frames += 1
            if self._obstacle_clear_frames > 5:
                target = self._find_target()
                if target is not None:
                    self.state = self.STATE_TRACK
                    self.lost_frames = 0
                    self.target_id = target.id
                    self.last_target_pos = (target.x, target.y)
                    self._tick_track()
                    return
                else:
                    self.state = self.STATE_REACQUIRE
                    self.reacquire_start = time.monotonic()
                    self._tick_reacquire()
                    return
        else:
            self._obstacle_clear_frames = 0

        gap_angle, _ = gap
        ang_z = clamp(self.pid_angle_ctrl.update(gap_angle, 1.0 / self.update_rate),
                      -self.max_ang, self.max_ang)
        lin_x = self.max_avoid_lin * max(0.3, 1.0 - abs(gap_angle) / (math.pi / 2.0))
        cmd = Twist()
        cmd.linear.x = lin_x
        cmd.angular.z = ang_z
        self.cmd_pub.publish(cmd)

    def _tick_reacquire(self):
        target = self._find_target()
        if target is not None:
            self.target_id = target.id
            self.last_target_pos = (target.x, target.y)
            self.lost_frames = 0
            self.pid_dist.reset()
            self.pid_angle_ctrl.reset()
            self.state = self.STATE_TRACK
            self._tick_track()
            return

        if time.monotonic() - self.reacquire_start > self.reacquire_timeout:
            self.target_id = -1
            self.state = self.STATE_SEARCH
            self._tick_search()
            return

        if self._obstacle_in_path():
            self.state = self.STATE_AVOID
            self._tick_avoid()
            return

        elapsed = time.monotonic() - self.reacquire_start
        pred_x = self.last_target_pos[0] + self.last_target_vel[0] * elapsed
        pred_y = self.last_target_pos[1] + self.last_target_vel[1] * elapsed
        _, angle_error = self._robot_frame(pred_x, pred_y)

        ang_z = clamp(self.pid_angle_ctrl.update(angle_error, 1.0 / self.update_rate),
                      -self.max_ang, self.max_ang)
        lin_x = self.max_avoid_lin * max(0.3, 1.0 - abs(angle_error) / (math.pi / 2.0))
        cmd = Twist()
        cmd.linear.x = lin_x
        cmd.angular.z = ang_z
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = FollowController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
