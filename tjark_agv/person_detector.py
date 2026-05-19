import math
import random
import time

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import String

from tjark_agv.detection import DetectedPerson, deserialize_persons, serialize_persons
from tjark_agv.geometry_utils import normalize_angle


class PersonDetector(Node):
    def __init__(self):
        super().__init__('person_detector')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('person_detector.update_rate', 20.0)
        self.declare_parameter('person_detector.noise_stddev_pos', 0.05)
        self.declare_parameter('person_detector.drop_probability', 0.02)
        self.declare_parameter('person_detector.camera.horizontal_fov', 1.0472)
        self.declare_parameter('person_detector.camera.image_width', 640)
        self.declare_parameter('person_detector.camera.image_height', 480)
        self.declare_parameter('person_detector.camera.max_range', 3.0)
        self.declare_parameter('person_detector.person_radius', 0.30)

        self.update_rate = self.get_parameter('person_detector.update_rate').value
        self.noise_stddev = self.get_parameter('person_detector.noise_stddev_pos').value
        self.drop_prob = self.get_parameter('person_detector.drop_probability').value
        self.cam_hfov = self.get_parameter('person_detector.camera.horizontal_fov').value
        self.cam_width = self.get_parameter('person_detector.camera.image_width').value
        self.cam_max_range = self.get_parameter('person_detector.camera.max_range').value
        self.person_radius = self.get_parameter('person_detector.person_radius').value

        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0
        self._latest_gt = None

        self.create_subscription(String, '/pedestrians/ground_truth', self.on_ground_truth, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.det_pub = self.create_publisher(String, '/pedestrians/detected', 10)
        self.create_timer(1.0 / self.update_rate, self.process)

        self.get_logger().info('PersonDetector started')

    def on_ground_truth(self, msg):
        self._latest_gt = deserialize_persons(msg.data)

    def on_odom(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def process(self):
        if self._latest_gt is None:
            return
        persons = self._latest_gt.persons
        if not persons:
            return

        now = time.monotonic()

        # Filter by camera range
        in_range = []
        for p in persons:
            dist = math.hypot(p.x - self.robot_x, p.y - self.robot_y)
            if dist <= self.cam_max_range:
                in_range.append(p)

        # Project to camera pixels for occlusion detection
        projected = []
        for p in in_range:
            proj = self._project_to_camera(p.x, p.y)
            if proj is not None:
                projected.append((p, proj))

        # Mark occluded (closer person blocks farther one when pixels overlap)
        occluded_ids = set()
        for i in range(len(projected)):
            for j in range(len(projected)):
                if i == j:
                    continue
                p_i, (uc_i, hw_i) = projected[i]
                p_j, (uc_j, hw_j) = projected[j]
                if (uc_i - hw_i < uc_j + hw_j) and (uc_j - hw_j < uc_i + hw_i):
                    dist_i = math.hypot(p_i.x - self.robot_x, p_i.y - self.robot_y)
                    dist_j = math.hypot(p_j.x - self.robot_x, p_j.y - self.robot_y)
                    if dist_i > dist_j:
                        occluded_ids.add(p_i.id)
                    else:
                        occluded_ids.add(p_j.id)

        # Generate detections with noise
        detections = []
        for p, _ in projected:
            if p.id in occluded_ids:
                continue
            if random.random() < self.drop_prob:
                continue
            noisy_x = p.x + random.gauss(0.0, self.noise_stddev)
            noisy_y = p.y + random.gauss(0.0, self.noise_stddev)
            det = DetectedPerson(
                id=p.id,
                x=noisy_x, y=noisy_y,
                vx=p.vx, vy=p.vy,
                covariance=[self.noise_stddev ** 2, 0.0, 0.0, self.noise_stddev ** 2],
                confidence=p.confidence * random.uniform(0.8, 1.0),
                is_tracked=False,
            )
            detections.append(det)

        msg = String()
        msg.data = serialize_persons(detections, timestamp=now, frame_id='odom')
        self.det_pub.publish(msg)

    def _project_to_camera(self, px, py):
        dx = px - self.robot_x
        dy = py - self.robot_y
        dist = math.hypot(dx, dy)
        if dist < 0.01:
            return None
        bearing = normalize_angle(math.atan2(dy, dx) - self.robot_yaw)
        if abs(bearing) > self.cam_hfov / 2.0:
            return None
        fx = self.cam_width / (2.0 * math.tan(self.cam_hfov / 2.0))
        cx = self.cam_width / 2.0
        u_center = fx * math.tan(bearing) + cx
        angular_half = math.atan(self.person_radius / dist)
        pixel_half = fx * math.tan(angular_half)
        return (u_center, pixel_half)


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
