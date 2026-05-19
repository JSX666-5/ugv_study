import math
import time

import numpy as np
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import String

from tjark_agv.detection import DetectedPerson, deserialize_persons, serialize_persons
from tjark_agv.geometry_utils import clamp


class KalmanFilter2D:
    """Constant velocity Kalman filter. State: [px, py, vx, vy], Meas: [px, py]"""

    def __init__(self, init_x, init_y, q_pos, q_vel, r_meas):
        self.x = np.array([init_x, init_y, 0.0, 0.0], dtype=float)
        self.P = np.eye(4) * 10.0
        self.P[2:, 2:] *= 0.1
        self.q_pos = q_pos
        self.q_vel = q_vel
        self.r_meas = r_meas
        self.H = np.array([
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
        ])
        self.R_mat = np.eye(2) * r_meas

    def predict(self, dt):
        F = np.array([
            [1.0, 0.0, dt, 0.0],
            [0.0, 1.0, 0.0, dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        Q = np.diag([self.q_pos * dt, self.q_pos * dt, self.q_vel * dt, self.q_vel * dt])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def update(self, zx, zy):
        z = np.array([zx, zy])
        S = self.H @ self.P @ self.H.T + self.R_mat
        K = self.P @ self.H.T @ np.linalg.inv(S)
        y = z - self.H @ self.x
        self.x = self.x + K @ y
        self.P = (np.eye(4) - K @ self.H) @ self.P
        return y, S

    def get_innovation_cov(self):
        return self.H @ self.P @ self.H.T + self.R_mat

    def get_position(self):
        return self.x[0], self.x[1]

    def get_velocity(self):
        return self.x[2], self.x[3]


class Track:
    _next_id = 1

    def __init__(self, x, y, q_pos, q_vel, r_meas):
        self.id = Track._next_id
        Track._next_id += 1
        self.kf = KalmanFilter2D(x, y, q_pos, q_vel, r_meas)
        self.lost_count = 0
        self.confirmed = False
        self.age = 1
        self.hit_count = 1

    @classmethod
    def reset_counter(cls):
        cls._next_id = 1


class MultiObjectTracker(Node):
    def __init__(self):
        super().__init__('multi_object_tracker')

        self.declare_parameter('use_sim_time', True)
        self.declare_parameter('tracker.update_rate', 20.0)
        self.declare_parameter('tracker.process_noise_pos', 0.1)
        self.declare_parameter('tracker.process_noise_vel', 0.5)
        self.declare_parameter('tracker.measurement_noise', 0.1)
        self.declare_parameter('tracker.mahalanobis_threshold', 5.99)
        self.declare_parameter('tracker.track_lost_max', 30)
        self.declare_parameter('tracker.track_confirm_min', 3)

        self.update_rate = self.get_parameter('tracker.update_rate').value
        self.q_pos = self.get_parameter('tracker.process_noise_pos').value
        self.q_vel = self.get_parameter('tracker.process_noise_vel').value
        self.r_meas = self.get_parameter('tracker.measurement_noise').value
        self.mahal_thresh = self.get_parameter('tracker.mahalanobis_threshold').value
        self.lost_max = self.get_parameter('tracker.track_lost_max').value
        self.confirm_min = self.get_parameter('tracker.track_confirm_min').value

        self.tracks = []
        self._latest_det = None
        self.last_time = time.monotonic()

        self.create_subscription(String, '/pedestrians/detected', self.on_detections, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.track_pub = self.create_publisher(String, '/pedestrians/tracked', 10)
        self.create_timer(1.0 / self.update_rate, self.process)

        self.get_logger().info('MultiObjectTracker started')

    def on_detections(self, msg):
        self._latest_det = deserialize_persons(msg.data)

    def on_odom(self, msg):
        pass  # odom available if needed for frame transforms

    def process(self):
        now = time.monotonic()
        dt = clamp(now - self.last_time, 0.001, 0.1)
        self.last_time = now

        if self._latest_det is None:
            return
        detections = self._latest_det.persons

        # Predict all tracks
        for trk in self.tracks:
            trk.kf.predict(dt)
            trk.age += 1

        # Data association: greedy nearest neighbor
        matched_det = [False] * len(detections)
        matched_trk = [False] * len(self.tracks)
        assignments = []

        for di, det in enumerate(detections):
            best_trk = -1
            best_mah = float('inf')
            for ti, trk in enumerate(self.tracks):
                if matched_trk[ti] or trk.lost_count > 0:
                    continue
                z = np.array([det.x, det.y])
                y = z - np.array([trk.kf.x[0], trk.kf.x[1]])
                try:
                    S = trk.kf.get_innovation_cov()
                    mah = y.T @ np.linalg.inv(S) @ y
                except np.linalg.LinAlgError:
                    continue
                if mah < self.mahal_thresh and mah < best_mah:
                    best_mah = mah
                    best_trk = ti
            if best_trk >= 0:
                matched_det[di] = True
                matched_trk[best_trk] = True
                assignments.append((di, best_trk))

        # Update matched
        for di, ti in assignments:
            det = detections[di]
            trk = self.tracks[ti]
            trk.kf.update(det.x, det.y)
            trk.lost_count = 0
            trk.hit_count += 1
            trk.confirmed = trk.hit_count >= self.confirm_min

        # Lost tracks
        for ti, trk in enumerate(self.tracks):
            if not matched_trk[ti]:
                trk.lost_count += 1

        # New tracks
        for di, matched in enumerate(matched_det):
            if not matched:
                det = detections[di]
                trk = Track(det.x, det.y, self.q_pos, self.q_vel, self.r_meas)
                self.tracks.append(trk)

        # Remove dead tracks
        self.tracks = [t for t in self.tracks if t.lost_count <= self.lost_max]

        # Re-association: try to match unmatched detections to lost tracks
        unmatched_det = [d for di, d in enumerate(detections) if not matched_det[di]]
        for det in unmatched_det:
            best_trk = None
            best_mah = float('inf')
            for trk in self.tracks:
                if trk.lost_count <= 0:
                    continue
                z = np.array([det.x, det.y])
                y = z - np.array([trk.kf.x[0], trk.kf.x[1]])
                try:
                    S = trk.kf.get_innovation_cov()
                    mah = y.T @ np.linalg.inv(S) @ y
                except np.linalg.LinAlgError:
                    continue
                if mah < self.mahal_thresh and mah < best_mah:
                    best_mah = mah
                    best_trk = trk
            if best_trk is not None:
                best_trk.kf.update(det.x, det.y)
                best_trk.lost_count = 0

        # Publish tracked
        tracked_list = []
        for trk in self.tracks:
            if not trk.confirmed:
                continue
            px, py = trk.kf.get_position()
            vx, vy = trk.kf.get_velocity()
            tracked_list.append(DetectedPerson(
                id=trk.id,
                x=px, y=py,
                vx=vx, vy=vy,
                covariance=[trk.kf.P[0, 0], trk.kf.P[0, 1], trk.kf.P[1, 0], trk.kf.P[1, 1]],
                confidence=0.9,
                is_tracked=True,
            ))

        msg = String()
        msg.data = serialize_persons(tracked_list, timestamp=now, frame_id='odom')
        self.track_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MultiObjectTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
