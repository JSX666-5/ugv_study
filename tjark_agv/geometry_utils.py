import math
import numpy as np


def normalize_angle(angle):
    """Wrap angle to [-pi, pi]"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value, min_val, max_val):
    return max(min_val, min(value, max_val))


def mahalanobis_sq(z, x_pred, P_pred, H, R):
    """Compute Mahalanobis distance^2 between measurement z and predicted state."""
    y = np.array(z) - H @ x_pred
    S = H @ P_pred @ H.T + R
    return y.T @ np.linalg.inv(S) @ y


def project_camera_angular(person_x, person_y, robot_x, robot_y, robot_yaw,
                           camera_hfov, image_width):
    """Project a person's position into camera pixel coordinates.

    Returns (pixel_center, pixel_half_width) or None if out of view.
    """
    dx = person_x - robot_x
    dy = person_y - robot_y
    dist = math.hypot(dx, dy)
    if dist < 0.01:
        return None

    bearing = normalize_angle(math.atan2(dy, dx) - robot_yaw)
    if abs(bearing) > camera_hfov / 2.0:
        return None

    fx = image_width / (2.0 * math.tan(camera_hfov / 2.0))
    cx = image_width / 2.0
    u_center = fx * math.tan(bearing) + cx

    angular_half = math.atan(0.30 / dist)
    pixel_half = fx * math.tan(angular_half)

    return u_center, pixel_half


def pixels_overlap(range_a, range_b):
    """Check if two pixel ranges overlap. Each range is (center, half_width)."""
    a_min = range_a[0] - range_a[1]
    a_max = range_a[0] + range_a[1]
    b_min = range_b[0] - range_b[1]
    b_max = range_b[0] + range_b[1]
    return max(a_min, b_min) < min(a_max, b_max)
