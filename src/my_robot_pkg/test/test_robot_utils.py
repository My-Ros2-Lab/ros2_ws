# cat << 'EOF' > ~/ros2_ws/src/my_robot_pkg/test/test_robot_utils.py
import math
import pytest


def clamp(value, min_val, max_val):
    """Clamp a value between min and max."""
    return max(min_val, min(value, max_val))


def normalize_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi]."""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def euclidean_distance(x1, y1, x2, y2):
    """Compute Euclidean distance between two points."""
    return math.sqrt((x2 - x1) ** 2 + (y2 - y1) ** 2)


# ── Tests ─────────────────────────────────────────────────────────────────

class TestClamp:
    def test_clamp_below_min(self):
        assert clamp(-5.0, 0.0, 1.0) == 0.0

    def test_clamp_above_max(self):
        assert clamp(5.0, 0.0, 1.0) == 1.0

    def test_clamp_within_range(self):
        assert clamp(0.5, 0.0, 1.0) == 0.5


class TestNormalizeAngle:
    def test_angle_within_range(self):
        assert abs(normalize_angle(0.5) - 0.5) < 1e-9

    def test_angle_above_pi(self):
        result = normalize_angle(4.0)
        assert -math.pi <= result <= math.pi

    def test_angle_below_neg_pi(self):
        result = normalize_angle(-4.0)
        assert -math.pi <= result <= math.pi


class TestEuclideanDistance:
    def test_same_point(self):
        assert euclidean_distance(0, 0, 0, 0) == 0.0

    def test_known_distance(self):
        # 3-4-5 right triangle
        assert abs(euclidean_distance(0, 0, 3, 4) - 5.0) < 1e-9
