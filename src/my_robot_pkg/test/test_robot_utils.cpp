// ~/ros2_ws/src/my_robot_cpp_pkg/test/test_robot_utils.cpp
// File: test/test_robot_utils.cpp

#include <gtest/gtest.h>
#include <cmath>
#include <algorithm>

// ------ Functions under test ------

double clamp(double value, double min_val, double max_val) {
    return std::max(min_val, std::min(value, max_val));
}

double normalize_angle(double angle) {
    while (angle > M_PI) {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI) {
        angle += 2.0 * M_PI;
    }
    return angle;
}

double euclidean_distance(double x1, double y1, double x2, double y2) {
    return std::sqrt(std::pow(x2 - x1, 2) + std::pow(y2 - y1, 2));
}

// ------ Test Cases ------

TEST(ClampTest, BelowMin) {
    EXPECT_DOUBLE_EQ(clamp(-5.0, 0.0, 1.0), 0.0);
}

TEST(ClampTest, AboveMax) {
    EXPECT_DOUBLE_EQ(clamp(5.0, 0.0, 1.0), 1.0);
}

TEST(ClampTest, WithinRange) {
    EXPECT_DOUBLE_EQ(clamp(0.5, 0.0, 1.0), 0.5);
}

TEST(NormalizeAngleTest, WithinRange) {
    EXPECT_NEAR(normalize_angle(0.5), 0.5, 1e-9);
}

TEST(NormalizeAngleTest, AbovePi) {
    double result = normalize_angle(4.0);
    EXPECT_GE(result, -M_PI);
    EXPECT_LE(result, M_PI);
}

TEST(EuclideanDistanceTest, SamePoint) {
    EXPECT_DOUBLE_EQ(euclidean_distance(0.0, 0.0, 0.0, 0.0), 0.0);
}

TEST(EuclideanDistanceTest, ThreeFourFiveTriangle) {
    EXPECT_NEAR(euclidean_distance(0, 0, 3, 4), 5.0, 1e-9);
}

int main(int argc, char **argv) {
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

