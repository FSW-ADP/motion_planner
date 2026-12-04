#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest/doctest.h>
#include "../src/motion_planner_lib_component.cpp"

TEST_CASE("Test calc_max_velocity_m_s") {
    rclcpp::init(0, nullptr);
    MotionPlanner planner(false);
    planner.prm.frictionCoefficient = 100.0;
    planner.prm.lanechangeRotationForce = 0.01;
    CHECK_EQ(planner.calc_max_velocity_m_s(9.0), 3.0);
}