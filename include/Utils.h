//
// Created by e321 on 09.07.25.
//

#ifndef MOTION_PLANNER_UTILS_H
#define MOTION_PLANNER_UTILS_H

#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <new_route_msgs/msg/detail/route__traits.hpp>


class Utils {
public:
    Utils();

    static double speedFromAccelAndDistance_m_s(double currentSpeed_m_s, double acceleration_m_ss, double distance_m);

    static double accelerationFromSpeedsAndDistance_m_ss(double startSpeed_m_s, double endSpeed_m_s, double distance_m);

    static double interpolateY(double x, double x1, double y1, double x2, double y2);

    static double find_radius(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b, const geometry_msgs::msg::Point &c);

    static double euclidianDistance2d_m(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);

    static double euclidianDistance3d_m(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);

    static ulong closest_path_index(const geometry_msgs::msg::Point &point, const nav_msgs::msg::Path &path);

    static double distanceToChangeSpeed_m(double startSpeed_m_s, double endSpeed_m_s, double accel_m_ss);

    static double calculateHeading_deg(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);

    static double calculateHeading_deg(double x1, double y1, double x2, double y2);

    static geometry_msgs::msg::Point interpolate_point(const geometry_msgs::msg::Point &origin, geometry_msgs::msg::Point direction, double length);

    static double find_radius(double x1, double y1, double x2, double y2, double x3, double y3);

    static geometry_msgs::msg::Point subtractPoints(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b);
};

#endif //MOTION_PLANNER_UTILS_H
