//
// Created by e321 on 09.07.25.
//

#include <cstdlib>
#include <geometry_msgs/msg/detail/point__struct.hpp>
#include <nav_msgs/msg/path.hpp>
#include <iostream>
#include "Utils.h"
#include <cmath>

double Utils::euclidianDistance2d_m(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y));
}

double Utils::euclidianDistance3d_m(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
    return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

ulong Utils::closest_path_index(const geometry_msgs::msg::Point &point, const nav_msgs::msg::Path &path) {
    if (path.poses.empty()) {
        std::cout << "Error: closest_path_index: path is empty" << std::endl;
        exit(-1);
    }
    double min_distance = euclidianDistance2d_m(path.poses.at(0).pose.position, point);
    ulong min_distance_index = 0;
    for (ulong i = 1; i < path.poses.size() - 1; i++) { //don't look for the last point on purpose so when using somewhere else you don't need to check, if i+1 still exists ...
        double dist = euclidianDistance2d_m(path.poses.at(i).pose.position, point);
        if (dist < min_distance) {
            min_distance = dist;
            min_distance_index = i;
        }
    }
    return min_distance_index;
}

double Utils::distanceToChangeSpeed_m(const double startSpeed_m_s, const double endSpeed_m_s, double accel_m_ss) {
    if (startSpeed_m_s > endSpeed_m_s && accel_m_ss > 0) { // when we should slow down but acceleration is a positive value
        accel_m_ss = -accel_m_ss;
    }
    return ((endSpeed_m_s * endSpeed_m_s) - (startSpeed_m_s * startSpeed_m_s)) / (2 * accel_m_ss);
}

double Utils::calculateHeading_deg(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
    return calculateHeading_deg(a.x, a.y, b.x, b.y);
}

double Utils::calculateHeading_deg(const double x1, const double y1, const double x2, const double y2) {
    double heading_deg = 90.0 - atan2(y2 - y1, x2 - x1) * 180.0 / M_PI;
    if (heading_deg < 0) {
        heading_deg += 360;
    }
    return heading_deg;
}

geometry_msgs::msg::Point Utils::interpolate_point(const geometry_msgs::msg::Point &origin, geometry_msgs::msg::Point direction, const double length) {
    double distance = euclidianDistance3d_m(origin, direction); //needed to normalize vector of direction
    direction.x = origin.x + (direction.x - origin.x) / distance * length;
    direction.y = origin.y + (direction.y - origin.y) / distance * length;
    direction.z = origin.z + (direction.z - origin.z) / distance * length;
    return direction;
}

double Utils::find_radius(const geometry_msgs::msg::Point& a, const geometry_msgs::msg::Point& b, const geometry_msgs::msg::Point& c) {
    return find_radius(a.x, a.y, b.x, b.y, c.x, c.y);
}

double Utils::find_radius(const double x1, const double y1, const double x2, const double y2, const double x3, const double y3) {
    double x12 = x1 - x2;
    double x13 = x1 - x3;

    double y12 = y1 - y2;
    double y13 = y1 - y3;

    double y31 = y3 - y1;
    double y21 = y2 - y1;

    double x31 = x3 - x1;
    double x21 = x2 - x1;

    // x1^2 - x3^2
    double sx13 = (x1 * x1) - (x3 * x3);

    // y1^2 - y3^2
    double sy13 = (y1 * y1) - (y3 * y3);

    double sx21 = (x2 * x2) - (x1 * x1);
    double sy21 = (y2 * y2) - (y1 * y1);

    double f = ((sx13) * (x12) + (sy13) * (x12) + (sx21) * (x13) + (sy21) * (x13)) /
               (2 * ((y31) * (x12) - (y21) * (x13)));
    double g = ((sx13) * (y12) + (sy13) * (y12) + (sx21) * (y13) + (sy21) * (y13)) /
               (2 * ((x31) * (y12) - (x21) * (y13)));

    double c = -(x1 * x1) - (y1 * y1) - 2 * g * x1 - 2 * f * y1;

    // eqn of circle be x^2 + y^2 + 2*g*x + 2*height_m*y + c = 0
    // where centre is (h = -g, k = -height_m) and radius r
    // as r^2 = h^2 + k^2 - c
    double h = -g;
    double k = -f;
    double sqr_of_r = h * h + k * k - c;

    //this is the radius
    return sqrt(sqr_of_r);
}

double Utils::speedFromAccelAndDistance_m_s(const double currentSpeed_m_s, const double acceleration_m_ss, const double distance_m) {
    const auto temp = sqrt((currentSpeed_m_s * currentSpeed_m_s) + (2 * acceleration_m_ss * distance_m));
    if (std::isnan(temp)) { return 0.0; }
    return temp;
}

double Utils::accelerationFromSpeedsAndDistance_m_ss(const double startSpeed_m_s, const double endSpeed_m_s, const double distance_m) {
    return ((endSpeed_m_s * endSpeed_m_s) - (startSpeed_m_s * startSpeed_m_s)) / (2 * distance_m);
}

double Utils::interpolateY(const double x, const double x1, const double y1, const double x2, const double y2) {
    if (x2 == x1) return y1; // vermeidet Division durch 0 (z.B. bei senkrechter Linie)
    return y1 + ((x - x1) / (x2 - x1)) * (y2 - y1);
}

geometry_msgs::msg::Point Utils::subtractPoints(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
    geometry_msgs::msg::Point result;
    result.x = b.x - a.x;
    result.y = b.y - a.y;
    result.z = b.z - a.z;
    return result;
}

