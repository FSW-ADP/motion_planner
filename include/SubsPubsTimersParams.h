//
// Created by e321 on 27.01.26.
//

#ifndef MOTION_PLANNER_SUBPUBTIM_H
#define MOTION_PLANNER_SUBPUBTIM_H

#include "rclcpp/rclcpp.hpp"

#include <ackermann_msgs/msg/ackermann_drive_stamped.hpp>
#include <adp_core_msgs/msg/object_array_stamped.hpp>
#include <adp_core_msgs/msg/object_trajectory_array_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <car_msgs/msg/steering_cmd_stamped.hpp>
#include <car_msgs/msg/vehicle_state_stamped.hpp>
#include <new_route_msgs/msg/route_stamped.hpp>
#include <no_stop_msgs/msg/no_stop.hpp>
#include <objects_on_lane_msgs/msg/objects_on_lane_stamped.hpp>
#include <routegoal_msgs/msg/routegoal_stamped.hpp>
#include <std_msgs/msg/int16.hpp>
#include <path_trajectory_msgs/msg/path_trajectory_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

struct Subscribers {
    rclcpp::Subscription<car_msgs::msg::VehicleStateStamped>::SharedPtr sub_vehicle_state;
    rclcpp::Subscription<car_msgs::msg::SteeringCMDStamped>::SharedPtr steering_cmd_sub_mpc;
    rclcpp::Subscription<car_msgs::msg::SteeringCMDStamped>::SharedPtr steering_cmd_sub_ftc;
    rclcpp::Subscription<car_msgs::msg::SteeringCMDStamped>::SharedPtr steering_cmd_sub_stanley;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_collisionBool;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr next_intersection_clear;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_mcm_acc1; //object position from MCM for the acc to consider
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_mcm_acc2; //object position from MCM for the acc to consider
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_mcm_acc_ego; //object position from MCM for the acc to consider
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_local_position;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_gps_velocity;
    rclcpp::Subscription<new_route_msgs::msg::RouteStamped>::SharedPtr sub_local_route; //from route_planner
    rclcpp::Subscription<no_stop_msgs::msg::NoStop>::SharedPtr sub_no_stop;
    rclcpp::Subscription<routegoal_msgs::msg::RoutegoalStamped>::SharedPtr sub_routegoal; //from maneuver_planner
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_heading;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_gps_heading;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_accel;
    rclcpp::Subscription<adp_core_msgs::msg::ObjectArrayStamped>::SharedPtr sub_adp_objects;
    rclcpp::Subscription<adp_core_msgs::msg::ObjectTrajectoryArrayStamped>::SharedPtr sub_adp_traj_objects;
    rclcpp::Subscription<adp_core_msgs::msg::ObjectArrayStamped>::SharedPtr sub_mcm_objects;
    rclcpp::Subscription<std_msgs::msg::Int16>::SharedPtr sub_cmd_lanechange;
};

struct Publishers {
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_ackermann_vehicle_control;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pub_ackermann_ad_calculation;
    rclcpp::Publisher<objects_on_lane_msgs::msg::ObjectsOnLaneStamped>::SharedPtr pub_display_objects_on_lane;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr pub_lanechange_progress;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_local_path;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_desired_path;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_local_position_obj;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_rviz_objects_on_lane;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_rviz_headway;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_no_stop_point;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_base_link_rear_bumper;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_base_link_front_bumper;
    rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr pub_base_link_front_axle;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_plot_steps;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_mpacc_viz;
    rclcpp::Publisher<path_trajectory_msgs::msg::PathTrajectoryStamped>::SharedPtr pub_path_trajectory;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_path_trajectory_viz;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_switch;
};

struct Timers {
    rclcpp::TimerBase::SharedPtr timer_calc_vel;
    rclcpp::TimerBase::SharedPtr timer_calc_path;
};

struct Params {
    int pDimension;
    double frictionCoefficient;
    double current_acceleration_m_ss;
    double comfortable_accel_m_ss;
    double comfortable_decel_m_ss;
    double max_decel_m_ss;
    double time_headway_s;
    double headwaySpeedDiff_p;
    double lanechangeRotationForce;
    double overtakeThreshold_percent;
    double mcmThresholdDesired_m_ss;
    double mcmThresholdPlanned_m_ss;
    bool overtakeEnabled;
    bool mcm_lanechange;
    double distRearaxleFrontbumper_m;
    double distRearaxleBackbumper_m;
    double wheelBase_m;
    double laneEndOffset_s;
    double offsetMinSafetyAcc_m;
    double completeStopThreshold_m_s;
    bool radarOnSFoff;
    double readTime_s;
    bool collectSpeedData;
    std::string fileDirectory; //current working directory when dealing with reading/writing any kind of files
};

Params declareParams(rclcpp::Node* node);

#endif //MOTION_PLANNER_SUBPUBTIM_H