//
// Created by e321 on 09.07.25.
//

#include <geometry_msgs/msg/pose.hpp>

#ifndef MOTION_PLANNER_STRUCTS_H
#define MOTION_PLANNER_STRUCTS_H

enum speedType {
    SOFT,       // decel/accel immediately for the whole distance (should be less than comfortable)
    MEDIUM,     // decel/accel with comfortable even if the speed of the speedlimit isn't reachable before it starts
    HARD };     // decel/accel immediately for the whole distance (should be more than comfortable)

struct BaselinkPositions {
    // todo these all are z == 0. maybe also add other positions?
    std_msgs::msg::Header header;
    geometry_msgs::msg::Point rearBumper;
    geometry_msgs::msg::Point rearAxle;
    geometry_msgs::msg::Point frontAxle;
    geometry_msgs::msg::Point frontBumper;
};

struct Step {
    geometry_msgs::msg::Point point;
    double speed_m_s{};
    double distanceFromEgo_m{};
    double timeFromEgo_s{};
    bool isStep = true; // if step is from objects or anything else it is false // todo remove or only use for colors?
    bool isSoft = false; // soft means, we are allowed to overshoot the start of the speedlimit
    speedType accel{};
    speedType decel{};
}; //coords and speed_km_h of a step

struct RoutgoalSpeed {
    double tempSpeedlimitSpeed_m_s = 0.0;
    double tempSpeedlimit_in_m = 0.0;
    double tempSpeedlimit_for_m = 0.0;
    speedType accel{};
    speedType decel{};
}; //coords and speed_km_h of a step

struct FrenetPoint {
    double position_m{};
    double width_m{}; //positive is right, negative is left
    [[maybe_unused]] double height_m{}; // todo needed when lanelet uses 3d maps
    bool onPath = true; //when false, objects was not mappable to path
    geometry_msgs::msg::Point point;
    int indexA{};
    int indexB{};
}; //coords for frenet

struct ObjectsOnLane {
    // -> positiv distance is infront, negative is behind
    double front_m = 5000.0;
    double frontRelSpeed_m_s = 1000.0;
    double vy_m_s = 0;
    double vx_m_s = 0;
    double vz_m_s = 0;
    geometry_msgs::msg::Point front{};
    double back_m = -5000.0;
    double back_rel_speed_m_s = -1000.0;
    geometry_msgs::msg::Point back{};
};

struct segment {
    geometry_msgs::msg::Pose start;
    geometry_msgs::msg::Pose end;
    int start_index{};
    int end_index{};
    std::string type;
    std::vector<float> heading;
    std::vector<float> radius;
    std::vector<float> speed_km_h;
};

struct headwayLane {
    double front_m = 0;
    double back_m = 3;
};

struct laneSlot {   // automatic lane change
    double frontSpeed_m_s = 0;
    double backSpeed_m_s = 0;
    double offsetFront = 0;
};

struct object_struct {
    double rel_speed_lon_m_s = 1000.0; //(+-)1000.0 == no real object
    double rel_speed_lat_m_s = 0;
    double rel_speed_alt_m_s = 0;
    double rel_distance_lon_m = 0; //positiv is infront, negative is back
    double rel_distance_lat_m = 0; //right = positive, left = negative
    double rel_distance_onLane = 5000.0; //(+-)5000.0 == no real object
    int lane = 0;
    bool v2v = false;
    int width_cm = 0; //maximum is 255
    int length_cm = 0;
    double orientation = 0;
    bool valid = false;
};

// enmus
enum virtualObject_enum{ COL, DNULL, COLREL, LEONARD };
enum Sensor_enum { NONE, RADAR, MCM, LIDAR, CAMERA, MEYE, FUSION };
enum laneTypes_enum { NORMAL, EMERGENCY, MOTORWAY_ACCES, MOTORWAY_EXIT }; // for route_message 0 = normal, 1 = em, 2 = ma, 3 = me

#endif //MOTION_PLANNER_STRUCTS_H
