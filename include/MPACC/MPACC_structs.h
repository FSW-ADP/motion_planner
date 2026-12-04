//
// Created by e321 on 12.07.25.
//

#ifndef MOTION_PLANNER_MPACC_STRUCTS_H
#define MOTION_PLANNER_MPACC_STRUCTS_H

#include <nav_msgs/msg/path.hpp>

/**
should stay fixed forever
distRearaxleFrontbumper_m
sampleTimeSpeed_s
namesp
// might change but who knows
comfortable_decel_m_ss
comfortable_accel_m_ss
frictionCoefficient
lanechangeRotationForce
time_headway_s
*/

struct MPACCStaticInput {
    double comfortable_accel_m_ss;
    double sampleTimeSpeed_s;
    double time_headway_s;
    double frictionCoefficient;
    double lanechangeRotationForce;
    double comfortable_decel_m_ss;
    double distRearaxleFrontbumper_m;
    std::string namesp;
    double offsetMinSafetyAcc_m;
    double laneEndOffset_s;
};

struct MPACCDynamicInput {
    char currentLane;
    std::vector<ObjectsOnLane> objectsLaneVec;
    double velEgo_m_s;
    double velDesired_m_s;
    BaselinkPositions baselinkPositions;
    nav_msgs::msg::Path plannedPath_base_link;
    std::vector<std::vector<RoutgoalSpeed>> routegoalSpeeds{15};
    std_msgs::msg::Header creationTime;
};

#endif //MOTION_PLANNER_MPACC_STRUCTS_H
