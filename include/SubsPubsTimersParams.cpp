//
// Created by e321 on 27.01.26.
//

#include "SubsPubsTimersParams.h"

Params declareParams(rclcpp::Node* node) {
    Params p{};

    p.pDimension = node->declare_parameter("map_dimensions", 2);
    p.frictionCoefficient = node->declare_parameter("friction_coefficient", 1.4);
    p.current_acceleration_m_ss = node->declare_parameter("acceleration_m_ss", 1.75); // todo missing?
    p.comfortable_accel_m_ss = p.current_acceleration_m_ss;
    p.comfortable_decel_m_ss = node->declare_parameter("comfortable_deaccel_m_ss", 1.0);     // todo rename all deaccel to decel in paramsfiles ... xD
    p.max_decel_m_ss = node->declare_parameter("strongest_deaccel_m_ss", 10.5);  // todo mising?
    p.time_headway_s = node->declare_parameter("time_headway_s",2.0); //distance in seconds we want to have between us and the car infront
    p.headwaySpeedDiff_p = node->declare_parameter("headwaySpeedDiff_p", 0.5);
    p.lanechangeRotationForce = node->declare_parameter("lanechangeRotationForce", 1.5); //todo what physical unit is this exactly?
    p.overtakeThreshold_percent = node->declare_parameter("overtakeThreshold_percent",0.05); //speed_km_h difference needed, to trigger an overtake in percent
    p.mcmThresholdDesired_m_ss = node->declare_parameter("mcmThresholdDesired_m_ss", -2.0);
    p.mcmThresholdPlanned_m_ss = node->declare_parameter("mcmThresholdPlanned_m_ss", -1.0);
    p.overtakeEnabled = node->declare_parameter("overtakeEnabled", false);
    p.mcm_lanechange = node->declare_parameter("mcm_lanechange", false);
    p.distRearaxleFrontbumper_m = node->declare_parameter("distRearaxleFrontbumper_m", 3.57);
    p.distRearaxleBackbumper_m = node->declare_parameter("distRearaxleBackbumper_m", 0.785);
    p.wheelBase_m = node->declare_parameter("wheel_base", 2.7);
    p.laneEndOffset_s = node->declare_parameter("laneEndOffset_s", 1.0);
    p.offsetMinSafetyAcc_m = node->declare_parameter("offsetMinSafetyAcc_m", 3.0);
    p.completeStopThreshold_m_s = node->declare_parameter("completeStopThreshold_m_s", 1.0);
    p.radarOnSFoff = node->declare_parameter("radarOnSFoff", false);
    p.readTime_s = node->declare_parameter("readTime_s", 0.6);
    p.collectSpeedData = node->declare_parameter("collectSpeedData", false);
    p.fileDirectory = node->declare_parameter("fileDirectory", std::string(""));

    return p;
}
