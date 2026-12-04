//
// Created by e321 on 09.07.25.
//

#ifndef MOTION_PLANNER_MPACC_H
#define MOTION_PLANNER_MPACC_H

#include <nav_msgs/msg/path.hpp>
#include "Utils.h"
#include "motion_planner_structs.h"
#include "MPACC_structs.h"
#include <visualization_msgs/msg/marker_array.hpp>

class MPACC {
private:
    /// input
    MPACCStaticInput mpaccStaticInput;
    MPACCDynamicInput mpaccDynamicInput;

    /// output
    double speed_km_h;
    double acceleration_m_ss;
    std::vector<Step> stepVec;
    // viz
    visualization_msgs::msg::MarkerArray mpacc_viz;
    // debugging viz
    nav_msgs::msg::Path rawMaximumSpeeds_viz;
    visualization_msgs::msg::MarkerArray mpaccDebugging_marker_viz;

public:
    MPACC();

    void init(const MPACCStaticInput& staticInput);
    void updateDynamicValues(MPACCDynamicInput& dynamicInput);
    void step();

    const std::vector<Step> &getStepVec() const;
    double getAcceleration_m_ss() const;
    double getSpeed_km_h() const;

    nav_msgs::msg::Path &getRawMaximumSpeedsViz();
    visualization_msgs::msg::MarkerArray &getMpaccDebuggingMarkerViz();
    visualization_msgs::msg::MarkerArray &getMpaccViz();

};


#endif //MOTION_PLANNER_MPACC_H
