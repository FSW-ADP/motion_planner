//
// Created by e321 on 09.07.25.
//

#include <ackermann_msgs/msg/detail/ackermann_drive_stamped__struct.hpp>
#include <visualization_msgs/msg/detail/marker_array__struct.hpp>
#include <iostream>
#include <cmath>
#include <rclcpp/publisher.hpp>
#include "MPACC/MPACC.h"
#include "motion_planner_structs.h"

// todo init should only contain things that are constant and won't change
void MPACC::init(const MPACCStaticInput& staticInput) {
    this->mpaccStaticInput = staticInput;
    std::cout << "init static" << std::endl;
    std::cout << "comfortable_accel_m_ss: " << staticInput.comfortable_accel_m_ss << std::endl;
    std::cout << "sampleTimeSpeed_s: " << staticInput.sampleTimeSpeed_s << std::endl;
    std::cout << "time_headway_s: " << staticInput.time_headway_s << std::endl;
    std::cout << "frictionCoefficient: " << staticInput.frictionCoefficient << std::endl;
    std::cout << "lanechangeRotationForce: " << staticInput.lanechangeRotationForce << std::endl;
    std::cout << "comfortable_decel_m_ss: " << staticInput.comfortable_decel_m_ss << std::endl;
    std::cout << "distRearaxleFrontbumper_m: " << staticInput.distRearaxleFrontbumper_m << std::endl;
    std::cout << "namesp: " << staticInput.namesp << std::endl;
    std::cout << "offsetMinSafetyAcc_m: " << staticInput.offsetMinSafetyAcc_m << std::endl;
}

void MPACC::updateDynamicValues(MPACCDynamicInput& dynamicInput) {
    this->mpaccDynamicInput = dynamicInput;
}

// todo currently mpacc doesn't know if we are doing a lane change or not, so it will ignore a slower vehicle,
//  if doing lane change to the right or left, if you ignore overtaking on the right (which is also not implemented)
// todo currently we will always also check the lane left from us for an slow object and we will brake for one, so we can't overtake on the right
void MPACC::step() {
    ackermann_msgs::msg::AckermannDriveStamped ack_msg;
    double tempSpeed_km_h = 0;
    bool stopCaratEnd = false; // if true, the path ends, and we need to stop the car at the end
    int steps = 50;
    double tempAcceleration_m_ss = 0;

    ///////////////////////////////// Calculate look-a-head-distance /////////////////////////////////
    double currentDistanceToStop_m = Utils::distanceToChangeSpeed_m(mpaccDynamicInput.velEgo_m_s, 0,
                                                                    mpaccStaticInput.comfortable_decel_m_ss);
    double lookAheadDistance_m = std::max(currentDistanceToStop_m + 100, 120.0 / 3.6 * 10.0); // todo 10 is time horizon get from params file ;)
    double distanceBetweenSteps_m = lookAheadDistance_m / steps; // todo calculate steps dynamically? so the gaps between steps don't get to big

    ///////////////////////////////// prepare step list /////////////////////////////////
    /// find look_ahead_index and check if it is beyond path end and handle that case
    ulong local_position_index = Utils::closest_path_index(mpaccDynamicInput.baselinkPositions.frontBumper, mpaccDynamicInput.plannedPath_base_link);
    if (local_position_index + 1 < mpaccDynamicInput.plannedPath_base_link.poses.size()){ // check if we still have a step left (only when we overshoot the laneend ...)
        ++local_position_index; // simply use one index after, so we definitely know, it is in front of our real cars position
        // todo you might wanna check for this, but the worst that can happen now is that we have ~ 2m gap between our position and next path point when resolution is ~1
    }
    ulong look_ahead_index_christian = mpaccDynamicInput.plannedPath_base_link.poses.size() - 1;
    double distanceEgoPositionFirstOrSecondPathPoint_m =
        Utils::euclidianDistance3d_m(
            mpaccDynamicInput.baselinkPositions.frontBumper,
            mpaccDynamicInput.plannedPath_base_link.poses.at(local_position_index).pose.position);
    double lengthAccumulatedPath_m = distanceEgoPositionFirstOrSecondPathPoint_m;
    for (ulong i = local_position_index; i < mpaccDynamicInput.plannedPath_base_link.poses.size() - 1; ++i) { //find the end based on real distances between all poses
        lengthAccumulatedPath_m += Utils::euclidianDistance3d_m(mpaccDynamicInput.plannedPath_base_link.poses.at(i).pose.position,
                                                                mpaccDynamicInput.plannedPath_base_link.poses.at(i + 1).pose.position);
        if (lengthAccumulatedPath_m >= lookAheadDistance_m){
            look_ahead_index_christian = i + 1;
            break;
        }
    }
    //check if path is shorter than lookahead
    if (look_ahead_index_christian == mpaccDynamicInput.plannedPath_base_link.poses.size() - 1){
        //std::cout << "path is shorter than look-a-head" << std::endl;
        distanceBetweenSteps_m = lengthAccumulatedPath_m / steps;
        stopCaratEnd = true;
    }

    ///////////////////////////////// create interpolated path /////////////////////////////////
    nav_msgs::msg::Path interpolatedPath;
    interpolatedPath.poses.resize(steps+1);
    interpolatedPath.poses.at(0).pose.position = mpaccDynamicInput.baselinkPositions.frontBumper; // true current position
    double tempLengthBetweenInterpolated_m = distanceEgoPositionFirstOrSecondPathPoint_m;
    bool inserted = false;
    for (ulong currStep = 0, i = local_position_index; i < mpaccDynamicInput.plannedPath_base_link.poses.size()-1 && static_cast<int>(currStep) < steps; ++i) {
        if (inserted){
            tempLengthBetweenInterpolated_m += Utils::euclidianDistance3d_m(
                    interpolatedPath.poses.at(currStep).pose.position,
                    mpaccDynamicInput.plannedPath_base_link.poses.at(i + 1).pose.position);
        } else {
            tempLengthBetweenInterpolated_m += Utils::euclidianDistance3d_m(
                    mpaccDynamicInput.plannedPath_base_link.poses.at(i).pose.position,
                    mpaccDynamicInput.plannedPath_base_link.poses.at(i + 1).pose.position);
        }
        inserted = false;
        if (tempLengthBetweenInterpolated_m == distanceBetweenSteps_m){ //very unlikely but let's still check
            ++currStep;
            tempLengthBetweenInterpolated_m = 0; // reset
            interpolatedPath.poses.at(currStep).pose = mpaccDynamicInput.plannedPath_base_link.poses.at(i+1).pose;
        } else if (tempLengthBetweenInterpolated_m > distanceBetweenSteps_m){
            ++currStep;
            //we interpolate backwards, as the calculation for the length of the step is easier that way
            // we don't need to use points from interpolated here, because we only need the direction, and it will be the same ;)
            interpolatedPath.poses.at(currStep).pose.position = Utils::interpolate_point(
                    mpaccDynamicInput.plannedPath_base_link.poses.at(i+1).pose.position,
                    mpaccDynamicInput.plannedPath_base_link.poses.at(i).pose.position,
                    tempLengthBetweenInterpolated_m - distanceBetweenSteps_m);
            tempLengthBetweenInterpolated_m = 0; // reset
            inserted = true; // needed to know in main loop body, if we need to use planned path as starting point or last point from interpolated path ;)
            --i; // look at the same place again, because we interpolated
        }
    }
    //quick fix for floating error not adding last point to stepsVec
    if (interpolatedPath.poses.at(steps).pose.position.x == 0
        && interpolatedPath.poses.at(steps).pose.position.y == 0
        && interpolatedPath.poses.at(steps).pose.position.z == 0) {
        //std::cout << "floating error last point not set - use last point of path and 'path is shorter than look-a-head' should be printed before ;)" << std::endl;
        interpolatedPath.poses.at(steps).pose = mpaccDynamicInput.plannedPath_base_link.poses.back().pose;
        //todo leave it as is or change something because of the floating error, so the last point is correctly filled?
    }

    rawMaximumSpeeds_viz.poses.clear();
    rawMaximumSpeeds_viz.poses.emplace_back();
    rawMaximumSpeeds_viz.header.frame_id = mpaccStaticInput.namesp + "base_link";
    stepVec.assign(steps + 1, Step());   // statt stepVec.resize(steps + 1);    //put needed points into StepVector
    stepVec.at(0).point = mpaccDynamicInput.baselinkPositions.frontBumper;
    stepVec.at(0).speed_m_s = mpaccDynamicInput.velEgo_m_s;
    if (mpaccDynamicInput.velEgo_m_s < 0.1){
        stepVec.at(0).speed_m_s = 0;
    }
    stepVec.at(0).distanceFromEgo_m = 0;

    ///////////////////////////////// create step list /////////////////////////////////
    for (int i = 1; i < (int)stepVec.size(); ++i) {
        stepVec.at(i).point = interpolatedPath.poses.at(i).pose.position;
        stepVec.at(i).speed_m_s = mpaccDynamicInput.velDesired_m_s; //todo route_planner get tempS// peed_km_h for future lanelets
        stepVec.at(i).distanceFromEgo_m = distanceBetweenSteps_m * i;
    }
    if (stopCaratEnd){
        double laneEndBuffer_m = mpaccStaticInput.laneEndOffset_s; // todo dirty just use seconds as meters
        double temp_m = 0;
        for (int i = (int)stepVec.size() - 1; i >= 0 && temp_m < laneEndBuffer_m; --i) {
            stepVec.at(i).speed_m_s = 0.0; // stop the car please :)
            temp_m += distanceBetweenSteps_m;
        }
    }

    ///////////////////////////////// calculate tempS
    ///peed_km_h from radius for every three following points and save slowest tempS
    ///peed_km_h to stepVec (road given, desired or corner) /////////////////////////////////
    for (int i = 1; i < (int)stepVec.size() - 1; ++i) {
        double radius_old = Utils::find_radius(
                        stepVec.at(i - 1).point.x, stepVec.at(i - 1).point.y,
                        stepVec.at(i).point.x, stepVec.at(i).point.y,
                        stepVec.at(i + 1).point.x, stepVec.at(i + 1).point.y);
        double cornerSpeed_m_s;
        if (radius_old > 1000) { //when radius is more than 1000m (or inf) max tempS// peed_km_h will be used
            cornerSpeed_m_s = 120.0 / 3.6;
        } else {
            cornerSpeed_m_s = sqrt(mpaccStaticInput.lanechangeRotationForce * mpaccStaticInput.frictionCoefficient * radius_old);
        }

        stepVec.at(i).speed_m_s = std::min(stepVec.at(i).speed_m_s, cornerSpeed_m_s);
    }

    // todo corner speeds from motion_planner segments, so the old acc is still compatible
    //  (or make a big rewrite, so that we have one submodule that prepares all the base acc information, then after that decides which acc gets those and will be used :))
    // todo speeds from new route_msgs to segments (might need a rehaul of the segments)
    // todo Speeds from v2x (also via segments?)
    // todo something else?

    mpaccDebugging_marker_viz.markers.clear(); // todo make vis stuff somewhere else!
    mpaccDebugging_marker_viz.markers.emplace_back();
    mpaccDebugging_marker_viz.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;

    ////////////////////////////// temporary speedlimit check ////////////////////////////////////
    if (!mpaccDynamicInput.routegoalSpeeds.at(mpaccDynamicInput.currentLane).empty()){
        for (int j = 1; j < (int)stepVec.size(); ++j) {
            auto temp = mpaccDynamicInput.routegoalSpeeds.at(mpaccDynamicInput.currentLane).at(0); // todo once new maneuver_stepgoal is implemented, this all needs to be done dynamically, because there coudl be multiple ones ;)
            // find the position of the object within the StepVec
            if ( j == 1 && temp.tempSpeedlimit_in_m <= stepVec.at(j - 1).distanceFromEgo_m && temp.tempSpeedlimitSpeed_m_s <= stepVec.at(j-1).speed_m_s + 0.5) {
                std::cout << "temp speed start distance: " << stepVec.at(j - 1).distanceFromEgo_m << std::endl;
                stepVec.at(j - 1).speed_m_s = temp.tempSpeedlimitSpeed_m_s;
                std::cout << "temp speed speed_km_h: " << stepVec.at(j - 1).speed_m_s * 3.6 << std::endl;
                double currentDuration_m = 0;
                for (int k = j ; k < (int)stepVec.size(); ++k) { // set all the speeds after the temp speedlimit for duration of speedmanagement
                    currentDuration_m += stepVec.at(k).distanceFromEgo_m - stepVec.at(k-1).distanceFromEgo_m;
                    if (currentDuration_m < temp.tempSpeedlimit_for_m){
                        stepVec.at(k).speed_m_s = std::min(temp.tempSpeedlimitSpeed_m_s, stepVec.at(k).speed_m_s);
                    } else if (currentDuration_m == temp.tempSpeedlimit_for_m){
                        stepVec.at(k).speed_m_s = std::min(temp.tempSpeedlimitSpeed_m_s, stepVec.at(k).speed_m_s);
                        break;
                    } else {
                        // insert new end step for temporary limit
                        Step tempSpeedLimitStep;
                        tempSpeedLimitStep.point = Utils::interpolate_point(
                                stepVec.at(k).point,
                                stepVec.at(k-1).point,
                                currentDuration_m - temp.tempSpeedlimit_for_m);
                        tempSpeedLimitStep.isStep = false;
                        tempSpeedLimitStep.distanceFromEgo_m = std::max(0.0, temp.tempSpeedlimit_in_m + temp.tempSpeedlimit_for_m);
                        tempSpeedLimitStep.speed_m_s = temp.tempSpeedlimitSpeed_m_s;
                        std::cout << "temp speed end distance: " << tempSpeedLimitStep.distanceFromEgo_m << std::endl;
                        stepVec.insert(stepVec.begin() + k - 1, tempSpeedLimitStep); // insert object at correct position into StepVec
                        break;
                    }
                }
                break;
            }
            if (temp.tempSpeedlimit_in_m > stepVec.at(j - 1).distanceFromEgo_m && temp.tempSpeedlimit_in_m < stepVec.at(j).distanceFromEgo_m
                && temp.tempSpeedlimitSpeed_m_s <= stepVec.at(j-1).speed_m_s) { // inbetween steps
                Step tempSpeedLimitStep;
                tempSpeedLimitStep.distanceFromEgo_m = temp.tempSpeedlimit_in_m;
                std::cout << "temp speed start distance: " << tempSpeedLimitStep.distanceFromEgo_m << std::endl;
                tempSpeedLimitStep.speed_m_s = temp.tempSpeedlimitSpeed_m_s;
                std::cout << "temp speed speed_km_h: " << tempSpeedLimitStep.speed_m_s * 3.6 << std::endl;
                tempSpeedLimitStep.point = Utils::interpolate_point(
                        stepVec.at(j-1).point,
                        stepVec.at(j).point,
                        temp.tempSpeedlimit_in_m - stepVec.at(j - 1).distanceFromEgo_m);
                tempSpeedLimitStep.isStep = false;
                stepVec.insert(stepVec.begin() + j, tempSpeedLimitStep); // insert object at correct position into StepVec
                double currentDuration_m = 0;
                for (int k = j + 1; k < static_cast<int>(stepVec.size()); ++k) { // set all the speeds after the temp speedlimit for duration of speedmanagement
                    currentDuration_m += stepVec.at(k).distanceFromEgo_m - stepVec.at(k-1).distanceFromEgo_m;
                    if (currentDuration_m < temp.tempSpeedlimit_for_m){
                        stepVec.at(k).speed_m_s = std::min(tempSpeedLimitStep.speed_m_s, stepVec.at(k).speed_m_s);
                    } else if (currentDuration_m == temp.tempSpeedlimit_for_m){
                        stepVec.at(k).speed_m_s = std::min(tempSpeedLimitStep.speed_m_s, stepVec.at(k).speed_m_s);
                        break;
                    } else {
                        // insert new end step for temporary limit
                        tempSpeedLimitStep.distanceFromEgo_m = std::max(0.0, temp.tempSpeedlimit_in_m + temp.tempSpeedlimit_for_m);
                        std::cout << "temp speed end distance: " << tempSpeedLimitStep.distanceFromEgo_m << std::endl;
                        stepVec.insert(stepVec.begin() + k - 1, tempSpeedLimitStep); // insert object at correct position into StepVec
                        break;
                    }
                }
                break;
            }
        }
        for (int i = 0; i < stepVec.size(); ++i) {
            if (stepVec.at(i).distanceFromEgo_m < 0){
                std::cout << "negative distanceFromEgo_m at step: " << i << " with " << stepVec.at(i).distanceFromEgo_m << std::endl;
            }
        }
    }

    ////////////////////////////// %% Objekte verarbeiten ////////////////////////////////////
    double t_a_inline = mpaccStaticInput.time_headway_s; //sicherheitsabstand sekunden
    std::vector<double> safetydistance;
    std::vector<double> speedObject;
    std::vector<geometry_msgs::msg::Point> positionObject;

    for (int i = 1; i < (int)mpaccDynamicInput.objectsLaneVec.size(); ++i) { //start at 1 to ignore cars to the right
        if (mpaccDynamicInput.objectsLaneVec.at(i).front_m != 5000.0 && mpaccDynamicInput.objectsLaneVec.at(i).front_m <= lookAheadDistance_m) { //check if object is real and within look-a-head
            safetydistance.emplace_back();
            speedObject.emplace_back();
            positionObject.emplace_back(mpaccDynamicInput.objectsLaneVec.at(i).front);
            //safteydistance BACK is calculated based on inline tempS
            //peed_km_h
            safetydistance.back() =
                    mpaccDynamicInput.objectsLaneVec.at(i).front_m - ((mpaccDynamicInput.velEgo_m_s
                    + mpaccDynamicInput.objectsLaneVec.at(i).frontRelSpeed_m_s) * t_a_inline + mpaccStaticInput.offsetMinSafetyAcc_m + mpaccStaticInput.distRearaxleFrontbumper_m);
            double tempObjectSpeed_m_s = mpaccDynamicInput.velEgo_m_s + mpaccDynamicInput.objectsLaneVec.at(i).frontRelSpeed_m_s;
            if (tempObjectSpeed_m_s < 5 / 3.6) { // other car is slower than 5km/h or has negative speed
                tempObjectSpeed_m_s = 0; // just stop until safety gap is big enough, that we can "crep" again
            }
            speedObject.back() = tempObjectSpeed_m_s;
            std::cout << "object distance from ego: " << mpaccDynamicInput.objectsLaneVec.at(i).front_m << std::endl;
            if (safetydistance.back() <= 0) {
                if (speedObject.back() > 0) {
                    speedObject.back() = sqrt((speedObject.back() * speedObject.back()) - std::abs(2 * mpaccStaticInput.comfortable_decel_m_ss * safetydistance.back()));
                    std::cout << "speed squared: " << speedObject.back() * speedObject.back() << std::endl;
                    std::cout << "subtracted: " << std::abs(2 * mpaccStaticInput.comfortable_decel_m_ss * safetydistance.back()) << std::endl;
                    std::cout << "result: " << speedObject.back() * speedObject.back() - std::abs(2 * mpaccStaticInput.comfortable_decel_m_ss * safetydistance.back()) << std::endl;
                    if (std::isnan(speedObject.back())){
                        // might throw a nan when root is negative, only happens, if we should go with a negative speed, might never happen, but just in case :)
                        speedObject.back() = 0.0;
                    }
                }
                //berechnen der geschwindigkeit, die object hätte, wenn es |safetydistance_m| mit comfortable_deaccel_m/s² bschleunigt hätte.
                // Je stärker der sicherheitsabstand verletzt ist, desto langsamer werden wir
                //P - Regler falls Sicherheitsabstand nicht eingehalten ist.
                safetydistance.back() = mpaccStaticInput.sampleTimeSpeed_s * mpaccDynamicInput.velEgo_m_s; //setzt geschwindigkeitsziel DIREKT vor uns
            }
        }
    }
    if (mpaccDynamicInput.objectsLaneVec.at(0).front_m == 5000.0
    && mpaccDynamicInput.objectsLaneVec.at(1).front_m == 5000.0
    && mpaccDynamicInput.objectsLaneVec.at(2).front_m == 5000.0){
        std::cout << " --------------------- no objects ---------------------" << std::endl;
    }

    //find the slowest object in front or on left lane
    for (int i = 0; i < (int)safetydistance.size(); ++i) {
        for (int j = 1; j < (int)stepVec.size(); ++j) {
            // find the position of the object within the StepVec
            if ((safetydistance.at(i) > stepVec.at(j - 1).distanceFromEgo_m && safetydistance.at(i) < stepVec.at(j).distanceFromEgo_m && speedObject.at(i) <= stepVec.at(j-1).speed_m_s) // inbetween steps (can't be infront, as first step is always 0)
                || (j == (int)stepVec.size()-1 && safetydistance.at(i) > stepVec.at(j).distanceFromEgo_m && speedObject.at(i) <= stepVec.at(j).speed_m_s)) { // after last step
                Step objectStep;
                objectStep.distanceFromEgo_m = safetydistance.at(i);
                std::cout << "object safety distance: " << objectStep.distanceFromEgo_m << std::endl;
                objectStep.speed_m_s = speedObject.at(i);
                std::cout << "object tempSpeed_km_h: " << objectStep.speed_m_s * 3.6 << std::endl;
                objectStep.point = positionObject.at(i); //todo add point of safety gap, not object itself?
                objectStep.isStep = false; // not a native step, added because of object
                stepVec.insert(stepVec.begin() + j, objectStep); // insert object at correct position into StepVec
                for (int k = j + 1; k < (int)stepVec.size(); ++k) { // set all the speeds after the object to object speed, if higher
                    stepVec.at(k).speed_m_s = std::min(objectStep.speed_m_s, stepVec.at(k).speed_m_s);
                }
                break;
            }
        }
    }

    /// debugging fiz for raw maximum possible speeds without acceleration smoothing
    rawMaximumSpeeds_viz.poses.resize(stepVec.size());
    for (int i = 0; i < (int)stepVec.size(); ++i) {
        rawMaximumSpeeds_viz.poses.at(i).pose.position.x = stepVec.at(i).distanceFromEgo_m;
        rawMaximumSpeeds_viz.poses.at(i).pose.position.y = stepVec.at(i).speed_m_s;
    }

    ///////////// first run forwards
    /// calculate all the acceleration values
    for (int i = 0; i < (int)stepVec.size() - 1; ++i) {
        if (stepVec.at(i+1).speed_m_s > stepVec.at(i).speed_m_s){ // we may go faster
            double distanceNextStep_m = stepVec.at(i+1).distanceFromEgo_m - stepVec.at(i).distanceFromEgo_m;
            double speedAfterAccel_m_s = Utils::speedFromAccelAndDistance_m_s(
                    stepVec.at(i).speed_m_s, mpaccStaticInput.comfortable_accel_m_ss, distanceNextStep_m);
            stepVec.at(i+1).speed_m_s = std::min(stepVec.at(i + 1).speed_m_s, speedAfterAccel_m_s); // use slower speed
        }
    }

    ///////////// second run backwards
    /// calculate all the de-acceleration values
    for (int i = (int)stepVec.size() - 1; i >= 1; --i) {
        if (stepVec.at(i-1).speed_m_s > stepVec.at(i).speed_m_s){ // step behind us has higher speed, braking might be needed
            double distancePrevStep_m = stepVec.at(i).distanceFromEgo_m - stepVec.at(i-1).distanceFromEgo_m;
            double speedBeforeDecel_m_s = Utils::speedFromAccelAndDistance_m_s(
                    stepVec.at(i).speed_m_s, mpaccStaticInput.comfortable_decel_m_ss, distancePrevStep_m);
            stepVec.at(i-1).speed_m_s = std::min(stepVec.at(i - 1).speed_m_s, speedBeforeDecel_m_s); // use slower speed
        }
    }
    /// check for stronger decel for sudden lane end (edge case that shouldn't happen in real world conditions but better safe than sorry)
    if (stepVec.front().speed_m_s + 0.1 < mpaccDynamicInput.velEgo_m_s) { // check if calculated value is lower than current speed,
        std::cout << "stronger braking triggered!" << std::endl;
        // needs another pass to smooth out braking with more than comfortable! e.g. switching to a lane that ends soon or has a tight corner close.
        double slowestSpeed_m_s = stepVec.front().speed_m_s;
        int indexSlowestSpeed = 1;
        for (int i = 1; i < static_cast<int>(stepVec.size()); ++i) { // find the slowest speed from the front, that causes the unreachable deceleration with comfort
            if (stepVec.at(i).speed_m_s < slowestSpeed_m_s){
                slowestSpeed_m_s = stepVec.at(i).speed_m_s;
                indexSlowestSpeed = i;
            } else {
                break; // slowest speed from the front found, next speed was same or faster
            }
        }
        tempSpeed_km_h = slowestSpeed_m_s * 3.6;
        // use distance from ego to the slowest speed and ego velocity and velocity at "goal" step to calculate a new deceleration
        double strongerDecel_m_s =
                Utils::accelerationFromSpeedsAndDistance_m_ss(
                        mpaccDynamicInput.velEgo_m_s, slowestSpeed_m_s, stepVec.at(indexSlowestSpeed).distanceFromEgo_m); // offset is 1 second with current speed , but not 0 and not negative
        tempAcceleration_m_ss = strongerDecel_m_s;
        if (strongerDecel_m_s > 0) {
            std::cout << "ERROR: shouldn be negative?!" << std::endl;
        }
        std::cout << "strongerDecel_m_s: " << strongerDecel_m_s << std::endl;
        stepVec.front().speed_m_s = mpaccDynamicInput.velEgo_m_s;
        for (int i = 1; i < indexSlowestSpeed; ++i) { // interpolate new speeds to smoothly reach the lowest speed
            double distanceNextStep_m = stepVec.at(i).distanceFromEgo_m - stepVec.at(i-1).distanceFromEgo_m;
            double speedAfterDecel_m_s = Utils::speedFromAccelAndDistance_m_s(stepVec.at(i-1).speed_m_s, strongerDecel_m_s, distanceNextStep_m);
            stepVec.at(i).speed_m_s = speedAfterDecel_m_s;
            //std::cout << "speedAfterDecel_m_s at " << i << ": " << speedAfterDecel_m_s << std::endl;
        }
        if (true){
            double distanceNextStep_m = stepVec.at(indexSlowestSpeed).distanceFromEgo_m - stepVec.at(indexSlowestSpeed-1).distanceFromEgo_m;
            //double speedAfterDecel_m_s = Utils::speedFromAccelAndDistance_m_s(stepVec.at(indexSlowestSpeed-1).speed_m_s, strongerDecel_m_s, distanceNextStep_m);
            //std::cout << "speedAfterDecel_m_s calc: " << speedAfterDecel_m_s << " slowestSpeed_m_s orig: " << slowestSpeed_m_s << std::endl;
        }
    }

    ///////////// third run forwards (optional)
    /// smooth peaks and stopping to stillstand
    // todo smooth peaks and stopping to 0 - is it even needed? -> testing will tell

    /////////////////// convert steps into Trajectory for MCM
    // todo mpacc -> mcm traj


    // in relation to current speed and configurable with time (this didn't worked well ...)
    /**double readDistance_m = std::max(velEgo_m_s * readTime_s, 1.25); // find a good minimum readDistance_m so the car will start to roll and not stall

    if (false){ //interpolate speed from readDistance
        for (int i = 0; i < (int)stepVec.size() - 1; ++i) {
            if (stepVec.at(i).distanceFromEgo_m <= readDistance_m && readDistance_m < stepVec.at(i+1).distanceFromEgo_m){
                if (stepVec.at(i).distanceFromEgo_m == readDistance_m) {
                    tempS
                   peed_km_h = stepVec.at(i).speed_m_s * 3.6f;
                } else {
                    tempS
                   peed_km_h = interpolateY(readDistance_m,
                                              stepVec.at(i).distanceFromEgo_m, stepVec.at(i).speed_m_s,
                                              stepVec.at(i+1).distanceFromEgo_m, stepVec.at(i+1).speed_m_s) * 3.6;
                }
                break;
            }
        }
    }
    if (false){ // get the closest step to readDistance (or always the next after?)
        for (int i = 0; i < (int)stepVec.size() - 1; ++i) {
            if (stepVec.at(i).distanceFromEgo_m <= readDistance_m && readDistance_m < stepVec.at(i+1).distanceFromEgo_m){
                if (readDistance_m - stepVec.at(i).distanceFromEgo_m <= stepVec.at(i+1).distanceFromEgo_m - readDistance_m && i != 0){
                    tempS
                   peed_km_h = stepVec.at(i).speed_m_s * 3.6;
                } else {
                    tempS
                   peed_km_h = stepVec.at(i+1).speed_m_s * 3.6;
                }
                break;
            }
        }
    }*/

    /////////////////////// viz ///////////////////////
    /// steps as is for debugging view
    for (int i = 0; i < (int)stepVec.size(); ++i) {
        mpaccDebugging_marker_viz.markers.emplace_back();
        mpaccDebugging_marker_viz.markers.back().header.frame_id = mpaccStaticInput.namesp + "base_link";
        mpaccDebugging_marker_viz.markers.back().ns = "raw_steps";
        mpaccDebugging_marker_viz.markers.back().action = visualization_msgs::msg::Marker::ADD;
        mpaccDebugging_marker_viz.markers.back().type = visualization_msgs::msg::Marker::SPHERE;
        mpaccDebugging_marker_viz.markers.back().pose.position.y = stepVec.at(i).speed_m_s;
        mpaccDebugging_marker_viz.markers.back().pose.position.x = stepVec.at(i).distanceFromEgo_m;
        mpaccDebugging_marker_viz.markers.back().pose.position.z = 0.1;
        mpaccDebugging_marker_viz.markers.back().scale.x = 1;
        mpaccDebugging_marker_viz.markers.back().scale.y = 1;
        mpaccDebugging_marker_viz.markers.back().scale.z = 1;
        mpaccDebugging_marker_viz.markers.back().color.r = 1;
        mpaccDebugging_marker_viz.markers.back().color.g = 0;
        mpaccDebugging_marker_viz.markers.back().color.b = 0;
        mpaccDebugging_marker_viz.markers.back().color.a = 0.9;
        mpaccDebugging_marker_viz.markers.back().id = mpaccDebugging_marker_viz.markers.at(mpaccDebugging_marker_viz.markers.size() - 2).id + 1;
    }

    /// interpolated steps for debugging view
    int indexCurrStep = 1;
    for (double i = stepVec.front().distanceFromEgo_m; i < stepVec.back().distanceFromEgo_m; i = i + 2.0) {
        while (indexCurrStep < (int)stepVec.size() - 1 && stepVec.at(indexCurrStep).distanceFromEgo_m < i){
            ++indexCurrStep; // look for the first index bigger than i
        }
        mpaccDebugging_marker_viz.markers.emplace_back();
        mpaccDebugging_marker_viz.markers.back().header.frame_id = mpaccStaticInput.namesp + "base_link";
        mpaccDebugging_marker_viz.markers.back().ns = "interpolated_steps";
        mpaccDebugging_marker_viz.markers.back().action = visualization_msgs::msg::Marker::ADD;
        mpaccDebugging_marker_viz.markers.back().type = visualization_msgs::msg::Marker::SPHERE;
        mpaccDebugging_marker_viz.markers.back().pose.position.y = Utils::interpolateY(i,
                                                                                       stepVec.at(indexCurrStep-1).distanceFromEgo_m, stepVec.at(indexCurrStep-1).speed_m_s,
                                                                                       stepVec.at(indexCurrStep).distanceFromEgo_m, stepVec.at(indexCurrStep).speed_m_s);
        mpaccDebugging_marker_viz.markers.back().pose.position.x = i;
        mpaccDebugging_marker_viz.markers.back().pose.position.z = 0;
        mpaccDebugging_marker_viz.markers.back().scale.x = 1;
        mpaccDebugging_marker_viz.markers.back().scale.y = 1;
        mpaccDebugging_marker_viz.markers.back().scale.z = 1;
        mpaccDebugging_marker_viz.markers.back().color.r = 0;
        mpaccDebugging_marker_viz.markers.back().color.g = 0;
        mpaccDebugging_marker_viz.markers.back().color.b = 1;
        mpaccDebugging_marker_viz.markers.back().color.a = 0.9;
        mpaccDebugging_marker_viz.markers.back().id = mpaccDebugging_marker_viz.markers.at(mpaccDebugging_marker_viz.markers.size() - 2).id + 1;
    }

    /// viz for visuals with car
    mpacc_viz.markers.clear();
    mpacc_viz.markers.resize(stepVec.size());
    mpacc_viz.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
    for (int i = 1; i < (int)stepVec.size(); ++i) {
        mpacc_viz.markers.at(i).header.frame_id = mpaccStaticInput.namesp + "base_link";
        mpacc_viz.markers.at(i).ns = "steps";
        mpacc_viz.markers.at(i).action = visualization_msgs::msg::Marker::ADD;
        mpacc_viz.markers.at(i).type = visualization_msgs::msg::Marker::SPHERE;
        mpacc_viz.markers.at(i).pose.position = stepVec.at(i).point;
        mpacc_viz.markers.at(i).pose.position.z += stepVec.at(i).speed_m_s / 33.3333 * 6; // height shows speed for better visual understanding of speed difference :)
        mpacc_viz.markers.at(i).scale.x = 1.0;
        mpacc_viz.markers.at(i).scale.y = 1.0;
        mpacc_viz.markers.at(i).scale.z = 1.0;

        if (!stepVec.at(i).isStep){ // non raw steps are red, because they only appear, when they are slower than us ;)
            mpacc_viz.markers.at(i).color.r = 0.5;
        } else if (stepVec.at(i).speed_m_s > stepVec.at(i - 1).speed_m_s){ // we are accelerating
            mpacc_viz.markers.at(i).color.g = 1;
        } else if (stepVec.at(i).speed_m_s == stepVec.at(i - 1).speed_m_s) { // we hold the same speed -> blue
            mpacc_viz.markers.at(i).color.b = 1;
        } else if (stepVec.at(i).speed_m_s < stepVec.at(i - 1).speed_m_s) { // we are slowing down -> red
            mpacc_viz.markers.at(i).color.r = 1;
        }

        mpacc_viz.markers.at(i).color.a = 1.0;
        mpacc_viz.markers.at(i).id = i;
    }
    // just use a second loop as it is easier to read with the indices
    for (int i = 2; i < (int)stepVec.size(); ++i) {
        if (!stepVec.at(i).isStep || !stepVec.at(i-1).isStep) {
            continue; // skip object steps for now, as they might be virtually misplaced from real position when the distance to safety gap is negative
        }
        mpacc_viz.markers.emplace_back();
        mpacc_viz.markers.back().header.frame_id = mpaccStaticInput.namesp + "base_link";
        mpacc_viz.markers.back().ns = "lines";
        mpacc_viz.markers.back().action = visualization_msgs::msg::Marker::ADD;
        mpacc_viz.markers.back().type = visualization_msgs::msg::Marker::LINE_LIST;
        mpacc_viz.markers.back().pose = mpacc_viz.markers.at(i).pose;
        mpacc_viz.markers.back().color = mpacc_viz.markers.at(i).color;
        mpacc_viz.markers.back().points.resize(2);
        mpacc_viz.markers.back().points.back() = Utils::subtractPoints(mpacc_viz.markers.at(i).pose.position,
                                                                mpacc_viz.markers.at(i - 1).pose.position);
        mpacc_viz.markers.back().scale.x = 0.1;
        mpacc_viz.markers.back().color.a = 1.0;
        mpacc_viz.markers.back().id = (mpacc_viz.markers.end()-2)->id + 1;
    }

    /** only needed when there is a point that we read the next speed from, but that didn't wanted to work correctly
    mpaccDebugging_marker_viz.markers.emplace_back();
    mpaccDebugging_marker_viz.markers.back().header.frame_id = namesp + "base_link";
    mpaccDebugging_marker_viz.markers.back().ns = "ReadSpeed";
    mpaccDebugging_marker_viz.markers.back().action = visualization_msgs::msg::Marker::ADD;
    mpaccDebugging_marker_viz.markers.back().type = visualization_msgs::msg::Marker::SPHERE;
    mpaccDebugging_marker_viz.markers.back().pose.position.y = tempS
    peed_km_h / 3.6f;
    mpaccDebugging_marker_viz.markers.back().pose.position.x = readDistance_m;
    mpaccDebugging_marker_viz.markers.back().pose.position.z = 0;
    mpaccDebugging_marker_viz.markers.back().scale.x = 1.5;
    mpaccDebugging_marker_viz.markers.back().scale.y = 1.5;
    mpaccDebugging_marker_viz.markers.back().scale.z = 1.0;
    mpaccDebugging_marker_viz.markers.back().color.r = 0;
    mpaccDebugging_marker_viz.markers.back().color.g = 1;
    mpaccDebugging_marker_viz.markers.back().color.b = 0;
    mpaccDebugging_marker_viz.markers.back().color.a = 0.9;
    mpaccDebugging_marker_viz.markers.back().id = mpaccDebugging_marker_viz.markers.at(mpaccDebugging_marker_viz.markers.size() - 2).id + 1;*/

    if (true){ // find next fastest / slowest speed and send it + real acceleration value
        if (tempAcceleration_m_ss == 0){
            if (stepVec.at(1).speed_m_s > mpaccDynamicInput.velEgo_m_s){ // accel
                double fastestSpeed_m_s = stepVec.front().speed_m_s;
                for (int i = 1; i < (int)stepVec.size(); ++i) { // find the fastest speed from the front
                    if (stepVec.at(i).speed_m_s > fastestSpeed_m_s){
                        fastestSpeed_m_s = stepVec.at(i).speed_m_s;
                    } else {
                        tempSpeed_km_h = fastestSpeed_m_s * 3.6;
                        tempAcceleration_m_ss = mpaccStaticInput.comfortable_accel_m_ss;
                        break; // slowest speed from the front found, next speed was same or faster
                    }
                }
            }
            else if (stepVec.at(1).speed_m_s < mpaccDynamicInput.velEgo_m_s){ // decel
                double slowestSpeed_m_s = stepVec.front().speed_m_s;
                for (int i = 1; i < (int)stepVec.size(); ++i) { // find the slowest speed from the front
                    if (stepVec.at(i).speed_m_s < slowestSpeed_m_s){
                        slowestSpeed_m_s = stepVec.at(i).speed_m_s;
                    } else {
                        tempSpeed_km_h = slowestSpeed_m_s * 3.6;
                        tempAcceleration_m_ss = -1 * Utils::accelerationFromSpeedsAndDistance_m_ss(stepVec.front().speed_m_s, slowestSpeed_m_s, stepVec.at(i-1).distanceFromEgo_m);
                        if (tempAcceleration_m_ss > mpaccStaticInput.comfortable_decel_m_ss + 0.1 || tempAcceleration_m_ss < mpaccStaticInput.comfortable_decel_m_ss - 0.1){
                            std::cout << "decel was too different from comfy: " << tempAcceleration_m_ss << std::endl;
                        } else {
                            tempAcceleration_m_ss = mpaccStaticInput.comfortable_decel_m_ss;
                        }
                        break; // slowest speed from the front found, next speed was same or faster
                    }
                }
            }
            else { // same (probably never happens)
                tempSpeed_km_h = mpaccDynamicInput.velEgo_m_s * 3.6;
                tempAcceleration_m_ss = mpaccStaticInput.comfortable_accel_m_ss;
                std::cout << "hello pls don't read this haha" << std::endl;
            }
        } else { // we already know we are braking harder than expected from backwards check
            std::cout << "braking stronger for something slow and close! ;)" << std::endl;
            tempAcceleration_m_ss = -tempAcceleration_m_ss;
        }
    }

    // todo quick n dirty ...
    if (look_ahead_index_christian == local_position_index) {
        // cars position is already tha last pose, something breaks in the logic above, would be better to slit everything apart in smaller methods *cough* and then check this first
        mpacc_viz.markers.clear();
        mpacc_viz.markers.resize(2);
        mpacc_viz.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
        mpacc_viz.markers.at(1).header.frame_id = mpaccStaticInput.namesp + "base_link";
        mpacc_viz.markers.at(1).ns = "steps";
        mpacc_viz.markers.at(1).action = visualization_msgs::msg::Marker::ADD;
        mpacc_viz.markers.at(1).type = visualization_msgs::msg::Marker::SPHERE;
        mpacc_viz.markers.at(1).pose.position = stepVec.back().point;
        mpacc_viz.markers.at(1).pose.position.z += 0.0; // height shows speed for better visual understanding of speed difference :)
        mpacc_viz.markers.at(1).scale.x = 1.0;
        mpacc_viz.markers.at(1).scale.y = 1.0;
        mpacc_viz.markers.at(1).scale.z = 1.0;
        mpacc_viz.markers.at(1).color.a = 1.0;
        mpacc_viz.markers.at(1).id = 1;
        mpacc_viz.markers.at(1).color.b = 1;

        /// didn't do this one is dirty anyway "mpaccDebugging_marker_viz"

        tempSpeed_km_h = 0.0;
        tempAcceleration_m_ss = 0.0;
    }

    speed_km_h = tempSpeed_km_h;
    acceleration_m_ss = tempAcceleration_m_ss;
}

const std::vector<Step> &MPACC::getStepVec() const {
    return stepVec;
}

double MPACC::getAcceleration_m_ss() const {
    return acceleration_m_ss;
}

double MPACC::getSpeed_km_h() const {
    return speed_km_h;
}

MPACC::MPACC() {}

nav_msgs::msg::Path &MPACC::getRawMaximumSpeedsViz()  {
    return rawMaximumSpeeds_viz;
}

visualization_msgs::msg::MarkerArray &MPACC::getMpaccDebuggingMarkerViz()  {
    return mpaccDebugging_marker_viz;
}

visualization_msgs::msg::MarkerArray &MPACC::getMpaccViz()  {
    return mpacc_viz;
}