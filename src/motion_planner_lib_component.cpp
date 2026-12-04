// c++ native
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <fstream>
// ros2 native
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int16.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include "std_msgs/msg/bool.hpp"
// ros2 custom
#include "objects_on_lane_msgs/msg/objects_on_lane_stamped.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "car_msgs/msg/vehicle_state_stamped.hpp"
#include "new_route_msgs/msg/route_stamped.hpp"
#include <routegoal_msgs/msg/routegoal_stamped.hpp>
#include "adp_core_msgs/msg/object_array_stamped.hpp"
#include "adp_core_msgs/msg/object_trajectory_array_stamped.hpp"
#include <car_msgs/msg/steering_cmd_stamped.hpp>
#include "no_stop_msgs/msg/no_stop.hpp"
#include "path_trajectory_msgs/msg/path_trajectory_stamped.hpp"
// c++ custom
#include "motion_planner_structs.h"
#include "SubsPubsTimersParams.h"
#include "MPACC/MPACC.h"

using namespace std::chrono_literals;

class MotionPlanner : public rclcpp::Node {

public:
    explicit MotionPlanner(bool unused) : Node("motion_planner_test"){} // needed for tests

    MotionPlanner() : Node("motion_planner") {
        init();
        prm = declareParams(this);
        declareSubscribers();
        declarePublishers();

        // declare params need to happen before this or static valuse will read defaults only
        MPACCStaticInput staticInput;
        staticInput.comfortable_accel_m_ss = prm.comfortable_accel_m_ss;
        staticInput.time_headway_s = prm.time_headway_s;
        staticInput.frictionCoefficient = prm.frictionCoefficient;
        staticInput.distRearaxleFrontbumper_m = prm.distRearaxleFrontbumper_m;
        staticInput.lanechangeRotationForce = prm.lanechangeRotationForce;
        staticInput.comfortable_decel_m_ss = prm.comfortable_decel_m_ss;
        staticInput.namesp = ns;
        staticInput.sampleTimeSpeed_s = sampleTimeSpeed_s;
        staticInput.offsetMinSafetyAcc_m = prm.offsetMinSafetyAcc_m;
        staticInput.laneEndOffset_s = prm.laneEndOffset_s;
        mpacc.init(staticInput);

        if (prm.collectSpeedData) { //start new measurement
            out.open(prm.fileDirectory + "collectedSpeedData.txt", std::ios::app);
            out << "Starting new measurement" << std::endl;
            out << "curr_speed km/h ; send_speed km/h ; send_accel m/s² ; drivekit bool" << std::endl;
            out << std::fixed << std::setprecision(16) << std::endl;
        }

        declareTimers(); // has to be after setting static MPACC stuff
    }

    // path generation
    nav_msgs::msg::Path plannedPath_base_link; //current path the car will follow "planned path"
    nav_msgs::msg::Path desiredPath_base_link; //path that we would like to go but can't cause another object is blocking us
    int lowestLane = 1; //when 1, then there is no emergencylane
    ulong egoCurrLaneIndex = 0.0; //current index on current lane (updated everytime a new position or path is received!)
    double remainingLaneDistance_m = 0.0; //distance in meters until end of current lane
    double distanceStop_m = 0.0; //~distance we would need, if we start to brake with comftable_deacceleration right now
    ulong look_ahead_index = 0; //~index of pose, at which we would end up if we started to brake with comftable deaccel right now
    const double min_lanechange_lenght = 5.0;

    std::vector<ObjectsOnLane> objectsLaneVec; //objects that are on our current, left and right neighbour lane

    ///////////////////////////////////////// ACC /////////////////////////////////////////
    MPACC mpacc;
    double accMemory_accel_m_ss = 0.0;
    std::vector<std::vector<RoutgoalSpeed>> routegoalSpeeds{15};

    /// old old velocity
    double distance_goalpoint_to = 0; //todo why global
    double minAccelToEnd_m_ss = 0;
    bool drivekit_lon_active = false;
    bool corner = false;
    double oldAcceleration_m_ss = 0.0; //stores original accel when braking for a speedzone given from maneuver_planner
    bool newRoutegoalSpeedlimit = false;
    double current_accelertion_m_ss = 0.0;
    bool last_segment = false;
    int current_segment = 0; //0 is straight, -1 is right , 1 is left
    std::vector<segment> segment_vec;
    geometry_msgs::msg::Pose path_end;
    bool acc_enabled = true; //enable or disable acc
    bool ignoreObjects = true;

    /// MPACC
    double sampleTimeSpeed_s = 0.1; // todo not used currently ... current mpacc is not how  it should be,
    // todo because there was a bug with vehicle control but I change so much in mpacc
    // todo because i though the problem is there and not vehicle control, so now mpacc is working but not as it should ...
    // todo the way it should be is, that it always sends the speed a certain point into the distance and acceleration really high, so we truly only regulate based on the next speed all the time.
    std::ofstream out; //speed_km_h of car and speed_km_h of calculation

    ///////////////////////////////////////// lane change stuff /////////////////////////////////////////
    char localCurrentLane = 0; //locally saves current lane, can be used to compare to the live value and get the time, where the car switches from FROM lane -> to TO lane.
    double length_lanechange_meter = 0; //actual position_m of the path
    bool lanechange_requested = false; //lane change request
    bool lanechange_allowed = false; //lane change request was allowed
    bool lanechange_send = false; //true if lanechange was sent
    bool lanechange_calculation = false; //if the lanechange is calculated or not
    short from_lane = 0; //lane change FROM
    short to_lane = 0; //lane change TO
    short lanechangeDirection = 0; //lanechange direction -1 is right, 1 is left
    bool is_changing = false; //true during a lanechange
    nav_msgs::msg::Path lanechange_local; //latest calculated lane change
    std::vector<headwayLane> headwayVec{3};
    bool writeFirstPathToFile = false; //writes first localPath to file

    /// automatic overtake
    bool freeLaneChoice = true; // if we have free choice to choose our lane from maneuver_planner
    bool overtakeAllowed = true; // if overtaking is currently allowed or not by motion_planner
    std::vector<laneSlot> laneSlotsVec;

    ///////////////////////////////////////// Cluster HMI /////////////////////////////////////////
    int direction = 1.0; //direction of lanechange for Cluster -1 is left, 1 is right
    std::chrono::time_point<std::chrono::system_clock> last_ts; //stops the time for calculating driven distance
    double driven_distance_m = 0; //distance in m driven during lanechange
    std_msgs::msg::Float64 codeLanechange; //codes for lane change information

    ////////////// Initialize //////////////
    void init() {
     // todo is this needed here or could this be done differently?
        routegoalSpeeds.resize(15);

        /// namespace ///
        ns = this->get_namespace();
        if (ns != "/") {
            ns += "/";
        }
        ns = ns.substr(1, ns.size());
    }
    void declareSubscribers() {

        sub.sub_vehicle_state = this->create_subscription<car_msgs::msg::VehicleStateStamped>(
            "vehicle_state", 1,std::bind(&MotionPlanner::vehicle_state_callback, this, std::placeholders::_1));
        sub.sub_cmd_lanechange = this->create_subscription<std_msgs::msg::Int16>(
            "lanechange_enable", 1,std::bind(&MotionPlanner::convert_enable_lanechange_callback, this, std::placeholders::_1));
        sub.sub_local_position = this->create_subscription<geometry_msgs::msg::PointStamped>(
            "local/position", 1,std::bind(&MotionPlanner::local_position_callback, this, std::placeholders::_1));
        sub.sub_local_route = this->create_subscription<new_route_msgs::msg::RouteStamped>(
            "local/route", 1,std::bind(&MotionPlanner::local_route_callback, this, std::placeholders::_1)); //current route
        sub.sub_no_stop = this->create_subscription<no_stop_msgs::msg::NoStop>(
            "no_stop", 1,std::bind(&MotionPlanner::no_stop_callback, this, std::placeholders::_1));
        sub.sub_routegoal = this->create_subscription<routegoal_msgs::msg::RoutegoalStamped>(
            "routegoal", 1,std::bind(&MotionPlanner::routegoal_callback, this, std::placeholders::_1)); //commands from maneuver_planner
        sub.sub_heading = this->create_subscription<std_msgs::msg::Float64>(
            "local/heading", 1,std::bind(&MotionPlanner::heading_callback,this, std::placeholders::_1)); //heading
        sub.sub_gps_heading = this->create_subscription<std_msgs::msg::Float64>(
            "gps/heading", 1,std::bind(&MotionPlanner::gps_heading_callback, this, std::placeholders::_1)); //heading_gps_deg

        //freespace
        sub.next_intersection_clear = this->create_subscription<std_msgs::msg::Float64>(
            "intersection_clear", 1,std::bind(&MotionPlanner::intersection_clear_callback, this, std::placeholders::_1));

        if (prm.radarOnSFoff){
            sub.sub_adp_objects = this->create_subscription<adp_core_msgs::msg::ObjectArrayStamped>(
                "perception_pdk/adp", 1,std::bind(&MotionPlanner::adp_objects_callback,this,std::placeholders::_1)); //radar objects
        }
        else{
            sub.sub_adp_traj_objects = this->create_subscription<adp_core_msgs::msg::ObjectTrajectoryArrayStamped>(
                "sensorfusion/adp", 1,std::bind(&MotionPlanner::adp_traj_objects_callback, this, std::placeholders::_1)); //sensorfusion objects
        }
    }
    void declarePublishers() {
        ////////////////////// Publisher //////////////////////
        /// misc
        pub.pub_base_link_rear_bumper = this->create_publisher<geometry_msgs::msg::PointStamped>("rviz/base_link_rear_bumper", 1);
        pub.pub_base_link_front_bumper = this->create_publisher<geometry_msgs::msg::PointStamped>("rviz/base_link_front_bumper", 1);
        pub.pub_base_link_front_axle = this->create_publisher<geometry_msgs::msg::PointStamped>("rviz/base_link_front_axle", 1);

        /// velocity
        pub.pub_ackermann_vehicle_control = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("ackermann",1); //sends speed_km_h and acceleration information to vehicle_control_longitude
        //todo pub_ackermann_ad_calculation not needed anymore, when mcm / collision stuff is handled in motion_planner
        pub.pub_ackermann_ad_calculation = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("ackermann_ad_calculation",1); //sends speed_km_h and acceleration information to v2x interface
        pub.pub_mpacc_viz = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/mpacc", 1);
        pub.pub_path_trajectory = this->create_publisher<path_trajectory_msgs::msg::PathTrajectoryStamped>("pathTrajectory", 1);
        pub.pub_path_trajectory_viz = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/pathTrajectory", 1);

        /// steering
        pub.pub_local_path = this->create_publisher<nav_msgs::msg::Path>("local/path",1); //sends path the car follows (ftc_deg or mpc_deg)

        /// HMI display
        pub.pub_display_objects_on_lane = this->create_publisher<objects_on_lane_msgs::msg::ObjectsOnLaneStamped>("display/obj_on_lane", 1); //publishes information for 6 cars to the display
        pub.pub_lanechange_progress = this->create_publisher<std_msgs::msg::Float64>("display/lanechange_progress",1); //sends progress of lanechange 0-1. negative is left, positiv is right and lane change codes

        /// MCM
        pub.pub_desired_path = this->create_publisher<nav_msgs::msg::Path>("out/desiredPath_base_link", 1);

        /// Objects
        pub.pub_local_position_obj = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/objects",1); // viz of to it known objects
        pub.pub_rviz_objects_on_lane = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/onLane",1); // viz of objects on lane (maximum 6)
        pub.pub_rviz_headway = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz/headway",1); // viz of headway
        pub.pub_no_stop_point = this->create_publisher<geometry_msgs::msg::PointStamped>("rviz/motion_planner_no_stop_point", 1); // viz of no stop point

        /// Visually debugging
        pub.pub_plot_steps = this->create_publisher<nav_msgs::msg::Path>("rviz_debug/steps", 1); //mpacc
        pub.pub_switch = this->create_publisher<visualization_msgs::msg::MarkerArray>("rviz_debug/switch", 1); //mpacc

    }
    void declareTimers() {
        tmr.timer_calc_path = this->create_wall_timer(30ms, std::bind(&MotionPlanner::calculate_path_callback, this)); //checks where we are or if we want to do a lane change and publishes i
        tmr.timer_calc_vel = this->create_wall_timer(1000ms * sampleTimeSpeed_s,std::bind(&MotionPlanner::vel_callback_new, this)); //calculates speeds and acceleration
    }

    //////////////////////////// Callbacks ////////////////////////////
    ///// todo put all subscribed data into a struct or give the variable a certain add on, so you immediately see, that this variable is from a subscription?

    ////////////// general data //////////////
    BaselinkPositions baselinkPositions;
    void local_position_callback(const geometry_msgs::msg::PointStamped::SharedPtr msg) {
        baselinkPositions.header = msg->header;
        baselinkPositions.rearAxle = msg->point;

        // todo let one node alone do all this and have ONE publisher that sends out the baselinkPosition struct! ;)
        geometry_msgs::msg::Point temp;
        double theta = heading_gps_deg * M_PI / 180;
        temp.y = -prm.distRearaxleBackbumper_m;
        temp.x = 0.0;
        temp = rotate_point_counterclockwise(-theta, temp);
        temp.x = baselinkPositions.rearAxle.x + temp.x;
        temp.y = baselinkPositions.rearAxle.y + temp.y;
        geometry_msgs::msg::PointStamped tempStamped;
        tempStamped.point = temp;
        tempStamped.header.frame_id = ns + "base_link";
        pub.pub_base_link_rear_bumper->publish(tempStamped);
        baselinkPositions.rearBumper = temp;

        temp.y = prm.distRearaxleFrontbumper_m;
        temp.x = 0.0;
        temp = rotate_point_counterclockwise(-theta, temp);
        temp.x = baselinkPositions.rearAxle.x + temp.x;
        temp.y = baselinkPositions.rearAxle.y + temp.y;
        tempStamped.point = temp;
        pub.pub_base_link_front_bumper->publish(tempStamped);
        baselinkPositions.frontBumper = temp;

        temp.y = prm.wheelBase_m;
        temp.x = 0.0;
        temp = rotate_point_counterclockwise(-theta, temp);
        temp.x = baselinkPositions.rearAxle.x + temp.x;
        temp.y = baselinkPositions.rearAxle.y + temp.y;
        tempStamped.point = temp;
        pub.pub_base_link_front_axle->publish(tempStamped);
        baselinkPositions.frontAxle = temp;

        pathIndexRemainingLane();
    }

    double heading_local_deg = 0.0; //heading
    void heading_callback(const std_msgs::msg::Float64::SharedPtr heading) {
        heading_local_deg = heading->data;
        //std::cout << "local heading: " << heading_local_deg << std::endl;

        //calculate heading from path, when there is no gps heading for testing
        /**if (local_route.paths.empty()) {
            return;
        }
        //calculate track heading
        geometry_msgs::msg::Point temp_position = local_route.paths.at(local_route.current_lane).poses.at(
                Utils::closest_path_index(baselinkPositions.rearAxle,
                                          local_route.paths.at(local_route.current_lane))).pose.position;
        geometry_msgs::msg::Point temp2_position = local_route.paths.at(local_route.current_lane).poses.at(
                1 + Utils::closest_path_index(baselinkPositions.rearAxle,
                                              local_route.paths.at(local_route.current_lane))).pose.position;
        heading_local_deg =
                180 - Utils::calculateHeading_deg(temp_position.y, temp_position.x, temp2_position.y, temp2_position.x);
        if (heading_local_deg < 0) {
            heading_local_deg += 360.0;
        }*/
    }

    double heading_gps_deg = 0.0; //heading_gps_deg
    void gps_heading_callback(const std_msgs::msg::Float64::SharedPtr heading) {
        heading_gps_deg = heading->data;
    }
    double nextIntersectionNotClearDistance_m = 0;
    bool brakedForIntersection = false;
    void intersection_clear_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        nextIntersectionNotClearDistance_m = msg->data;
    }

    double velEgo_m_s = 0.0; //current speed_km_h of our car
    void vehicle_state_callback(const car_msgs::msg::VehicleStateStamped::SharedPtr msg) {
        velEgo_m_s = (msg->vehicle_state.wheels.lf_speed.data
                      + msg->vehicle_state.wheels.rf_speed.data
                      + msg->vehicle_state.wheels.lr_speed.data
                      + msg->vehicle_state.wheels.rr_speed.data) / 4 / 3.6;
        //std::cout << velEgo_m_s << std::endl;
        if (velEgo_m_s < 0) {
            velEgo_m_s = 0;
        }
        drivekit_lon_active = (bool) msg->vehicle_state.drivekit.brake_enabled.data &&
                              (bool) msg->vehicle_state.drivekit.throttle_enabled.data;
        if (!drivekit_lon_active) {
            last_segment = false;
        }
    }

    ////////////// route / path / lane changes //////////////
    void convert_enable_lanechange_callback(const std_msgs::msg::Int16::SharedPtr msg) {
        std::cout << "lanechange from ros callback: " << msg->data << std::endl;
        enable_lanechange(msg->data);
    }

    new_route_msgs::msg::Route local_route;
    void local_route_callback(const new_route_msgs::msg::RouteStamped::SharedPtr msg) {
        if (!validateRouteMsgs(msg)) {
            return;
        }
        local_route = msg->routes;

        if (msg->routes.lanetype == EMERGENCY || msg->routes.current_lane == 0 || msg->routes.lanetype == MOTORWAY_ACCES) {
            lowestLane = 0; //we could drive on 0
        } else {
            lowestLane = 1; //lowest drivable lane is 1 as 0 is dummy empty
        }
        map_objects_on_lanes();
    }
    static bool validateRouteMsgs(const new_route_msgs::msg::RouteStamped::SharedPtr msg) {
        if (msg->routes.lanetype == EMERGENCY
        && (msg->routes.paths.empty() || msg->routes.paths.at(0).poses.empty())) { //emergencylane but there are no paths or path0 is empty
            //TODO send signal to stop the car?
            std::cout << "ERROR route has empty path 0 with emergency lane true" << std::endl;
            return false;
        }

        for (int i = 1; i < msg->routes.paths.size(); ++i) {
            if (msg->routes.paths.at(i).poses.empty()) {
                //TODO send signal to stop the car?
                std::cout << "ERROR path " << i << " size: " << msg->routes.paths.at(i).poses.size() << std::endl;
                return false;
            }
        }

        return true;
    }

    routegoal_msgs::msg::Routegoal routegoal; //latest commands from maneuver_planner
    void routegoal_callback(const routegoal_msgs::msg::RoutegoalStamped::SharedPtr msg) {
        routegoal = msg->routegoal;
        routegoal_logic();
    }
    double velDesired_m_s = 0.0; //speed_km_h we want to go or highest legal allowed speed_km_h
    void routegoal_logic() { // todo find better name
        //100 means don't lanechange/ stay on current lane
        if (static_cast<int>(routegoal.lane) != 100 && static_cast<int>(routegoal.lane) >= lowestLane &&
            routegoal.lane < static_cast<short>(local_route.paths.size())) {
            if (routegoal.trigger_distance <= 0) { //time to do the lanechange is now!
                if (!lanechange_requested && !lanechange_allowed && !is_changing && routegoal.lane != local_route.current_lane) { //no other lanechange is in progress and to lane is different than from lane
                    std::cout << "lanchenge request from routegoal (maneuver_planner) : " << routegoal.lane << std::endl;
                    enable_lanechange(routegoal.lane);
                    freeLaneChoice = false; //when maneuver_planner tells us what to do, automatic overtake will be disabled
                }
            } else {
                //todo what else?
            }
        } else if (static_cast<int>(routegoal.lane) == 100) {
            freeLaneChoice = true; //lane 100 means we are free to use any lane we want
        }

        //4 means temporary speedlimit
        if (routegoal.road_sign_code == 4) { // routegoal for mpacc
            if (routegoal.duration_distance > 0) {
                if (static_cast<int>(routegoal.lane) < 15 && static_cast<int>(routegoal.lane) >= 0){
                    routegoalSpeeds.at(routegoal.lane).emplace_back();
                    auto temp = routegoalSpeeds.at(routegoal.lane).back();
                    temp.tempSpeedlimitSpeed_m_s = routegoal.speed_kmh / 3.6f;
                    temp.tempSpeedlimit_in_m = routegoal.trigger_distance;
                    temp.tempSpeedlimit_for_m = routegoal.duration_distance;
                    temp.decel = SOFT;
                    newRoutegoalSpeedlimit = true;
                } else {
                    std::cerr << "speedlimit with free lanechoice!" << std::endl;
                }
            }
            else if (routegoal.duration_distance == 0){
                newRoutegoalSpeedlimit = false;
            }
        }

        if (routegoal.road_sign_code != 4) {
            velDesired_m_s = static_cast<float>(routegoal.speed_kmh) / 3.6f; //speed_km_h is always immediate set
            calculate_velocities(); // only for smacc -> split apart in submodules, basically same calculation is included in mpacc
        }
    }

    ////////////// object related //////////////
    no_stop_msgs::msg::NoStop noStopVec;
    void no_stop_callback(const no_stop_msgs::msg::NoStop::SharedPtr msg) {
        noStopVec = *msg;
    }

    adp_core_msgs::msg::ObjectArrayStamped adp_objects; //array with objects from MCM message
    bool adpObjectReceived = false;
    void adp_objects_callback(const adp_core_msgs::msg::ObjectArrayStamped::SharedPtr msg) { // raw radar objects tod (in future only sensor fusion objects should always be used)
        if (!adpTrajObjectReceived){
            adpObjectReceived = true;
            adp_objects = *msg;

            if (msg->header.frame_id == ns + "radar_tf"){
                for (int i = 0; i < adp_objects.num_objects; ++i) {
                    adp_objects.objects.at(i).measurement_vector.x += prm.wheelBase_m;
                }
            }
            map_objects_on_lanes();
        }
    }

    bool adpTrajObjectReceived = false;
    adp_core_msgs::msg::ObjectTrajectoryArrayStamped adp_traj_objects; //array with objects from MCM message
    void adp_traj_objects_callback(const adp_core_msgs::msg::ObjectTrajectoryArrayStamped::SharedPtr msg) { // sensorfusion objects with trajectiory prediction
        adpTrajObjectReceived = true;
        adpObjectReceived = true;
        adp_traj_objects = *msg;
        adp_objects.num_objects = msg->num_objects;
        adp_objects.header = msg->header;
        for (int i = 0; i < adp_objects.num_objects; ++i) {
            adp_objects.objects.at(i).measurement_vector = msg->objects.at(i).measurement_vector;
            adp_objects.objects.at(i).object_attributes = msg->objects.at(i).object_attributes;
            adp_objects.objects.at(i).header = msg->objects.at(i).header;
            adp_objects.objects.at(i).motion_model = msg->objects.at(i).motion_model;
            adp_objects.objects.at(i).measurement_parameters = msg->objects.at(i).measurement_parameters;
            adp_objects.objects.at(i).measurement_noise = msg->objects.at(i).measurement_noise;
            adp_objects.objects.at(i).sensor_index = msg->objects.at(i).sensor_index;
            adp_objects.objects.at(i).original_sensor_indices = msg->objects.at(i).original_sensor_indices;
            adp_objects.objects.at(i).object_index = msg->objects.at(i).object_index;
        }
        map_objects_on_lanes();
    }

    //////////////////////////// Timers ////////////////////////////
    ////////////// path //////////////
    void calculate_path_callback() {
        //////////////////////////// check if all necessary data is available ////////////////////////////
        if (local_route.paths.empty()) {
            std::cout << "No local Routes Data" << std::endl;
            return;
        }

        builtin_interfaces::msg::Time stamp = this->now();

        //////////////////////////// maintain correct lane relations ////////////////////////////
        if (!is_changing && from_lane != local_route.current_lane) { //only check this after lanechange was completed
            std::cout << "publish current path from routes: " << local_route.current_lane << std::endl;
            localCurrentLane = local_route.current_lane; //this is only reset after a lanechange
            // todo this might make problems, when during lane change the route layout changes and therefore the lane numbers
        }
        from_lane = local_route.current_lane;
        to_lane = from_lane + lanechangeDirection;

        //////////////////////////// check for lanechange ////////////////////////////
        //when lanechange is allowed, check if to_lane is invalid
        if (lanechange_allowed && (to_lane >= (int) local_route.paths.size() || to_lane < lowestLane)) {
            //cancel lanechange, to_lane no longer exist
            is_changing = false;
            lanechange_allowed = false;
            lanechange_requested = false;
            lanechange_calculation = false;
            lanechange_send = false;
            lanechangeDirection = 0;
            driven_distance_m = 0;
            std::cout << "Lane " << to_lane << " doesn't exist. No lane change possible!" << std::endl;
            codeLanechange.data = 403;
            pub.pub_lanechange_progress->publish(codeLanechange);
            return;
        }
            //when we have a lane change request we check if the lanes are free to go!
        else if (lanechange_requested) {
            if (objectsLaneVec.empty()) {
                std::cout << "No objects on lane Data - radar is off? - cancel lanechange request" << std::endl;
                codeLanechange.data = 405;
                pub.pub_lanechange_progress->publish(codeLanechange);
                lanechange_requested = false;
                return;
            }
            //get lane index for vector direction
            int indexObjectsOnLaneVec = 0; //right lane
            if (to_lane - from_lane > 0) {
                indexObjectsOnLaneVec = 2; //left lane
            } else if (to_lane - from_lane == 0) {
                lanechange_requested = false; //from and to lane are the same
                std::cout << "from and to lane are the same!" << std::endl;
                codeLanechange.data = 401;
                pub.pub_lanechange_progress->publish(codeLanechange);
            }
            //std::cout << "headway is: " << headway << "\nfront_m: " << objectsLaneVec.at(indexObjectsOnLaneVec).front_m << "\nback_m: " << objectsLaneVec.at(indexObjectsOnLaneVec).back_m << std::endl;
            //check if headway is correct
            if (objectsLaneVec.at(indexObjectsOnLaneVec).front_m > headwayVec.at(indexObjectsOnLaneVec).front_m
                && objectsLaneVec.at(indexObjectsOnLaneVec).back_m < -headwayVec.at(indexObjectsOnLaneVec).back_m) {
                //headway is okay, lane change is allowed
                lanechange_allowed = true;
                lanechange_requested = false;
            } else {
                std::cout << "Lanechange blocked!" << std::endl;
            }
        }

        //lanechange not enabled and we are currently not changing
        if (!lanechange_allowed && !is_changing) {
            //no lanechange - send normal path
            plannedPath_base_link.header.frame_id = ns + "base_link";
            plannedPath_base_link.header.stamp = stamp;
            ulong current_index_on_path = Utils::closest_path_index(baselinkPositions.rearAxle, local_route.paths.at(from_lane));
            plannedPath_base_link.poses.resize(local_route.paths.at(from_lane).poses.size() - current_index_on_path);
            std::copy(local_route.paths.at(from_lane).poses.begin() + (long) current_index_on_path,
                      local_route.paths.at(from_lane).poses.end(), plannedPath_base_link.poses.begin());
            for (int i = 0; i < plannedPath_base_link.poses.size()-1; ++i) {
                if (plannedPath_base_link.poses.at(i).pose.position.x == plannedPath_base_link.poses.at(i+1).pose.position.x
                && plannedPath_base_link.poses.at(i).pose.position.y == plannedPath_base_link.poses.at(i+1).pose.position.y
                && plannedPath_base_link.poses.at(i).pose.position.z == plannedPath_base_link.poses.at(i+1).pose.position.z) {
                    std::cout << "doppelte poses AAAAAHHHHHHHH" << std::endl;
                }
            }
            pub.pub_local_path->publish(plannedPath_base_link); //to ftc_deg/mpc_deg
            pathIndexRemainingLane();

            if (writeFirstPathToFile) {
                writeFirstPathToFile = false;
                std::ofstream pathWriter;
                pathWriter.open(prm.fileDirectory + "path.txt", std::ios::out);
                for (auto &pose: plannedPath_base_link.poses) {
                    pathWriter << pose.pose.position.x << "," << pose.pose.position.y << std::endl;
                }
                pathWriter.close();
            }

            //when local path just follows, there are two possibilitys why:
            //If lanechange was requested, that means it was rejected by the headway check
            if (lanechange_requested) {

                //so we send the blocked lanechange as desiredPath_base_link to let the other car know we would like to go there
                desiredPath_base_link = clac_lane_change_local(from_lane, to_lane);

                //add some straight path after desired lanechange to be able to have a time horizon of 10 secodns
                if (desiredPath_base_link.poses.empty()) {
                    desiredPath_base_link.poses.clear();
                    desiredPath_base_link.header.frame_id = ns + "base_link";
                    desiredPath_base_link.header.stamp = stamp;
                    pub.pub_desired_path->publish(desiredPath_base_link);
                } else {
                    ulong size_desiredPath = desiredPath_base_link.poses.size();

                    //merge lanechange with to_lane to have a smooth lanechange
                    ulong closest_index_desiredPath_End =
                            Utils::closest_path_index(desiredPath_base_link.poses.back().pose.position,
                                               (local_route.paths.at(to_lane))) +
                            1; //to one to know for sure the point is coming after our last point //todo make distance dynamic to point distances
                    int size_additional_path = (int) std::max(velDesired_m_s, velEgo_m_s) * 10 +
                                               1; //todo 10 is time horizon and std max gets faster speed_km_h, to be on the save side to have always enough path

                    if (size_additional_path + closest_index_desiredPath_End >=
                        local_route.paths.at(to_lane).poses.size()) {
                        // out of range
                        size_additional_path = local_route.paths.at(to_lane).poses.size() - 1 -
                                               closest_index_desiredPath_End; //todo -1 needed to stay inbound?
                    }
                    desiredPath_base_link.poses.resize(desiredPath_base_link.poses.size() + size_additional_path);
                    //source, number of elements, destination
                    std::copy(
                            local_route.paths.at(to_lane).poses.begin() + closest_index_desiredPath_End, //start source
                            local_route.paths.at(to_lane).poses.begin() + closest_index_desiredPath_End +
                            size_additional_path, //end source
                            desiredPath_base_link.poses.begin() + size_desiredPath); //start destination

                    desiredPath_base_link.header.stamp = stamp;
                    pub.pub_desired_path->publish(desiredPath_base_link); //populated!!!
                    std::cout << "Send desired Path!" << std::endl;
                }
            } else {
                //check future merging area lanechange
                //check if ma is there
                bool merginArea = false;

                // todo new implementation needed for new route message
                /**
                if (!is_changing && !lanechange_allowed && !lanechange_requested && !lanechange_calculation && !lanechange_send && !local_route.constrains.merging.poses.empty()){

                    // we are only interested in knowing if we aren't parallel to the merging lane yet
                    if (current_index_on_path < local_route.constrains.startmerge){
                        //we are infront of the merginarea
                        int size_additional_path = (int) std::max(velDesired_m_s, velEgo_m_s) * 10 + 1; //todo timeHorizon and points dynamic
                        if (current_index_on_path + size_additional_path > local_route.constrains.startmerge){
                            desiredPath_base_link.poses.clear();
                            desiredPath_base_link.poses.insert(std::end(desiredPath_base_link.poses), std::begin(local_route.paths.at(from_lane).poses)+(int)current_index_on_path, std::begin(local_route.paths.at(from_lane).poses)+(int)local_route.constrains.startmerge);
                            nav_msgs::msg::Path mergingChange = clac_merging_lanechange();
                            desiredPath_base_link.poses.insert(std::end(desiredPath_base_link.poses), std::begin(mergingChange.poses), std::end(mergingChange.poses)); //add new points to the list until it is long enough
                            ulong closest_index_end = Utils::closest_path_index(desiredPath_base_link.poses.back().pose.position, local_route.constrains.merging);
                            if (local_route.constrains.merging.poses.size() > closest_index_end + 1){
                                desiredPath_base_link.poses.insert(std::end(desiredPath_base_link.poses), std::begin(local_route.constrains.merging.poses)+(int)(closest_index_end + 1), std::end(local_route.constrains.merging.poses)); //noch den ganzen restlichen path ranhängen
                            }
                            pub_desired_path->publish(desiredPath_base_link);
                            merginArea = true;
                        }
                    }
                }
                */

                if (!merginArea){
                    //if it wasn't requested we will stay on planned path, so we just send an empty desiredPath_base_link
                    desiredPath_base_link.poses.clear();
                    desiredPath_base_link.header.frame_id = ns + "base_link";
                    desiredPath_base_link.header.stamp = stamp;
                    pub.pub_desired_path->publish(desiredPath_base_link);
                }

            }
        }

            //lanechange_allowed is true and no lanechanged was calculated (false)
        else if (lanechange_allowed && !lanechange_calculation) {
            lanechange_local = clac_lane_change_local(from_lane, to_lane);
            lanechange_calculation = true; //calculation ready
            lanechange_allowed = false;
            is_changing = true; //currently lanechangeing

            if (lanechange_local.poses.empty()) {
                //no points in lanechange
                is_changing = false;
                lanechange_allowed = false;
                lanechange_calculation = false;
                lanechange_send = false;
                lanechangeDirection = 0;
                driven_distance_m = 0;
                std::cout << "Error! No points in lanechange path! (path too short)" << std::endl;
                codeLanechange.data = 402;
                pub.pub_lanechange_progress->publish(codeLanechange);
                return;
            }

            //merging lanechange with parts of the routes
            int size_only_lanechange =
                    lanechange_local.poses.size() + 2; //+2 to check if binding to following path is also correct

            //merge lanechange with to_lane to have a smooth lanechange
            int closest_index_to_lanchange_end = Utils::closest_path_index(
                    lanechange_local.poses.at(lanechange_local.poses.size() - 1).pose.position,
                    (local_route.paths.at(to_lane)));

            nav_msgs::msg::Path final_change;
            final_change.header.frame_id = ns + "base_link";
            final_change.poses.resize(lanechange_local.poses.size() + (local_route.paths.at(to_lane).poses.size()) -
                                      (closest_index_to_lanchange_end + 1));
            std::copy(lanechange_local.poses.begin(), lanechange_local.poses.begin() + lanechange_local.poses.size(),
                      final_change.poses.begin());
            std::copy((local_route.paths.at(to_lane).poses.begin()) + (closest_index_to_lanchange_end + 1),
                      (local_route.paths.at(to_lane).poses.begin()) + (local_route.paths.at(to_lane).poses.size()),
                      final_change.poses.begin() + lanechange_local.poses.size());

            if (size_only_lanechange > final_change.poses.size()) {
                size_only_lanechange = final_change.poses.size();
            }

            lanechange_local = final_change;

            // Vor dem Loop: sicherstellen, dass überhaupt genug Punkte da sind
            if (lanechange_local.poses.size() < 2) {
                std::cout << "lanechange_local too short after merging, skipping cleanup" << std::endl;
            } else {
                // reference_angle Berechnung nur wenn size >= 2
                double reference_angle = 180 + atan2(
                    lanechange_local.poses.at(1).pose.position.y - lanechange_local.poses.at(0).pose.position.y,
                    lanechange_local.poses.at(1).pose.position.x - lanechange_local.poses.at(0).pose.position.x
                ) * 180.0 / M_PI;

                // Wichtig: von hinten nach vorne laufen oder Größe dynamisch halten
                for (int i = 1; i < static_cast<int>(lanechange_local.poses.size()); ++i) {
                    double distance_poses = Utils::euclidianDistance2d_m(
                        lanechange_local.poses.at(i - 1).pose.position,
                        lanechange_local.poses.at(i).pose.position);

                    if (distance_poses > 0.0 && distance_poses < 2.0) {
                        // hier könntest du den Winkel-Kram wieder einbauen
                        // momentan passiert nichts
                    } else {
                        // Pose mit Distanz 0 (oder zu groß) entfernen
                        lanechange_local.poses.erase(lanechange_local.poses.begin() + i);
                        --i;   // damit der nächste Index korrekt bleibt
                        std::cout << "removed pose with distance of: " << distance_poses << std::endl;
                    }
                }
            }

            //lanechange_local = local_route.paths.at(to_lane); //no lanechange, directly publish lane

            //In the case the car triggert braking to stop for end of lane but also a lanchange is triggered,
            // we reset last_sement to cancle braking so the car can accelerate again
            last_segment = false; //reset braking for goal at lanechange start
            std::cout << "publish lanechange" << std::endl;
        }

        //////////////////////////// during lanechange ////////////////////////////
        if (is_changing) { //lanechange in progress
            if (!lanechange_send) { //send lanechange once
                lanechange_local.header.stamp = stamp;
                pub.pub_local_path->publish(lanechange_local); //to ftc_deg
                desiredPath_base_link.poses.clear();
                desiredPath_base_link.header.frame_id = ns + "base_link";
                desiredPath_base_link.header.stamp = stamp;
                pub.pub_desired_path->publish(desiredPath_base_link);  //send an empty desiredPath_base_link because it could be that there was a populated desiredPath_base_link before
                plannedPath_base_link = lanechange_local;
                lanechange_send = true;
                last_ts = std::chrono::system_clock::now();
                //get directions for cluster hmi information
                if (from_lane < to_lane) {
                    direction = -1; //left
                } else {
                    direction = 1; //right
                }
            }

            //check if lane change is over
            std_msgs::msg::Float64 progress;
            double lanechange_curved_lenght = std::max(length_lanechange_meter, min_lanechange_lenght) * 1.1;// * 1.478; //100%
            std::chrono::time_point<std::chrono::system_clock> now_ts = std::chrono::system_clock::now();
            std::chrono::duration<double> fp_ms = now_ts - last_ts;
            last_ts = std::chrono::system_clock::now();
            driven_distance_m += fp_ms.count() * velEgo_m_s;
            progress.data = direction * (driven_distance_m / lanechange_curved_lenght);
            pub.pub_lanechange_progress->publish(progress); //for hmi

            if (std::abs(progress.data) >= 1.0) {
                progress.data = 0;
                is_changing = false;
                lanechange_allowed = false;
                lanechange_requested = false;
                lanechange_calculation = false;
                lanechange_send = false;
                driven_distance_m = 0.0;
                pub.pub_lanechange_progress->publish(progress);
                std::cout << "Lanechange was succesful from: " << from_lane << " to " << to_lane << std::endl; // todo might show wrong lane ids but only cosmetic
                last_segment = false; //reset braking for goal at lanechange end
            }
        }
        ////////////////////////////////////////////////////////
        local_path_change_check();
    }

    ////////////// acc //////////////

    void vel_callback_new() {
        if(plannedPath_base_link.poses.empty()){
            std::cout << "vel_callback_new: no planned path" << std::endl;
            return;
        }
        std_msgs::msg::Header creationTime;
        creationTime.stamp = this->now();

        MPACCDynamicInput dynamicInput;
        dynamicInput.objectsLaneVec = objectsLaneVec;
        dynamicInput.velEgo_m_s = velEgo_m_s;
        dynamicInput.velDesired_m_s = velDesired_m_s;
        dynamicInput.baselinkPositions = baselinkPositions;
        dynamicInput.plannedPath_base_link = plannedPath_base_link;
        dynamicInput.routegoalSpeeds = routegoalSpeeds;
        dynamicInput.currentLane = local_route.current_lane;
        mpacc.updateDynamicValues(dynamicInput);
        mpacc.step();

        if (!drivekit_lon_active || mpacc.getStepVec().empty()) { //drivekit not enabled. set speed_km_h and accel for Sync!
            // when the drive kit isn't active we set the wanted speed_km_h to our current speed_km_h.
            // that way the vehicle_control always is synchronized and won't run away eg. throttle stuck at 100%
            // acceleration is set higher than physically possible, so the software can always catch up faster at stay synced at all times.
            std::cout << "car not enabled - send sync speed to vehicle_control" << std::endl;
            auto curr_speed = velEgo_m_s;
            if (velEgo_m_s <= 0.01) {
                curr_speed = 0;
            }
            sendSpeed(curr_speed, 9999.0, true); //sync speed to car
        } else {
            double acceleration_m_ss = mpacc.getAcceleration_m_ss();

            /// max deccel check
            if (velEgo_m_s * 3.6 > mpacc.getSpeed_km_h() && prm.max_decel_m_ss < acceleration_m_ss) { //deceleration is always a positive number, vehicleControl knows to de/acelerate based on destination speed
                std::cout << "Deacceleration capped to: " << prm.max_decel_m_ss << " from " << acceleration_m_ss << std::endl;
                acceleration_m_ss = prm.max_decel_m_ss;
            }

            sendSpeed(mpacc.getSpeed_km_h(), acceleration_m_ss * 3.6, true);
        }
        createPathTrajectory(mpacc.getStepVec(), creationTime);

        auto & temp_plot_steps = mpacc.getRawMaximumSpeedsViz();
        temp_plot_steps.header = creationTime; // todo ignore creation time or put it into mpacc for all the markers etc

        pub.pub_plot_steps->publish(mpacc.getRawMaximumSpeedsViz());
        pub.pub_switch->publish(mpacc.getMpaccDebuggingMarkerViz());
        pub.pub_mpacc_viz->publish(mpacc.getMpaccViz());
    }

    /////////////////// functions ///////////////////
    double segmentLenght_m(const new_route_msgs::msg::Segment &segment) {
        return segmentLenght_m(segment, 0);
    }
    double segmentLenght_m(const new_route_msgs::msg::Segment &segment, const int & start_ix) const {
        // sanity check
        if (start_ix >= segment.centerline_size) {
            std::cerr << "segmentsLenght_m: start_ix = " << start_ix << "out of bounds" << std::endl;
        }
        double length = 0;
        for (int i = segment.centerline_start_ix + start_ix; i < segment.centerline_size-1; ++i) {
            const auto & a = local_route.paths.at(segment.path_ix).poses.at(i).pose.position;
            const auto & b = local_route.paths.at(segment.path_ix).poses.at(i).pose.position;
            length += Utils::euclidianDistance2d_m(a,b);
        }
        return length;
    }
    double segmentsLenght_m(const new_route_msgs::msg::Segment &startSegment, const int & start_ix, const new_route_msgs::msg::Segment &endSegment) const {
        // sanity check
        if (start_ix >= startSegment.centerline_size) {
            std::cerr << "segmentLenght_m: start_ix = " << start_ix << "out of bounds" << std::endl;
        }
        if (startSegment.path_ix != endSegment.path_ix) {
            std::cerr << "segmentsLenght_m: startSegment.path_ix != endSegment.path_ix" << std::endl;
        }

        double length = 0;
        const auto & path = local_route.paths.at(startSegment.path_ix);
        for (int i = startSegment.centerline_start_ix + start_ix; i < endSegment.centerline_start_ix + endSegment.centerline_size - 1; ++i) {
            const auto & a = path.poses.at(i).pose.position;
            const auto & b = path.poses.at(i+1).pose.position;
            length += Utils::euclidianDistance2d_m(a,b);
        }
        return length;
    }

    /// acc general
    void map_objects_on_lanes() {
        // todo currently only looks at the objects closest to us but not, if another one further away might be slow,
        //  so we would e.g. blindly follow our car infront into a clean slam into a wall and only then start to brake xD

        // todo when lanechange to left (and maybe also right? but i think not) it doesn't react to the object right of us and crashes through it
        if (local_route.paths.empty()) {
            return;
        }
        objectsLaneVec.clear();

        adp_core_msgs::msg::ObjectArrayStamped objects_list = adp_objects;

        geometry_msgs::msg::Point empty;
        FrenetPoint ego_vehicle = get_frenet(baselinkPositions.rearAxle,local_route.paths.at(local_route.current_lane));

        //todo fix this from_lane stuff or else object check during lanechange is broken
        from_lane = local_route.current_lane;

        ulong currIndex = Utils::closest_path_index(baselinkPositions.rearAxle, local_route.paths.at(from_lane));
        double currLaneWidth = getLaneWidth_m(from_lane, currIndex);

        objects_on_lane_msgs::msg::ObjectsOnLaneStamped objectsOnLane;
        objectsOnLane.objlane.ego_offset_lat_cm.data = int(ego_vehicle.width_m * 100); //offset in cm to the optimal path line
        objectsOnLane.header.frame_id = ns + "base_link";
        geometry_msgs::msg::Point fake_position = baselinkPositions.rearAxle;
        fake_position.x += 500.0;
        fake_position.y += 500.0;

        //runs three times for our 3 lanes of interest (right, current, and left one)
        visualization_msgs::msg::MarkerArray rvizObjectsLocal;
        rvizObjectsLocal.markers.emplace_back();
        rvizObjectsLocal.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
        visualization_msgs::msg::MarkerArray rvizObjectsLane;
        rvizObjectsLane.markers.emplace_back();
        rvizObjectsLane.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
        int indexRvizObjectsLane = 1;

        for (int i = -1; i < 2; ++i) {
            //check if lane exist
            if ((local_route.current_lane + i < (int) local_route.paths.size() && local_route.current_lane + i >= lowestLane)) {
                if (i == -1) { //right lane exists
                    //right_lane = true;
                } else if (i == 1) { //left lane exists
                    //left_lane = true;
                }

                object_struct object_front1;
                object_struct object_front2;
                object_struct object_front3;
                object_front1.rel_distance_onLane = 5000.0;
                object_front2.rel_distance_onLane = 5000.0;
                object_front3.rel_distance_onLane = 5000.0;

                object_struct object_back1;
                object_struct object_back2;
                object_struct object_back3;
                object_struct object_back4;
                object_back1.rel_distance_onLane = -5000.0;
                object_back2.rel_distance_onLane = -5000.0;
                object_back3.rel_distance_onLane = -5000.0;
                object_back4.rel_distance_onLane = -5000.0;

                ego_vehicle = get_frenet(baselinkPositions.rearAxle,local_route.paths.at(local_route.current_lane + i));

                geometry_msgs::msg::Point front_local;
                geometry_msgs::msg::Point back_local;

                for (int j = 0; j < objects_list.num_objects; ++j) {
                    geometry_msgs::msg::Point obj_baselink;

                    obj_baselink.x = objects_list.objects.at(j).measurement_vector.x;
                    obj_baselink.y = objects_list.objects.at(j).measurement_vector.y;
                    if (prm.pDimension == 3) {
                        obj_baselink.z = objects_list.objects.at(j).measurement_vector.z;
                    }

                    std::string temp_ns = ns; // todo ugly?
                    if (ns != "/") {
                        temp_ns = "/" + temp_ns;
                    }
                    if (objects_list.header.frame_id != temp_ns + "base_link"){ // no translation needed, already in base_link :)
                        // use heading of the car to rotate the measured objects to the local scale for rviz and use in freenet
                        double theta = ((heading_local_deg) * M_PI / 180.0); //heading_local_deg

                        obj_baselink = rotate_point_counterclockwise(theta, obj_baselink);
                        obj_baselink.x = obj_baselink.x + baselinkPositions.rearAxle.x;
                        obj_baselink.y = obj_baselink.y + baselinkPositions.rearAxle.y;
                        obj_baselink.z = obj_baselink.z + baselinkPositions.rearAxle.z; //todo correkt?
                    }


                    //Rviz
                    if (i == 0) {
                        rvizObjectsLocal.markers.emplace_back();
                        rvizObjectsLocal.markers.at(j + 1).header.frame_id = ns + "base_link";
                        rvizObjectsLocal.markers.at(j + 1).ns = "Objects Baselink motion_planner";
                        rvizObjectsLocal.markers.at(j + 1).action = visualization_msgs::msg::Marker::ADD;
                        rvizObjectsLocal.markers.at(j + 1).id = j;
                        rvizObjectsLocal.markers.at(j + 1).type = visualization_msgs::msg::Marker::SPHERE;;
                        rvizObjectsLocal.markers.at(j + 1).pose.position.x = obj_baselink.x;
                        rvizObjectsLocal.markers.at(j + 1).pose.position.y = obj_baselink.y;
                        rvizObjectsLocal.markers.at(j + 1).pose.position.z = obj_baselink.z;
                        rvizObjectsLocal.markers.at(j + 1).scale.x = 2;
                        rvizObjectsLocal.markers.at(j + 1).scale.y = 2;
                        rvizObjectsLocal.markers.at(j + 1).scale.z = 2;
                        rvizObjectsLocal.markers.at(j + 1).color.r = 0.0f;
                        rvizObjectsLocal.markers.at(j + 1).color.g = 2.0f;
                        rvizObjectsLocal.markers.at(j + 1).color.b = 2.0f;
                        rvizObjectsLocal.markers.at(j + 1).color.a = 1.0;
                    }

                    //get fre coords for object
                    FrenetPoint fre_point_obj = get_frenet(obj_baselink, local_route.paths.at(local_route.current_lane + i));

                    if (!fre_point_obj.onPath) { //object isn't on path
                        continue;
                    }

                    //get lane width_m at position of the current Object
                    int laneWidthIndex = Utils::closest_path_index(obj_baselink, local_route.paths.at(local_route.current_lane + i));
                    float laneWidth = getLaneWidth_m(local_route.current_lane + i, laneWidthIndex) * 1.05; //adding 5% more width_m so that lanes slightly overlap to ensure no dead-zones between lanes!

                    //check if object is on the lane
                    if (fre_point_obj.width_m < laneWidth / 2 && fre_point_obj.width_m > -laneWidth / 2) {
                        //check if object is in front or back
                        if (fre_point_obj.position_m - ego_vehicle.position_m > 0) {
                            //object in front
                            if (fre_point_obj.position_m - ego_vehicle.position_m < object_front3.rel_distance_onLane) {
                                //object is closer than the furthers of closest
                                object_struct closerObject;
                                closerObject.rel_distance_onLane = fre_point_obj.position_m - ego_vehicle.position_m;
                                closerObject.rel_distance_lon_m = objects_list.objects.at(j).measurement_vector.x;
                                closerObject.rel_distance_lat_m = objects_list.objects.at(j).measurement_vector.y;
                                int obj_width_cm = int(objects_list.objects.at(j).object_attributes.object_width * 100);
                                if (obj_width_cm > 255) { obj_width_cm = 255; }
                                closerObject.width_cm = obj_width_cm;
                                closerObject.length_cm = int(objects_list.objects.at(j).object_attributes.object_length * 100);
                                closerObject.rel_speed_lon_m_s = objects_list.objects.at(j).measurement_vector.vx;
                                closerObject.rel_speed_lat_m_s = objects_list.objects.at(j).measurement_vector.vy;
                                closerObject.rel_speed_alt_m_s = objects_list.objects.at(j).measurement_vector.vz;
                                closerObject.v2v = false;

                                for (unsigned char original_sensor_indice : objects_list.objects.at(j).original_sensor_indices) {
                                    //when object was from cpm or mcm it is flagged as v2v.
                                    if(original_sensor_indice == adp_core_msgs::msg::ObjectStamped::SENSOR_INDEX_CPM ||
                                       original_sensor_indice == adp_core_msgs::msg::ObjectStamped::SENSOR_INDEX_MCM ){
                                        closerObject.v2v = true;
                                        break;
                                    }
                                }
                                ///////////////////////////////////////////////////////////////////////////////////////////////////////

                                closerObject.lane = i + 1;
                                closerObject.orientation = objects_list.objects.at(j).measurement_vector.orientation;

                                // find position to slot in new closer objects
                                if(closerObject.rel_distance_onLane < object_front1.rel_distance_onLane){ //closest
                                    object_front3 = object_front2;
                                    object_front2 = object_front1;
                                    object_front1 = closerObject;
                                    front_local = obj_baselink; //only the closest inline vehicle
                                } else if (closerObject.rel_distance_onLane < object_front2.rel_distance_onLane){ //second
                                    object_front3 = object_front2;
                                    object_front2 = closerObject;
                                } else { //third
                                    object_front3 = closerObject;
                                }
                            }
                        } else {
                            //object is in behind us
                            if (fre_point_obj.position_m - ego_vehicle.position_m > object_back4.rel_distance_onLane) {
                                //object is closer than the one before
                                object_struct closerObject;
                                closerObject.rel_distance_onLane = fre_point_obj.position_m - ego_vehicle.position_m;
                                closerObject.rel_distance_lon_m = objects_list.objects.at(j).measurement_vector.x;
                                closerObject.rel_distance_lat_m = objects_list.objects.at(j).measurement_vector.y;
                                int obj_width_cm = int(objects_list.objects.at(j).object_attributes.object_width * 100);
                                if (obj_width_cm > 255) { obj_width_cm = 255; }
                                closerObject.width_cm = obj_width_cm;
                                closerObject.length_cm = int(objects_list.objects.at(j).object_attributes.object_length * 100);
                                closerObject.rel_speed_lon_m_s = objects_list.objects.at(j).measurement_vector.vx;
                                closerObject.rel_speed_lat_m_s = objects_list.objects.at(j).measurement_vector.vy;
                                closerObject.rel_speed_alt_m_s = objects_list.objects.at(j).measurement_vector.vz;
                                closerObject.v2v = false;

                                for (unsigned char original_sensor_indice : objects_list.objects.at(j).original_sensor_indices) {
                                    //when object was from cpm or mcm it is flagged as v2v.
                                    if(original_sensor_indice == adp_core_msgs::msg::ObjectStamped::SENSOR_INDEX_CPM ||
                                       original_sensor_indice == adp_core_msgs::msg::ObjectStamped::SENSOR_INDEX_MCM ){
                                        closerObject.v2v = true;
                                        break;
                                    }
                                }

                                ///////////////////////////////////////////////////////////////////////////////////////////////////////

                                closerObject.lane = i + 1;
                                closerObject.orientation = objects_list.objects.at(j).measurement_vector.orientation;

                                // find position to slot in new closer objects
                                if(closerObject.rel_distance_onLane > object_back1.rel_distance_onLane){ //closest
                                    object_back4 = object_back3;
                                    object_back3 = object_back2;
                                    object_back2 = object_back1;
                                    object_back1 = closerObject;
                                    back_local = obj_baselink; //only the closest inline vehicle
                                } else if (closerObject.rel_distance_onLane > object_back2.rel_distance_onLane){ //second
                                    object_back4 = object_back3;
                                    object_back3 = object_back2;
                                    object_back2 = closerObject;
                                } else if (closerObject.rel_distance_onLane > object_back3.rel_distance_onLane){ //second
                                    object_back4 = object_back3;
                                    object_back3 = closerObject;
                                } else { //fourth
                                    object_back4 = closerObject;
                                }
                            }
                        }
                    }
                }

                //////////////////////////// check for empty object slots && rviz marker ///////////////////////////////

                if (object_front1.rel_distance_onLane == 5000.0) {
                    //no front vehicle found
                    object_front1.rel_speed_lon_m_s = 1000.0;
                    front_local = fake_position;
                } else {
                    //we have a real object on lane in front
                    rvizObjectsLane.markers.emplace_back();
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).header.frame_id = ns + "base_link";
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).ns = "objectsOnLane_front";
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).action = visualization_msgs::msg::Marker::ADD;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).type = visualization_msgs::msg::Marker::SPHERE;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).pose.position.x = front_local.x;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).pose.position.y = front_local.y;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).pose.position.z = front_local.z;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).scale.x = 3;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).scale.y = 3;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).scale.z = 3;
                    switch (i) {
                        case -1:
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.r = 1.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.g = 0.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.b = 0.0f;
                            break;
                        case 0:
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.r = 1.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.g = 1.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.b = 0.0f;
                            break;
                        case 1:
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.r = 0.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.g = 1.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.b = 0.0f;
                            break;
                        default:
                            break;
                    }
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).color.a = 1.0;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).id = indexRvizObjectsLane;
                    ++indexRvizObjectsLane;
                }

                if (object_back1.rel_distance_onLane == -5000.0) {
                    //no back vehicle found
                    object_back1.rel_speed_lon_m_s = -1000.0;
                    back_local = fake_position;
                } else {
                    //we have a real object on lane in back
                    rvizObjectsLane.markers.emplace_back();
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).header.frame_id = ns + "base_link";
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).ns = "objectsOnLane_back";
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).action = visualization_msgs::msg::Marker::ADD;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).type = visualization_msgs::msg::Marker::SPHERE;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).pose.position.x = back_local.x;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).pose.position.y = back_local.y;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).pose.position.z = back_local.z;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).scale.x = 3;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).scale.y = 3;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).scale.z = 3;
                    switch (i) {
                        case -1:
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.r = 0.4f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.g = 0.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.b = 0.0f;
                            break;
                        case 0:
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.r = 0.4f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.g = 0.4f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.b = 0.0f;
                            break;
                        case 1:
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.r = 0.0f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.g = 0.4f;
                            rvizObjectsLane.markers.at(indexRvizObjectsLane).color.b = 0.0f;
                            break;
                        default:
                            break;
                    }
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).color.a = 1.0;
                    rvizObjectsLane.markers.at(indexRvizObjectsLane).id = indexRvizObjectsLane;
                    ++indexRvizObjectsLane;
                }

                objectsLaneVec.emplace_back();
                objectsLaneVec.back().front_m = object_front1.rel_distance_onLane;
                objectsLaneVec.back().back_m = object_back1.rel_distance_onLane;
                // get absolute object speed, not only from lon axis because when the object is driving orthogonally to us, it's speed would be close to 0 !!!
                objectsLaneVec.back().frontRelSpeed_m_s = lengthOfPoint2d_m(velEgo_m_s + object_front1.rel_speed_lon_m_s, object_front1.rel_speed_lat_m_s) - velEgo_m_s;

                objectsLaneVec.back().vx_m_s = object_front1.rel_speed_lon_m_s;
                objectsLaneVec.back().vy_m_s = object_front1.rel_speed_lat_m_s;
                objectsLaneVec.back().vz_m_s = object_front1.rel_speed_alt_m_s;

                objectsLaneVec.back().back_rel_speed_m_s = object_back1.rel_speed_lon_m_s;

                objectsLaneVec.back().front = front_local;
                objectsLaneVec.back().back = back_local;

                ///////////////////////////////// objects to hmi and hdf 5 /////////////////////////////////////////////

                //Cluster HMI Stuff
                if (object_front1.rel_distance_onLane != 5000.0) {
                    objectsOnLane.objlane.objects.emplace_back();
                    objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_front1.rel_speed_lon_m_s;
                    objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_front1.rel_speed_lat_m_s;
                    objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_front1.rel_distance_lon_m * 100);
                    objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_front1.rel_distance_lat_m * 100);
                    objectsOnLane.objlane.objects.back().lane.data = int(object_front1.lane);
                    objectsOnLane.objlane.objects.back().v2v.data = object_front1.v2v;
                    objectsOnLane.objlane.objects.back().width_cm = object_front1.width_cm;
                    objectsOnLane.objlane.objects.back().length_cm = object_front1.length_cm;
                    objectsOnLane.objlane.objects.back().orientation.data = object_front1.orientation;

                    if (object_front2.rel_distance_onLane != 5000.0) {
                        objectsOnLane.objlane.objects.emplace_back();
                        objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_front2.rel_speed_lon_m_s;
                        objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_front2.rel_speed_lat_m_s;
                        objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_front2.rel_distance_lon_m * 100);
                        objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_front2.rel_distance_lat_m * 100);
                        objectsOnLane.objlane.objects.back().lane.data = int(object_front2.lane);
                        objectsOnLane.objlane.objects.back().v2v.data = object_front2.v2v;
                        objectsOnLane.objlane.objects.back().width_cm = object_front2.width_cm;
                        objectsOnLane.objlane.objects.back().length_cm = object_front2.length_cm;
                        objectsOnLane.objlane.objects.back().orientation.data = object_front2.orientation;

                        if (object_front3.rel_distance_onLane != 5000.0) {
                            objectsOnLane.objlane.objects.emplace_back();
                            objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_front3.rel_speed_lon_m_s;
                            objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_front3.rel_speed_lat_m_s;
                            objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_front3.rel_distance_lon_m * 100);
                            objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_front3.rel_distance_lat_m * 100);
                            objectsOnLane.objlane.objects.back().lane.data = int(object_front3.lane);
                            objectsOnLane.objlane.objects.back().v2v.data = object_front3.v2v;
                            objectsOnLane.objlane.objects.back().width_cm = object_front3.width_cm;
                            objectsOnLane.objlane.objects.back().length_cm = object_front3.length_cm;
                            objectsOnLane.objlane.objects.back().orientation.data = object_front3.orientation;
                        }
                    }
                }

                if (object_back1.rel_distance_onLane != -5000.0) {
                    objectsOnLane.objlane.objects.emplace_back();
                    objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_back1.rel_speed_lon_m_s;
                    objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_back1.rel_speed_lat_m_s;
                    objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_back1.rel_distance_lon_m * 100);
                    objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_back1.rel_distance_lat_m * 100);
                    objectsOnLane.objlane.objects.back().lane.data = int(object_back1.lane);
                    objectsOnLane.objlane.objects.back().v2v.data = object_back1.v2v;
                    objectsOnLane.objlane.objects.back().width_cm = object_back1.width_cm;
                    objectsOnLane.objlane.objects.back().length_cm = object_back1.length_cm;
                    objectsOnLane.objlane.objects.back().orientation.data = object_back1.orientation;

                    if (object_back2.rel_distance_onLane != -5000.0) {
                        objectsOnLane.objlane.objects.emplace_back();
                        objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_back2.rel_speed_lon_m_s;
                        objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_back2.rel_speed_lat_m_s;
                        objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_back2.rel_distance_lon_m * 100);
                        objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_back2.rel_distance_lat_m * 100);
                        objectsOnLane.objlane.objects.back().lane.data = int(object_back2.lane);
                        objectsOnLane.objlane.objects.back().v2v.data = object_back2.v2v;
                        objectsOnLane.objlane.objects.back().width_cm = object_back2.width_cm;
                        objectsOnLane.objlane.objects.back().length_cm = object_back2.length_cm;
                        objectsOnLane.objlane.objects.back().orientation.data = object_back2.orientation;

                        if (object_back3.rel_distance_onLane != -5000.0) {
                            objectsOnLane.objlane.objects.emplace_back();
                            objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_back3.rel_speed_lon_m_s;
                            objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_back3.rel_speed_lat_m_s;
                            objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_back3.rel_distance_lon_m * 100);
                            objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_back3.rel_distance_lat_m * 100);
                            objectsOnLane.objlane.objects.back().lane.data = int(object_back3.lane);
                            objectsOnLane.objlane.objects.back().v2v.data = object_back3.v2v;
                            objectsOnLane.objlane.objects.back().width_cm = object_back3.width_cm;
                            objectsOnLane.objlane.objects.back().length_cm = object_back3.length_cm;
                            objectsOnLane.objlane.objects.back().orientation.data = object_back3.orientation;

                            if (i != 0 && object_back4.rel_distance_onLane != -5000.0) {
                                objectsOnLane.objlane.objects.emplace_back();
                                objectsOnLane.objlane.objects.back().speed_lon_ms.data = object_back4.rel_speed_lon_m_s;
                                objectsOnLane.objlane.objects.back().speed_lat_ms.data = object_back4.rel_speed_lat_m_s;
                                objectsOnLane.objlane.objects.back().distance_lon_cm.data = int(object_back4.rel_distance_lon_m * 100);
                                objectsOnLane.objlane.objects.back().distance_lat_cm.data = int(object_back4.rel_distance_lat_m * 100);
                                objectsOnLane.objlane.objects.back().lane.data = int(object_back4.lane);
                                objectsOnLane.objlane.objects.back().v2v.data = object_back4.v2v;
                                objectsOnLane.objlane.objects.back().width_cm = object_back4.width_cm;
                                objectsOnLane.objlane.objects.back().length_cm = object_back4.length_cm;
                                objectsOnLane.objlane.objects.back().orientation.data = object_back4.orientation;
                            }
                        }
                    }
                }
            } else {
                // lane doesn't exist so no objects on lane lol
                objectsLaneVec.emplace_back();
                objectsLaneVec.back().front = fake_position;
                objectsLaneVec.back().back = fake_position;
            }
        }

        pub.pub_local_position_obj->publish(rvizObjectsLocal); //publish rviz Marker all objects from adp_core
        pub.pub_rviz_objects_on_lane->publish(rvizObjectsLane); //publish rviz Marker only relevant objects infront or behind (at maximum 6, 2 for each lane (2 left, 1 curr, 0 right)

        objectsOnLane.header.stamp = this->now();
        pub.pub_display_objects_on_lane->publish(objectsOnLane);
        calculateHeadway();

        ////// check no_stop message to move stopping position
        checkNoStop();

        //Overtake is only check when it is enabled, allowed, we have free right to choose any lane and are currently not in a lane change.
        if (prm.overtakeEnabled && overtakeAllowed && freeLaneChoice && !is_changing) {
            checkOvertake();
        }
    }
    void sendSpeed(double speed_km_h, double accel_km_s, bool toVehicleControl) {
        ackermann_msgs::msg::AckermannDriveStamped ack_msg;
        ack_msg.header.stamp = this->now();

        std::cout << "nextIntersectionNotClearDistance_m: "<< nextIntersectionNotClearDistance_m << std::endl;
        if (!local_route.segments.empty() && nextIntersectionNotClearDistance_m > 0) { // todo only for Ba quick n dirty implementation
            std::cout << "CHECK INTERSECTION" << std::endl;
            double distance_to_stop_m = Utils::distanceToChangeSpeed_m(velEgo_m_s, 0, prm.comfortable_accel_m_ss);


            ///// WIP find true distance to no_stop of intersection ... ////// todo something seems to be wrong with this -> nextIntersectionNotClearDistance_m ?
            // 1. get current segment
            const auto & currSegment = local_route.segments.front(); // first segment is always the one, we currently are :>
            new_route_msgs::msg::Segment ankerSegment = local_route.segments.front();
            // 2. follow segments.fronts.front() and collect distance, until next is no_stop (with same id of message, but should be the first one)
            while (true){
                // sanity check
                if (ankerSegment.segment_front_ixs.empty()){
                    std::cerr << "no no_stop found!!!" << std::endl;
                    exit(EXIT_FAILURE);
                }
                // inner end loop contition
                if (ankerSegment.no_stop != 0) {
                    break;
                }
                // element for next loop iteration
                if (!ankerSegment.segment_front_ixs.empty()) {
                    ankerSegment = local_route.segments.at(ankerSegment.segment_front_ixs.front());
                }
                else {
                    std::cerr << "no no_stop found!!!" << std::endl;
                    exit(EXIT_FAILURE);
                }
            }
            const int & rearAxle_path_ix = Utils::closest_path_index(baselinkPositions.rearAxle, local_route.paths.at(currSegment.path_ix));
            double distance_to_noStop_m = segmentsLenght_m(currSegment, rearAxle_path_ix - currSegment.centerline_start_ix, ankerSegment);
            // 3. use that distance instead of nextIntersectionNotClearDistance_m and compare the difference
            ///// WIP find true distance to no_stop of intersection ... //////
            std::cout << "distance_to_stop m: " << distance_to_stop_m << std::endl;
            std::cout << "next noStop m: " << distance_to_noStop_m << std::endl;

            if (brakedForIntersection || distance_to_stop_m + 15 >= nextIntersectionNotClearDistance_m) { // nextIntersectionNotClearDistance_m oder distance_to_noStop_m
                std::cout << "INTERSECTION STOP NOW" << std::endl;
                speed_km_h = 0.0;
                accel_km_s = -Utils::accelerationFromSpeedsAndDistance_m_ss(velEgo_m_s, 0, std::max(nextIntersectionNotClearDistance_m - 5, 0.1)) * 3.6f;
                //brakedForIntersection = true;
                if (accel_km_s < 3.6) {
                    accel_km_s = 3.6;
                }
            } else {
                std::cout << "INTERSECTION SLOW SOON" << std::endl;
            }
        } else {
            std::cout << "INTERSECTION CLEAR" << std::endl;
            brakedForIntersection = false;
        }

        if (speed_km_h >= 3.5){ // only add, when not standing
            ack_msg.drive.speed = (float)(speed_km_h + 0.5); // todo vehicle control is always little bit slower than it should be
        } else {
            ack_msg.drive.speed = (float)speed_km_h;
        }
        ack_msg.drive.acceleration = (float)accel_km_s;

        if (toVehicleControl) {
            pub.pub_ackermann_vehicle_control->publish(ack_msg);
            if (prm.collectSpeedData) {
                out << velEgo_m_s * 3.6 << "," << ack_msg.drive.speed << "," << ack_msg.drive.acceleration / 3.6 << ",1" << std::endl;
            }
            std::cout << "to car - Speed_km_h: " << ack_msg.drive.speed << " acceleration_m_s: " << ack_msg.drive.acceleration / 3.6 << std::endl;
        } else {
            pub.pub_ackermann_ad_calculation->publish(ack_msg);
            if (prm.collectSpeedData) {
                out << velEgo_m_s * 3.6 << "," << ack_msg.drive.speed << "," << ack_msg.drive.acceleration / 3.6 << ",0" << std::endl;
            }
            std::cout << "to v2x - Speed_ms: " << ack_msg.drive.speed / 3.6f << " Speed_km_h: " << ack_msg.drive.speed << std::endl;
        }
    }

    /// new acc stuff
    void createPathTrajectory(const std::vector<Step> & accTrajectory, const std_msgs::msg::Header & creationTime) const {
        const nav_msgs::msg::Path & curPath = local_route.paths.at(local_route.current_lane);
        path_trajectory_msgs::msg::PathTrajectoryStamped trajectory;
        trajectory.header = creationTime;
        visualization_msgs::msg::MarkerArray path_trajectory_viz;
        path_trajectory_viz.markers.emplace_back();
        path_trajectory_viz.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;

        // Initialize with first point (ego position)
        FrenetPoint positionA = get_frenet(accTrajectory.front().point, curPath);
        path_trajectory_msgs::msg::Step step;
        step.point = positionA.point;
        step.speed_m_s = accTrajectory.at(0).speed_m_s;
        step.distance_from_ego_m = 0;
        step.time_from_ego_s = 0;
        trajectory.steps.emplace_back(step);
        addMarker(path_trajectory_viz, step, 0);

        // Process each trajectory point
        for (ulong i = 1; i < accTrajectory.size(); ++i) {
            FrenetPoint positionB = get_frenet(accTrajectory.at(i).point, curPath);

            // Calculate acceleration for this segment (will be 0 if speed is constant)
            double segment_acceleration_m_ss = Utils::accelerationFromSpeedsAndDistance_m_ss(
                accTrajectory.at(i-1).speed_m_s,
                accTrajectory.at(i).speed_m_s,
                accTrajectory.at(i).distanceFromEgo_m - accTrajectory.at(i-1).distanceFromEgo_m);

            // Determine start index (skip if first waypoint equals positionA)
            int startIdx = positionA.indexB;
            if (startIdx < curPath.poses.size() &&
                curPath.poses.at(startIdx).pose.position == positionA.point) {
                startIdx++;
            }

            // Interpolate waypoints between A and B
            for (int j = startIdx; j < positionB.indexB; ++j) {
                geometry_msgs::msg::Point waypoint = curPath.poses.at(j).pose.position;
                double tempDistance_m = Utils::euclidianDistance2d_m(trajectory.steps.back().point, waypoint);

                step.point = waypoint;

                // Calculate speed based on acceleration (handles both constant and changing speed)
                if (segment_acceleration_m_ss != 0) {
                    step.speed_m_s = Utils::speedFromAccelAndDistance_m_s(
                        trajectory.steps.back().speed_m_s,
                        segment_acceleration_m_ss,
                        tempDistance_m);
                } else {
                    step.speed_m_s = trajectory.steps.back().speed_m_s;
                }

                step.distance_from_ego_m = trajectory.steps.back().distance_from_ego_m + tempDistance_m;

                // Calculate time using average speed
                double avg_speed = (step.speed_m_s + trajectory.steps.back().speed_m_s) / 2.0;
                step.time_from_ego_s = trajectory.steps.back().time_from_ego_s +
                    (avg_speed > 0 ? tempDistance_m / avg_speed : 0);

                trajectory.steps.emplace_back(step);
                addMarker(path_trajectory_viz, step, i);
            }


            step.point = accTrajectory.at(i).point;
            step.speed_m_s = accTrajectory.at(i).speed_m_s;
            step.distance_from_ego_m = accTrajectory.at(i).distanceFromEgo_m;
            //double distance_m = accTrajectory.at(i).distanceFromEgo_m - accTrajectory.at(i-1).distanceFromEgo_m;
            //double avg_speed = (accTrajectory.at(i).speed_m_s + accTrajectory.at(i-1).speed_m_s) / 2.0;
            //step.time_from_ego_s = avg_speed > 0 ? distance_m / avg_speed : 0;
            double distance1_m = Utils::euclidianDistance2d_m(accTrajectory.at(i).point, accTrajectory.at(i-1).point);
            double distance2_m = accTrajectory.at(i).distanceFromEgo_m - accTrajectory.at(i-1).distanceFromEgo_m;
            //std::cout << "euclidean: " << distance1_m << " m" << std::endl;
            //std::cout << "diff distanceFromEgo_m: " << distance2_m << " m" << std::endl;
            double time_s = 2 * distance2_m / (accTrajectory.at(i).speed_m_s + accTrajectory.at(i-1).speed_m_s);
            step.time_from_ego_s = time_s;
            trajectory.steps.emplace_back(step);
            addMarker(path_trajectory_viz, step, i);

            positionA = positionB;
        }

        fixBrokenTime_s(trajectory, accTrajectory);
        pub.pub_path_trajectory->publish(trajectory);
        pub.pub_path_trajectory_viz->publish(path_trajectory_viz);
    }
    static void fixBrokenTime_s(path_trajectory_msgs::msg::PathTrajectoryStamped & trajectoryStamped, std::vector<Step> accTrajectory) {
        double accumulated_time_s = 0;
        for (int i = 1; i < accTrajectory.size(); ++i) {
            double distance_m = accTrajectory.at(i).distanceFromEgo_m - accTrajectory.at(i-1).distanceFromEgo_m;
            double time_s = 2 * distance_m / (accTrajectory.at(i).speed_m_s + accTrajectory.at(i-1).speed_m_s);
            accumulated_time_s += time_s;
            accTrajectory.at(i).timeFromEgo_s = accumulated_time_s;
            //std::cout << i << " : " << accumulated_time_s << " seconds" << std::endl;
        }
        //std::cout << " seconds" << std::endl;

        accumulated_time_s = 0;
        for (int i = 1; i < trajectoryStamped.steps.size(); ++i) {
            double distance_m = trajectoryStamped.steps.at(i).distance_from_ego_m - trajectoryStamped.steps.at(i-1).distance_from_ego_m;
            double time_s = 2 * distance_m / (trajectoryStamped.steps.at(i).speed_m_s + trajectoryStamped.steps.at(i-1).speed_m_s);
            accumulated_time_s += time_s;
            trajectoryStamped.steps.at(i).time_from_ego_s = accumulated_time_s;
            //std::cout << i << " : " << accumulated_time_s << " seconds" << std::endl;
        }
        //std::cout << " seconds" << std::endl;
        //std::cout << " seconds" << std::endl;
    }
    void addMarker(visualization_msgs::msg::MarkerArray& marker, const path_trajectory_msgs::msg::Step &step, const int i) const {
        marker.markers.emplace_back();
        marker.markers.back().header.frame_id = ns + "base_link";
        marker.markers.back().ns = std::to_string(i+1);
        marker.markers.back().action = visualization_msgs::msg::Marker::ADD;
        marker.markers.back().type = visualization_msgs::msg::Marker::SPHERE;
        marker.markers.back().pose.position = step.point;
        marker.markers.back().pose.position.z += step.speed_m_s / 33.3333 * 6 + 1;
        marker.markers.back().scale.x = 1;
        marker.markers.back().scale.y = 1;
        marker.markers.back().scale.z = 1;
        marker.markers.back().color.r = i%3 == 0 ? 1 : 0;
        marker.markers.back().color.g = i%3 == 1 ? 1 : 0;
        marker.markers.back().color.b = i%3 == 2 ? 1 : 0;
        marker.markers.back().color.a = 0.9;
        marker.markers.back().id = marker.markers.at(marker.markers.size() - 2).id + 1;
        // todo change color like in pacc
        // todo add info within step for every 10th point?
    }

    //////// lane change //////
    void enable_lanechange(const short msg) {
        std::cout << "lanechange requested from " << from_lane << " to " << msg << std::endl;
        if (msg < lowestLane || msg >= local_route.paths.size()) {
            std::cout << "Goal lane out of reach" << std::endl;
            codeLanechange.data = 403;
            pub.pub_lanechange_progress->publish(codeLanechange);
            return;
        }
        //if new lane is send, it cancels old lane change if there is one and starts a new one
        //todo make this a method?
        lanechange_requested = false;
        lanechange_allowed = false;
        lanechange_calculation = false;
        is_changing = false;
        lanechange_send = false;
        lanechangeDirection = 0;
        driven_distance_m = 0;
        //todo warning when lane change is canceled?

        if (msg < from_lane) {
            lanechangeDirection = -1;
            codeLanechange.data = 400;
        } else if (msg > from_lane) {
            lanechangeDirection = 1;
            codeLanechange.data = 399;
        } else {
            lanechangeDirection = 0;
            codeLanechange.data = 401;
            pub.pub_lanechange_progress->publish(codeLanechange);
            std::cout << "lane change to current lane is not possible" << std::endl;
            return;
        }
        to_lane = local_route.current_lane + lanechangeDirection;
        pub.pub_lanechange_progress->publish(codeLanechange);
        lanechange_requested = true; //can be requested, even when there is currently no lane
    }
    nav_msgs::msg::Path clac_lane_change_local_old(int from, int to) {
        nav_msgs::msg::Path _lane_change;
        _lane_change.header.frame_id = ns + "base_link";
        nav_msgs::msg::Path reaction_path;
        reaction_path.header.frame_id = ns + "base_link";
        int current_position_closest_point_id_to = 0;
        double min_lanechange_lenght = 26;

        /** 1. calculate position_m of reaction time for path_control */
        // get the closest point from our current position FROM path
        ulong current_position_closest_point_id_from = Utils::closest_path_index(baselinkPositions.rearAxle,(local_route.paths.at(from)));
        int reaction_time = 1; //reaction time in seconds todo experiment to find the smallest possible value
        double path_control_react_distance_meter = velEgo_m_s / reaction_time;

        // get distance between two poses - needed to transform meter -> poses/meter
        double distance_between_poses = Utils::euclidianDistance2d_m(
                (local_route.paths.at(from).poses.at(current_position_closest_point_id_from).pose.position),
                (local_route.paths.at(from).poses.at(current_position_closest_point_id_from + 1).pose.position));
        //std::cout << "distance between poses: " << distance_between_poses << std::endl;

        // amount of poses within the reaction distance
        int points_in_reactiondistance = ceil(path_control_react_distance_meter * (1.0 / distance_between_poses));

        /** 1.1 check if from lane is not out of bounce at lanechange start TODO seperate method? */
        if ((ulong) current_position_closest_point_id_from + points_in_reactiondistance >=
            (local_route.paths.at(
                    from).poses.size())) //from lane not long enough
        {
            std::cout << "FROM path too short for a lane change (reactiontime)" << std::endl;
            return _lane_change; //send empty lanechange TODO send error?
        } else {
            //get the closest point in to lane at reaction_distance start (current position)
            current_position_closest_point_id_to = Utils::closest_path_index(
                    (local_route.paths.at(from).poses.at(
                            current_position_closest_point_id_from).pose.position),
                    (local_route.paths.at(to)));

            // check if to lane is not out of bounce at lanechange start
            if ((ulong) current_position_closest_point_id_to + points_in_reactiondistance >=
                (local_route.paths.at(to).poses.size())) //to lane not long enough
            {
                std::cout << "TO path too short for an overtake (reactiontime)" << std::endl;
                return _lane_change; //send empty lanechange TODO send error?
            }
        }
        //fill reaction path with points
        for (int i = 0; i < points_in_reactiondistance; ++i) {
            reaction_path.poses.emplace_back((local_route.paths.at(from).poses.at(
                    current_position_closest_point_id_from + i)));
        }

        /** 2. get distance between lanes at start pose */
        double distance_lanes_start = Utils::euclidianDistance2d_m(
                (local_route.paths.at(from).poses.at(
                        current_position_closest_point_id_from + points_in_reactiondistance).pose.position),
                (local_route.paths.at(to).poses.at(
                        current_position_closest_point_id_to + points_in_reactiondistance).pose.position));
        //std::cout << "distanz between lanes at lanechange start: " << distance_lanes_start << std::endl;

        /** 3. calculate position_m of lanechange */
        length_lanechange_meter = sqrt((2 * distance_lanes_start * (velEgo_m_s * velEgo_m_s)) / prm.lanechangeRotationForce) * 2;
        //todo in order to calculate the position_m, we need the width_m. But we can't get the width_m, because we don't know the position_m?
        //todo see @lanechangelenghtparadox

        // convert lanechangelenght into number of poses with minimal position_m of min_lanechange_lenght
        //TODO include current desired speed_km_h and current acceleration
        int points_in_lanechange = std::ceil(std::max(length_lanechange_meter * (1.0 / distance_between_poses),
                                                      min_lanechange_lenght * (1.0 / distance_between_poses)));
        //std::cout << "points in lanechange: " << points_in_lanechange << std::endl;

        //If even, make it odd, because we need a middlepoint as center of rotation
        if (points_in_lanechange % 2 == 0) {
            ++points_in_lanechange;
        }

        /** 3a. check if to and from lane at lanechange end are not out of bounce */
        if ((ulong) current_position_closest_point_id_from + points_in_reactiondistance + points_in_lanechange >=
            (local_route.paths.at(
                    from).poses.size())) //from lane not long enough
        {
            std::cout << "FROM path to short for an lane change (lanechange position_m)" << std::endl;
            return _lane_change; //send empty lanechange TODO send error?
        } else {
            // check if to lane is not out of bounce at lanechange start
            if ((ulong) current_position_closest_point_id_to + points_in_reactiondistance + points_in_lanechange >=
                (local_route.paths.at(
                        to).poses.size())) //to lane not long enough
            {
                std::cout << "TO path to short for an lane change (lanechange position_m)" << std::endl;
                return _lane_change; //send empty lanechange TODO send error?
            }
        }

        //points_in_lanechange = 10; //set fixed lanechange position_m

        //give the lanechange its correct size
        _lane_change.poses.resize(points_in_lanechange);

        /** 4. get distance bewtween the paths at the pose where the lanechange is ending */
        int index_end_lanechange_to = Utils::closest_path_index(
                (local_route.paths.at(from).poses.at(
                        current_position_closest_point_id_from + points_in_reactiondistance +
                        points_in_lanechange).pose.position),
                (local_route.paths.at(to)));
        distance_goalpoint_to = Utils::euclidianDistance2d_m(
                (local_route.paths.at(from).poses.at(
                        current_position_closest_point_id_from + points_in_reactiondistance +
                        points_in_lanechange).pose.position),
                (local_route.paths.at(to).poses.at(index_end_lanechange_to).pose.position));
        //std::cout << "distance between paths at lanechange end = " << distance_goalpoint_to << std::endl;
        //todo if this distance and the distance that was used to calculate lanechangelength difference is to big, recalculate lanechangelenght?
        //@lanechangelenghtparadox

        /** 5. calculate lanechange_path  */
        double linear_step = 1.0 / points_in_lanechange; // 1.0 -> 100% -> lanechange completed
        //std::cout << "linear_step " << linear_step << std::endl;
        double curve_step = 2.0 / points_in_lanechange; //needed for half 2x² funktion [0;0.5]
        //std::cout << "curve_step: " << curve_step << std::endl;
        double linear_factor = 0;
        double curve_factor = 0;
        std::vector<double> two_x_squared_vec;
        double factor;
        ulong factor_index = 0;

        for (int i = 0; i < points_in_lanechange; i++) {
            linear_factor += linear_step; //maximum allowed is 1 => 100% which is exactly on the "to_lane"
            if (i < points_in_lanechange / 2) {
                curve_factor += curve_step; //0 to 1
                factor = linear_factor * curve_factor;
                //std::cout << "y - factor: " << factor << std::endl;
                //std::cout << "x - i: " << i << std::endl;
                two_x_squared_vec.emplace(two_x_squared_vec.begin(), factor);
            } else {
                if (factor_index >= two_x_squared_vec.size()) {
                    factor = 1;
                } else {
                    factor = 1 - two_x_squared_vec.at(factor_index++);
                }
            }

            //std::cout << "curve_factor is: " << curve_factor << std::endl;
            //std::cout << "linear_factor is: " << linear_factor << std::endl;

            //current vector from lane - to lane
            //todo check for points in lanechange > index_end_lanechange_to. else vector out of bound
            double x_vec = (local_route.paths.at(
                    to).poses.at(index_end_lanechange_to - (points_in_lanechange - i - 1)).pose.position.x) -
                           (local_route.paths.at(from).poses.at(
                                   current_position_closest_point_id_from + points_in_reactiondistance +
                                   i).pose.position.x);
            double y_vec = (local_route.paths.at(
                    to).poses.at(index_end_lanechange_to - (points_in_lanechange - i - 1)).pose.position.y) -
                           (local_route.paths.at(from).poses.at(
                                   current_position_closest_point_id_from + points_in_reactiondistance +
                                   i).pose.position.y);
            //double y_vec = local_route.paths.at(to).poses.at(index_end_lanechange_to - (points_in_lanechange - i - 1)).pose.position.y - local_route.paths.at(from).poses.at(current_position_closest_point_id_from + i).pose.position.y;

            x_vec = x_vec * factor;
            y_vec = y_vec * factor; //factor;

            _lane_change.poses.at(i).pose.position.x = (local_route.paths.at(from).poses.at(
                    current_position_closest_point_id_from +
                    points_in_reactiondistance + i).pose.position.x + x_vec);
            _lane_change.poses.at(i).pose.position.y = (local_route.paths.at(from).poses.at(
                    current_position_closest_point_id_from +
                    points_in_reactiondistance + i).pose.position.y + y_vec);
        }

        //combine reaction path and lanechange
        for (auto &pose: _lane_change.poses) {
            reaction_path.poses.emplace_back(pose);
        }

        return reaction_path;
    }

    nav_msgs::msg::Path clac_lane_change_local(int from, int to) {
        nav_msgs::msg::Path _lane_change;
        _lane_change.header.frame_id = ns + "base_link";
        nav_msgs::msg::Path reaction_path;
        reaction_path.header.frame_id = ns + "base_link";

        // 1. Aktuelle Position auf dem FROM-Pfad
        ulong current_position_closest_point_id_from = Utils::closest_path_index(
            baselinkPositions.rearAxle, local_route.paths.at(from));

        // Reaction-Time
        const int reaction_time = 1; // Sekunden
        double path_control_react_distance_meter = velEgo_m_s / reaction_time;

        // Distanz zwischen zwei aufeinanderfolgenden Poses (für Meter → Pose-Umwandlung)
        if (current_position_closest_point_id_from + 1 >= local_route.paths.at(from).poses.size()) {
            std::cout << "FROM path too short (cannot compute pose distance)" << std::endl;
            return _lane_change;
        }

        double distance_between_poses = Utils::euclidianDistance2d_m(
            local_route.paths.at(from).poses.at(current_position_closest_point_id_from).pose.position,
            local_route.paths.at(from).poses.at(current_position_closest_point_id_from + 1).pose.position);

        if (distance_between_poses < 1e-6) {
            std::cout << "distance_between_poses ~ 0 – path sampling kaputt?" << std::endl;
            return _lane_change;
        }

        int points_in_reactiondistance = static_cast<int>(
            std::ceil(path_control_react_distance_meter / distance_between_poses));

        // 1.1 Längen-Check für Reaction
        if (current_position_closest_point_id_from + points_in_reactiondistance >=
            local_route.paths.at(from).poses.size()) {
            std::cout << "FROM path too short for a lane change (reactiontime)" << std::endl;
            return _lane_change;
        }

        // Entsprechenden Startpunkt auf dem TO-Pfad finden
        int current_position_closest_point_id_to = Utils::closest_path_index(
            local_route.paths.at(from).poses.at(current_position_closest_point_id_from).pose.position,
            local_route.paths.at(to));

        if (current_position_closest_point_id_to + points_in_reactiondistance >=
            static_cast<int>(local_route.paths.at(to).poses.size())) {
            std::cout << "TO path too short for a lane change (reactiontime)" << std::endl;
            return _lane_change;
        }

        // Reaction-Path füllen
        for (int i = 0; i < points_in_reactiondistance; ++i) {
            reaction_path.poses.emplace_back(
                local_route.paths.at(from).poses.at(current_position_closest_point_id_from + i));
        }

        // 2. Distanz zwischen den Spuren am Start des eigentlichen Spurwechsels
        double distance_lanes_start = Utils::euclidianDistance2d_m(
            local_route.paths.at(from).poses.at(
                current_position_closest_point_id_from + points_in_reactiondistance).pose.position,
            local_route.paths.at(to).poses.at(
                current_position_closest_point_id_to + points_in_reactiondistance).pose.position);

        // 3. Länge des Spurwechsels berechnen
        length_lanechange_meter = std::sqrt(
            (2.0 * distance_lanes_start * (velEgo_m_s * velEgo_m_s)) / prm.lanechangeRotationForce) * 2.0;

        int points_in_lanechange = static_cast<int>(std::ceil(
            std::max(length_lanechange_meter / distance_between_poses,
                     min_lanechange_lenght / distance_between_poses)));

        // Ungerade machen (Mitte als Rotationszentrum)
        if (points_in_lanechange % 2 == 0) {
            ++points_in_lanechange;
        }

        // 3a. Längen-Check für den eigentlichen Spurwechsel
        if (current_position_closest_point_id_from + points_in_reactiondistance + points_in_lanechange >=
            local_route.paths.at(from).poses.size()) {
            std::cout << "FROM path too short for lane change (lanechange length)" << std::endl;
            return _lane_change;
        }
        if (current_position_closest_point_id_to + points_in_reactiondistance + points_in_lanechange >=
            static_cast<int>(local_route.paths.at(to).poses.size())) {
            std::cout << "TO path too short for lane change (lanechange length)" << std::endl;
            return _lane_change;
        }

        // Start-Indizes für den eigentlichen Spurwechsel
        const int start_from = static_cast<int>(current_position_closest_point_id_from) + points_in_reactiondistance;
        const int start_to   = current_position_closest_point_id_to + points_in_reactiondistance;

        // 4. (optional) Distanz am Ende speichern (falls du sie noch brauchst)
        distance_goalpoint_to = Utils::euclidianDistance2d_m(
            local_route.paths.at(from).poses.at(start_from + points_in_lanechange - 1).pose.position,
            local_route.paths.at(to).poses.at(start_to + points_in_lanechange - 1).pose.position);

        // 5. Spurwechsel-Punkte berechnen (VORWÄRTS)
        _lane_change.poses.resize(points_in_lanechange);

        double linear_step = 1.0 / points_in_lanechange;
        double curve_step  = 2.0 / points_in_lanechange;
        double linear_factor = 0.0;
        double curve_factor  = 0.0;
        std::vector<double> two_x_squared_vec;
        double factor = 0.0;
        size_t factor_index = 0;

        for (int i = 0; i < points_in_lanechange; ++i) {
            linear_factor += linear_step;

            if (i < points_in_lanechange / 2) {
                curve_factor += curve_step;
                factor = linear_factor * curve_factor;
                two_x_squared_vec.insert(two_x_squared_vec.begin(), factor);
            } else {
                if (factor_index >= two_x_squared_vec.size()) {
                    factor = 1.0;
                } else {
                    factor = 1.0 - two_x_squared_vec[factor_index++];
                }
            }

            const auto& from_pose = local_route.paths.at(from).poses.at(start_from + i).pose.position;
            const auto& to_pose   = local_route.paths.at(to).poses.at(start_to + i).pose.position;

            double x_vec = (to_pose.x - from_pose.x) * factor;
            double y_vec = (to_pose.y - from_pose.y) * factor;

            _lane_change.poses[i].pose.position.x = from_pose.x + x_vec;
            _lane_change.poses[i].pose.position.y = from_pose.y + y_vec;
            // z und orientation kannst du bei Bedarf noch setzen
        }

        // Reaction + Lanechange zusammenbauen
        for (const auto& pose : _lane_change.poses) {
            reaction_path.poses.emplace_back(pose);
        }

        return reaction_path;
    }

    /** todo implement with new route message
    nav_msgs::msg::Path clac_merging_lanechange() {
        nav_msgs::msg::Path _lane_change;
        _lane_change.header.frame_id = namesp + "base_link";

        double min_lanechange_lenght = 26;


        /// 2. get distance between lanes at start pose
        double distance_lanes_start = Utils::euclidianDistance2d_m((
                                                                       local_route.paths.at(from_lane).poses.at(
                                                                               local_route.constrains.startmerge).pose.position),
                                                               local_route.constrains.merging.poses.at(0).pose.position);

        /// 3. calculate position_m of lanechange
        int lenght_lanechange_m = (int) sqrt((2 * distance_lanes_start * (velEgo_m_s * velEgo_m_s)) / lanechangeRotationForce) * 2;

        int points_in_lanechange = std::ceil(std::max(lenght_lanechange_m, (int)min_lanechange_lenght));

        //If even, make it odd, because we need a middlepoint as center of rotation
        if (points_in_lanechange % 2 == 0) {
            ++points_in_lanechange;
        }

        _lane_change.poses.resize(points_in_lanechange);

        ulong index_end_lanechange_to = Utils::closest_path_index(
                local_route.paths.at(from_lane).poses.at(local_route.constrains.startmerge + points_in_lanechange).pose.position,
                local_route.constrains.merging);

        distance_goalpoint_to = Utils::euclidianDistance2d_m(
                local_route.paths.at(from_lane).poses.at(
                        local_route.constrains.startmerge + points_in_lanechange).pose.position,
                local_route.constrains.merging.poses.at(points_in_lanechange).pose.position);

        /// 5. calculate lanechange_path
        double linear_step = 1.0 / points_in_lanechange; // 1.0 -> 100% -> lanechange completed
        //std::cout << "linear_step " << linear_step << std::endl;
        double curve_step = 2.0 / points_in_lanechange; //needed for half 2x² funktion [0;0.5]
        //std::cout << "curve_step: " << curve_step << std::endl;
        double linear_factor = 0;
        double curve_factor = 0;
        std::vector<double> two_x_squared_vec;
        double factor;
        ulong factor_index = 0;

        for (int i = 0; i < points_in_lanechange; i++) {
            linear_factor += linear_step; //maximum allowed is 1 => 100% which is exactly on the "to_lane"
            if (i < points_in_lanechange / 2) {
                curve_factor += curve_step; //0 to 1
                factor = linear_factor * curve_factor;
                //std::cout << "y - factor: " << factor << std::endl;
                //std::cout << "x - i: " << i << std::endl;
                two_x_squared_vec.emplace(two_x_squared_vec.begin(), factor);
            } else {
                if (factor_index >= two_x_squared_vec.size()) {
                    factor = 1;
                } else {
                    factor = 1 - two_x_squared_vec.at(factor_index++);
                }
            }

            double x_vec = (local_route.constrains.merging.poses.at(index_end_lanechange_to - (points_in_lanechange - i - 1)).pose.position.x) -
                           (local_route.paths.at(from_lane).poses.at(local_route.constrains.startmerge + i).pose.position.x);
            double y_vec = (local_route.constrains.merging.poses.at(index_end_lanechange_to - (points_in_lanechange - i - 1)).pose.position.y) -
                           (local_route.paths.at(from_lane).poses.at(local_route.constrains.startmerge + i).pose.position.y);

            x_vec = x_vec * factor;
            y_vec = y_vec * factor; //factor;

            _lane_change.poses.at(i).pose.position.x =
                    local_route.paths.at(from_lane).poses.at(local_route.constrains.startmerge + i).pose.position.x + x_vec;
            _lane_change.poses.at(i).pose.position.y =
                    local_route.paths.at(from_lane).poses.at(local_route.constrains.startmerge + i).pose.position.y + y_vec;
        }


        return _lane_change;
    }
    */
    void calculateHeadway() {
        double headwayDistance_m = velEgo_m_s * prm.time_headway_s;
        headwayVec.clear();

        visualization_msgs::msg::MarkerArray rvizHeadwayMarker;
        rvizHeadwayMarker.markers.emplace_back();
        rvizHeadwayMarker.markers.at(0).action = visualization_msgs::msg::Marker::DELETEALL;
        int index = 0;
        for (int i = -1; i < 2; ++i) {

            headwayVec.emplace_back();
            if ((local_route.current_lane + i < (int) local_route.paths.size() &&
                    local_route.current_lane + i >= lowestLane)) {
                uint closest_point_path = Utils::closest_path_index(baselinkPositions.rearAxle,
                                                             (local_route.paths.at(
                                                                     local_route.current_lane +
                                                                     i))); //todo really repetitive
                //get distance between poses to convert meters -> amount of poses
                //TODO check if out of bounce
                int offset = 1;
                if (closest_point_path + 1 == local_route.paths.at(local_route.current_lane + i).poses.size()) {
                    offset = -offset;
                }
                double distance_between_poses = Utils::euclidianDistance2d_m( //todo really repetitive
                        local_route.paths.at(local_route.current_lane + i).poses.at(
                                closest_point_path).pose.position,
                        local_route.paths.at(local_route.current_lane + i).poses.at(
                                closest_point_path + offset).pose.position);
                int points_in_headway_front = std::ceil(
                        (headwayDistance_m + prm.wheelBase_m) * (1.0 / distance_between_poses));
                headwayVec.at(i + 1).front_m = headwayDistance_m;

                int points_in_headway_back = 0;
                if (objectsLaneVec.at(i + 1).back_rel_speed_m_s != -1000) {
                    double carSpeedBehind_m_s = velEgo_m_s + objectsLaneVec.at(i + 1).back_rel_speed_m_s;

                    //get lane width_m for fre Object
                    float laneWidth = getLaneWidth_m(local_route.current_lane + i, closest_point_path) * 1.05; //adding 5% more width_m so that lanes slightly overlap to ensure no dead-zones between lanes!

                    double lenghtLanechange_m = std::max(
                            sqrt((2 * laneWidth * (velEgo_m_s * velEgo_m_s)) / prm.lanechangeRotationForce) * 2,
                            min_lanechange_lenght); //todo lane width isn't distance between lane mids + see @lanechangelenghtparadox
                    double lanechangeTime_s = lenghtLanechange_m / velEgo_m_s;

                    //zero when rel speed negative
                    double travelDistanceCarBehind_m = std::max(lanechangeTime_s * objectsLaneVec.at(i + 1).back_rel_speed_m_s, 0.0); //lanechange duration in seconds (~5seconds) * speed_km_h of the vehicle behind
                    travelDistanceCarBehind_m = travelDistanceCarBehind_m * prm.headwaySpeedDiff_p;
                    double safetyGap_m = prm.time_headway_s * carSpeedBehind_m_s; //this will be the gap, that is there AFTER the lanechange is done
                    points_in_headway_back = std::ceil((safetyGap_m + travelDistanceCarBehind_m + prm.distRearaxleBackbumper_m) * (1.0 / distance_between_poses));
                    headwayVec.at(i + 1).back_m = safetyGap_m + travelDistanceCarBehind_m;

                    if (i == 0) { //can't lanechange to where we are, so we only need the safetyGap
                        points_in_headway_back = std::ceil(safetyGap_m * (1.0 / distance_between_poses));
                        headwayVec.at(i + 1).back_m = safetyGap_m;
                    }
                    if (points_in_headway_back < 3) { //TODO dirty
                        points_in_headway_back = std::ceil(3 * (1.0 / distance_between_poses));
                        headwayVec.at(i + 1).back_m = 3;
                    } else if (points_in_headway_back > 200) { //TODO dirty
                        points_in_headway_back = std::ceil(200 * (1.0 / distance_between_poses));
                        headwayVec.at(i + 1).back_m = 200;
                    }
                }

                //TODO do not render headways that are invalid
                //headway in front
                if (closest_point_path + points_in_headway_front <
                    local_route.paths.at(local_route.current_lane + i).poses.size()) {
                    ++index;
                    rvizHeadwayMarker.markers.emplace_back();
                    rvizHeadwayMarker.markers.at(index).header.frame_id = ns + "base_link";
                    rvizHeadwayMarker.markers.at(index).header.stamp = this->get_clock()->now();
                    rvizHeadwayMarker.markers.at(index).ns = "headway_front";
                    rvizHeadwayMarker.markers.at(index).action = visualization_msgs::msg::Marker::ADD;
                    rvizHeadwayMarker.markers.at(index).type = visualization_msgs::msg::Marker::SPHERE;
                    rvizHeadwayMarker.markers.at(index).pose.position = local_route.paths.at(
                            local_route.current_lane + i).poses.at(
                            closest_point_path + points_in_headway_front).pose.position;
                    if (prm.pDimension == 2) {
                        rvizHeadwayMarker.markers.at(index).pose.position.z = 0.0;
                    }
                    rvizHeadwayMarker.markers.at(index).scale.x = 1;
                    rvizHeadwayMarker.markers.at(index).scale.y = 1;
                    rvizHeadwayMarker.markers.at(index).scale.z = 1;
                    rvizHeadwayMarker.markers.at(index).color.a = 0.9;
                    rvizHeadwayMarker.markers.at(index).id = index;
                }

                //headway behind
                if (closest_point_path - points_in_headway_back <
                    local_route.paths.at(local_route.current_lane + i).poses.size()) {
                    ++index;
                    rvizHeadwayMarker.markers.emplace_back();
                    rvizHeadwayMarker.markers.at(index).header.frame_id = ns + "base_link";
                    rvizHeadwayMarker.markers.at(index).header.stamp = this->get_clock()->now();
                    rvizHeadwayMarker.markers.at(index).ns = "headway_back";
                    rvizHeadwayMarker.markers.at(index).action = visualization_msgs::msg::Marker::ADD;
                    rvizHeadwayMarker.markers.at(index).type = visualization_msgs::msg::Marker::SPHERE;
                    rvizHeadwayMarker.markers.at(index).pose =
                            local_route.paths.at(local_route.current_lane +i)
                            .poses.at(closest_point_path - points_in_headway_back).pose;
                    rvizHeadwayMarker.markers.at(index).scale.x = 1;
                    rvizHeadwayMarker.markers.at(index).scale.y = 1;
                    rvizHeadwayMarker.markers.at(index).scale.z = 1;
                    rvizHeadwayMarker.markers.at(index).color.a = 0.9;
                    rvizHeadwayMarker.markers.at(index).id = index;
                }
            }
        }
        pub.pub_rviz_headway->publish(rvizHeadwayMarker);
    }
    void checkNoStop() {
        /// check if no_stop empty or now object in front of us
        if (noStopVec.no_stop_vec.empty() || objectsLaneVec.at(1).frontRelSpeed_m_s == 1000){
            geometry_msgs::msg::PointStamped noStopPoint;
            noStopPoint.header.frame_id = ns + "base_link";
            noStopPoint.point.z = 1000000.0;
            pub.pub_no_stop_point->publish(noStopPoint);
            return;
        }
        //todo go through no_stop vec and check if two following segments are able to be combined? but lanelet map shouldn't be designed like that!
        // there always has to be a normal lanelet after and before each no_stop lanelet, that is big enough to fit the car.

        geometry_msgs::msg::Point empty;
        FrenetPoint ego = get_frenet(baselinkPositions.rearAxle, local_route.paths.at(local_route.current_lane)); //get distance
        /**for (ulong i = 0; i < noStopVec.no_stop_vec.size(); ++i) {
            frenet_point start = get_frenet(noStopVec.no_stop_vec.at(i).start_end.at(0), local_route.paths.at(local_route.current_lane), empty); //get distance
            frenet_point end = get_frenet(noStopVec.no_stop_vec.at(i).start_end.at(1), local_route.paths.at(local_route.current_lane), empty); //get distance

            if (start.position_m < ego.position_m + objectsLaneVec.at(1).front_m && ego.position_m + objectsLaneVec.at(1).front_m < end.position_m + distRearaxleBackbumper_m + distRearaxleFrontbumper_m + offsetMinSafetyAcc_m){ // todo object lenght missing?
                // we found the closest object in front of us to be within a no_stop area. Move object "virtually" to the beginning of the area.
                double tempRelDistanceEgoStart_m = start.position_m - ego.position_m;
                if(tempRelDistanceEgoStart_m < 0) {
                    continue; //todo what should we do, when we are within no_stop but other object is also within?
                }
                objectsLaneVec.at(1).front_m = tempRelDistanceEgoStart_m;
                objectsLaneVec.at(1).frontRelSpeed_m_s = -velEgo_m_s;
                geometry_msgs::msg::PointStamped noStopPoint;
                noStopPoint.header.frame_id = namesp + "base_link";
                noStopPoint.point = noStopVec.no_stop_vec.at(i).start_end.at(0);
                pub_no_stop_point->publish(noStopPoint);
            }
        }*/
        FrenetPoint start = get_frenet(noStopVec.no_stop_vec.front().start_end.at(0), local_route.paths.at(local_route.current_lane)); //get distance
        FrenetPoint end = get_frenet(noStopVec.no_stop_vec.back().start_end.at(1), local_route.paths.at(local_route.current_lane)); //get distance

        if (start.position_m < ego.position_m + objectsLaneVec.at(1).front_m && ego.position_m + objectsLaneVec.at(1).front_m < end.position_m + prm.distRearaxleBackbumper_m + prm.distRearaxleFrontbumper_m + prm.offsetMinSafetyAcc_m + 2.0){ // todo instead of 2.0m use half object lenght
            // we found the closest object in front of us to be within a no_stop area. Move object "virtually" to the beginning of the area.
            double tempRelDistanceEgoStart_m = start.position_m - ego.position_m;
            if(tempRelDistanceEgoStart_m < 0) {
                //todo what should we do, when we are within no_stop but other object is also within?
            }
            objectsLaneVec.at(1).front_m = tempRelDistanceEgoStart_m;
            objectsLaneVec.at(1).frontRelSpeed_m_s = -velEgo_m_s;
            geometry_msgs::msg::PointStamped noStopPoint;
            noStopPoint.header.frame_id = ns + "base_link";
            noStopPoint.point = noStopVec.no_stop_vec.at(0).start_end.at(0);
            pub.pub_no_stop_point->publish(noStopPoint);
        }
        else {
            geometry_msgs::msg::PointStamped noStopPoint;
            noStopPoint.header.frame_id = ns + "base_link";
            noStopPoint.point.z = 1000000.0;
            pub.pub_no_stop_point->publish(noStopPoint);
        }
    }
    void checkOvertake() {
        ///////////////////////// old /////////////////////////
        /**
        //TODO this could cause that we are just at the point where we can trigger a lanechange and right after we
        //TODO are finished the lane is not ecommended again which imediatly would trigger a lanechange back
        //possible fix would be to higher the limit for this check and the maneuver_planner waits a certain time before triggering the lanechange back?

        if(local_route.paths.size()-1 > local_route.current_lane){ //check if there is a lane left from us
            bool leftLane = false;
            for (auto& lane : local_route.constrains.take_lane) { //check if that lane is a recommended lane
                //std::cout << "recommended lane: " << (int)lane << std::endl;
                if (local_route.current_lane+1 == lane){
                    leftLane = true;
                }
            }
            //checkf if speed_km_h fron vehicle in front only going 2/3 of our current speed_km_h or
            // if the car is currently driving only <66% of the possible desired_speed
            //todo check for congestion? else we would try to change lane to the most right
            //TODO Needs some more checks to make the decision better!
            if (leftLane && objectsLaneVec.at(1).front_m < 130){ //object in front of us is closer than 130 meters
                if (objectsLaneVec.at(1).frontRelSpeed_m_s + velEgo_m_s < velEgo_m_s * overtakeThreshold_m_s || (velEgo_m_s < overtakeThreshold_m_s * velDesired_m_s && velEgo_m_s > overtakeThreshold_m_s * velDesired_m_s * overtakeThreshold_m_s)){
                    std::cout << "OVERTAKE slow car infront" << std::endl;
                    enable_lanechange_callback((short)(local_route.current_lane+1));
                }
            }
        }*/

        //////////////////// new ///////////////////////////
        /**
         * We need to know the speedslots for our 3 lanes of interest.
         * leftfront, leftback, midfront, midback, rightfront, rightback
         * then we choose the lane, that matches with our desired_vel the best.
         * When more lanes have the same higest speed_km_h, we chose the one most to the right
         */
        laneSlotsVec.clear(); //reset old vector
        //we don't have to check, if the object vector is empty, as this function is only called, when the object vector was created
        std::vector<double> offsetSpeedFront;
        for (int i = 0; i < 3; ++i) { //create new slots and check best fit -> lanechange left, stay or lanechange right
            laneSlotsVec.emplace_back();
            if (objectsLaneVec.at(i).frontRelSpeed_m_s == 1000) { //check if object is fake
                laneSlotsVec.at(i).frontSpeed_m_s = velDesired_m_s + 2; //+2 so we definitively hit <= 0
                laneSlotsVec.at(i).backSpeed_m_s = 16.6; //60 km/h TODO what about congestions?
            } else {
                laneSlotsVec.at(i).frontSpeed_m_s = objectsLaneVec.at(i).frontRelSpeed_m_s + velEgo_m_s;
                laneSlotsVec.at(i).backSpeed_m_s = objectsLaneVec.at(i).back_rel_speed_m_s + velEgo_m_s;
            }
            laneSlotsVec.at(i).offsetFront = velDesired_m_s - laneSlotsVec.at(i).frontSpeed_m_s;
        }

        //check where we want to go
        //if all lanes are slower than the threshold, we want to obey the driving right "law"
        float overtakeThreshold_m_s = (float) velDesired_m_s * prm.overtakeThreshold_percent;
        if (laneSlotsVec.at(0).offsetFront <= overtakeThreshold_m_s
            && laneSlotsVec.at(1).offsetFront <= overtakeThreshold_m_s
            && laneSlotsVec.at(2).offsetFront <= overtakeThreshold_m_s) {
            //std::cout << "right: " << laneSlotsVec.at(0).offsetFront << " threshold is " << overtakeThreshold_m_s << std::endl;
            if (local_route.current_lane - 1 >= 1) { //check if there is a right lane available
                // todo check this from the route goal, not from route_message
                //  -> route message only tells you if a lane ends and when, not if afterwards the route keeps going after lane change?
                /*if (local_route.ending_m.at(local_route.current_lane - 1) == -1 // check if that right lane is not ending soon
                || local_route.ending_m.at(local_route.current_lane - 1) >= 500.0) {  // or at least x meters long? */
                std::cout << "Auto lanechange right" << std::endl;
                codeLanechange.data = 407;
                pub.pub_lanechange_progress->publish(codeLanechange);
                enable_lanechange(local_route.current_lane - 1);
                return;
            }
        } else if (laneSlotsVec.at(2).offsetFront + overtakeThreshold_m_s <
                   laneSlotsVec.at(1).offsetFront //the left slot is faster than the current + threshold
                   && objectsLaneVec.at(1).front_m <
                      100.0) {  //and the object is less than 100m away //todo dynamically based on certain percentage of headway?
            //std::cout << "left: " << laneSlotsVec.at(2).offsetFront << " mid: " << laneSlotsVec.at(1).offsetFront
            //          << " right: " << laneSlotsVec.at(0).offsetFront << std::endl;
            //std::cout << "mid distance: " << objectsLaneVec.at(1).front_m << "m" << std::endl;

            if (local_route.paths.size() > local_route.current_lane + 1) { //check if there is a lane left from us
                // todo check this from the route goal, not from route_message
                //  -> route message only tells you if a lane ends and when, not if afterwards the route keeps going after lane change?
                std::cout << "Auto lanechange left" << std::endl;
                codeLanechange.data = 406;
                pub.pub_lanechange_progress->publish(codeLanechange);
                enable_lanechange(local_route.current_lane + 1);
                return;
            }
        }
        //else we stay where we are (do nothing)
    }

    /////////////////// old acc "modules" ///////////////////
    void calculate_velocities() {
        if (plannedPath_base_link.poses.size() < 5) { // brake when lane end and we still driving and drivekit on
            std::cout << "Error - local path shorter than 5 poses!" << std::endl;

            //disable anything lanechange relevant so if the car manages to overshoot lane end it won't trigger a lanechange afterwards
            lanechange_requested = false;
            lanechange_allowed = false;
            lanechange_calculation = false;
            is_changing = false;
            lanechange_send = false;
            lanechangeDirection = 0;
            driven_distance_m = 0;
            return;
        }
        if (plannedPath_base_link.poses.size() <= 10) {
            //todo 11 migh not be enough, it work but it is kinda stupid
            std::cout << "Error - local path shorter than 11 poses!" << std::endl;
            return;
        }
        segment_vec.clear();
        //calculates all angles between poses
        std::string last_type = "first"; //so we know it'position_m the first one
        double heading1 = Utils::calculateHeading_deg(plannedPath_base_link.poses.at(0).pose.position.y,
                                                plannedPath_base_link.poses.at(0).pose.position.x,
                                                plannedPath_base_link.poses.at(1).pose.position.y,
                                                plannedPath_base_link.poses.at(1).pose.position.x);
        for (ulong i = 2; i < plannedPath_base_link.poses.size() - 10; i += 10) {
            double heading_diff_average = 0.0;
            //get the average from 10 poses to determine if its a straight or a turn
            for (int j = 0; j < 10; ++j) {
                double heading2 = Utils::calculateHeading_deg(plannedPath_base_link.poses.at(i - 1 + j).pose.position.y,
                                                        plannedPath_base_link.poses.at(i - 1 + j).pose.position.x,
                                                        plannedPath_base_link.poses.at(i + j).pose.position.y,
                                                        plannedPath_base_link.poses.at(i + j).pose.position.x);
                //std::cout << "heading1!: " << heading1 << std::endl;
                double diff_heading = heading2 - heading1;
                diff_heading = std::fmod(diff_heading + 180.0, 360.0) - 180.0;
                if (diff_heading < -180) {
                    diff_heading += 360;
                } else if (diff_heading > 180) {
                    diff_heading -= 360;
                }
                //std::cout << "diff_heading!: " << diff_heading << std::endl;
                heading_diff_average += diff_heading;
                heading1 = heading2;
            }
            //TODO clean up redundant code
            if (heading_diff_average < 1.5 && heading_diff_average > -1.5) { //segment is a straight
                if (last_type != "straight") {
                    if (last_type != "first") {
                        segment_vec.at(segment_vec.size() - 1).end = plannedPath_base_link.poses.at(i - 3).pose;
                        segment_vec.at(segment_vec.size() - 1).end_index = i - 3;
                    }
                    segment_vec.emplace_back();
                    segment_vec.at(segment_vec.size() - 1).type = "straight";
                    segment_vec.at(segment_vec.size() - 1).start = plannedPath_base_link.poses.at(i - 2).pose;
                    segment_vec.at(segment_vec.size() - 1).start_index = i - 2;
                    last_type = "straight";
                }
            } else if (heading_diff_average > 1.5) { //segment is a right? turn
                if (last_type != "right") {
                    if (last_type != "first") {
                        segment_vec.at(segment_vec.size() - 1).end = plannedPath_base_link.poses.at(i - 3).pose;
                        segment_vec.at(segment_vec.size() - 1).end_index = i - 3;
                    }
                    segment_vec.emplace_back();
                    segment_vec.at(segment_vec.size() - 1).type = "right";
                    segment_vec.at(segment_vec.size() - 1).start = plannedPath_base_link.poses.at(i - 2).pose;
                    segment_vec.at(segment_vec.size() - 1).start_index = i - 2;
                    last_type = "right";
                }
            } else if (heading_diff_average < -1.5) { //segment is a left? turn
                if (last_type != "left") {
                    if (last_type != "first") {
                        segment_vec.at(segment_vec.size() - 1).end = plannedPath_base_link.poses.at(i - 3).pose;
                        segment_vec.at(segment_vec.size() - 1).end_index = i - 3;
                    }
                    segment_vec.emplace_back();
                    segment_vec.at(segment_vec.size() - 1).type = "left";
                    segment_vec.at(segment_vec.size() - 1).start = plannedPath_base_link.poses.at(i - 2).pose;
                    segment_vec.at(segment_vec.size() - 1).start_index = i - 2;
                    last_type = "left";
                }
            }
            segment_vec.at(segment_vec.size() - 1).heading.emplace_back(heading_diff_average);
        }
        if (segment_vec.empty()) {
            std::cout << "error - segments empty" << std::endl;
            return;
        }
        segment_vec.at(segment_vec.size() - 1).end_index = plannedPath_base_link.poses.size() - 1;
        //std::cout << "Finished angle calculation!" << std::endl;

        for (int i = 0; i < segment_vec.size(); ++i) {
            if (segment_vec.at(i).type == "straight") {
                //skip calculation for the straights
                segment_vec.at(i).speed_km_h.emplace_back(velDesired_m_s * 3.6f); //straight means max velocity drivable
            } else {
                double r = Utils::find_radius(segment_vec.at(i).start.position.x, segment_vec.at(i).start.position.y,
                        //get the middlepoint between start and endpoint
                                       plannedPath_base_link.poses.at(segment_vec.at(i).start_index +
                                                                   ((segment_vec.at(i).end_index -
                                                                     segment_vec.at(i).start_index) /
                                                                    2)).pose.position.x,
                                       plannedPath_base_link.poses.at(segment_vec.at(i).start_index +
                                                                   ((segment_vec.at(i).end_index -
                                                                     segment_vec.at(i).start_index) /
                                                                    2)).pose.position.y,
                                       segment_vec.at(i).end.position.x, segment_vec.at(i).end.position.y);

                //std::cout << "plain radius!: " << r << std::endl;

                if (r > 5000 || std::isnan(
                        r)) { //if the radius is bigger than 5km we assume maximum speed_km_h is possible (basically a straight) or if nan the number was too big
                    r = 5000;
                }
                //std::cout << "cleaned radius!: " << r << std::endl;
                double calculated_maxVel_km_h = calc_max_velocity_m_s(r) * 3.6;
                //std::cout << "calculated speeds!: " << calculated_maxVel_km_h << std::endl;

                if (calculated_maxVel_km_h < 0.0) {
                    std::cout << "calculated_maxVel_km_h is negative!: " << calculated_maxVel_km_h << std::endl;
                    return;
                }
                //check if calculated speed_km_h is higher than desired/allowed speed_km_h
                calculated_maxVel_km_h = std::min(calculated_maxVel_km_h, velDesired_m_s * 3.6);
                segment_vec.at(i).speed_km_h.emplace_back(
                        calculated_maxVel_km_h); //straight means max velocity drivable
            }
        }
    }
    float get_path_velocity_km_h() {
        if (plannedPath_base_link.poses.empty()) {
            return -1.0f;
        }
        //prepare some variables
        double maxVelocity_km_h = -10.0;


        //std::cout << "distance to stop: " << distance_to_stop_m << "m" << std::endl;
        //std::cout << "amount poses : " << amount_poses << std::endl;
        if (!last_segment) { //only calculate and check while we are not in the final stopping phase
            if (distanceStop_m > remainingLaneDistance_m) {
                //(velEgo_m_s * X) is rection time offset depending on speed (distance traveled in X second)
                //look ahead distance is bigger than our path so brake!!
                std::cout << "path is too short - braking to stop before end is reached!" << std::endl;
                maxVelocity_km_h = 0.0; //stopping for goal
                last_segment = true;
            } else {
                for (int j = 0; j < segment_vec.size(); ++j) {
                    //find the segment we are currently inside
                    if (segment_vec.at(j).start_index <= egoCurrLaneIndex && segment_vec.at(j).end_index >= egoCurrLaneIndex) {
                        double min_speed_km_h = segment_vec.at(j).speed_km_h.at(0);

                        //find the segment the look a head point is inside
                        for (int i = j; i < segment_vec.size(); ++i) {
                            //find the slowest speed of all following segments
                            if (segment_vec.at(i).speed_km_h.at(0) < min_speed_km_h) {
                                min_speed_km_h = segment_vec.at(i).speed_km_h.at(0);
                            }
                            //finished when look ahead point is in segment
                            if (segment_vec.at(i).start_index <= look_ahead_index &&
                                segment_vec.at(i).end_index >=
                                look_ahead_index) { //find the segment with the loook-ahead point
                                maxVelocity_km_h = min_speed_km_h;
                                break;
                            }
                        }
                        break;
                    }
                }
            }
        } else {
            maxVelocity_km_h = 0.0; //stopping for goal!
        }

        return maxVelocity_km_h;
    }
    double calc_max_velocity_m_s(const double radius) const {
        return sqrt(prm.frictionCoefficient * radius * prm.lanechangeRotationForce);
    }

    /////////////////// specific utils ///////////////////
    double getLaneWidth_m(int lane_index, ulong pose_index) {
        // safetycheck
        if (lane_index >= local_route.paths_start_segment_index.size()){
            std::cerr << "lane_index out of range! lane_index: " << lane_index << " paths_size: " << local_route.paths_start_segment_index.size() << std::endl;
            return 3.5; // default value for lane width? xD
        }

        geometry_msgs::msg::Point a, b;

        /// find the correct segment from the path
        auto currSegment = local_route.segments.at(local_route.paths_start_segment_index.at(lane_index));
        bool segmentDirectionForwards = currSegment.centerline_start_ix < (int)pose_index;
        for (int i = 0; i < local_route.segments.size(); i++){ // stop when all segments were visited once, there might be a loop
            if (currSegment.centerline_start_ix <= (int) pose_index
                && (int)pose_index <= currSegment.centerline_start_ix + currSegment.centerline_size) { // pose_index in this segment or a following one
                // todo get bounds points a and b from interpolation? extend a line from centerline_pose orthogonal to track heading average from pose front and behind.
                auto localIndex = (int)pose_index - currSegment.centerline_start_ix;
                if (localIndex < local_route.bounds.at(currSegment.left_bound_ix).bound.poses.size()
                && localIndex < local_route.bounds.at(currSegment.right_bound_ix).bound.poses.size()){
                    a = local_route.bounds.at(currSegment.left_bound_ix).bound.poses.at(localIndex).pose.position;
                    b = local_route.bounds.at(currSegment.right_bound_ix).bound.poses.at(localIndex).pose.position;
                    break;
                }
                std::cerr << "bound index out of range!" << std::endl;
                return 3.5; // default value for lane width? xD
            }
            if ((segmentDirectionForwards && currSegment.segment_front_ixs.empty())
            || (!segmentDirectionForwards && !currSegment.segment_front_ixs.empty())){
                std::cerr << "segment with pose_index not found!" << std::endl;
                return 3.5; // default value for lane width? xD
            }
            currSegment = segmentDirectionForwards
                    ? local_route.segments.at(currSegment.segment_front_ixs.at(0))
                    : local_route.segments.at(currSegment.segment_back_ixs.at(0));
        }

        /// calculate the distance between the poses of the bounds
        return Utils::euclidianDistance2d_m(a,b);
    }
    void pathIndexRemainingLane() {
        if(plannedPath_base_link.poses.empty()){
            return;
        }

        distanceStop_m = velEgo_m_s * prm.laneEndOffset_s + prm.distRearaxleFrontbumper_m + Utils::distanceToChangeSpeed_m(velEgo_m_s, 0, prm.comfortable_decel_m_ss);
        egoCurrLaneIndex = Utils::closest_path_index(baselinkPositions.rearAxle, plannedPath_base_link);
        remainingLaneDistance_m = 0;
        bool first = true;
        for (ulong i = egoCurrLaneIndex; i < plannedPath_base_link.poses.size()-1; ++i) {
            remainingLaneDistance_m += Utils::euclidianDistance2d_m(plannedPath_base_link.poses.at(i).pose.position,
                                                                plannedPath_base_link.poses.at(i + 1).pose.position);
            if (first && remainingLaneDistance_m > distanceStop_m){
                look_ahead_index = i;
                first = false;
            }
        }
    }
    FrenetPoint get_frenet(const geometry_msgs::msg::Point &q, const nav_msgs::msg::Path &path) const {
        FrenetPoint fp;

        int a_index;
        int b_index;
        //loking for the closest point on path
        ulong p_index = Utils::closest_path_index(q, path);
        //handling edgecases
        if (p_index == 0) { //object might be out of bounce
            if (Utils::euclidianDistance2d_m(q, path.poses.at(p_index).pose.position) <
                    Utils::euclidianDistance2d_m(q, path.poses.at(p_index + 1).pose.position)) {
                //object is out of path negative
                fp.onPath = false;
                return fp;
            }
            a_index = (int)p_index;
            b_index = (int)p_index + 1;

        } else if (p_index == path.poses.size() - 1) { //object might be out of bounce
            if (Utils::euclidianDistance2d_m(q, path.poses.at(p_index).pose.position) <
                    Utils::euclidianDistance2d_m(q, path.poses.at(p_index - 1).pose.position)) {
                //object is out of path positive
                fp.onPath = false;
                return fp;
            }
            a_index = (int)p_index - 1;
            b_index = (int)p_index;

        } else {
            //looking for the second-closest point on the path
            if (Utils::euclidianDistance2d_m(q, path.poses.at(p_index - 1).pose.position) >
                    Utils::euclidianDistance2d_m(q, path.poses.at(p_index + 1).pose.position)) {
                a_index = (int)p_index;
                b_index = (int)p_index + 1;
            } else {
                a_index = (int)p_index - 1;
                b_index = (int)p_index;
            }
        }

        fp.indexA = a_index;
        fp.indexB = b_index;

        //Path vector
        geometry_msgs::msg::Point ab;
        ab.x = path.poses.at(b_index).pose.position.x - path.poses.at(a_index).pose.position.x;
        ab.y = path.poses.at(b_index).pose.position.y - path.poses.at(a_index).pose.position.y;

        //Object vector
        geometry_msgs::msg::Point aq;
        aq.x = q.x - path.poses.at(a_index).pose.position.x;
        aq.y = q.y - path.poses.at(a_index).pose.position.y;

        //https://youtu.be/KG_3Sc-tcao?t=520
        //
        double proj_norm = (aq.x * ab.x + aq.y * ab.y) / (ab.x * ab.x + ab.y * ab.y);
        geometry_msgs::msg::Point projection;
        projection.x = proj_norm * ab.x;
        projection.y = proj_norm * ab.y;

        fp.width_m = Utils::euclidianDistance2d_m(aq, projection);

        //check if width_m is positiv or negative
        geometry_msgs::msg::Point a_point = path.poses.at(a_index).pose.position;
        geometry_msgs::msg::Point b_point = path.poses.at(b_index).pose.position;
        geometry_msgs::msg::Point ortho;
        ortho.x = a_point.x + (proj_norm * ab.x);
        ortho.y = a_point.y + (proj_norm * ab.y);
        double path_angle = 90 - atan2(b_point.y - a_point.y, b_point.x - a_point.x) * 180.0 / M_PI;
        if (path_angle < 0) {
            path_angle += 360;
        }

        path_angle = std::fmod(path_angle, 360.0);
        double point_angle = 90 - atan2(q.y - ortho.y, q.x - ortho.x) * 180.0 / M_PI;
        if (point_angle < 0) {
            point_angle += 360;
        }

        point_angle = std::fmod(point_angle, 360.0);
        double diff_heading = point_angle - path_angle;
        diff_heading = std::fmod(diff_heading + 180.0, 360.0) - 180.0;
        //std::cout << diff_heading << std::endl;
        if (diff_heading < -180) {
            diff_heading += 360;
        } else if (diff_heading > 180) {
            diff_heading -= 360;
        }
        if (diff_heading < 0.0) {
            fp.width_m *= -1;
        }

        for (int i = 0; i < a_index - 1; i++) {
            if (prm.pDimension == 2) {
                    fp.position_m += Utils::euclidianDistance2d_m(path.poses.at(i).pose.position, path.poses.at(i + 1).pose.position);
            }
            else {
                    fp.position_m += Utils::euclidianDistance3d_m(path.poses.at(i).pose.position, path.poses.at(i + 1).pose.position);
            }
        }

        geometry_msgs::msg::Point zero_point;
        fp.position_m += Utils::euclidianDistance2d_m(zero_point, projection);

        projection.x += path.poses.at(a_index).pose.position.x;
        projection.y += path.poses.at(a_index).pose.position.y;
        if (prm.pDimension == 3){
            projection.z = q.z;
        }
        fp.point = projection;

        return fp;
    }
    void local_path_change_check() {
        //check if path end changes, then we have a new path
        if (path_end != plannedPath_base_link.poses.back().pose) {
            //reset all variables for a new clean calculation
            path_end = plannedPath_base_link.poses.back().pose;
            calculate_velocities();
        }
    }

    /////////////////// general utils ///////////////////
    static bool compareBySizeX(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
        return a.x < b.x;
    }
    static geometry_msgs::msg::Point geometry_msgs_Point(const double x, const double y, const double z = 0.0) {
        geometry_msgs::msg::Point p;
        p.x = x;
        p.y = y;
        p.z = z;
        return p;
    }
    static double lengthOfPoint2d_m(const double x, const double y) {
        return Utils::euclidianDistance2d_m(geometry_msgs::msg::Point(), geometry_msgs_Point(x,y));
    }
    static double distance_two_points_3d_m(const geometry_msgs::msg::Point &a, const geometry_msgs::msg::Point &b) {
        return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
    }
    static geometry_msgs::msg::Point rotate_point_counterclockwise(const double angle, geometry_msgs::msg::Point p) {
        double s = sin(angle);
        double c = cos(angle);

        // rotate point todo make rotate clockwise but also fix all the stuff that is currently using it "backwards"
        double xnew = p.x * c - p.y * s;
        double ynew = p.x * s + p.y * c;

        // translate point back:
        p.x = xnew;
        p.y = ynew;
        return p;
    }

    ///// general /////
    std::string ns;         // namespace
    Params prm{};      // parameters
    Subscribers sub;
    Publishers pub;
    Timers tmr;
};