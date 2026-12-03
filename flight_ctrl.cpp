#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>

#include <cmath>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

struct Waypoint {
    std::string label;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

class MissionController {
public:
    MissionController() : pnh_("~"), rate_(10.0) {
        pnh_.param("arrival_radius", radius_tol_, 0.5);
        pnh_.param("hold_time", hold_sec_, 1.0);
        pnh_.param("param_wait_timeout", timeout_sec_, 120.0);
        pnh_.param<std::string>("log_file", csv_path_, "flight_log.csv");

        odom_sub_ = nh_.subscribe("/drone_0_visual_slam/odom", 10,
                                  &MissionController::onOdometry, this);
        goal_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("/move_base_simple/goal", 10);
    }

    int execute() {
        const std::string ns = ros::this_node::getName();
        ROS_INFO("Node '%s' active. Expected params: p2_x..p4_z", ns.c_str());

        if (!waitForOdometry()) return 0;
        if (!loadRouteFromParams(ns)) return 1;

        waitForPlanner();

        if (!openLogFile()) return 1;

        runFlightLoop();
        printSummary();
        return 0;
    }

private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber odom_sub_;
    ros::Publisher goal_pub_;
    ros::Rate rate_;

    double radius_tol_;
    double hold_sec_;
    double timeout_sec_;
    std::string csv_path_;

    Waypoint drone_pose_;
    bool has_odom_ = false;
    double path_accum_ = 0.0;

    std::vector<Waypoint> route_;
    std::vector<double> leg_durations_;
    std::ofstream log_stream_;
    ros::Time t_mission_start_;

    void onOdometry(const nav_msgs::Odometry::ConstPtr& msg) {
        const double nx = msg->pose.pose.position.x;
        const double ny = msg->pose.pose.position.y;
        const double nz = msg->pose.pose.position.z;

        if (has_odom_) {
            const double dx = nx - drone_pose_.x;
            const double dy = ny - drone_pose_.y;
            const double dz = nz - drone_pose_.z;
            path_accum_ += std::sqrt(dx * dx + dy * dy + dz * dz);
        }

        drone_pose_.x = nx;
        drone_pose_.y = ny;
        drone_pose_.z = nz;
        has_odom_ = true;
    }

    static double planarDistance(const Waypoint& a, const Waypoint& b) {
        return std::hypot(a.x - b.x, a.y - b.y);
    }

    bool waitForOdometry() {
        ROS_INFO("Waiting for odometry on /drone_0_visual_slam/odom...");
        while (ros::ok() && !has_odom_) {
            ros::spinOnce();
            rate_.sleep();
        }
        return ros::ok();
    }

    bool fetchMissingParams(std::vector<Waypoint>& pts, std::vector<std::string>& missing) {
        const std::vector<std::string> prefixes = {"p2", "p3", "p4"};
        const std::vector<std::string> labels = {"B", "C", "D"};
        missing.clear();
        pts.resize(3);

        for (size_t i = 0; i < prefixes.size(); ++i) {
            pts[i].label = labels[i];
            const std::string kx = prefixes[i] + "_x";
            const std::string ky = prefixes[i] + "_y";
            const std::string kz = prefixes[i] + "_z";

            if (!pnh_.getParam(kx, pts[i].x)) missing.push_back(kx);
            if (!pnh_.getParam(ky, pts[i].y)) missing.push_back(ky);
            if (!pnh_.getParam(kz, pts[i].z)) missing.push_back(kz);
        }
        return missing.empty();
    }

    bool loadRouteFromParams(const std::string& ns) {
        std::vector<Waypoint> mid_pts;
        std::vector<std::string> missing;
        const ros::Time t_wait = ros::Time::now();
        int tick = 0;

        while (ros::ok() && !fetchMissingParams(mid_pts, missing)) {
            if (tick % 50 == 0) {
                ROS_WARN("Missing %zu param(s), e.g.: rosparam set %s/%s <val>",
                         missing.size(), ns.c_str(), missing.front().c_str());
            }
            if ((ros::Time::now() - t_wait).toSec() > timeout_sec_) {
                ROS_ERROR("Parameter timeout (%.0f s) exceeded.", timeout_sec_);
                return false;
            }
            ++tick;
            ros::spinOnce();
            rate_.sleep();
        }
        if (!ros::ok()) return false;

        Waypoint start_pt = drone_pose_;
        start_pt.label = "A (Start)";
        Waypoint end_pt = drone_pose_;
        end_pt.label = "A (Home)";

        route_.clear();
        route_.push_back(start_pt);
        for (const auto& p : mid_pts) route_.push_back(p);
        route_.push_back(end_pt);

        for (const auto& wp : route_) {
            ROS_INFO("Waypoint %-9s -> [%.2f, %.2f, %.2f]",
                     wp.label.c_str(), wp.x, wp.y, wp.z);
        }
        return true;
    }

    void waitForPlanner() {
        for (int i = 0; ros::ok() && goal_pub_.getNumSubscribers() == 0 && i < 100; ++i) {
            if (i == 0) ROS_WARN("Waiting for planner to subscribe to /move_base_simple/goal...");
            ros::spinOnce();
            rate_.sleep();
        }
    }

    bool openLogFile() {
        log_stream_.open(csv_path_);
        if (!log_stream_.is_open()) {
            ROS_ERROR("Failed to open CSV file: %s", csv_path_.c_str());
            return false;
        }
        log_stream_ << std::fixed << std::setprecision(3);
        log_stream_ << "time_s,x,y,z,target_id,dist_m\n";
        return true;
    }

    void sendGoal(const Waypoint& wp) {
        geometry_msgs::PoseStamped msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "world";
        msg.pose.position.x = wp.x;
        msg.pose.position.y = wp.y;
        msg.pose.position.z = wp.z;
        msg.pose.orientation.w = 1.0;

        goal_pub_.publish(msg);
        ROS_INFO("Sent goal %s: (%.2f, %.2f, %.2f)",
                 wp.label.c_str(), wp.x, wp.y, wp.z);
    }

    void runFlightLoop() {
        t_mission_start_ = ros::Time::now();
        ros::Time t_leg_start = t_mission_start_;
        ros::Time t_zone_enter;

        size_t idx = 1;
        bool goal_sent = false;
        bool inside_zone = false;

        while (ros::ok() && idx < route_.size()) {
            ros::spinOnce();

            const Waypoint& active_wp = route_[idx];
            if (!goal_sent) {
                sendGoal(active_wp);
                goal_sent = true;
                inside_zone = false;
            }

            const double dist = planarDistance(drone_pose_, active_wp);
            ROS_INFO_THROTTLE(1.0, "To %s: %.2f m", active_wp.label.c_str(), dist);

            if (dist < radius_tol_) {
                if (!inside_zone) {
                    inside_zone = true;
                    t_zone_enter = ros::Time::now();
                } else if ((ros::Time::now() - t_zone_enter).toSec() >= hold_sec_) {
                    const double dt = (ros::Time::now() - t_leg_start).toSec();
                    leg_durations_.push_back(dt);
                    ROS_INFO("Reached %s in %.2f s", active_wp.label.c_str(), dt);

                    ++idx;
                    goal_sent = false;
                    t_leg_start = ros::Time::now();
                }
            } else {
                inside_zone = false;
            }

            const double elapsed = (ros::Time::now() - t_mission_start_).toSec();
            log_stream_ << elapsed << ","
                        << drone_pose_.x << "," << drone_pose_.y << "," << drone_pose_.z << ","
                        << idx << "," << dist << "\n";

            rate_.sleep();
        }
        log_stream_.close();
    }

    void printSummary() {
        const double total_sec = (ros::Time::now() - t_mission_start_).toSec();
        if (leg_durations_.size() == route_.size() - 1) {
            ROS_INFO("--- Mission Complete ---");
        } else {
            ROS_WARN("--- Mission Interrupted (%zu/4 legs) ---", leg_durations_.size());
        }

        ROS_INFO("Total time:   %.2f s", total_sec);
        ROS_INFO("Total length: %.2f m", path_accum_);
        for (size_t i = 0; i < leg_durations_.size(); ++i) {
            ROS_INFO("Leg %s -> %s: %.2f s",
                     route_[i].label.c_str(), route_[i + 1].label.c_str(), leg_durations_[i]);
        }
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "mission_node");
    MissionController controller;
    return controller.execute();
}
