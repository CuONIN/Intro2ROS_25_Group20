#include "ros/ros.h"
#include "geometry_msgs/Pose.h"
#include "geometry_msgs/PointStamped.h"
#include "std_msgs/String.h"
#include <vector>
#include <cmath>

// Custom service message type
#include "waypoint_manager/Trigger.h"

// Waypoint server class
class WaypointServer {
private:
    ros::NodeHandle nh_;
    ros::ServiceServer service_;
    ros::Publisher waypoint_pub_;
    ros::Publisher status_pub_;
    
    // Waypoint list, each element is [x, y] coordinates
    std::vector<std::vector<double>> waypoints_ = {
        // 0
        {-62.900, -12.290}, // 1
        // 1
        {-60.400, 20.000}, // 2
        // 2
        {-57.700, 33.600}, // 3
        {-54.400, 41.100}, // 4
        {-45.560, 46.000}, // 5
        {-33.600, 50.000}, // 6
        // 3
        {-14.320, 52.800}, // 7
        // 4
        { 39.640, 52.460}, // 8
        // 5 turn
        // {115.500, 52.73}, // Debug point 2
        {115.500, 52.73}, // 9
        {123.200, 48.200}, // 10
        {123.200, 43.200}, // 11
        // trafic light
        {122.870, 10.260}, // 12
        // 6 turn
        {123.000, 5.010}, // 13
        {126.000, 3.010}, // 14
        {129.000, 2.860}, // 15
        {133.000, 4.100}, // 16
        // trafic light
        // 7 turn
        {225.500, 4.100}, // 17
        {226.480, 5.530}, // 18
        {228.480, 7.930}, // 19
        {229.560, 9.730}, // 20
        // 8
        {229.560, 29.540}, // 21
        // 9
        {226.230, 37.970}, // 22
        {220.970, 44.620}, // 23
        {210.460, 48.980}, // 24
        {199.920, 52.200}, // 25
        // 5
        {121.160, 52.200}, // 26
        // 10 turn
        // { 45.510, 52.040}, //  Debug point 7
        { 45.510, 52.040}, // 27
        { 42.910, 47.040}, // 28
        { 45.320, 40.000}, // 29
        // traffic light
        { 45.320, 10.000}, // 30
        // 11 turn
        { 44.370,  8.010}, // 31
        { 41.370,  4.010}, // 32
        { 38.370,  2.410}, // 33
        { 33.370,  3.840}, // 34
        // 12
        { 20.330,  3.840}, // 35
        // 13
        { -5.790,  3.000}, // 36
        //14 traffic light
        {-59.000,  2.300}, // 37
        // 15
        {-63.000,  2.460}, // 38
        // 16
        {-63.900, -5.290}, // 39
        {-63.900, -12.290}, // 40
    };
    
    int current_waypoint_index_ = 0;
    bool navigation_completed_ = false;

public:
    WaypointServer() {
        // Register service: client requests next waypoint
        service_ = nh_.advertiseService("check_waypoint", &WaypointServer::requestNextWaypoint, this);
        
        // Publish waypoint information
        waypoint_pub_ = nh_.advertise<geometry_msgs::PointStamped>("/clicked_point", 10);
        
        // Publish navigation status
        status_pub_ = nh_.advertise<std_msgs::String>("/navigation_status", 10);
        
        ROS_INFO("Waypoint server started, waiting for client requests...");
    }

    // Service callback: handle client request for next waypoint
    bool requestNextWaypoint(waypoint_manager::Trigger::Request &req, 
                           waypoint_manager::Trigger::Response &res) {
        if (navigation_completed_) {
            res.success = false;
            res.message = "Navigation completed, all waypoints have been visited";
            ROS_WARN("Client requested waypoint, but navigation is already completed");
            return true;
        }

        if (current_waypoint_index_ >= waypoints_.size()) {
            navigation_completed_ = true;
            res.success = false;
            res.message = "All waypoints have been visited";
            ROS_INFO("Navigation completed! All waypoints have been visited");
            
            // Publish completion status
            std_msgs::String status_msg;
            status_msg.data = "COMPLETED";
            status_pub_.publish(status_msg);
            
            // Publish empty waypoint to clear global planner
            geometry_msgs::PointStamped clear_msg;
            clear_msg.header.stamp = ros::Time::now();
            clear_msg.header.frame_id = "world";
            clear_msg.point.x = 0.0;
            clear_msg.point.y = 0.0;
            clear_msg.point.z = 0.0;
            waypoint_pub_.publish(clear_msg);
            
            return true;
        }

        // Get current waypoint
        const auto& waypoint = waypoints_[current_waypoint_index_];
        
        // Publish waypoint information to topic
        geometry_msgs::PointStamped waypoint_msg;
        waypoint_msg.header.stamp = ros::Time::now();
        waypoint_msg.header.frame_id = "world";
        waypoint_msg.point.x = waypoint[0];
        waypoint_msg.point.y = waypoint[1];
        waypoint_msg.point.z = 0.819;
        
        waypoint_pub_.publish(waypoint_msg);
        
        // Also return waypoint information through service response
        res.waypoint.header.stamp = ros::Time::now();
        res.waypoint.header.frame_id = "world";
        res.waypoint.pose.position.x = waypoint[0];
        res.waypoint.pose.position.y = waypoint[1];
        res.waypoint.pose.position.z = 0.819;
        res.waypoint.pose.orientation.w = 1.0; // Default orientation
        
        // Set response
        res.success = true;
        res.message = "Waypoint " + std::to_string(current_waypoint_index_ + 1) + " published: (" + 
                     std::to_string(waypoint[0]) + ", " + std::to_string(waypoint[1]) + ")";
        
        // Publish status information - show the next waypoint that will be requested
        std_msgs::String status_msg;
        if (current_waypoint_index_ + 1 < waypoints_.size()) {
            const auto& next_waypoint = waypoints_[current_waypoint_index_ + 1];
            status_msg.data = "NAVIGATING_TO_WAYPOINT_" + std::to_string(current_waypoint_index_ + 2) + "_OF_" + 
                             std::to_string(waypoints_.size()) + " (" + 
                             std::to_string(next_waypoint[0]) + ", " + std::to_string(next_waypoint[1]) + ")";
        } else {
            status_msg.data = "NAVIGATING_TO_WAYPOINT_" + std::to_string(current_waypoint_index_ + 1) + "_OF_" + 
                             std::to_string(waypoints_.size()) + " (" + 
                             std::to_string(waypoint[0]) + ", " + std::to_string(waypoint[1]) + ")";
        }
        status_pub_.publish(status_msg);
        
        // Update index
        current_waypoint_index_++;
        
        ROS_INFO("Published waypoint %d: (%.1f, %.1f)", current_waypoint_index_, waypoint[0], waypoint[1]);
        
        return true;
    }

    // Get current waypoint index (for debugging)
    int getCurrentIndex() const {
        return current_waypoint_index_;
    }

    // Reset navigation (for restarting)
    void resetNavigation() {
        current_waypoint_index_ = 0;
        navigation_completed_ = false;
        ROS_INFO("Navigation has been reset");
    }

    void run() {
        ROS_INFO("Waypoint Checker Server Ready.");
        ros::Rate loop_rate(10);
        
        while (ros::ok()) {
            // Publish current waypoint
            if (current_waypoint_index_ < waypoints_.size() && current_waypoint_index_ > 0 && !navigation_completed_) {
                geometry_msgs::PointStamped goal_msg;
                goal_msg.header.stamp = ros::Time::now();
                goal_msg.header.frame_id = "world";
                goal_msg.point.x = waypoints_[current_waypoint_index_][0];
                goal_msg.point.y = waypoints_[current_waypoint_index_][1];
                goal_msg.point.z = 0.819;

                waypoint_pub_.publish(goal_msg);
            }
            
            ros::spinOnce();
            loop_rate.sleep();
        }
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "waypoint_checker_server");
    WaypointServer server;
    server.run();
    return 0;
} 