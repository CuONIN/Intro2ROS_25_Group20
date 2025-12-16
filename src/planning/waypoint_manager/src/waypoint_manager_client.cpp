#include "ros/ros.h"
#include "nav_msgs/Odometry.h"
#include "geometry_msgs/PointStamped.h"
#include "std_msgs/String.h"
#include "waypoint_manager/Trigger.h"
#include <cmath>

// Waypoint client class
class WaypointClient {
private:
    ros::NodeHandle nh_;
    ros::Subscriber odom_sub_;
    ros::Subscriber waypoint_sub_;
    ros::Subscriber status_sub_;
    ros::ServiceClient waypoint_client_;
    
    // Robot state
    nav_msgs::Odometry current_odom_;
    geometry_msgs::PointStamped current_waypoint_;
    std::string navigation_status_;
    
    // Control parameters
    double arrival_threshold_;  // Arrival threshold
    double request_cooldown_;   // Request cooldown time
    ros::Time last_request_time_;
    bool waiting_for_waypoint_;
    bool navigation_active_;
    
    // Status flags
    bool odom_received_;
    bool waypoint_received_;

public:
    WaypointClient() : 
        arrival_threshold_(4.5),
        request_cooldown_(2.0),
        waiting_for_waypoint_(false),
        navigation_active_(false),
        odom_received_(false),
        waypoint_received_(false) {
        
        // Read configuration from parameter server
        nh_.param("arrival_threshold", arrival_threshold_, 4.5);
        nh_.param("request_cooldown", request_cooldown_, 2.0);
        
        // Subscribe to topics
        odom_sub_ = nh_.subscribe("odom", 1000, &WaypointClient::odomCallback, this);
        waypoint_sub_ = nh_.subscribe("/clicked_point", 10, &WaypointClient::waypointCallback, this);
        status_sub_ = nh_.subscribe("/navigation_status", 10, &WaypointClient::statusCallback, this);
        
        // Create service client
        waypoint_client_ = nh_.serviceClient<waypoint_manager::Trigger>("check_waypoint");
        
        // Wait for service to be available
        ROS_INFO("Waiting for waypoint server to start...");
        waypoint_client_.waitForExistence();
        ROS_INFO("Connected to waypoint server");
        
        // Request first waypoint
        requestNextWaypoint();
    }

    // Odometry callback
    void odomCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        current_odom_ = *msg;
        odom_received_ = true;
        
        // Check if we need to request next waypoint
        checkWaypointArrival();
    }

    // Waypoint callback
    void waypointCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
        current_waypoint_ = *msg;
        waypoint_received_ = true;
        waiting_for_waypoint_ = false;
        navigation_active_ = true;
        
        ROS_INFO("Received new waypoint: (%.1f, %.1f)", msg->point.x, msg->point.y);
    }

    // Status callback
    void statusCallback(const std_msgs::String::ConstPtr& msg) {
        navigation_status_ = msg->data;
        
        if (navigation_status_ == "COMPLETED") {
            navigation_active_ = false;
            ROS_INFO("Navigation task completed!");
        }
    }

    // Check if we have reached the current waypoint
    void checkWaypointArrival() {
        if (!waypoint_received_ || !odom_received_ || !navigation_active_) {
            return;
        }

        // Calculate distance to waypoint
        double distance = calculateDistance(current_odom_.pose.pose.position, current_waypoint_.point);
        
        // If we reached the waypoint and cooldown time has passed
        if (distance < arrival_threshold_ && 
            (ros::Time::now() - last_request_time_).toSec() > request_cooldown_) {
            
            ROS_INFO("Reached waypoint (%.1f, %.1f), distance: %.2f", 
                    current_waypoint_.point.x, current_waypoint_.point.y, distance);
            
            // Request next waypoint
            requestNextWaypoint();
        }
    }

    // Request next waypoint
    void requestNextWaypoint() {
        if (waiting_for_waypoint_) {
            return; // Avoid duplicate requests
        }

        waypoint_manager::Trigger srv;
        
        if (waypoint_client_.call(srv)) {
            if (srv.response.success) {
                waiting_for_waypoint_ = true;
                last_request_time_ = ros::Time::now();
                ROS_INFO("Requested next waypoint: %s", srv.response.message.c_str());
                
                // If server directly returned waypoint info, update current waypoint
                if (srv.response.waypoint.header.frame_id != "") {
                    current_waypoint_.header = srv.response.waypoint.header;
                    current_waypoint_.point = srv.response.waypoint.pose.position;
                    waypoint_received_ = true;
                    waiting_for_waypoint_ = false;
                    navigation_active_ = true;
                    
                    ROS_INFO("Received waypoint from service: (%.1f, %.1f)", 
                            srv.response.waypoint.pose.position.x, 
                            srv.response.waypoint.pose.position.y);
                }
            } else {
                if (srv.response.message.find("completed") != std::string::npos) {
                    navigation_active_ = false;
                    ROS_INFO("Navigation task completed");
                } else {
                    ROS_WARN("Failed to request waypoint: %s", srv.response.message.c_str());
                }
            }
        } else {
            ROS_ERROR("Unable to connect to waypoint server");
        }
    }

    // Calculate distance between two points
    double calculateDistance(const geometry_msgs::Point& p1, const geometry_msgs::Point& p2) {
        return std::sqrt(std::pow(p1.x - p2.x, 2) + std::pow(p1.y - p2.y, 2));
    }

    // Get current status information
    void printStatus() {
        if (!odom_received_) {
            ROS_INFO("Status: Waiting for odometry data...");
            return;
        }

        if (!waypoint_received_) {
            ROS_INFO("Status: Waiting for waypoint data...");
            return;
        }

        if (!navigation_active_) {
            ROS_INFO("Status: Navigation not active");
            return;
        }

        double distance = calculateDistance(current_odom_.pose.pose.position, current_waypoint_.point);
        ROS_INFO("Status: Navigating - Distance to target: %.2f, Status: %s", distance, navigation_status_.c_str());
    }

    void run() {
        ros::Rate rate(10); // 10 Hz
        
        while (ros::ok()) {
            // Check if we have received at least one odometry message
            if (current_odom_.header.seq != 0) {
                // Print status periodically
                static int status_counter = 0;
                if (++status_counter >= 50) { // Print status every 5 seconds
                    printStatus();
                    status_counter = 0;
                }
            } else {
                ROS_INFO("Waiting for the first odom message...");
            }
            
            ros::spinOnce();
            rate.sleep();
        }
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "waypoint_checker_client");
    WaypointClient client;
    client.run();
    return 0;
} 