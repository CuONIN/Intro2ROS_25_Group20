#include <ros/ros.h>
#include <simulation/VehicleControl.h>
#include "math.h"
#include <ros/console.h>
#include <tf/transform_datatypes.h>
#include <tf_conversions/tf_eigen.h>
#include <eigen_conversions/eigen_msg.h>
#include <nav_msgs/Odometry.h>
#include <trajectory_msgs/MultiDOFJointTrajectoryPoint.h>
#include <std_msgs/Float64.h>
#include <geometry_msgs/Twist.h>
#include <eigen3/Eigen/Dense>
#include <std_msgs/String.h>
#define PI M_PI

constexpr float loop_interval = 0.05;

class dummyControllerNode{
ros::NodeHandle nh;


ros::Subscriber current_state;
ros::Subscriber target_state;
ros::Subscriber cmd_state_machine;
ros::Publisher car_commands;
ros::Timer timer;


// Controller internals (you will have to set them below)
// Current state
Eigen::Vector3d x; // current position in the world frame
Eigen::Vector3d v; // current velocity in the body frame
Eigen::Matrix3d R; // current orientation
Eigen::Vector3d omega; // current angular velocity in the *body* frame
double yaw;

// Desired state
Eigen::Vector3d xd; // desired position in the world frame
Eigen::Vector3d vd; // desired velocity in the body frame
Eigen::Vector3d ad; // desired acceleration in the world frame
Eigen::Vector3d omegad; // current angular velocity in the *body* frame
double yawd; // desired yaw angle

double hz; // frequency of the main control loop

double wheelbase; // wheelbase of car
double radius; // radius of turning

double last_error_v;
double last_error_yaw;
double integral_error_yaw;
std::string state_flag;

public:
dummyControllerNode():hz(1000.0){

current_state = nh.subscribe("/odom", 1, &dummyControllerNode::onCurrentState, this);
target_state = nh.subscribe("/cmd_vel", 1, &dummyControllerNode::onTargetState, this);
cmd_state_machine = nh.subscribe("/state_machine/status", 1, &dummyControllerNode::getStateMachine, this);
car_commands = nh.advertise<simulation::VehicleControl>("car_command", 1);
timer = nh.createTimer(ros::Rate(hz), &dummyControllerNode::controlLoop, this);

// Initialize value of wheelbase
wheelbase = 2.7;

last_error_v = 0.0;
last_error_yaw = 0.0;
integral_error_yaw = 0.0;
}

void getStateMachine(const std_msgs::String::ConstPtr& msg)
{
state_flag = msg->data;
ROS_INFO("Control node received state machine status: %s", state_flag.c_str());


}

void onCurrentState(const nav_msgs::Odometry& cur_state){
// x : position under global frame
// v : velocity under body frame
// omega : angular velocity under body frame
x << cur_state.pose.pose.position.x,cur_state.pose.pose.position.y,cur_state.pose.pose.position.z;
v << cur_state.twist.twist.linear.x,cur_state.twist.twist.linear.y,cur_state.twist.twist.linear.z;
omega << cur_state.twist.twist.angular.x,cur_state.twist.twist.angular.y,cur_state.twist.twist.angular.z;
Eigen::Quaterniond q;
tf::quaternionMsgToEigen (cur_state.pose.pose.orientation, q);
R = q.toRotationMatrix();

// Rotate omega
omega = R.transpose()*omega;

v = R.transpose()*v;

radius = v(0) / omega(2);
yaw = atan(wheelbase / radius);

}

void onTargetState(const geometry_msgs::Twist& cmd2controller){
//callback for desired state
//xd <<
vd << cmd2controller.linear.x, cmd2controller.linear.y, cmd2controller.linear.z;
//ad <<
omegad << cmd2controller.angular.x, cmd2controller.angular.y, cmd2controller.angular.z;

// 这里你可以根据字符串做你需要的逻辑
if (state_flag == "DRIVE") {
ROS_INFO("CAR DRIVING");
} else if (state_flag == "STOP") {
ROS_INFO("CAR Stopping");
vd.setZero();
omegad.setZero();
} else {
ROS_WARN("CAR APPROACHING FINAL");
vd.setZero();
omegad.setZero();
}

if (vd(0) == 0 or omegad(2) == 0) {
yawd = 0; // no turning or car stoped
}
else {
radius = vd(0) / omegad(2);
yawd = atan(wheelbase / radius); // use ackermann model to calculate designed yaw value
}
}

void controlLoop(const ros::TimerEvent& t){

simulation::VehicleControl msg;
double dt = 1.0 / hz;

double error_v = vd(0) - v(0);
double derivative_error_v = (error_v - last_error_v) / dt;
double kp = 10.0;
double kd = 0.5;

double error_yaw = yawd - yaw;
double derivative_error_yaw = (error_yaw - last_error_yaw) / dt;
integral_error_yaw += error_yaw * dt;
double kp_yaw = 1.5;
double ki_yaw = 0.5;
double kd_yaw = 0.2;

msg.Throttle = kp * error_v + kd * derivative_error_v; // Throttle value from -1 to 1, this is the torque applied to the motors
msg.Steering = - yawd * kp_yaw; //Steering value from -1 to 1, in which: positive value <=> turning right
msg.Brake = 0; // Brake value from 0 to 1, this will apply brake torque to stop the car
msg.Reserved = 0; // Not used!

car_commands.publish(msg);

last_error_v = error_v;
last_error_yaw = error_yaw;

}

};

int main(int argc, char **argv)
{
ros::init(argc, argv, "dummy_controller_node");
//ros::NodeHandle nh;
ROS_INFO_NAMED("controller", "Controller started!");
dummyControllerNode n;
ros::spin();

//ros::Publisher pub = nh.advertise<simulation::VehicleControl>("car_command", 1);
//ros::Rate loop_rate(1 / loop_interval);
//float elapsed_time = 0.0f;

/*while (ros::ok())
{
simulation::VehicleControl msg;
msg.Throttle = 0.5f; // Throttle value from -1 to 1, this is the torque applied to the motors
msg.Steering = sin(6.28 * elapsed_time) * 0.5; //Steering value from -1 to 1, in which: positive value <=> turning right
msg.Brake = 0.0f; // Brake value from 0 to 1, this will apply brake torque to stop the car
msg.Reserved = 0.0f; // Not used!

pub.publish(msg);

ros::spinOnce();
loop_rate.sleep();
elapsed_time += loop_interval;

}*/

//return 0;
}