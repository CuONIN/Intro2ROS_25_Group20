#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>
#include <random>
#include <eigen_conversions/eigen_msg.h>
#include <Eigen/Dense>

class OdometrySimulator {
public:
  OdometrySimulator() {
    ros::NodeHandle pnh("~");
    pnh.param("pose_noise_stddev", pose_noise_stddev_, 0.05);     // meters
    pnh.param("twist_noise_stddev", twist_noise_stddev_, 0.02);   // m/s or rad/s

    pose_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/pose", 1, &OdometrySimulator::poseCallback, this);
    twist_sub_ = nh_.subscribe("/Unity_ROS_message_Rx/OurCar/CoM/twist", 1, &OdometrySimulator::twistCallback, this);

    odom_pub_ = nh_.advertise<nav_msgs::Odometry>("odom", 1);

    ROS_INFO("Odometry Simulator Node Initialized");
  }

private:
  ros::NodeHandle nh_;
  ros::Subscriber pose_sub_;
  ros::Subscriber twist_sub_;
  ros::Publisher odom_pub_;
  tf::TransformBroadcaster tf_broadcaster_;

  geometry_msgs::Pose latest_pose_;
  geometry_msgs::Twist latest_twist_;
  ros::Time latest_stamp_;

  double pose_noise_stddev_ = 0.0;
  double twist_noise_stddev_ = 0.0;

  std::default_random_engine generator_;
  std::normal_distribution<double> noise_{0.0, 1.0};

  double sampleNoise(double stddev) {
    return noise_(generator_) * stddev;
  }

  void poseCallback(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    latest_stamp_ = msg->header.stamp;
    latest_pose_ = msg->pose;
    publishOdometry();
  }

  void twistCallback(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    latest_twist_ = msg->twist;
  }

  void publishOdometry() {
    nav_msgs::Odometry odom;
    odom.header.stamp = latest_stamp_;
    odom.header.frame_id = "world";
    odom.child_frame_id = "base_link";

    // Apply noise to position
    odom.pose.pose.position.x = latest_pose_.position.x + sampleNoise(pose_noise_stddev_);
    odom.pose.pose.position.y = latest_pose_.position.y + sampleNoise(pose_noise_stddev_);
    odom.pose.pose.position.z = latest_pose_.position.z + sampleNoise(pose_noise_stddev_);

    // Keep orientation (or optionally add small noise here)
    odom.pose.pose.orientation = latest_pose_.orientation;

    // Apply noise to linear and angular velocity
    odom.twist.twist.linear.x = latest_twist_.linear.x + sampleNoise(twist_noise_stddev_);
    odom.twist.twist.linear.y = latest_twist_.linear.y + sampleNoise(twist_noise_stddev_);
    odom.twist.twist.linear.z = latest_twist_.linear.z + sampleNoise(twist_noise_stddev_);

    odom.twist.twist.angular.x = latest_twist_.angular.x + sampleNoise(twist_noise_stddev_);
    odom.twist.twist.angular.y = latest_twist_.angular.y + sampleNoise(twist_noise_stddev_);
    odom.twist.twist.angular.z = latest_twist_.angular.z + sampleNoise(twist_noise_stddev_);

    odom_pub_.publish(odom);

    // TF broadcast
    geometry_msgs::TransformStamped tf_msg;
    tf_msg.header.stamp = latest_stamp_;
    tf_msg.header.frame_id = "world";
    tf_msg.child_frame_id = "base_link";
    tf_msg.transform.translation.x = odom.pose.pose.position.x;
    tf_msg.transform.translation.y = odom.pose.pose.position.y;
    tf_msg.transform.translation.z = odom.pose.pose.position.z;
    tf_msg.transform.rotation = odom.pose.pose.orientation;

    tf_broadcaster_.sendTransform(tf_msg);
  }
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "odometry_simulator");
  OdometrySimulator sim_node;
  ros::spin();
  return 0;
}
