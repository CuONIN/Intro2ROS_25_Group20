#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/opencv.hpp>
#include <cstdlib>
#include <ctime>
#include <sstream>

class ImageSaver {
public:
    ImageSaver() {
        // Initialize random seed
        std::srand(std::time(nullptr));
        
        // Generate a random starting number to reduce chance of duplicates
        image_counter = std::rand() % 20001 + 180000;  // Random number between 180000-200000
        frame_skip_counter = 0;
        
        image_transport::ImageTransport it(node_handle);
        image_subscriber = it.subscribe("/Unity_ROS_message_Rx/OurCar/Sensors/RGBCameraLeft/image_raw", 1, &ImageSaver::imageCallback, this);
        
        ROS_INFO("Starting image saving from index: %d", image_counter);
    }

    void imageCallback(const sensor_msgs::ImageConstPtr& msg) {
        const int SKIP_INTERVAL = 5; // Save 1 image every 5 frames
        
        // Skip frames according to the interval
        if (frame_skip_counter % SKIP_INTERVAL != 0) {
            frame_skip_counter++;
            return;
        }

        // Convert ROS image message to OpenCV format
        cv::Mat opencv_image;
        try {
            opencv_image = cv_bridge::toCvShare(msg, "bgr8")->image;
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("Could not convert from '%s' to 'bgr8'.", msg->encoding.c_str());
            frame_skip_counter++;
            return;
        }

        // Generate filename with timestamp to further reduce duplicates
        std::stringstream filename_stream;
        filename_stream << "/home/dingyi/IntroTOROS/intro2ros_25_group20/src/perception/save_images/images/image_" 
                       << image_counter << "_" << ros::Time::now().toNSec() << ".jpg";
        
        std::string full_filename = filename_stream.str();
        
        // Save the image
        if (cv::imwrite(full_filename, opencv_image)) {
            ROS_INFO("Successfully saved: %s", full_filename.c_str());
            image_counter++;
        } else {
            ROS_ERROR("Failed to save: %s", full_filename.c_str());
        }
        
        frame_skip_counter++;
    }

private:
    ros::NodeHandle node_handle;
    image_transport::Subscriber image_subscriber;
    int image_counter;
    int frame_skip_counter;
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "image_saver_node");
    ImageSaver image_saver_instance;
    ros::spin();
    return 0;
}
