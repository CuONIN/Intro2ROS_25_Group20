#include <ros/ros.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/octomap.h>
#include <std_srvs/Trigger.h>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>
#include <cstdlib>
#ifndef REPO_ROOT
#define REPO_ROOT "."
#endif

class OctomapPLYExporter {
private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber octomap_sub_;
    ros::ServiceServer export_service_;
    
    std::string output_dir_;
    std::string file_prefix_;
    bool auto_export_;
    double min_occupancy_;
    
    octomap::OcTree* current_octree_;
    
public:
    OctomapPLYExporter() : pnh_("~"), current_octree_(nullptr) {
        // Load parameters 
        std::string target_dir = std::string(REPO_ROOT) + "/docs/octomap_exports";
        pnh_.param("output_dir", output_dir_, target_dir);
        pnh_.param("file_prefix", file_prefix_, std::string("octomap"));
        pnh_.param("auto_export", auto_export_, false);
        pnh_.param("min_occupancy", min_occupancy_, 0.5);
        
        // Create output directory
        std::string mkdir_cmd = "mkdir -p " + output_dir_;
        system(mkdir_cmd.c_str());
        
        // Setup subscriber and service
        octomap_sub_ = nh_.subscribe("/perception/octomap_binary", 1, &OctomapPLYExporter::octomapCallback, this);
        export_service_ = nh_.advertiseService("export_octomap_ply", &OctomapPLYExporter::exportService, this);
        
        ROS_INFO("OctoMap PLY Exporter initialized");
        ROS_INFO("Output directory: %s", output_dir_.c_str());
        ROS_INFO("Auto export: %s", auto_export_ ? "true" : "false");
        ROS_INFO("Service: export_octomap_ply");
    }
    
    ~OctomapPLYExporter() {
        if (current_octree_) {
            delete current_octree_;
        }
    }
    
    void octomapCallback(const octomap_msgs::Octomap::ConstPtr& msg) {
        // Convert message to OcTree
        if (current_octree_) {
            delete current_octree_;
        }
        
        current_octree_ = dynamic_cast<octomap::OcTree*>(octomap_msgs::msgToMap(*msg));
        
        if (auto_export_) {
            exportPLY();
            exportBT();
        }
    }
    
    bool exportService(std_srvs::Trigger::Request& req, std_srvs::Trigger::Response& res) {
        if (!current_octree_) {
            res.success = false;
            res.message = "No octomap data available";
            return true;
        }
        
        std::string ply_filename = exportPLY();
        std::string bt_filename = exportBT();
        
        if (!ply_filename.empty() && !bt_filename.empty()) {
            res.success = true;
            res.message = "PLY exported to: " + ply_filename + ", BT exported to: " + bt_filename;
        } else if (!ply_filename.empty()) {
            res.success = true;
            res.message = "PLY exported to: " + ply_filename + " (BT export failed)";
        } else if (!bt_filename.empty()) {
            res.success = true;
            res.message = "BT exported to: " + bt_filename + " (PLY export failed)";
        } else {
            res.success = false;
            res.message = "Both PLY and BT exports failed";
        }
        
        return true;
    }
    
    std::string exportPLY() {
        if (!current_octree_) {
            ROS_WARN("No octomap data to export");
            return "";
        }
        
        try {
            // Generate filename with timestamp
            auto now = std::chrono::system_clock::now();
            auto time_t = std::chrono::system_clock::to_time_t(now);
            std::stringstream ss;
            ss << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
            std::string filename = output_dir_ + "/" + file_prefix_ + "_" + ss.str() + ".ply";
            
            // Extract occupied voxels
            std::vector<octomap::point3d> occupied_points;
            std::vector<double> occupancy_values;
            
            for (octomap::OcTree::leaf_iterator it = current_octree_->begin_leafs(),
                 end = current_octree_->end_leafs(); it != end; ++it) {
                
                if (current_octree_->isNodeOccupied(*it)) {
                    double occupancy = it->getOccupancy();
                    if (occupancy >= min_occupancy_) {
                        occupied_points.push_back(it.getCoordinate());
                        occupancy_values.push_back(occupancy);
                    }
                }
            }
            
            if (occupied_points.empty()) {
                ROS_WARN("No occupied voxels found in octomap");
                return "";
            }
            
            // Write PLY file
            writePLY(occupied_points, occupancy_values, filename);
            
            ROS_INFO("Exported %zu points to %s", occupied_points.size(), filename.c_str());
            return filename;
            
        } catch (const std::exception& e) {
            ROS_ERROR("Export failed: %s", e.what());
            return "";
        }
    }
    
    std::string exportBT() {
        if (!current_octree_) {
            ROS_WARN("No octomap data to export");
            return "";
        }
        
        try {
            // Generate filename with timestamp
            auto now = std::chrono::system_clock::now();
            auto time_t = std::chrono::system_clock::to_time_t(now);
            std::stringstream ss;
            ss << std::put_time(std::localtime(&time_t), "%Y%m%d_%H%M%S");
            std::string filename = output_dir_ + "/" + file_prefix_ + "_" + ss.str() + ".bt";
            
            // Write BT file (binary octomap format)
            if (current_octree_->writeBinary(filename)) {
                ROS_INFO("Exported octomap to BT file: %s", filename.c_str());
                return filename;
            } else {
                ROS_ERROR("Failed to write BT file: %s", filename.c_str());
                return "";
            }
            
        } catch (const std::exception& e) {
            ROS_ERROR("BT export failed: %s", e.what());
            return "";
        }
    }
    
    void writePLY(const std::vector<octomap::point3d>& points, 
                  const std::vector<double>& occupancy_values,
                  const std::string& filename) {
        std::ofstream file(filename);
        
        if (!file.is_open()) {
            throw std::runtime_error("Could not open file: " + filename);
        }
        
        // Write PLY header
        file << "ply\n";
        file << "format ascii 1.0\n";
        file << "element vertex " << points.size() << "\n";
        file << "property float x\n";
        file << "property float y\n";
        file << "property float z\n";
        file << "property uchar red\n";
        file << "property uchar green\n";
        file << "property uchar blue\n";
        file << "property float occupancy\n";
        file << "end_header\n";
        
        // Write points
        for (size_t i = 0; i < points.size(); ++i) {
            const octomap::point3d& point = points[i];
            double occ = occupancy_values[i];
            
            // Color based on occupancy (red = high occupancy, blue = low occupancy)
            int red = static_cast<int>(255 * occ);
            int green = static_cast<int>(255 * (1.0 - occ));
            int blue = 100;
            
            file << point.x() << " " << point.y() << " " << point.z() << " "
                 << red << " " << green << " " << blue << " " << occ << "\n";
        }
        
        file.close();
    }
    
    void run() {
        ros::spin();
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "octomap_ply_exporter");
    
    try {
        OctomapPLYExporter exporter;
        exporter.run();
    } catch (const std::exception& e) {
        ROS_ERROR("Error: %s", e.what());
        return 1;
    }
    
    return 0;
}
