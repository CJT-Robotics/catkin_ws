#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_srvs/Trigger.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/ply_io.h>
#include <pcl_ros/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <iostream>
#include <string>
#include <ctime>

class CJTMapper {
private:
    ros::NodeHandle nh;
    ros::NodeHandle pnh;
    ros::Subscriber sub;
    ros::Publisher pub;
    ros::ServiceServer save_srv;
    
    pcl::PointCloud<pcl::PointXYZI> global_map;
    std::string final_path;
    double offset_front;

    void replaceAll(std::string& str, const std::string& from, const std::string& to) {
        size_t start_pos = 0;
        while((start_pos = str.find(from, start_pos)) != std::string::npos) {
            str.replace(start_pos, from.length(), to);
            start_pos += to.length();
        }
    }

    std::string getTimestamp() {
        time_t now = time(0);
        struct tm tstruct;
        char buf[80];
        tstruct = *localtime(&now);
        strftime(buf, sizeof(buf), "%Y-%m-%d_%H-%M-%S", &tstruct);
        return buf;
    }

public:
    CJTMapper() : pnh("~") {
        std::string team_name, mission, year, pattern, log_dir;
        pnh.param<std::string>("team_name", team_name, "CJT-Robotics");
        pnh.param<std::string>("mission", mission, "Mission1");
        pnh.param<std::string>("year", year, "2026");
        pnh.param<std::string>("log_dir", log_dir, "/home/markus/maps/");
        pnh.param<std::string>("filename_pattern", pattern, "RoboCup[year]-[teamname]-[mission]-[timestamp]");
        pnh.param<double>("robot_front_offset", offset_front, 0.3);

        std::string filename = pattern;
        replaceAll(filename, "[year]", year);
        replaceAll(filename, "[teamname]", team_name);
        replaceAll(filename, "[mission]", mission);
        replaceAll(filename, "[timestamp]", getTimestamp());

        final_path = log_dir + filename + ".ply";

        sub = nh.subscribe("/cloud_registered", 10, &CJTMapper::callback, this);
        pub = nh.advertise<sensor_msgs::PointCloud2>("/cjt/cjt_global_map", 1);
        
        save_srv = pnh.advertiseService("save_map", &CJTMapper::saveCallback, this);
    }

    void callback(const sensor_msgs::PointCloud2ConstPtr& msg) {
        pcl::PointCloud<pcl::PointXYZI>::Ptr current_scan(new pcl::PointCloud<pcl::PointXYZI>);
        pcl::fromROSMsg(*msg, *current_scan);

        pcl::VoxelGrid<pcl::PointXYZI> sor;
        sor.setInputCloud(current_scan);
        sor.setLeafSize(0.05f, 0.05f, 0.05f);
        pcl::PointCloud<pcl::PointXYZI> filtered_scan;
        sor.filter(filtered_scan);

        global_map += filtered_scan;

        static int global_count = 0;
        if (global_count++ % 100 == 0) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr temp_ptr(new pcl::PointCloud<pcl::PointXYZI>(global_map));
            sor.setInputCloud(temp_ptr);
            sor.filter(global_map);
        }

        static int pub_count = 0;
        if (pub_count++ % 20 == 0) {
            sensor_msgs::PointCloud2 out_msg;
            pcl::toROSMsg(global_map, out_msg);
            out_msg.header.frame_id = msg->header.frame_id;
            pub.publish(out_msg);
        }
    }

    bool saveCallback(std_srvs::Trigger::Request &req, std_srvs::Trigger::Response &res) {
        save();
        res.success = true;
        res.message = "Karte erfolgreich unter " + final_path + " gespeichert.";
        return true;
    }

    void save() {
        if (global_map.empty()) {
            ROS_WARN("Map leer");
            return;
        }

        Eigen::Affine3f transform = Eigen::Affine3f::Identity();
        transform.translation() << -offset_front, 0.0, 0.0; 
        
        pcl::PointCloud<pcl::PointXYZI> final_cloud;
        pcl::transformPointCloud(global_map, final_cloud, transform);

        pcl::io::savePLYFileASCII(final_path, final_cloud);
        ROS_INFO("MAP MANUELL GESPEICHERT: %s", final_path.c_str());
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "cjt_mapper_node");
    CJTMapper mapper;
    ros::spin();
    mapper.save();
    return 0;
}