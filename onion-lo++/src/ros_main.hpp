#pragma once
#ifndef Onion_LO_H
#define Onion_LO_H

#include <iostream>
#include <fstream>
#include <string>
#include <Eigen/Core>
#include <vector>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <regex>
#include <filesystem>
#include <fstream>
#include <thread>
// ROS
#include "ros/ros.h"
#include "ros/init.h"
#include "ros/node_handle.h"
#include "nav_msgs/Odometry.h"
#include "nav_msgs/Path.h"
#include "sensor_msgs/PointCloud2.h"
#include <sensor_msgs/PointCloud.h>
#include <sensor_msgs/point_cloud_conversion.h>
#include "sensor_msgs/point_cloud2_iterator.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <signal.h>
#include <condition_variable>
#include <memory>

//pcl
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_ros/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/io/ply_io.h>
#include <pcl/filters/random_sample.h>
#include <sophus/se3.hpp>
#include <octomap/octomap.h>
#include <octomap/OcTree.h>
#include <octomap/math/Pose6D.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/octomap.h>
#include <octomap/OcTree.h>
#include <octomap/math/Pose6D.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
//file
#include <livox_ros_driver/CustomMsg.h>
#include <tbb/parallel_for.h>
#include <ros_common_lib.h>
#include <trajlo/common_type.h>
#include "traj_odom.hpp"
#include "Save_Map.hpp"
#include "kitti_helper.hpp"
using namespace std;
using namespace std::chrono;
namespace fs = std::filesystem;
using PointField = sensor_msgs::PointField;
MeasureGroup meas;
//----------------Class---------------------
class Onion_LO {
public:
    /// Ros node stuff
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    ros::Subscriber sub_lidar_;
    ros::Subscriber sub_pointcloud_;
    ros::Publisher odom_publisher_;
    ros::Publisher traj_publisher_;
    ros::Publisher frame_publisher_;
    ros::Publisher kpoints_publisher_;
    ros::Publisher local_map_publisher_;
    ros::Publisher bin_pointcloud_pub_;
    ros::Publisher octomap_pub_;
    nav_msgs::Path path_msg_;
    tf2_ros::TransformBroadcaster tf_broadcaster_;
    double save_timestamp;
    int queue_size_{1000};
	//yaml
	std::string odom_frame_{"odom"};
    std::string child_frame_{"base_link"};
    std::string lidar_type;
	std::string lidar_topic;
	int save_frame_num_beg;
	int save_frame_num_end;
	bool Save_path = false;
	bool pcd_save_en = false;
	int scan_num = 0;
	//PCL
	PointCloudXYZ::Ptr complete_map;
	std::vector< double > T_body_lidar_data, T_body_gt_data, T_vis_lidar_data;
	traj::TrajLOdometry::Ptr trajLOdometry;
	traj::TrajConfig config_;
	std::vector<Sophus::SE3d> poses_vector; 
	Save_VoxelHashMap SAVE_MAP;
	// ------------------------Function declaration------------------------------
   	void processBinFolder(const std::string &folder_path);
   	void KITTI_Callback(const sensor_msgs::PointCloud2::ConstPtr& lidar_msg);
   	void livox_handler(const livox_ros_driver::CustomMsg::ConstPtr& livox_msg_in);
   	void PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr &msg);
	traj::Scan::Ptr Msg2Scan(const sensor_msgs::PointCloud2 &msg);
	void LiDAR_odom(const sensor_msgs::PointCloud2::ConstPtr& lidar_msg);
	PointCloudXYZRGB::Ptr convertToPCL(const std::vector<traj::PointXYZI>& input, Vector3dVector &cloud2);
    Onion_LO(const ros::NodeHandle &nh, const ros::NodeHandle &pnh)
    	: nh_(nh), pnh_(pnh){
		pnh_.getParam("Map/pcd_save_en", pcd_save_en);
		pnh_.getParam("Map/Save_path", Save_path);
		pnh_.getParam("Map/save_frame_num_beg", save_frame_num_beg);
		pnh_.getParam("Map/save_frame_num_end", save_frame_num_end);
		pnh_.getParam("Map/child_frame", child_frame_);
		
		pnh_.getParam("Onion/lidar_topic", lidar_topic);
		pnh_.getParam("Onion/lidar_type", config_.type);
		pnh_.getParam("Onion/exp_key_num", config_.exp_key_num);
		pnh_.getParam("Onion/Resolution_v", config_.Resolution_v);
		pnh_.getParam("Onion/Resolution_h", config_.Resolution_h);
		
		pnh_.getParam("Traj/voxel_size", config_.voxel_size);
		pnh_.getParam("Traj/init_interval", config_.init_interval);
		pnh_.getParam("Traj/seg_interval", config_.seg_interval);
		pnh_.getParam("Traj/seg_num", config_.seg_num);
		pnh_.getParam("Traj/kinematic_constrain", config_.kinematic_constrain);
		pnh_.getParam("Traj/init_pose_weight", config_.init_pose_weight);
		pnh_.getParam("Traj/converge_thresh", config_.converge_thresh);
		pnh_.getParam("Traj/max_iterations", config_.max_iterations);
		pnh_.getParam("Traj/frame_num", config_.frame_num);
		pnh_.getParam("Traj/point_num", config_.point_num);
		pnh_.getParam("Traj/raw_point_num", config_.raw_point_num);
		
		trajLOdometry = traj::TrajLOdometry::Ptr(new traj::TrajLOdometry(config_));
		if (child_frame_ != "base_link") {
			static tf2_ros::StaticTransformBroadcaster br;
		    geometry_msgs::TransformStamped alias_transform_msg;
		    alias_transform_msg.header.stamp = ros::Time::now();
		    alias_transform_msg.transform.translation.x = 0.0;
		    alias_transform_msg.transform.translation.y = 0.0;
		    alias_transform_msg.transform.translation.z = 0.0;
		    alias_transform_msg.transform.rotation.x = 0.0;
		    alias_transform_msg.transform.rotation.y = 0.0;
		    alias_transform_msg.transform.rotation.z = 0.0;
		    alias_transform_msg.transform.rotation.w = 1.0;
		    alias_transform_msg.header.frame_id = child_frame_;
		    alias_transform_msg.child_frame_id = "base_link";
		    br.sendTransform(alias_transform_msg);
    	}
    	complete_map.reset(new PointCloudXYZ());
    	SAVE_MAP.voxel_size_ = 2.0;
		SAVE_MAP.reslt_  = 0.2;
		odom_publisher_ = pnh_.advertise<nav_msgs::Odometry>("odometry", queue_size_);
		frame_publisher_ = pnh_.advertise<sensor_msgs::PointCloud2>("frame", queue_size_);
		kpoints_publisher_ = pnh_.advertise<sensor_msgs::PointCloud2>("keypoints", queue_size_); 
		local_map_publisher_ = pnh_.advertise<sensor_msgs::PointCloud2>("local_map", queue_size_);
		octomap_pub_ = pnh_.advertise<octomap_msgs::Octomap>("octomap_binary", queue_size_);
		bin_pointcloud_pub_ = pnh_.advertise<sensor_msgs::PointCloud2>("kitti_raw", queue_size_); 
		path_msg_.header.frame_id = odom_frame_;
		traj_publisher_ = pnh_.advertise<nav_msgs::Path>("trajectory", queue_size_);

		if (config_.type == "LIVOX") {
			sub_lidar_ = nh_.subscribe( lidar_topic, queue_size_, &Onion_LO::livox_handler, this, ros::TransportHints().tcpNoDelay());
		}
		else {
			sub_lidar_ = nh_.subscribe( lidar_topic, queue_size_, &Onion_LO::PointCloudCallback, this, ros::TransportHints().tcpNoDelay());
		}
		ROS_INFO_STREAM("\033[32mOnion-LO2 ROS1 Odometry Node Initialized\033[0m");
    }
     ~Onion_LO(){};
};
#endif 
