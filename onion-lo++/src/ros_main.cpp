#include "ros_main.hpp"       
double total_duration_ms =  0;
void Onion_LO::livox_handler(const livox_ros_driver::CustomMsg::ConstPtr& livox_msg_in) {
    PointCloudXYZIT::Ptr pcl_data(new PointCloudXYZIT);
    
    double base_time_ns = livox_msg_in->header.stamp.toNSec();
    save_timestamp = base_time_ns * 1e-9;
    
    float pre_time = 0.0f;
    cout << "point_num --- " << livox_msg_in->point_num << endl;
    float point_time = 100.0f / livox_msg_in->point_num;
    
    for (unsigned int i = 0; i < livox_msg_in->point_num; ++i) {
        PointXYZIT pt;
        pt.x = livox_msg_in->points[i].x;
        pt.y = livox_msg_in->points[i].y;
        pt.z = livox_msg_in->points[i].z;
        pt.intensity = livox_msg_in->points[i].reflectivity;

        double offset_ns = static_cast<double>(livox_msg_in->points[i].offset_time);
        double time_s = offset_ns * 1e-9;
        
        if (i == 0) {
            time_s = fabs(time_s) < 1.0 ? time_s : 0.0;
        } else {
            if (fabs(time_s - pre_time) >= 1.0) {
                time_s = pre_time + point_time * 1e-3;
            }
        }
        pre_time = time_s;

        pt.time = (base_time_ns * 1e-9) + time_s;

        pcl_data->push_back(pt);
    }

    sensor_msgs::PointCloud2 T_pointcloud;
    pcl::toROSMsg(*pcl_data, T_pointcloud);
    T_pointcloud.header = livox_msg_in->header;
    PointCloudCallback(boost::make_shared<sensor_msgs::PointCloud2>(T_pointcloud));
}


void Onion_LO::PointCloudCallback(const sensor_msgs::PointCloud2::ConstPtr &msg){
	LiDAR_odom(msg);
}

void Onion_LO::LiDAR_odom(const sensor_msgs::PointCloud2::ConstPtr& lidar_msg) {
	cout<<"----------------Onion LO----------------"<<endl;
	auto t1 = std::chrono::high_resolution_clock::now();
	PointCloudXYZRGB::Ptr cloud_xyzi(new PointCloudXYZRGB);
	Vector3dVector cloud_xyz;
	auto curr_scan = Msg2Scan(*lidar_msg);
	trajLOdometry->Start(curr_scan);
	auto deskew_scan = trajLOdometry->deskew_points;
	trajLOdometry->deskew_points.clear();
	Sophus::SE3d new_pose = trajLOdometry->current_pose;
	cloud_xyzi = convertToPCL(deskew_scan, cloud_xyz);
	poses_vector.push_back(new_pose);
	auto t2 = std::chrono::high_resolution_clock::now();
	double duration_ms = std::chrono::duration<double, std::milli>(t2 - t1).count();
	total_duration_ms += duration_ms;
	ROS_INFO("\033[33mAVG_Processing time: %.3f ms\033[0m", total_duration_ms/scan_num);
	if (pcd_save_en){
		SAVE_MAP.XYZ_AddPoints(cloud_xyz);
		Vector3dVector new_points;
		new_points = SAVE_MAP.Pointcloud();
		pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZ>);
		filtered_cloud->reserve(new_points.size());
		for (const auto& pt : new_points) {
		    filtered_cloud->push_back(pcl::PointXYZ(pt[0], pt[1], pt[2]));
		}
		*complete_map += *filtered_cloud;
		if (scan_num%1== 0){
			octomap::OcTree tree(0.2);
			for (const auto& p : complete_map->points)
				tree.updateNode( octomap::point3d(p.x, p.y, p.z), true );
			tree.updateInnerOccupancy();
			octomap_msgs::Octomap octo_msg;
			octomap_msgs::binaryMapToMsg(tree, octo_msg);
			octo_msg.header = path_msg_.header;
			octomap_pub_.publish(octo_msg);
			complete_map->clear();
		}
	}

	//---------------------------PUB-------------------------------------------------------
	
    const Eigen::Vector3d t_current = new_pose.translation();
    const Eigen::Quaterniond q_current = new_pose.unit_quaternion();
    geometry_msgs::TransformStamped transform_msg;
    transform_msg.header.stamp = ros::Time::now();
    transform_msg.header.frame_id = odom_frame_;
    transform_msg.child_frame_id = child_frame_;
    transform_msg.transform.rotation.x = q_current.x();
    transform_msg.transform.rotation.y = q_current.y();
    transform_msg.transform.rotation.z = q_current.z();
    transform_msg.transform.rotation.w = q_current.w();
    transform_msg.transform.translation.x = t_current.x();
    transform_msg.transform.translation.y = t_current.y();
    transform_msg.transform.translation.z = t_current.z();
    tf_broadcaster_.sendTransform(transform_msg);
    nav_msgs::Odometry odom_msg;
    odom_msg.header.stamp = ros::Time::now();                                                                    
    odom_msg.header.frame_id = odom_frame_;
    odom_msg.child_frame_id = child_frame_;
    odom_msg.pose.pose.orientation.x = q_current.x();
    odom_msg.pose.pose.orientation.y = q_current.y();
    odom_msg.pose.pose.orientation.z = q_current.z();
    odom_msg.pose.pose.orientation.w = q_current.w();
    odom_msg.pose.pose.position.x = t_current.x();
    odom_msg.pose.pose.position.y = t_current.y();
    odom_msg.pose.pose.position.z = t_current.z();
    if (scan_num%1==0){
		geometry_msgs::PoseStamped pose_msg;
		pose_msg.pose = odom_msg.pose.pose;
		pose_msg.header = odom_msg.header;
		path_msg_.poses.push_back(pose_msg);
		traj_publisher_.publish(path_msg_);
	}

	if (Save_path){
    	std::ofstream foutC(ROOT_DIR+string("results/Onion.txt"), std::ios::app);
		foutC.setf(std::ios::fixed, std::ios::floatfield);
		foutC << save_timestamp << " "
		      << odom_msg.pose.pose.position.x << " "
		      << odom_msg.pose.pose.position.y << " "
		      << odom_msg.pose.pose.position.z << " "
		      << odom_msg.pose.pose.orientation.x << " "
		      << odom_msg.pose.pose.orientation.y << " "
		      << odom_msg.pose.pose.orientation.z << " "
		      << odom_msg.pose.pose.orientation.w << std::endl;
		foutC.close();
    }
	
	sensor_msgs::PointCloud2 map_msg;
	pcl::toROSMsg(*cloud_xyzi, map_msg);	
	map_msg.header.stamp = ros::Time::now();
	map_msg.header.frame_id = odom_frame_;
	local_map_publisher_.publish(map_msg);
	

	sensor_msgs::PointCloud2 key_pointcloud;
	pcl::toROSMsg(*cloud_xyzi, key_pointcloud);
	key_pointcloud.header.stamp = ros::Time::now();
	key_pointcloud.header.frame_id = odom_frame_;
	frame_publisher_.publish(key_pointcloud);
	scan_num++;
}

traj::Scan::Ptr Onion_LO::Msg2Scan(const sensor_msgs::PointCloud2& msg) {
    traj::Scan::Ptr scan(new traj::Scan);
    scan->timestamp = msg.header.stamp.toNSec();
    int num = msg.height * msg.width;
    scan->size = num;
    scan->points.resize(num);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
    sensor_msgs::PointCloud2ConstIterator<double> iter_time(msg, "time");
    bool has_intensity = false;
    for (const auto &field : msg.fields) {
        if (field.name == "intensity") {
            has_intensity = true;
            break;
        }
    }

    std::unique_ptr<sensor_msgs::PointCloud2ConstIterator<float>> iter_intensity;
    if (has_intensity) {
        iter_intensity.reset(new sensor_msgs::PointCloud2ConstIterator<float>(msg, "intensity"));
    }

    for (int i = 0; i < num; ++i, ++iter_x, ++iter_y, ++iter_z, ++iter_time) {
        traj::PointXYZIT& pt = scan->points[i];
        pt.x = *iter_x;
        pt.y = *iter_y;
        pt.z = *iter_z;
        pt.ts = *iter_time;
        if (config_.type == "KITTI")
        	pt.ts = (scan->timestamp+*iter_time*1e08)*1e-9;
        if (has_intensity) {
            pt.intensity = **iter_intensity;
            ++(*iter_intensity);
        } else {
            pt.intensity = 0.0f;
        }
    }
    return scan;
}

PointCloudXYZRGB::Ptr Onion_LO::convertToPCL(const std::vector<traj::PointXYZI>& input,
                                             Vector3dVector& cloud2) {
    PointCloudXYZRGB::Ptr cloud(new PointCloudXYZRGB);
    cloud->points.reserve(input.size());

    cloud2.clear();
    cloud2.reserve(input.size());

    for (const auto& pt : input) {
        pcl::PointXYZRGB pcl_pt;
        pcl_pt.x = pt.x;
        pcl_pt.y = pt.y;
        pcl_pt.z = pt.z;

        int label = static_cast<int>(std::lround(pt.intensity));
        switch (label) {
            case 0: // 绿色
                pcl_pt.r = static_cast<uint8_t>(0);
                pcl_pt.g = static_cast<uint8_t>(100);
                pcl_pt.b = static_cast<uint8_t>(130);
                break;
            case 1: // 黄
                pcl_pt.r = static_cast<uint8_t>(255);
                pcl_pt.g = static_cast<uint8_t>(255);
                pcl_pt.b = static_cast<uint8_t>(0);
                break;
            default:
                pcl_pt.r = static_cast<uint8_t>(255);
                pcl_pt.g = static_cast<uint8_t>(0);
                pcl_pt.b = static_cast<uint8_t>(0);
                break;
        }

        cloud->points.emplace_back(pcl_pt);
        cloud2.emplace_back(pt.x, pt.y, pt.z);
    }
    cloud->width    = static_cast<uint32_t>(cloud->points.size());
    cloud->height   = 1;
    cloud->is_dense = false;
    return cloud;
}


int main(int argc, char **argv) {
    ros::init(argc, argv, "Onion_LO_main");
    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");
    Onion_LO* Onion_LO_instance = new Onion_LO(nh, nh_private);	
    ros::Rate rate(1000);
    ros::spin();
}
