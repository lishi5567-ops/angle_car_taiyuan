#include <string>
#include <vector>
#include <ros/ros.h>
#include "ros/package.h"
#include <stdio.h>
#include <stack>
#include <math.h>
#include <time.h>

#include <sensor_msgs/PointCloud2.h>

#include <pcl/common/common.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/features/normal_3d.h>

#include "DBSCAN_kdtree.h"
#include "DBSCAN_simple.h"

#include <Eigen/Core>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <pcl/console/time.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/approximate_voxel_grid.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree.h>
#include <pcl/search/kdtree.h>
#include <DBSCAN_kdtree.h>

#include <pcl/filters/passthrough.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/filters/conditional_removal.h>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>

#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <sys/times.h>
#include <sys/vtimes.h>
#include <numeric>

#include <geometry_msgs/Pose2D.h>
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <boost/circular_buffer.hpp>
// #include <PilotautoInfos_msgs/PilotautoInfos.h>
// #include <PilotautoInfos_msgs/Endpose.h>
// #include "PilotautoInfos_msgs/Platformdate.h"
#include "angle_msgs/Angle.h"
#include "location_msgs/Location.h"
#include "chassis_msgs/Chassis_Msg.h"
// #include "decision_planning_msgs/DrivingCmd.h"

typedef pcl::PointXYZI PointT;

ros::NodeHandle *nh;
ros::Publisher points_plane_pub, points_selected_pub,
    tractor_parking_pose_arrow_pub, target_center_pose_pub,
    dowel_arrow_marker_pub;

ros::Publisher angle_car_taiyuan_pub;

ros::Subscriber back_lidar_sub;
ros::Subscriber car_angle_msg_sub;
ros::Subscriber location_msgs_sub;
ros::Subscriber chassis_sub;
ros::Subscriber decision_planning_sub;

sensor_msgs::PointCloud2 cloud_view1, cloud_view2;
pcl::PointCloud<PointT>::Ptr selected_cloud;

int corePointMinPts_, minClusterSize_, maxClusterSize_;
float ClusterTolerance_, distanceThreshold_, radiusSearch_;
float manual_limit_, dowel_trans_, selected_cloud_length_limit_;

float angle_offset_{0.0};
float original_angel_offset_{0.0};
float downsample_size_{0.3};
float line_offset_limit_{0.1};
float auto_cali_offset_{0.0};
int auto_cali_flag_ = 0;
int receive_chassis_ = 0;
bool have_trailer_flag = false;
float _angle_msg{0.0};
std::vector<double> angle_car_buffer;
std::vector<bool> have_trailer_buffer;
std::vector<int> neutral_gear_buffer;

double global_distance = 0.0;
int over_limit_number = 0;
float height_limit_ = 0.0;

float vehicle_speed = 3.0;

std::string main_decision_state_;
bool vehicle_park_flag = false;

struct tractor_pose
{
    double tractor_pose_utm_x;
    double tractor_pose_utm_y;
};

std::vector<tractor_pose> tractor_pose_buffer;

struct Line
{
    double A, B, C; // 表示 Ax + By + C = 0
};

// 两点确定一条直线
Line getLineFromPoints(double x1, double y1, double x2, double y2)
{
    Line line;
    line.A = y2 - y1;
    line.B = x1 - x2;
    line.C = x2 * y1 - x1 * y2;
    return line;
}

double pointToLineDistance(double x0, double y0, double A, double B, double C)
{
    return std::abs(A * x0 + B * y0 + C) / std::sqrt(A * A + B * B);
}

// void carAngleCallMsgback(const angle_msgs::AngleConstPtr &angle)
void chassisCallback(const chassis_msgs::Chassis_Msg::ConstPtr &vehicleInfo)
{
    // bool curr_trailer_have = vehicleInfo->trailer_st;
    bool curr_trailer_have = 1;
    have_trailer_buffer.push_back(curr_trailer_have);

    while (have_trailer_buffer.size() >= 100)
    {
        have_trailer_buffer.erase(have_trailer_buffer.begin());
    }

    int have_trailer_num = 0;
    for (int i = 0; i < have_trailer_buffer.size(); i++)
    {
        if (!have_trailer_buffer[i])
        {
            have_trailer_num += 1;
        }
    }

    // 避免由于底盘掉帧导致的主挂夹角复零位。
    if (have_trailer_num >= 50)
    {
        have_trailer_flag = false;
    }
    else
    {
        have_trailer_flag = true;
    }

    int gear_status = vehicleInfo->current_gear;
    neutral_gear_buffer.push_back(gear_status);

    while (neutral_gear_buffer.size() >= 100)
    {
        neutral_gear_buffer.erase(neutral_gear_buffer.begin());
    }

    int neutral_gear_num = 0;
    for (int i = 0; i < neutral_gear_buffer.size(); i++)
    {
        if (neutral_gear_buffer[i] == 0)
        {
            neutral_gear_num += 1;
        }
    }

    if (neutral_gear_num >= 50)
    {
        vehicle_park_flag = true;
    }
    else
    {
        vehicle_park_flag = false;
    }
}

// void planningDecisionCallback(const decision_planning_msgs::DrivingCmdConstPtr & planning)
// {
//     if(planning->main_decision_state == "Reach_The_End_Parking")
//     {
//         vehicle_park_flag = true;
//     }
//     else
//     {
//         vehicle_park_flag = false;
//     }
// }

void locationMsgsCallback(const location_msgs::LocationConstPtr &location)
{
    vehicle_speed = std::sqrt(location->east_velocity * location->east_velocity +
                              location->north_velocity * location->north_velocity);

    // 按照主挂夹角和车头位置航向，当前的测量值当做实际的偏差值，angle_offset_ 。
    // 偏差值初始化为0，设置自动标定开关。
    double x_off = 639098;
    double y_off = 4173818;

    if (auto_cali_flag_ && have_trailer_flag)
    {
        // angle_offset_ = 0.0;
        // 车头定位走了足够的一段直线，并且主挂夹角小于一定的阈值,则将当前测量得到的值的取相反数作为偏差值；
        // 确定一个容器，存储车头位置信息，当容器中的第一个点和最后一个点距离大于140米之后
        // 将第一个点和最后一个点连成直线，判断容器中的所有点距离这个直线的距离，当其中所有的点距离直线的距离小于offset值时
        // 满足自动标定条件，
        // 存储最近的100个主挂夹角值，取前30个计算其均值作为偏差值，避免将弯道前的主挂夹角计算进去

        tractor_pose pose;
        pose.tractor_pose_utm_x = location->tractor_pose_x - x_off;
        pose.tractor_pose_utm_y = location->tractor_pose_y - y_off;
        tractor_pose_buffer.push_back(pose);
        if (tractor_pose_buffer.size() > 18000)
        {
            tractor_pose_buffer.erase(tractor_pose_buffer.begin());
        }

        while (true)
        {
            tractor_pose first_pose = tractor_pose_buffer[0];
            tractor_pose last_pose = tractor_pose_buffer[tractor_pose_buffer.size() - 1];

            double distance = std::sqrt((first_pose.tractor_pose_utm_x - last_pose.tractor_pose_utm_x) * (first_pose.tractor_pose_utm_x - last_pose.tractor_pose_utm_x) + (first_pose.tractor_pose_utm_y - last_pose.tractor_pose_utm_y) * (first_pose.tractor_pose_utm_y - last_pose.tractor_pose_utm_y));

            if (distance > 102.0)
            {
                tractor_pose_buffer.erase(tractor_pose_buffer.begin());
            }
            else
            {
                break;
            }
        }

        tractor_pose first_pose = tractor_pose_buffer[0];
        tractor_pose last_pose = tractor_pose_buffer[tractor_pose_buffer.size() - 1];

        double distance = std::sqrt((first_pose.tractor_pose_utm_x - last_pose.tractor_pose_utm_x) * (first_pose.tractor_pose_utm_x - last_pose.tractor_pose_utm_x) + (first_pose.tractor_pose_utm_y - last_pose.tractor_pose_utm_y) * (first_pose.tractor_pose_utm_y - last_pose.tractor_pose_utm_y));

        global_distance = distance;
        if (distance > 100.0)
        {
            // 计算直线方程
            Line line_function = getLineFromPoints(first_pose.tractor_pose_utm_x, first_pose.tractor_pose_utm_y, last_pose.tractor_pose_utm_x, last_pose.tractor_pose_utm_y);
            double A = line_function.A;
            double B = line_function.B;
            double C = line_function.C;

            // 遍历所有轨迹点是否在一条直线上
            int num = 0;
            bool is_update_angle_car = true;
            for (std::vector<tractor_pose>::iterator it = tractor_pose_buffer.begin(); it != tractor_pose_buffer.end(); ++it)
            {
                double x = it->tractor_pose_utm_x;
                double y = it->tractor_pose_utm_y;
                if (pointToLineDistance(x, y, A, B, C) > line_offset_limit_)
                {
                    is_update_angle_car = false;
                    num += 1;
                }
            }
            over_limit_number = num;

            // 取前50个主挂夹角值计算均值
            if (is_update_angle_car && angle_car_buffer.size() >= 100)
            {
                double update_angle_car_value = 0.0;
                for (int i = 0; i < 50; i++)
                {
                    update_angle_car_value += angle_car_buffer[i];
                }
                update_angle_car_value /= 50.0;

                if (std::abs(update_angle_car_value) < 2.0)
                {
                    angle_offset_ = -1.0 * update_angle_car_value + auto_cali_offset_;
                }
            }
        }
    }
    else
    { //新接挂的零位自动复位为默认值；
        angle_offset_ = original_angel_offset_;
    }
}

void getParams()
{
    ros::param::param<float>("~angleCarTaiyuan/angle_offset", angle_offset_, 0.0);
    ros::param::param<float>("~angleCarTaiyuan/downsample_size", downsample_size_, 0.1);
    ros::param::param<float>("~angleCarTaiyuan/line_offset_limit", line_offset_limit_, 0.1);
    ros::param::param<float>("~angleCarTaiyuan/auto_cali_offset", auto_cali_offset_, 0.0);
    ros::param::param<int>("~angleCarTaiyuan/auto_cali_flag", auto_cali_flag_, 0);
    ros::param::param<int>("~angleCarTaiyuan/receive_chassis", receive_chassis_, 0);

    ros::param::param<int>("~angleCarTaiyuan/cluster/setCorePointMinPts", corePointMinPts_, 15);
    ros::param::param<float>("~angleCarTaiyuan/cluster/setClusterTolerance", ClusterTolerance_, 0.3);
    ros::param::param<int>("~angleCarTaiyuan/cluster/setMinClusterSize", minClusterSize_, 15);
    ros::param::param<int>("~angleCarTaiyuan/cluster/setMaxClusterSize", maxClusterSize_, 10000);
    ros::param::param<float>("~angleCarTaiyuan/cluster/height_limit", height_limit_, 10000);

    ros::param::param<float>("~angleCarTaiyuan/extract_plane/setDistanceThreshold", distanceThreshold_, 0.08);

    ros::param::param<float>("~angleCarTaiyuan/compute_normals/setRadiusSearch", radiusSearch_, 0.5);

    ros::param::param<float>("~angleCarTaiyuan/distance_params/manual_limit", manual_limit_, 1.5);
    ros::param::param<float>("~angleCarTaiyuan/distance_params/dowel_trans", dowel_trans_, -1.63);
    ros::param::param<float>("~angleCarTaiyuan/distance_params/selected_cloud_length_limit", selected_cloud_length_limit_, 3.5);

    original_angel_offset_ = angle_offset_;
}

void centerPoseMarkerPub(Eigen::Vector4f center_pose, float heading_)
{
    visualization_msgs::Marker marker;
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.header.frame_id = "sq";
    marker.ns = "final_position";
    marker.pose.orientation.w = 1.0;
    marker.action = visualization_msgs::Marker::ADD;
    marker.lifetime = ros::Duration();
    marker.scale.x = 0.5;
    marker.scale.y = 0.5;
    marker.scale.z = 0.5;
    marker.color.b = 0;
    marker.color.g = 255;
    marker.color.r = 0;
    marker.color.a = 1;
    geometry_msgs::Pose pose;
    pose.position.x = center_pose(0);
    pose.position.y = center_pose(1);
    pose.position.z = center_pose(2);
    pose.orientation.w = 1.0;
    pose.orientation.x = 0.0;
    pose.orientation.y = 0.0;
    pose.orientation.z = 0.0;
    marker.pose = pose;
    target_center_pose_pub.publish(marker);

    if (heading_ == 0.0)
        return;
    heading_ = heading_ / 180.0 * M_PI;
    Eigen::Quaternionf q;
    q = Eigen::AngleAxisf(heading_, Eigen::Vector3f::UnitZ()) * Eigen::AngleAxisf(0.0, Eigen::Vector3f::UnitY()) * Eigen::AngleAxisf(0.0, Eigen::Vector3f::UnitX());
    q.normalized();

    visualization_msgs::Marker arrow_marker;
    arrow_marker.header.frame_id = "sq"; // 选择RViz中的坐标系
    arrow_marker.header.stamp = ros::Time::now();
    arrow_marker.ns = "arrow2";
    arrow_marker.id = 1;
    arrow_marker.type = visualization_msgs::Marker::ARROW; // 指定标记类型为箭头
    arrow_marker.action = visualization_msgs::Marker::ADD;
    arrow_marker.pose.position.x = center_pose(0);
    arrow_marker.pose.position.y = center_pose(1);
    arrow_marker.pose.position.z = center_pose(2);
    arrow_marker.pose.orientation.x = q.x();
    arrow_marker.pose.orientation.y = q.y();
    arrow_marker.pose.orientation.z = q.z();
    arrow_marker.pose.orientation.w = q.w();
    // arrow size
    arrow_marker.scale.x = 5.0; // 箭头的杆长度
    arrow_marker.scale.y = 0.5; // 箭头的宽度
    arrow_marker.scale.z = 0.6; // 箭头的高度
    // arrow colour
    arrow_marker.color.r = 1.0f;
    arrow_marker.color.g = 0.0f;
    arrow_marker.color.b = 0.0f;
    arrow_marker.color.a = 1.0;
    tractor_parking_pose_arrow_pub.publish(arrow_marker);
}

float Normal2heading(Eigen::Vector4f normal)
{
    float heading = atan2(normal[1], normal[0]) * 180 / M_PI;

    // heading  = -90.0 - heading;
    return heading;
}

int nearest_point_index(pcl::PointCloud<PointT>::Ptr cloud, Eigen::Vector4f center)
{
    int nearest_index = -1;
    float min_distance = std::numeric_limits<float>::max();

    for (size_t i = 0; i < cloud->size(); ++i)
    {
        float distance = (cloud->points[i].getVector3fMap() - center.head<3>()).squaredNorm();
        if (distance < min_distance)
        {
            min_distance = distance;
            nearest_index = static_cast<int>(i);
        }
    }
    return nearest_index;
}

void extractPlane(pcl::PointCloud<PointT>::Ptr cloud, pcl::PointCloud<PointT>::Ptr plane)
{
    pcl::SACSegmentation<PointT> seg;
    pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
    pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
    seg.setModelType(pcl::SACMODEL_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(1000);
    seg.setDistanceThreshold(distanceThreshold_);
    seg.setInputCloud(cloud);

    seg.segment(*inliers, *coefficients);

    if (inliers->indices.size() == 0)
    {
        std::cout << "No plane found." << std::endl;
        return;
    }

    pcl::ExtractIndices<PointT> extract;
    extract.setInputCloud(cloud);
    extract.setIndices(inliers);
    extract.setNegative(false); // false表示提取平面点
    extract.filter(*plane);
}

Eigen::Vector4f computePointCloudNormals(pcl::PointCloud<PointT>::Ptr cloud, int index)
{
    pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);
    pcl::NormalEstimation<PointT, pcl::Normal> ne;
    ne.setInputCloud(cloud);
    ne.setViewPoint(-5.0, 0.0, 0.0); // set view_point
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>());
    ne.setSearchMethod(tree);
    // ne.setKSearch(50);
    ne.setRadiusSearch(radiusSearch_);
    ne.compute(*normals);
    Eigen::Vector4f normal(normals->at(index).normal_x, normals->at(index).normal_y, normals->at(index).normal_z, normals->at(index).curvature);
    return normal;
}

// for computing selected plane centre
void octreeSampling(pcl::PointCloud<PointT>::Ptr cloudIn, pcl::PointCloud<PointT>::Ptr cloudOut, float resolution)
{
    pcl::octree::OctreePointCloud<PointT> octree(resolution);
    octree.setInputCloud(cloudIn);
    octree.addPointsFromInputCloud();
    std::vector<PointT, Eigen::aligned_allocator<PointT>> voxel_centers;
    octree.getOccupiedVoxelCenters(voxel_centers);
    for (const auto &point : voxel_centers)
    {
        cloudOut->points.push_back(point);
    }
    cloudOut->width = cloudOut->points.size();
    cloudOut->height = 1;
    cloudOut->is_dense = true;
}

// calculate the dowel position of the trailer
void centerPose2DowelPose(Eigen::Vector4f trailerFrontCentroid, Eigen::Vector4f pointCloudNormals)
{
    trailerFrontCentroid(2) = trailerFrontCentroid(2) - 0.1; //
    // double translationDistance = dowel_trans_;
    double translationDistance = 0.0;
    Eigen::Vector4f dowelPose = trailerFrontCentroid + translationDistance * pointCloudNormals;
    double Dowel_heading = Normal2heading(pointCloudNormals);
    // double Dowel_heading = 90-Normal2heading(pointCloudNormals);
    geometry_msgs::Quaternion q_dowel_ = tf::createQuaternionMsgFromYaw(Dowel_heading * (M_PI / 180));
    Eigen::Quaternionf q_dowel;
    q_dowel.x() = q_dowel_.x;
    q_dowel.y() = q_dowel_.y;
    q_dowel.z() = q_dowel_.z;
    q_dowel.w() = q_dowel_.w;
    q_dowel.normalized();

    // publish tractor dowel pose arrow
    visualization_msgs::Marker dowel_arrow_marker;
    dowel_arrow_marker.header.frame_id = "sq";
    dowel_arrow_marker.header.stamp = ros::Time::now();
    dowel_arrow_marker.ns = "arrow";
    dowel_arrow_marker.id = 0;
    dowel_arrow_marker.type = visualization_msgs::Marker::ARROW;
    dowel_arrow_marker.action = visualization_msgs::Marker::ADD;
    // arrow position
    dowel_arrow_marker.pose.position.x = dowelPose(0);
    dowel_arrow_marker.pose.position.y = dowelPose(1);
    dowel_arrow_marker.pose.position.z = dowelPose(2);
    dowel_arrow_marker.pose.orientation.x = q_dowel.x();
    dowel_arrow_marker.pose.orientation.y = q_dowel.y();
    dowel_arrow_marker.pose.orientation.z = q_dowel.z();
    dowel_arrow_marker.pose.orientation.w = q_dowel.w();
    // arrow size
    dowel_arrow_marker.scale.x = 5.0; // 箭头的杆长度
    dowel_arrow_marker.scale.y = 0.1; // 箭头的宽度
    dowel_arrow_marker.scale.z = 0.1; // 箭头的高度
    // arrow colour
    dowel_arrow_marker.color.r = 144.0f;
    dowel_arrow_marker.color.g = 0.0f;
    dowel_arrow_marker.color.b = 33.0f;
    dowel_arrow_marker.color.a = 1.0;
    dowel_arrow_marker_pub.publish(dowel_arrow_marker);
}

void callback(const sensor_msgs::PointCloud2ConstPtr &points_msg)
{
    double then = ros::Time::now().toSec();

    double time0 = omp_get_wtime();
    std::cout.precision(9);

    // step 1: pre process
    pcl::PointCloud<PointT>::Ptr cloud_raw(new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr cloud_processed(new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr cloud_processed2(new pcl::PointCloud<PointT>);

    pcl::fromROSMsg(*points_msg, *cloud_raw);

    std::vector<int> raw;
    pcl::removeNaNFromPointCloud(*cloud_raw, *cloud_raw, raw);
    // must do this filter, otherwise cause kdtree issues! (why?)
    pcl::ApproximateVoxelGrid<PointT> voxel_grid_filter; // ApproximateVoxelGrid VoxelGrid
    voxel_grid_filter.setLeafSize(downsample_size_, downsample_size_, downsample_size_);
    voxel_grid_filter.setInputCloud(cloud_raw);
    voxel_grid_filter.filter(*cloud_raw);

    // step 3: cluster
    pcl::search::KdTree<PointT>::Ptr tree(new pcl::search::KdTree<PointT>);
    tree->setInputCloud(cloud_raw);
    std::vector<pcl::PointIndices> cluster_indices;
    DBSCANKdtreeCluster<PointT> ec;
    ec.setCorePointMinPts(corePointMinPts_);
    ec.setClusterTolerance(ClusterTolerance_);
    ec.setMinClusterSize(minClusterSize_);
    ec.setMaxClusterSize(maxClusterSize_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(cloud_raw);
    ec.extract(cluster_indices);

    std::vector<pcl::PointCloud<PointT>> clusters;
    for (std::vector<pcl::PointIndices>::const_iterator it = cluster_indices.begin(); it != cluster_indices.end(); it++)
    {
        pcl::PointCloud<PointT> tmp_cloud;

        for (std::vector<int>::const_iterator pit = it->indices.begin(); pit != it->indices.end(); ++pit)
        {
            PointT tmp;
            tmp.x = cloud_raw->points[*pit].x;
            tmp.y = cloud_raw->points[*pit].y;
            tmp.z = cloud_raw->points[*pit].z;
            tmp.intensity = cloud_raw->points[*pit].intensity;

            if (tmp.z < height_limit_)
            {
                continue;
            }
            tmp_cloud.push_back(tmp);
        }
        clusters.push_back(tmp_cloud);
    }

    // step 4: extract the plane of cluster point-cloud, and compute the plane normal
    pcl::PointCloud<PointT>::Ptr cloud_extracted(new pcl::PointCloud<PointT>);
    pcl::PointCloud<PointT>::Ptr tmp_selected_cloud(new pcl::PointCloud<PointT>);
    double minimum_distance = manual_limit_;
    float heading{90.123456};
    Eigen::Vector4f final_normal{0.0, 0.0, 0.0, 1.0};
    Eigen::Vector4f selected_centroid{0.0, 0.0, 0.0, 1.0};
    for (unsigned int i = 0; i < clusters.size(); i++)
    {
        // 1、提取平面
        pcl::PointCloud<PointT>::Ptr cluster_ptr(new pcl::PointCloud<PointT>);
        *cluster_ptr = clusters[i];
        if (cluster_ptr->size() < 700)
            continue;
        pcl::PointCloud<PointT>::Ptr cloud_plane(new pcl::PointCloud<PointT>);
        extractPlane(cluster_ptr, cloud_plane);
        if (cloud_plane->size() < 400)
            continue;

        // 2、提取平面的密度中心点
        Eigen::Vector4f centroid;
        pcl::compute3DCentroid(*cloud_plane, centroid);
        int nearest_index = nearest_point_index(cloud_plane, centroid);
        if (nearest_index <= 0)
        {
            continue;
        }

        // 异常处理1：丢弃识别到的车两侧的平面
        if (std::abs(centroid(0)) < 1.0 && std::abs(centroid(1)) > 1.6)
        {
            continue;
        }

        double distance = std::sqrt(std::pow(centroid(0), 2) + std::pow(centroid(1), 2));
        // 3、只提取限定范围内的点云（点云的中心点）
        if (distance < minimum_distance)
        {
            // 异常处理2：判断法向量与地面的夹角，与地面水平的点云丢弃
            Eigen::Vector4f tem_normal;
            tem_normal = computePointCloudNormals(cloud_plane, nearest_index); // 点云坐标值越大 normal计算越不稳定
            {
                // 判断法向量与地面的角度
                Eigen::Vector4f up_direction = {0.0, 0.0, 1.0, 1.0};
                float cos_theta = std::abs(tem_normal(2)) / (std::sqrt(tem_normal(0) * tem_normal(0) +
                                                             tem_normal(1) * tem_normal(1) + tem_normal(2) * tem_normal(2)));
                
                std::cout<<"cos_theta:"<<cos_theta<<std::endl;
                if (cos_theta > 1.0)
                    cos_theta = 1.0;
                if (cos_theta < -1.0)
                    cos_theta = -1.0;
                // 计算弧度并转换为角度
                float angleRad = acos(cos_theta);
                float angleDeg = angleRad * (180.0 / M_PI);
                if (angleDeg < 45.0)
                {
                    continue;
                }
            }

            // 4、记录提取出的平面点云
            *cloud_extracted += *cloud_plane;

            selected_centroid = centroid;
            final_normal = tem_normal;
            heading = Normal2heading(final_normal);
            // std::cout<<"final_normal="<<final_normal<<"heading = "<<heading<<std::endl;
            minimum_distance = distance;
            tmp_selected_cloud = cloud_plane;
        }
    }

    *selected_cloud = *tmp_selected_cloud;

    // pub all plane clouds from clusters
    pcl::toROSMsg(*cloud_extracted, cloud_view1);
    cloud_view1.header.frame_id = "sq";
    cloud_view1.header.stamp = points_msg->header.stamp;
    points_plane_pub.publish(cloud_view1);

    std::cout << "selected clouds size = " << selected_cloud->size() << std::endl;

    // pub final plane clouds by selection
    pcl::toROSMsg(*selected_cloud, cloud_view2);
    cloud_view2.header.frame_id = "sq";
    cloud_view2.header.stamp = points_msg->header.stamp;
    points_selected_pub.publish(cloud_view2);

    centerPoseMarkerPub(selected_centroid, heading);
    centerPose2DowelPose(selected_centroid, final_normal);

    static float min_value = 0.0;
    static float max_value = 0.0;
    if (selected_centroid(0) < min_value)
    {
        min_value = selected_centroid(0);
    }
    if (selected_centroid(0) > max_value)
    {
        max_value = selected_centroid(0);
    }
    std::cout << "min_value = " << min_value << std::endl;
    std::cout << "max_value = " << max_value << std::endl;

    // 处理异常值
    {
        static double last_heading = heading;

        // if(!have_trailer_flag && receive_chassis_)
        // {
        //     last_heading = 90.0;
        //     heading = 90.0;
        // }

        // 异常处理3：静止时后向激光雷达被人为动态干扰
        // if (vehicle_speed > -9.9)
        std::cout<<"vehicle_park_flag: "<<vehicle_park_flag<<std::endl;
        std::cout<<"have_trailer_flag: "<<have_trailer_flag<<std::endl;
        // if(vehicle_park_flag && have_trailer_flag)
        if( !have_trailer_flag)
        {
            heading = last_heading;
        }
        else
        {
            // static double last_heading = heading;
            std::cout<<"1111: "<<heading<<std::endl;

            // 如果没有检测到面，则保持上一次的主挂夹角值
            if (std::abs(heading - 90.123456) < 0.00001)
            {
                heading = last_heading;
            }

            // 异常处理4：大曲率转弯时雷达扫到了箱体侧面
            if (std::abs(heading - last_heading) > 75.0 && std::abs(heading - last_heading) < 105.0)
            {
                if (heading > last_heading)
                    heading -= 90.0;
                else
                    heading += 90.0;
            }
            last_heading = heading;
        }
    }

    if (auto_cali_flag_)
    {
        angle_car_buffer.push_back(heading - 180.0);
        if (angle_car_buffer.size() >= 110)
        {
            angle_car_buffer.erase(angle_car_buffer.begin());
        }
    }

    _angle_msg = -heading - 180.0 + angle_offset_;

    if(_angle_msg > 180)
    {
        _angle_msg -= 360.0;
    }
    if(_angle_msg < -180.0)
    {
        _angle_msg += 360.0;
    }

    // if(_angle_msg<-40)
    // {
    //     _angle_msg -=1.5;
    // }

    angle_msgs::Angle angle_msg;
    angle_msg.angle_msg = _angle_msg;
    angle_msg.header.stamp = ros::Time::now();
    angle_car_taiyuan_pub.publish(angle_msg);

    std::cout << "\n------- angle_car_taiyuan: " << _angle_msg << " -------\n"
              << "angle_offset_ : " << angle_offset_ << "\n"
              << "global_distance : " << global_distance << "\n"
              << "over_limit_number : " << over_limit_number << "\n"
              << "auto_cali_offset : " << auto_cali_offset_ << "\n"
              << std::endl;

    double time1 = omp_get_wtime();
    ROS_INFO("pre-process costs: %f(ms)", (time1 - time0) * 1000);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "angleCarTaiyuan");
    nh = new ros::NodeHandle;

    getParams();

    back_lidar_sub = nh->subscribe("/ns4/zvision_lidar_points", 1, callback);
    location_msgs_sub = nh->subscribe("/location_msg", 1, locationMsgsCallback);
    chassis_sub = nh->subscribe("/Chassis_Msg", 1, chassisCallback);
    // decision_planning_sub = nh->subscribe("/DecisionPlanning",1,planningDecisionCallback);

    angle_car_taiyuan_pub = nh->advertise<angle_msgs::Angle>("/angle_car", 1);

    points_plane_pub = nh->advertise<sensor_msgs::PointCloud2>("/plane_points_", 1, true);
    points_selected_pub = nh->advertise<sensor_msgs::PointCloud2>("/selected_points_", 1, true);
    tractor_parking_pose_arrow_pub = nh->advertise<visualization_msgs::Marker>("/tractor_parking_pose_arrow_", 1, true);
    target_center_pose_pub = nh->advertise<visualization_msgs::Marker>("/center_pose_", 1, true);
    dowel_arrow_marker_pub = nh->advertise<visualization_msgs::Marker>("/dowel_arrow_", 1, true);

    selected_cloud = pcl::PointCloud<PointT>::Ptr(new pcl::PointCloud<PointT>);

    ros::spin();
    return 0;
}