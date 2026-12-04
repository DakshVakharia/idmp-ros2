/*
 *    IDMP - Interactive Distance Field Mapping and Planning to Enable Human-Robot Collaboration
 *    Copyright (C) 2024 Usama Ali
 *
 *    This program is free software: you can redistribute it and/or modify
 *    it under the terms of the GNU General Public License v3 as published by
 *    the Free Software Foundation.
 *
 *    This program is distributed in the hope that it will be useful,
 *    but WITHOUT ANY WARRANTY; without even the implied warranty of
 *    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 *    GNU General Public License v3 for more details.
 *
 *    You should have received a copy of the GNU General Public License v3
 *    along with this program.  If not, see https://www.gnu.org/licenses/gpl-3.0.html.
 *
 *    Authors: Usama Ali <usama.ali@thws.de>
 *             Adrian Mueller <adrian.mueller@thws.de>
 *             Lan Wu <Lan.Wu-2@uts.edu.au>
 */

#include <IDMP/IDMP_main.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <image_geometry/pinhole_camera_model.h>

#include <chrono>
#include <fstream>
#include <numeric>
#include <stdexcept>

#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/statistical_outlier_removal.h>

namespace IDMP_ros
{

    IDMPNode::IDMPNode()
    : Node("idmp_ros")
    , m_worldFrameId( "base_link" )
    , m_tf2Buffer(get_clock())
    , m_tf2Listener(m_tf2Buffer, true) // dedicated thread: blocking lookups must not stall the listener
    , filtOutl(false)
    , pubPcl(false)
    {
        IDMP_ros::IDMPParam idmpParams;
        std::string pclTopic;
        std::vector<std::string> camTopics;
        std::vector<std::string> camFrames;

        idmpParams.rleng = static_cast<float>(declareDoubleParam("idmp_rleng", idmpParams.rleng));
        idmpParams.tree_min_hl = static_cast<float>(declareDoubleParam("idmp_tree_hl_min", idmpParams.tree_min_hl));
        idmpParams.tree_max_hl = static_cast<float>(declareDoubleParam("idmp_tree_hl_max", idmpParams.tree_max_hl));
        idmpParams.tree_clust_hl = static_cast<float>(declareDoubleParam("idmp_tree_hl_clust", idmpParams.tree_clust_hl));
        idmpParams.tree_init_hl = static_cast<float>(declareDoubleParam("idmp_tree_hl_init", idmpParams.tree_init_hl));
        idmpParams.map_scale_param = static_cast<float>(declareDoubleParam("idmp_map_scale", idmpParams.map_scale_param));
        idmpParams.dynamic = declare_parameter<bool>("idmp_dynamic", idmpParams.dynamic);
        idmpParams.fusion = declare_parameter<bool>("idmp_fusion", idmpParams.fusion);
        idmpParams.dyn_tresh = static_cast<float>(declareDoubleParam("idmp_dyn_tresh", idmpParams.dyn_tresh));
        idmpParams.fus_min = static_cast<float>(declareDoubleParam("idmp_fus_min", idmpParams.fus_min));
        idmpParams.fus_max = static_cast<float>(declareDoubleParam("idmp_fus_max", idmpParams.fus_max));
        filtOutl = declare_parameter<bool>("idmp_filt_outl", filtOutl);
        pubPcl = declare_parameter<bool>("idmp_pub_pcl", pubPcl);
        m_worldFrameId = declare_parameter<std::string>("idmp_world_frame", m_worldFrameId);
        pclTopic = declare_parameter<std::string>("idmp_pcl_topic", std::string());
        camTopics = declare_parameter<std::vector<std::string>>("idmp_caminfo_topics", std::vector<std::string>());
        camFrames = declare_parameter<std::vector<std::string>>("idmp_camera_frames", std::vector<std::string>());
        if (camTopics.size() != camFrames.size()) {
            throw std::runtime_error("idmp_caminfo_topics has " + std::to_string(camTopics.size()) +
                                     " entries but idmp_camera_frames has " + std::to_string(camFrames.size()) +
                                     " entries; they must have the same length");
        }
        numCams = camTopics.size();
        idmp.setParams(idmpParams, numCams);
        RCLCPP_INFO_STREAM(get_logger(), "Starting IDMP with:");
        RCLCPP_INFO_STREAM(get_logger(), "Dynamic:\t"<<idmpParams.dynamic);
        RCLCPP_INFO_STREAM(get_logger(), "Fusion:\t\t"<<idmpParams.fusion);

        RCLCPP_INFO_STREAM(get_logger(), "IDMP input:\t"<<pclTopic);
        RCLCPP_INFO_STREAM(get_logger(), "Number of Cameras:\t"<<numCams);

        // Same concurrency as the ROS 1 MultiThreadedSpinner: the query service may run
        // while the cloud callback is busy (both take mtx); each callback type itself is serial.
        m_cloudCbGroup = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_camInfoCbGroup = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        m_serviceCbGroup = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

        // Best effort accepts both reliable and best effort sensor publishers.
        const rclcpp::QoS sensorQos = rclcpp::QoS(1).best_effort();
        rclcpp::SubscriptionOptions cloudOptions;
        cloudOptions.callback_group = m_cloudCbGroup;
        pclSub = create_subscription<sensor_msgs::msg::PointCloud2>(pclTopic, sensorQos,
            [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
                pcl::PointCloud<pcl::PointXYZRGB>::Ptr cld(new pcl::PointCloud<pcl::PointXYZRGB>);
                pcl::fromROSMsg(*msg, *cld);
                pclCB(cld);
            }, cloudOptions);
        for(int i = 0; i < numCams; i++) {
            RCLCPP_INFO_STREAM(get_logger(), "IDMP Camera "<<i<<":\t"<<camTopics[i]<<"\tregistered to transform:\t"<<camFrames[i]);
            rclcpp::SubscriptionOptions camInfoOptions;
            camInfoOptions.callback_group = m_camInfoCbGroup;
            camInfoSubs.push_back(create_subscription<sensor_msgs::msg::CameraInfo>(camTopics[i], sensorQos,
                [this, i](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) {
                    camInfoCB(msg, i);
                }, camInfoOptions));
            camTransforms.push_back(camFrames[i]);
        }

        // gp_pcl was a latched ROS 1 topic
        m_pclPub = create_publisher<sensor_msgs::msg::PointCloud2>("gp_pcl", rclcpp::QoS(1).transient_local());
        m_query_svc = create_service<idmp_ros::srv::GetDistanceGradient>("query_dist_field",
            std::bind(&IDMPNode::queryMap, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3),
            rmw_qos_profile_services_default, m_serviceCbGroup);
        m_distanceSlice = create_publisher<sensor_msgs::msg::PointCloud2>("distances", 10);
    }

    double IDMPNode::declareDoubleParam(const std::string& name, double defaultValue) {
        // A typed double parameter rejects integer YAML values in ROS 2, so declare it
        // dynamically and convert whatever numeric type was provided.
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.dynamic_typing = true;
        declare_parameter(name, rclcpp::ParameterValue(defaultValue), descriptor);
        const rclcpp::ParameterValue value = get_parameter(name).get_parameter_value();
        if (value.get_type() == rcl_interfaces::msg::ParameterType::PARAMETER_INTEGER) {
            return static_cast<double>(value.get<int64_t>());
        }
        if (value.get_type() == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE) {
            return value.get<double>();
        }
        throw std::runtime_error("parameter '" + name + "' must be a number");
    }

    void IDMPNode::camInfoCB(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& cam_info, const int camId){
        mtx.lock();
        m_model.fromCameraInfo(cam_info);
        IDMP_ros::camParam c( m_model, cam_info->width, cam_info->height);
        idmp.setCam(c, camId);
        mtx.unlock();
        // one-shot: drop the subscription (the executor keeps it alive while this callback runs)
        camInfoSubs[camId].reset();
    }

    void IDMPNode::queryMap(const std::shared_ptr<rmw_request_id_t> /*request_header*/,
                            const std::shared_ptr<idmp_ros::srv::GetDistanceGradient::Request> req,
                            std::shared_ptr<idmp_ros::srv::GetDistanceGradient::Response> res) {
        std::vector<float> queryPoints(req->points.begin(), req->points.end());
        int N_pts = queryPoints.size()/3;
        std::vector<double> resVec;
        resVec.resize( N_pts * 8, 0 );
        auto start = std::chrono::high_resolution_clock::now();
        mtx.lock();
        idmp.test( queryPoints.data(), 3, N_pts, resVec.data() );
        mtx.unlock();
        std::cout << "Query: "<< (std::chrono::high_resolution_clock::now()-start).count()*1E-6 << std::endl << std::flush;
        res->stamp = this->now();
        res->distances.resize(N_pts, 0);
        res->gradients.resize(N_pts*3, 0);
        res->in_bounds.resize(N_pts, 1);
        // #pragma omp parallel for
        for (int index = 0; index < N_pts; index++) {
            int k8 = index * 8;
            res->distances[index] = static_cast<double>(resVec[k8]);
            res->gradients[(index*3)] = static_cast<double>(resVec[k8 + 1]);
            res->gradients[(index*3)+1] = static_cast<double>(resVec[k8 + 2]);
            res->gradients[(index*3)+2] = static_cast<double>(resVec[k8 + 3]);
        }

        // uncomment to publish queried distance field
        // m_distanceSlice->publish(ptsToPcl(queryPoints, &resVec, m_worldFrameId));
    }

    Eigen::Matrix4f IDMPNode::lookupTf(const std::string& target_frame, const std::string& source_frame, const tf2::TimePoint& time, const tf2::Duration timeout) {
        geometry_msgs::msg::TransformStamped transfMsg;
        try {
            transfMsg = m_tf2Buffer.lookupTransform(target_frame, source_frame, time, timeout);
        } catch(std::exception &e){
            RCLCPP_ERROR_STREAM(get_logger(), e.what());
            return Eigen::Matrix4f::Zero();
        }
        return tf2::transformToEigen(transfMsg.transform).matrix().cast<float>();
    }

    void IDMPNode::pclCB(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& msg) {
        static int cnt = 1;
        static std::vector<double> times;
        static pcl::PointCloud<pcl::PointXYZRGB>::Ptr transfCld(new pcl::PointCloud<pcl::PointXYZRGB>);
        static pcl::PointCloud<pcl::PointXYZRGB>::Ptr filtCld(new pcl::PointCloud<pcl::PointXYZRGB>);

        const rclcpp::Time stamp = pcl_conversions::fromPCL(msg->header.stamp);
        const tf2::TimePoint tfStamp(std::chrono::nanoseconds(stamp.nanoseconds()));

        if(msg->header.frame_id != m_worldFrameId) { //transform pointcloud into world frame if not already done
            geometry_msgs::msg::TransformStamped cldFrame;
            try {
                cldFrame = m_tf2Buffer.lookupTransform(m_worldFrameId, msg->header.frame_id, tfStamp, tf2::durationFromSec(0.1));
            } catch(std::exception &e){
                RCLCPP_ERROR_STREAM(get_logger(), e.what());
                return;
            }
            const Eigen::Matrix4f cldTf = tf2::transformToEigen(cldFrame.transform).matrix().cast<float>();
            pcl::transformPointCloud(*msg, *transfCld, cldTf);
        } else {
            *transfCld = *msg;
        }

        if(filtOutl) { //perform outlier filtering
            pcl::StatisticalOutlierRemoval<pcl::PointXYZRGB> sor;
            sor.setInputCloud(transfCld);
            sor.setMeanK(20);
            sor.setStddevMulThresh(1.0);
            sor.filter (*filtCld);
        }
        std::vector<Eigen::Matrix4f> camPoses;
        for(auto tfFrame:camTransforms) {
            camPoses.push_back(lookupTf(m_worldFrameId, tfFrame, tfStamp, tf2::durationFromSec(0.1)));
        }
        mtx.lock();
        auto start = std::chrono::high_resolution_clock::now();
        if(filtOutl) idmp.processFrame(*filtCld, camPoses);
        else idmp.processFrame(*transfCld, camPoses);
        times.push_back((std::chrono::high_resolution_clock::now()-start).count()*1E-6);
        std::cout <<cnt<<" "<< std::accumulate(times.begin(), times.end(), 0.0)/times.size() << std::endl << std::flush;

        if(pubPcl) {
            pcl::PointCloud<pcl::PointXYZRGB> cloud;
            idmp.getAllPoints(cloud);
            cloud.header.frame_id = m_worldFrameId;
            sensor_msgs::msg::PointCloud2 cloudMsg;
            pcl::toROSMsg(cloud, cloudMsg);
            m_pclPub->publish(cloudMsg);
        }
        mtx.unlock();
        cnt++;
    }

    pcl::PointCloud<pcl::PointXYZRGB> IDMPNode::ptsToPcl(std::vector<float> &pts, std::vector<uint8_t> &col, std::string frame){
        pcl::PointCloud<pcl::PointXYZRGB> pcl;
        pcl.header.frame_id = frame;
        pcl.width = pts.size()/3;
        pcl.height = 1;
        pcl.points.resize(pts.size()/3);
        #pragma omp parallel for
        for(int i = 0; i < pts.size()/3; i++) {
            int i3 = i*3;
            pcl::PointXYZRGB p;
            p.x = pts[i3];
            p.y = pts[i3 + 1];
            p.z = pts[i3 + 2];
            p.r = col[i3];
            p.g = col[i3 + 1];
            p.b = col[i3 + 2];
            pcl.points[i] = p;
        }
        return pcl;
    }


    sensor_msgs::msg::PointCloud2 IDMPNode::ptsToPcl(std::vector<float> &pts, std::vector<double> *queryRes, std::string frame) {
        bool useDist = !(queryRes==NULL);
        sensor_msgs::msg::PointCloud2 pcl_msg;
        //Modifier to describe what the fields are.
        sensor_msgs::PointCloud2Modifier modifier(pcl_msg);

        if(useDist) {
            modifier.setPointCloud2Fields(4,
                "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
        } else {
            modifier.setPointCloud2Fields(4,
                "x", 1, sensor_msgs::msg::PointField::FLOAT32,
                "y", 1, sensor_msgs::msg::PointField::FLOAT32,
                "z", 1, sensor_msgs::msg::PointField::FLOAT32,
                "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
        }
        //Msg header
        pcl_msg.header = std_msgs::msg::Header();
        pcl_msg.header.stamp = this->now();
        pcl_msg.header.frame_id = frame;

        pcl_msg.height = 1;
        pcl_msg.width = pts.size()/3;
        pcl_msg.is_dense = true;

        //Total number of bytes per poins
        pcl_msg.point_step = 16;//(useDist ? 16 : 12);

        pcl_msg.row_step = pcl_msg.point_step * pcl_msg.width;
        pcl_msg.data.resize(pcl_msg.row_step);
        //Iterators for PointCloud msg
        sensor_msgs::PointCloud2Iterator<float> iterX(pcl_msg, "x");
        sensor_msgs::PointCloud2Iterator<float> iterY(pcl_msg, "y");
        sensor_msgs::PointCloud2Iterator<float> iterZ(pcl_msg, "z");
        sensor_msgs::PointCloud2Iterator<float> iterIntensity(pcl_msg, "intensity");

        //iterate over the message and populate the fields.
        for(int i = 0; i < pts.size()/3; i++) {
            *iterX = pts[i*3];
            *iterY = pts[i*3+1];
            *iterZ = pts[i*3+2];

            // Increment the iterators
            ++iterX;
            ++iterY;
            ++iterZ;
            if(useDist) {
                *iterIntensity = (*queryRes)[i*8];
                ++iterIntensity;
            }
        }
        return pcl_msg;
    }
}

int main( int argc, char** argv )
{
    rclcpp::init( argc, argv );
    std::shared_ptr<IDMP_ros::IDMPNode> node;
    try {
        node = std::make_shared<IDMP_ros::IDMPNode>();
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("idmp_ros"), "Failed to start IDMP: %s", e.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
