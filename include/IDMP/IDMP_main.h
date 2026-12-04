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

#ifndef IDMP_MAIN_H
#define IDMP_MAIN_H


#include "../IDMP/IDMP.h"

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/time.hpp>
#include <image_geometry/pinhole_camera_model.h>
#include <idmp_ros/srv/get_distance_gradient.hpp>
#include <mutex>

namespace IDMP_ros
{
    class IDMPNode : public rclcpp::Node
    {

    public:
        IDMPNode();

    private:
        void camInfoCB(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info_msg, const int camId);
        void pclCB(const pcl::PointCloud<pcl::PointXYZRGB>::ConstPtr& msg);
        void queryMap(const std::shared_ptr<rmw_request_id_t> request_header,
                      const std::shared_ptr<idmp_ros::srv::GetDistanceGradient::Request> req,
                      std::shared_ptr<idmp_ros::srv::GetDistanceGradient::Response> res);

        sensor_msgs::msg::PointCloud2 ptsToPcl(std::vector<float> &pts, std::vector<double> *queryRes, std::string frame);
        pcl::PointCloud<pcl::PointXYZRGB> ptsToPcl(std::vector<float> &pts, std::vector<uint8_t> &col, std::string frame);
        Eigen::Matrix4f lookupTf(const std::string& target_frame, const std::string& source_frame, const tf2::TimePoint& time, const tf2::Duration timeout);

        // Declares a numeric parameter that accepts both integer and double YAML values.
        double declareDoubleParam(const std::string& name, double defaultValue);


    private:
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_pclPub;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_distanceSlice;

        // Callback groups mirror the ROS 1 semantics: the cloud and camera info callbacks
        // are not run concurrently with themselves, while the query service can run in
        // parallel with the cloud callback (both are protected by mtx).
        rclcpp::CallbackGroup::SharedPtr m_cloudCbGroup;
        rclcpp::CallbackGroup::SharedPtr m_camInfoCbGroup;
        rclcpp::CallbackGroup::SharedPtr m_serviceCbGroup;

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pclSub;
        std::vector<rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr> camInfoSubs;
        std::string m_worldFrameId; // the map frame

        int numCams;
        std::vector<std::string> camTransforms;

        image_geometry::PinholeCameraModel m_model;

        rclcpp::Service<idmp_ros::srv::GetDistanceGradient>::SharedPtr m_query_svc;

        tf2_ros::Buffer m_tf2Buffer;
        tf2_ros::TransformListener m_tf2Listener;

        IDMP_ros::IDMP idmp;

        std::vector<double> pRes;
        bool filtOutl;
        bool pubPcl;
        std::mutex mtx;
    };

}

#endif
