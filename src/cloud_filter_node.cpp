/*
 *    Crop box and voxel grid filter for IDMP (ROS 2 replacement for the ROS 1
 *    sensor_filters / point_cloud2_filters chain). Part of IDMP, GPL-3.0.
 *    Does NOT remove the robot body from the cloud.
 */
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/crop_box.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

using Cloud = pcl::PointCloud<pcl::PointXYZRGB>;
using Msg = sensor_msgs::msg::PointCloud2;

class CloudFilter : public rclcpp::Node
{
public:
    CloudFilter() : Node("cloud_filter"), buffer_(get_clock()), listener_(buffer_, this, true)
    {
        cropActive_ = declare_parameter("crop_active", false);
        cropNegative_ = declare_parameter("crop_negative", false);
        // Frame in which cropping and voxelisation happen; empty keeps the input frame.
        filterFrame_ = declare_parameter("filter_frame", std::string());
        outputFrame_ = declare_parameter("output_frame", std::string());
        cropMin_ = declare_parameter("crop_min", std::vector<double>{-1.0, -1.0, -1.0});
        cropMax_ = declare_parameter("crop_max", std::vector<double>{1.0, 1.0, 1.0});
        leaf_ = declare_parameter("leaf_size", 0.05);
        minPoints_ = declare_parameter("min_points_per_voxel", 0);
        xLimit_ = declare_parameter("x_limit", 5.0);
        if (cropMin_.size() != 3 || cropMax_.size() != 3 || leaf_ <= 0.0)
            throw std::runtime_error("crop_min/crop_max need 3 values and leaf_size must be positive");

        pub_ = create_publisher<Msg>("output", rclcpp::QoS(1));
        sub_ = create_subscription<Msg>("input", rclcpp::QoS(1).best_effort(),
            [this](const Msg::ConstSharedPtr msg) { filter(*msg); });
    }

private:
    bool transform(Cloud::Ptr &cloud, const std::string &target)
    {
        if (target.empty() || cloud->header.frame_id == target) return true;
        try {
            const auto stamp = pcl_conversions::fromPCL(cloud->header.stamp);
            const auto tf = buffer_.lookupTransform(target, cloud->header.frame_id,
                rclcpp::Time(stamp), rclcpp::Duration::from_seconds(0.1));
            Cloud::Ptr out(new Cloud);
            pcl::transformPointCloud(*cloud, *out, tf2::transformToEigen(tf.transform).matrix().cast<float>());
            out->header.frame_id = target;
            cloud = out;
        } catch (const tf2::TransformException &e) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s", e.what());
            return false;
        }
        return true;
    }

    void filter(const Msg &msg)
    {
        Cloud::Ptr cloud(new Cloud);
        pcl::fromROSMsg(msg, *cloud);
        cloud->is_dense = false;  // make PCL check for NaN points
        if (!transform(cloud, filterFrame_)) return;

        if (cropActive_) {
            pcl::CropBox<pcl::PointXYZRGB> crop;
            crop.setInputCloud(cloud);
            crop.setMin(Eigen::Vector4f(cropMin_[0], cropMin_[1], cropMin_[2], 1.f));
            crop.setMax(Eigen::Vector4f(cropMax_[0], cropMax_[1], cropMax_[2], 1.f));
            crop.setNegative(cropNegative_);
            Cloud::Ptr out(new Cloud);
            crop.filter(*out);
            cloud = out;
        }

        pcl::VoxelGrid<pcl::PointXYZRGB> voxel;
        voxel.setInputCloud(cloud);
        voxel.setLeafSize(leaf_, leaf_, leaf_);
        voxel.setMinimumPointsNumberPerVoxel(minPoints_);
        voxel.setFilterFieldName("x");
        voxel.setFilterLimits(-xLimit_, xLimit_);
        Cloud::Ptr down(new Cloud);
        voxel.filter(*down);

        if (!transform(down, outputFrame_)) return;
        Msg out;
        pcl::toROSMsg(*down, out);
        out.header.stamp = msg.header.stamp;  // keep full stamp precision for TF
        pub_->publish(out);
    }

    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Publisher<Msg>::SharedPtr pub_;
    rclcpp::Subscription<Msg>::SharedPtr sub_;
    std::string filterFrame_, outputFrame_;
    std::vector<double> cropMin_, cropMax_;
    bool cropActive_, cropNegative_;
    double leaf_, xLimit_;
    int minPoints_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CloudFilter>());
    rclcpp::shutdown();
    return 0;
}
