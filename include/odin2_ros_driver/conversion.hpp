#pragma once
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <odin2_ros_driver/OdomPacket.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include "core.hpp"
namespace odin_driver {
sensor_msgs::PointCloud2 rawCloud(const sdk::OdinPointCloudPacket&, const std_msgs::Header&);
sensor_msgs::PointCloud2 slamCloud(const sdk::OdinSlamPacket&, const std_msgs::Header&);
sdk::OdinImuSample imuSample(const sdk::OdinImuPacket&);
sensor_msgs::Imu imuMessage(const sdk::OdinImuSample&, const std_msgs::Header&);
std::vector<sdk::OdinOdomData> odomSamples(const sdk::OdinOdomPacket&);
nav_msgs::Odometry odomMessage(const sdk::OdinOdomData&, const std_msgs::Header&,
                               const DeviceSettings&, const std::string& child_frame = "imu");
odin2_ros_driver::OdomPacket odomPacket(const sdk::OdinOdomPacket&, const std_msgs::Header&,
                                       sdk::OdomSourceType);
geometry_msgs::TransformStamped odomToTransform(const sdk::OdinOdomData&,
    const std_msgs::Header&, const DeviceSettings&, const std::string& parent_frame,
    const std::string& child_frame);
}  // namespace odin_driver
