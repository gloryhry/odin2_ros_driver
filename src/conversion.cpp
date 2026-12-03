#include "odin2_ros_driver/conversion.hpp"

#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace odin_driver {
namespace {
sensor_msgs::PointField field(const std::string& n, uint32_t offset, uint8_t type) {
  sensor_msgs::PointField f;
  f.name = n;
  f.offset = offset;
  f.datatype = type;
  f.count = 1;
  return f;
}
template <class T>
void put(std::vector<uint8_t>& data, size_t at, T value) {
  std::memcpy(data.data() + at, &value, sizeof(T));
}
template <class P>
bool invalid(const P& p) {
  return !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || p.x <= 0;
}
sensor_msgs::PointCloud2 cloud(const std_msgs::Header& h, size_t count, uint32_t stride) {
  if (count > std::numeric_limits<uint32_t>::max() / stride)
    throw std::runtime_error("point cloud too large");
  sensor_msgs::PointCloud2 out;
  out.header = h;
  out.height = 1;
  out.width = count;
  out.point_step = stride;
  out.row_step = count * stride;
  out.is_bigendian = false;
  out.is_dense = false;
  out.data.resize(out.row_step);
  out.fields = {field("x", 0, 7), field("y", 4, 7), field("z", 8, 7)};
  return out;
}
constexpr double kOdomScale = 1e-6;
template <class T>
T record(const std::vector<uint8_t>& bytes, size_t index) {
  T value{};
  std::memcpy(&value, bytes.data() + index * sizeof(T), sizeof(T));
  return value;
}
size_t records(size_t bytes, size_t size, uint16_t declared) {
  const auto available = bytes / size;
  return declared > 0 && declared < available ? declared : available;
}
geometry_msgs::Quaternion quaternion(const int64_t* input) {
  double q[4];
  for (size_t i = 0; i < 4; ++i) q[i] = static_cast<double>(input[i]) * kOdomScale;
  double norm = 0;
  for (int i = 0; i < 4; ++i)
    norm += static_cast<double>(q[i]) * q[i];
  if (!std::isfinite(norm) || norm < 1e-12)
    throw std::runtime_error("invalid quaternion");
  norm = std::sqrt(norm);
  geometry_msgs::Quaternion out;
  out.x = q[0] / norm;
  out.y = q[1] / norm;
  out.z = q[2] / norm;
  out.w = q[3] / norm;
  return out;
}
}  // namespace
sensor_msgs::PointCloud2 rawCloud(const sdk::OdinPointCloudPacket& p, const std_msgs::Header& h) {
  constexpr uint32_t kPointStep = 18;
  constexpr size_t kPointsPerGroup = 256 * 6;
  constexpr float kSubframeInterval = 1.0f / 328.5f;
  const auto count = records(p.payload.size(), sizeof(sdk::OdinRawPoint<float>), p.point_count);
  auto out = cloud(h, count, kPointStep);
  out.fields.push_back(field("intensity", 12, sensor_msgs::PointField::UINT8));
  out.fields.push_back(field("confidence", 13, sensor_msgs::PointField::UINT8));
  out.fields.push_back(field("offset_time", 14, sensor_msgs::PointField::FLOAT32));
  for (size_t i = 0; i < count; ++i) {
    const auto v = record<sdk::OdinRawPoint<float>>(p.payload, i);
    const bool bad = invalid(v);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const size_t at = i * kPointStep;
    put(out.data, at, bad ? nan : v.x * 0.001f);
    put(out.data, at + 4, bad ? nan : v.y * 0.001f);
    put(out.data, at + 8, bad ? nan : v.z * 0.001f);
    out.data[at + 12] = v.intensity;
    out.data[at + 13] = v.confidence;
    // Preserve invalid points so the rolling scan group follows the SDK index.
    // This float is deliberately unaligned in the official 18-byte wire layout.
    put(out.data, at + 14, (i / kPointsPerGroup) * kSubframeInterval);
  }
  return out;
}
sensor_msgs::PointCloud2 slamCloud(const sdk::OdinSlamPacket& p, const std_msgs::Header& h) {
  const auto count = records(p.payload.size(), sizeof(sdk::OdinSlamPoint<float>), p.point_count);
  auto out = cloud(h, count, 16);
  out.fields.push_back(field("rgba", 12, 6));
  for (size_t i = 0; i < count; ++i) {
    const auto v = record<sdk::OdinSlamPoint<float>>(p.payload, i);  // world-transformed points can legitimately have x <= 0
    const bool bad = !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z) ||
                     (v.x == 0 && v.y == 0 && v.z == 0);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    put(out.data, i * 16, bad ? nan : v.x * 0.001f);
    put(out.data, i * 16 + 4, bad ? nan : v.y * 0.001f);
    put(out.data, i * 16 + 8, bad ? nan : v.z * 0.001f);
    uint32_t rgba = (uint32_t(v.a) << 24) | (uint32_t(v.r) << 16) | (uint32_t(v.g) << 8) | v.b;
    put(out.data, i * 16 + 12, rgba);
  }
  return out;
}
sdk::OdinImuSample imuSample(const sdk::OdinImuPacket& p) {
  if (p.payload.size() != sizeof(sdk::OdinImuSample))
    throw std::runtime_error("SDK IMU callback must contain one 40-byte sample");
  return record<sdk::OdinImuSample>(p.payload, 0);
}
std::vector<sdk::OdinOdomData> odomSamples(const sdk::OdinOdomPacket& p) {
  const auto count = records(p.payload.size(), sizeof(sdk::OdinOdomData), p.data_count);
  std::vector<sdk::OdinOdomData> out;
  out.reserve(count);
  for (size_t i = 0; i < count; ++i) out.push_back(record<sdk::OdinOdomData>(p.payload, i));
  return out;
}
sensor_msgs::Imu imuMessage(const sdk::OdinImuSample& p, const std_msgs::Header& h) {
  const float values[] = {p.gyro_x, p.gyro_y, p.gyro_z, p.acc_x, p.acc_y, p.acc_z};
  for (float v : values)
    if (!std::isfinite(v))
      throw std::runtime_error("non-finite IMU sample");
  sensor_msgs::Imu out;
  out.header = h;
  out.orientation.w = 1;
  out.orientation_covariance[0] = -1;
  out.angular_velocity.x = p.gyro_x;
  out.angular_velocity.y = p.gyro_y;
  out.angular_velocity.z = p.gyro_z;
  out.linear_acceleration.x = p.acc_x;
  out.linear_acceleration.y = p.acc_y;
  out.linear_acceleration.z = p.acc_z;
  return out;
}
nav_msgs::Odometry odomMessage(const sdk::OdinOdomData& p, const std_msgs::Header& h,
                               const DeviceSettings& cfg, const std::string& child_frame) {
  nav_msgs::Odometry out;
  out.header = h;
  out.child_frame_id = prefixedFrame(cfg, child_frame);
  for (int i = 0; i < 3; ++i)
    if (!std::isfinite(p.pos[i]) || !std::isfinite(p.linear_velocity[i]) ||
        !std::isfinite(p.angular_velocity[i]))
      throw std::runtime_error("non-finite odometry");
  out.pose.pose.position.x = static_cast<double>(p.pos[0]) * kOdomScale;
  out.pose.pose.position.y = static_cast<double>(p.pos[1]) * kOdomScale;
  out.pose.pose.position.z = static_cast<double>(p.pos[2]) * kOdomScale;
  out.pose.pose.orientation = quaternion(p.orient);
  out.twist.twist.linear.x = static_cast<double>(p.linear_velocity[0]) * kOdomScale;
  out.twist.twist.linear.y = static_cast<double>(p.linear_velocity[1]) * kOdomScale;
  out.twist.twist.linear.z = static_cast<double>(p.linear_velocity[2]) * kOdomScale;
  out.twist.twist.angular.x = static_cast<double>(p.angular_velocity[0]) * kOdomScale;
  out.twist.twist.angular.y = static_cast<double>(p.angular_velocity[1]) * kOdomScale;
  out.twist.twist.angular.z = static_cast<double>(p.angular_velocity[2]) * kOdomScale;
  std::copy(cfg.pose_covariance.begin(), cfg.pose_covariance.end(), out.pose.covariance.begin());
  std::copy(cfg.twist_covariance.begin(), cfg.twist_covariance.end(), out.twist.covariance.begin());
  return out;
}
odin2_ros_driver::OdomPacket odomPacket(const sdk::OdinOdomPacket& p, const std_msgs::Header& h,
                                        sdk::OdomSourceType type) {
  odin2_ros_driver::OdomPacket out;
  out.header = h;
  out.device_timestamp_ns = packetTimestampNs(OdomEnvelope{p, type});
  out.frame_count = p.frame_count;
  out.source_type = static_cast<uint8_t>(type);
  for (const auto& v : odomSamples(p)) {
    odin2_ros_driver::OdomSample s;
    s.position.x = static_cast<double>(v.pos[0]) * kOdomScale;
    s.position.y = static_cast<double>(v.pos[1]) * kOdomScale;
    s.position.z = static_cast<double>(v.pos[2]) * kOdomScale;
    s.orientation.x = static_cast<double>(v.orient[0]) * kOdomScale;
    s.orientation.y = static_cast<double>(v.orient[1]) * kOdomScale;
    s.orientation.z = static_cast<double>(v.orient[2]) * kOdomScale;
    s.orientation.w = static_cast<double>(v.orient[3]) * kOdomScale;
    s.linear_velocity.x = static_cast<double>(v.linear_velocity[0]) * kOdomScale;
    s.linear_velocity.y = static_cast<double>(v.linear_velocity[1]) * kOdomScale;
    s.linear_velocity.z = static_cast<double>(v.linear_velocity[2]) * kOdomScale;
    s.angular_velocity.x = static_cast<double>(v.angular_velocity[0]) * kOdomScale;
    s.angular_velocity.y = static_cast<double>(v.angular_velocity[1]) * kOdomScale;
    s.angular_velocity.z = static_cast<double>(v.angular_velocity[2]) * kOdomScale;
    for (size_t i = 0; i < 18; ++i)
      s.sdk_covariance[i] = static_cast<double>(v.cov[i]) * kOdomScale;
    s.source_type = v.type;
    out.samples.push_back(s);
  }
  return out;
}
geometry_msgs::TransformStamped odomToTransform(const sdk::OdinOdomData& p,
    const std_msgs::Header& h, const DeviceSettings& cfg, const std::string& parent_frame,
    const std::string& child_frame) {
  geometry_msgs::TransformStamped out;
  out.header = h;
  out.header.frame_id = prefixedFrame(cfg, parent_frame);
  out.child_frame_id = prefixedFrame(cfg, child_frame);
  if (out.header.frame_id == out.child_frame_id)
    throw std::runtime_error("TF parent equals child");
  out.transform.translation.x = static_cast<double>(p.pos[0]) * kOdomScale;
  out.transform.translation.y = static_cast<double>(p.pos[1]) * kOdomScale;
  out.transform.translation.z = static_cast<double>(p.pos[2]) * kOdomScale;
  out.transform.rotation = quaternion(p.orient);
  return out;
}
}  // namespace odin_driver
