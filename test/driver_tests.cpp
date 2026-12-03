#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <limits>

#include "OdinFrameAssembler.hpp"
#include "OdinProtocol.hpp"
#include "odin2_ros_driver/conversion.hpp"
#include "odin2_ros_driver/decoder.hpp"
#include "odin2_ros_driver/sdk.hpp"
using namespace odin_driver;
template <class T>
T read(const std::vector<uint8_t>& bytes, size_t offset) {
  T v;
  std::memcpy(&v, bytes.data() + offset, sizeof(T));
  return v;
}
template <class T>
std::vector<uint8_t> bytesOf(const std::vector<T>& records) {
  std::vector<uint8_t> result(records.size() * sizeof(T));
  if (!result.empty()) std::memcpy(result.data(), records.data(), result.size());
  return result;
}
TEST(Conversion, RawUnitsFieldsAndInvalidPoints) {
  sdk::OdinPointCloudPacket p;
  sdk::OdinRawPoint<float> good;
  good.x = 1000;
  good.y = -2000;
  good.z = 500;
  good.intensity = 42;
  good.confidence = 200;
  p.payload = bytesOf<sdk::OdinRawPoint<float>>({good, {}});
  auto out = rawCloud(p, {});
  EXPECT_FLOAT_EQ(read<float>(out.data, 0), 1);
  EXPECT_FLOAT_EQ(read<float>(out.data, 4), -2);
  EXPECT_FLOAT_EQ(read<float>(out.data, 8), .5);
  EXPECT_EQ(out.data[12], 42);
  EXPECT_EQ(out.data[13], 200);
  EXPECT_EQ(out.fields[4].name, "confidence");
  EXPECT_TRUE(std::isnan(read<float>(out.data, 18)));
  EXPECT_EQ(out.height, 1);
}
TEST(Conversion, RawOfficialLayoutAndRollingScanTime) {
  sdk::OdinPointCloudPacket p;
  sdk::OdinRawPoint<float> good;
  good.x = 1000;
  good.y = -2000;
  good.z = 500;
  good.intensity = 42;
  good.confidence = 200;
  std::vector<sdk::OdinRawPoint<float>> points(49152, good);
  points[1535] = {};  // Invalid points retain their original rolling-scan index.
  points[6143].z = std::numeric_limits<float>::infinity();
  p.payload = bytesOf(points);
  std_msgs::Header h;
  h.stamp = ros::Time(123, 456);
  h.frame_id = "odin2/lidar";
  const auto out = rawCloud(p, h);
  ASSERT_EQ(out.fields.size(), 6);
  const std::vector<std::string> names = {"x", "y", "z", "intensity", "confidence", "offset_time"};
  const std::vector<uint32_t> offsets = {0, 4, 8, 12, 13, 14};
  const std::vector<uint8_t> types = {
      sensor_msgs::PointField::FLOAT32, sensor_msgs::PointField::FLOAT32,
      sensor_msgs::PointField::FLOAT32, sensor_msgs::PointField::UINT8,
      sensor_msgs::PointField::UINT8,   sensor_msgs::PointField::FLOAT32};
  for (size_t i = 0; i < names.size(); ++i) {
    EXPECT_EQ(out.fields[i].name, names[i]);
    EXPECT_EQ(out.fields[i].offset, offsets[i]);
    EXPECT_EQ(out.fields[i].datatype, types[i]);
    EXPECT_EQ(out.fields[i].count, 1);
  }
  ASSERT_EQ(out.point_step, 18);
  EXPECT_EQ(out.width, points.size());
  EXPECT_EQ(out.height, 1);
  EXPECT_EQ(out.row_step, points.size() * 18);
  EXPECT_EQ(out.data.size(), out.row_step);
  EXPECT_FALSE(out.is_bigendian);
  EXPECT_FALSE(out.is_dense);
  EXPECT_EQ(out.header.stamp, h.stamp);
  EXPECT_EQ(out.header.frame_id, h.frame_id);
  const std::vector<std::pair<size_t, float>> scan_times = {
      {0, 0}, {1535, 0}, {1536, .00304414f}, {6144, .01217656f}, {49151, .09436834f}};
  for (const auto& sample : scan_times)
    EXPECT_NEAR(read<float>(out.data, sample.first * 18 + 14), sample.second, 1e-8);
  for (size_t i : {1535u, 6143u})
    for (size_t coordinate : {0u, 4u, 8u})
      EXPECT_TRUE(std::isnan(read<float>(out.data, i * 18 + coordinate)));
  EXPECT_FLOAT_EQ(read<float>(out.data, 1536 * 18), 1);
  EXPECT_FLOAT_EQ(read<float>(out.data, 6144 * 18), 1);
}
TEST(Conversion, SlamNegativeWorldCoordinatesAndColor) {
  sdk::OdinSlamPacket p;
  sdk::OdinSlamPoint<float> pt;
  pt.x = -1000;
  pt.y = 100;
  pt.r = 10;
  pt.g = 20;
  pt.b = 30;
  pt.a = 255;
  p.payload = bytesOf<sdk::OdinSlamPoint<float>>({pt});
  auto out = slamCloud(p, {});
  EXPECT_FLOAT_EQ(read<float>(out.data, 0), -1);
  EXPECT_EQ(read<uint32_t>(out.data, 12), 0xff0a141e);
}
TEST(Conversion, ImuAndOdomPreserveSdkMeaning) {
  sdk::OdinImuSample sample;
  sample.gyro_x = 1;
  sample.acc_z = 9.81;
  auto imu = imuMessage(sample, {});
  EXPECT_EQ(imu.orientation_covariance[0], -1);
  EXPECT_FLOAT_EQ(imu.linear_acceleration.z, 9.81);
  sdk::OdinOdomPacket p;
  sdk::OdinOdomData od;
  od.orient[3] = 2000000;
  for (int i = 0; i < 18; ++i)
    od.cov[i] = int64_t(i) * 1000000;
  p.payload = bytesOf<sdk::OdinOdomData>({od});
  auto raw = odomPacket(p, {}, sdk::OdomSourceType::kOdom2ImuHigh);
  EXPECT_EQ(raw.samples[0].sdk_covariance[17], 17);
  auto standard = odomMessage(od, {}, defaults());
  EXPECT_DOUBLE_EQ(standard.pose.pose.orientation.w, 1);
  EXPECT_EQ(standard.pose.covariance[0], 1e6);
  EXPECT_EQ(standard.child_frame_id, "odin2/imu");
}
TEST(Time, CommonMappingAndRollback) {
  TimeMapper mapper;
  bool reset;
  auto a = mapper.map(Channel::kImu, 1000000000, ros::Time(100, 0), reset);
  ASSERT_TRUE(a);
  auto b = mapper.map(Channel::kRawPoint, 1100000000, ros::Time(100, 200000000), reset);
  ASSERT_TRUE(b);
  EXPECT_EQ(b->toNSec() - a->toNSec(), 100000000);
  EXPECT_FALSE(mapper.map(Channel::kRawPoint, 1090000000, ros::Time(100, 300000000), reset));
  auto c = mapper.map(Channel::kRawPoint, 1, ros::Time(101, 0), reset);
  EXPECT_TRUE(c);
  EXPECT_TRUE(reset);
}
TEST(Time, ZeroHostAndOffset) {
  TimeMapper m("offset", 100000000000LL);
  bool reset;
  EXPECT_FALSE(m.map(Channel::kImu, 1, ros::Time(), reset));
  auto t = m.map(Channel::kImu, 100, ros::Time(1, 0), reset);
  ASSERT_TRUE(t);
  EXPECT_EQ(t->toNSec(), 100000000100ULL);
}
TEST(Queue, BothBoundsAndOversizedPacket) {
  BoundedQueue q;
  q.configure(2, 100);
  Envelope e;
  e.bytes = 40;
  e.channel = Channel::kImu;
  EXPECT_EQ(q.push(e), 0);
  EXPECT_EQ(q.push(e), 0);
  EXPECT_EQ(q.push(e), 1);
  EXPECT_EQ(q.size(), 2);
  e.bytes = 101;
  EXPECT_EQ(q.push(e), 1);
  EXPECT_EQ(q.bytes(), 80);
  q.clear();
  EXPECT_EQ(q.size(), 0);
}
TEST(Config, ExactMjpegCapabilityAndUnsupportedAcquisitionParameters) {
  auto cfg = defaults();
  auto s = cfg.streams.at(Channel::kImage0);
  s.enabled = true;
  s.mode = {16, 16, 10, sdk::OdinDataFormat::kImageMjpeg};
  sdk::OdinSensorCapability cap;
  cap.channel = Channel::kImage0;
  cap.modes.push_back({16, 16, 10, sdk::OdinDataFormat::kImageMjpeg});
  EXPECT_NO_THROW(validateStream(Channel::kImage0, s, {cap}));
  s.mode.width = 32;
  EXPECT_THROW(validateStream(Channel::kImage0, s, {cap}), std::invalid_argument);
  s = cfg.streams.at(Channel::kImu);
  s.mode.fps = 100;
  EXPECT_THROW(validateStream(Channel::kImu, s, {}), std::invalid_argument);
}
TEST(Conversion, EmptyAndNonfinite) {
  EXPECT_EQ(rawCloud({}, {}).width, 0);
  EXPECT_TRUE(slamCloud({}, {}).data.empty());
  sdk::OdinImuSample imu;
  imu.acc_x = std::numeric_limits<float>::infinity();
  EXPECT_THROW(imuMessage(imu, {}), std::runtime_error);
  sdk::OdinOdomData od;
  std::fill(std::begin(od.orient), std::end(od.orient), 0);
  EXPECT_THROW(odomMessage(od, {}, defaults()), std::runtime_error);
}
TEST(Time, ExtremeValuesAndRosJump) {
  TimeMapper mapped;
  bool reset;
  ASSERT_TRUE(mapped.map(Channel::kImu, 1, ros::Time(100, 0), reset));
  EXPECT_FALSE(mapped.map(Channel::kImu, INT64_MAX, ros::Time(100, 1), reset));
  EXPECT_TRUE(mapped.map(Channel::kRawPoint, 2, ros::Time(200, 0), reset));
  EXPECT_TRUE(reset);
  TimeMapper offset("offset", INT64_MAX);
  EXPECT_FALSE(offset.map(Channel::kImu, 1, ros::Time(1, 0), reset));
  TimeMapper negative("offset", INT64_MIN);
  EXPECT_FALSE(negative.map(Channel::kImu, 0, ros::Time(1, 0), reset));
}

TEST(Conversion, PayloadCountsAndFixedPointOdometry) {
  sdk::OdinOdomData d{};
  d.type = 1;
  d.pos[0] = 1234567;
  d.orient[3] = 1000000;
  d.linear_velocity[1] = -250000;
  d.angular_velocity[2] = 125000;
  d.cov[17] = 17500000;
  sdk::OdinOdomPacket p;
  p.timestamp = 1234567;
  p.payload = bytesOf<sdk::OdinOdomData>({d, d});
  EXPECT_EQ(odomSamples(p).size(), 2u);  // data_count=0 is normal on this firmware.
  auto out = odomMessage(odomSamples(p).front(), {}, defaults());
  EXPECT_NEAR(out.pose.pose.position.x, 1.234567, 1e-12);
  EXPECT_DOUBLE_EQ(out.twist.twist.linear.y, -.25);
  EXPECT_DOUBLE_EQ(out.twist.twist.angular.z, .125);
  p.data_count = 1;
  EXPECT_EQ(odomSamples(p).size(), 1u);
  const auto raw = odomPacket(p, {}, sdk::OdomSourceType::kOdom2ImuHigh);
  EXPECT_EQ(raw.device_timestamp_ns, 1234567000ULL);
  EXPECT_FLOAT_EQ(raw.samples[0].sdk_covariance[17], 17.5);
  auto transform = odomToTransform(d, {}, defaults(), "odom", "imu");
  EXPECT_EQ(transform.header.frame_id, "odin2/odom");
  EXPECT_EQ(transform.child_frame_id, "odin2/imu");
  EXPECT_NEAR(transform.transform.translation.x, 1.234567, 1e-12);
  EXPECT_DOUBLE_EQ(transform.transform.rotation.w, 1);
  EXPECT_THROW(odomToTransform(d, {}, defaults(), "imu", "imu"), std::runtime_error);
  sdk::OdinPointCloudPacket cloud;
  cloud.point_count = 65535;
  cloud.payload = bytesOf<sdk::OdinRawPoint<float>>({{1000, 0, 0, 42, 200}});
  EXPECT_EQ(rawCloud(cloud, {}).width, 1u);
  cloud.payload.resize(1);
  EXPECT_TRUE(rawCloud(cloud, {}).data.empty());
  sdk::OdinImuPacket imu;
  EXPECT_THROW(imuSample(imu), std::runtime_error);
  sdk::OdinImuSample sample;
  sample.acc_z = 9.81;
  imu.payload = bytesOf<sdk::OdinImuSample>({sample});
  EXPECT_FLOAT_EQ(imuSample(imu).acc_z, 9.81);
}
TEST(Time, MicrosecondsNanosecondsOverflowAndSubstreams) {
  sdk::OdinImagePacket p;
  p.timestamp = 123;
  EXPECT_EQ(packetTimestampNs(p), 123000u);
  p.timestamp = UINT64_MAX;
  EXPECT_EQ(packetTimestampNs(p), UINT64_MAX);
  TimeMapper mapper;
  bool reset = false;
  ASSERT_TRUE(mapper.map(Channel::kOdom, 0, 2000000000ULL, ros::Time(100, 0), reset));
  ASSERT_TRUE(mapper.map(Channel::kOdom, 1, 1000000000ULL, ros::Time(100, 100), reset));
  EXPECT_FALSE(reset);
  EXPECT_FALSE(mapper.map(Channel::kOdom, 0, 1900000000ULL, ros::Time(100, 200), reset));
  EXPECT_FALSE(reset);
  EXPECT_FALSE(mapper.map(Channel::kImage0, packetTimestampNs(p), ros::Time(100, 300), reset));
}
std::vector<uint8_t> fixture(const std::string& name) {
  const char* root = std::getenv("ODIN_TEST_FIXTURES");
  if (!root) throw std::runtime_error("ODIN_TEST_FIXTURES is required");
  std::ifstream file(std::string(root) + "/" + name, std::ios::binary);
  return {std::istreambuf_iterator<char>(file), {}};
}
TEST(Decoder, MjpegFixtureAndStereoIsolation) {
  sdk::OdinImagePacket p;
  p.payload = fixture("mjpeg.jpg");
  p.timestamp = 123;
  const auto cpu_only = [](sdk::OdinDataFormat format) {
    auto candidates = decoding::discover(format);
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(),
                                    [](const auto& c) { return c.hardware; }),
                     candidates.end());
    return candidates;
  };
  const auto now = [] { return std::chrono::steady_clock::now(); };
  Decoder left(cpu_only, now), right(cpu_only, now);
  std_msgs::Header h;
  h.stamp = ros::Time(5, 0);
  auto images = left.decode(p, h);
  ASSERT_EQ(images.size(), 1u);
  EXPECT_EQ(images[0].width, 16u);
  EXPECT_EQ(images[0].encoding, "bgr8");
  EXPECT_EQ(images[0].header.stamp, h.stamp);
  auto broken = p;
  broken.payload = {1,2,3,4};
  EXPECT_THROW(left.decode(broken, h), std::runtime_error);
  EXPECT_EQ(right.decode(p, h).size(), 1u);
}
std::vector<uint8_t> wire(uint8_t type, const std::vector<uint8_t>& payload,
                          uint16_t count = 1, uint32_t frame = 7, uint16_t udp = 1) {
  sdk::OdinDataFrameHeader h;
  h.version = 1;
  h.length = sizeof(h) + payload.size();
  h.dot_or_sample_count = count;
  h.udp_count = udp;
  h.frame_count = frame;
  h.data_type = type;
  h.timestamp = 12345;
  std::vector<uint8_t> bytes(sizeof(h) + payload.size());
  std::memcpy(bytes.data(), &h, sizeof(h));
  std::copy(payload.begin(), payload.end(), bytes.begin() + sizeof(h));
  return bytes;
}
TEST(SdkProtocol, RawPointConversionAndFrameBoundary) {
  sdk::OdinFrameAssembler assembler(1, false);
  sdk::OdinRawPoint<uint16_t> point;
  point.x = 1000; point.y = 28000; point.z = 30500;
  point.intensity = 42; point.confidence = 200;
  bool called = false;
  assembler.SetPointCloudCallback([&](const sdk::OdinPointCloudPacket& p) {
    called = true;
    EXPECT_EQ(p.point_count, 1);
    auto out = rawCloud(p, {});
    ASSERT_EQ(out.width, 1u);
    EXPECT_FLOAT_EQ(read<float>(out.data, 0), 1);
    EXPECT_FLOAT_EQ(read<float>(out.data, 4), -2);
    EXPECT_FLOAT_EQ(read<float>(out.data, 8), .5);
  });
  auto first = wire(0, bytesOf<sdk::OdinRawPoint<uint16_t>>({point}));
  assembler.ProcessRawPointData(first.data(), first.size());
  EXPECT_FALSE(called);
  auto next = wire(0, bytesOf<sdk::OdinRawPoint<uint16_t>>({point}), 1, 8);
  assembler.ProcessRawPointData(next.data(), next.size());
  EXPECT_TRUE(called);
}
TEST(SdkProtocol, CurrentAndLegacyImuSamples) {
  for (bool legacy : {false, true}) {
    sdk::OdinFrameAssembler assembler(1, false);
    sdk::OdinImuSample a, b;
    a.timestamp = 1000; a.sequence = 10; a.acc_z = 9.81;
    b.timestamp = 2000; b.sequence = 11; b.acc_z = 9.82;
    std::vector<uint8_t> payload;
    if (legacy) {
      payload.resize(48);
      std::memcpy(payload.data(), &a, 24);
      std::memcpy(payload.data() + 24, &b, 24);
    } else payload = bytesOf<sdk::OdinImuSample>({a,b});
    std::vector<uint64_t> times;
    assembler.SetImuCallback([&](const sdk::OdinImuPacket& p) {
      EXPECT_EQ(p.sample_count, 1);
      EXPECT_EQ(p.payload.size(), 40u);
      times.push_back(p.timestamp);
      EXPECT_GT(imuSample(p).acc_z, 9.8);
    });
    auto bytes = wire(32, payload, 2);
    assembler.ProcessImuData(bytes.data(), bytes.size());
    ASSERT_EQ(times.size(), 2u);
    EXPECT_EQ(times[0], legacy ? 12345u : 1000u);
    EXPECT_EQ(times[1], legacy ? 12345u : 2000u);
  }
}
TEST(SdkProtocol, OriginalJpegAssemblyWithTcpFragmentation) {
  const auto jpeg = fixture("mjpeg.jpg");
  ASSERT_GT(jpeg.size(), 4u);
  std::vector<uint8_t> payload(jpeg.begin(), jpeg.end() - 2);
  const uint32_t length = jpeg.size();
  for (int shift : {24,16,8,0}) payload.push_back(uint8_t(length >> shift));
  payload.insert(payload.end(), {0xff,0xd9});
  sdk::OdinFrameAssembler assembler(1, true);
  unsigned called = 0;
  assembler.SetImageCallback([&](const sdk::OdinImagePacket& p) {
    ++called;
    EXPECT_EQ(p.payload, jpeg);
    EXPECT_EQ(p.timestamp, 12345u);
    EXPECT_EQ(p.frame_count, 7u);
  });
  auto bytes = wire(16, payload);
  assembler.ProcessImageData(bytes.data(), 11);
  EXPECT_EQ(called, 0u);
  assembler.ProcessImageData(bytes.data() + 11, bytes.size() - 11);
  EXPECT_EQ(called, 1u);
}
TEST(LiveSdk, UnreachableDeviceAndStreamErrors) {
  auto api = makeLiveSdk();
  sdk::DiscoveredDevice d;
  d.model = "ODIN2"; d.host_ip = "127.0.0.1"; d.network.ip_address = "127.0.0.2";
  EXPECT_EQ(api->connect(d), 0u);
  Command command;
  EXPECT_EQ(api->execute(0, command).code, sdk::OdinResult::kNotInitialized);
  for (auto handle : {0u,123456u}) {
    for (auto channel : {Channel::kRawPoint, Channel::kImage0}) {
      const auto reply = api->start(handle, channel, defaults().streams.at(channel), 1);
      EXPECT_EQ(reply.code, sdk::OdinResult::kNotInitialized);
      EXPECT_NE(reply.message.find(channelName(channel)), std::string::npos);
      EXPECT_NE(reply.message.find("not initialized"), std::string::npos);
      EXPECT_NE(reply.message.find("SDK result 1"), std::string::npos);
      EXPECT_NE(reply.message.find("StartStream"), std::string::npos);
    }
    EXPECT_EQ(api->close(handle, Channel::kRawPoint).code, sdk::OdinResult::kNotInitialized);
  }
  api->disconnect(0);
}
int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::Time::init();
  auto log_initializer = makeLiveSdk();
  return RUN_ALL_TESTS();
}
