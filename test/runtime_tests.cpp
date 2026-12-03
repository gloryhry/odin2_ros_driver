#include <gtest/gtest.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <sensor_msgs/CompressedImage.h>
#include <sensor_msgs/PointCloud2.h>
#include <nav_msgs/Odometry.h>
#include <tf2_msgs/TFMessage.h>
#include <thread>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <fstream>
#include <mutex>

#include "odin2_ros_driver/DeviceStatus.h"
#include "odin2_ros_driver/EncodedFrame.h"
#include "odin2_ros_driver/OdomPacket.h"
#include "odin2_ros_driver/driver.hpp"

using namespace odin_driver;
namespace {
bool until(const std::function<bool()>& condition, double seconds = 3) {
  const auto end = ros::WallTime::now() + ros::WallDuration(seconds);
  while (ros::ok() && ros::WallTime::now() < end) {
    if (condition())
      return true;
    ros::WallDuration(.005).sleep();
  }
  return condition();
}

// A device boundary with caller-controlled data ingress and a healthy command plane.
class FeedSdk : public SdkFacade {
 public:
  std::vector<sdk::DiscoveredDevice> discover(uint32_t) override {
    sdk::DiscoveredDevice d;
    d.sn = "manual";
    return {d};
  }
  sdk::OdinDeviceHandle connect(const sdk::DiscoveredDevice&) override {
    return 1;
  }
  void disconnect(sdk::OdinDeviceHandle) override {}
  void callbacks(sdk::OdinDeviceHandle, PacketCallback value) override {
    std::lock_guard<std::mutex> lock(mutex_);
    callback_ = std::move(value);
  }
  Reply start(sdk::OdinDeviceHandle, Channel, const StreamSettings&, uint32_t) override {
    return {};
  }
  Reply close(sdk::OdinDeviceHandle, Channel) override {
    return {};
  }
  void sync(sdk::OdinDeviceHandle, bool, uint32_t) override {}
  Reply execute(sdk::OdinDeviceHandle, const Command& command) override {
    Reply out;
    if (command.kind == CommandKind::SetDeviceMode)
      mode_ = command.mode;
    if (command.kind == CommandKind::Capabilities) {
      for (auto channel : channels()) {
        sdk::OdinSensorCapability cap;
        cap.channel = channel;
        cap.modes.push_back({16, 16, 25, sdk::OdinDataFormat::kImageMjpeg});
        out.capabilities.push_back(cap);
      }
    }
    return out;
  }
  void emit(Channel channel, Packet packet) {
    PacketCallback callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      callback = callback_;
    }
    ASSERT_TRUE(bool(callback));
    callback(channel, std::move(packet));
  }

 private:
  std::atomic<uint8_t> mode_{1};
  std::mutex mutex_;
  PacketCallback callback_;
};

template <class Message>
class Inbox {
 public:
  Inbox(ros::NodeHandle& node, const std::string& topic) {
    subscriber = node.subscribe<Message>(topic, 100, [this](const typename Message::ConstPtr& p) {
      std::lock_guard<std::mutex> lock(mutex_);
      values_.push_back(*p);
    });
  }
  std::vector<Message> values() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return values_;
  }
  ros::Subscriber subscriber;

 private:
  mutable std::mutex mutex_;
  std::vector<Message> values_;
};

DeviceSettings settings() {
  auto value = defaults();
  for (auto& stream : value.streams)
    stream.second.enabled = false;
  value.name = "runtime";
  value.sn = "manual";
  value.worker_threads = 1;
  return value;
}

class Running {
 public:
  explicit Running(DeviceSettings cfg, decoding::Discovery discovery = decoding::discover)
      : node("/runtime_" + std::to_string(++names_)),
        status(node, "status"),
        sdk(std::make_shared<FeedSdk>()),
        driver(node, cfg, sdk, std::move(discovery)) {
    driver.start();
  }
  ~Running() {
    driver.stop();
  }
  bool ready() {
    return until([this] {
      auto v = status.values();
      return !v.empty() && v.back().state == "running";
    });
  }
  ros::NodeHandle node;
  Inbox<odin2_ros_driver::DeviceStatus> status;
  std::shared_ptr<FeedSdk> sdk;
  DeviceDriver driver;

 private:
  static std::atomic<unsigned> names_;
};
std::atomic<unsigned> Running::names_{0};

sdk::OdinPointCloudPacket cloud(uint32_t sequence, uint64_t time) {
  sdk::OdinPointCloudPacket p;
  p.frame_count = sequence;
  p.timestamp = time == UINT64_MAX ? time : time / 1000;
  sdk::OdinRawPoint<float> point;
  point.x = 1000;
  point.y = sequence;
  p.point_count = 1;
  p.payload.resize(sizeof(point));
  std::memcpy(p.payload.data(), &point, sizeof(point));
  return p;
}
float cloudY(const sensor_msgs::PointCloud2& p) {
  float value;
  std::memcpy(&value, p.data.data() + 4, sizeof(value));
  return value;
}

TEST(Runtime, CounterAndTimestampRestartWithoutImuResumesAtFirstPacket) {
  auto cfg = settings();
  cfg.streams.at(Channel::kRawPoint).enabled = true;
  Running device(cfg);
  Inbox<sensor_msgs::PointCloud2> output(device.node, "points_raw");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] { return output.subscriber.getNumPublishers() > 0; }));
  auto initial = device.status.values().back();
  device.sdk->emit(Channel::kRawPoint, cloud(100000, 100000000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 1; }));
  device.sdk->emit(Channel::kRawPoint, cloud(1, 1000000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 2; }));
  device.sdk->emit(Channel::kRawPoint, cloud(2, 1100000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 3; }));
  ASSERT_TRUE(until(
      [&] { return device.status.values().back().clock_resets == initial.clock_resets + 1; }));
  auto state = device.status.values().back();
  EXPECT_EQ(state.reconnects, initial.reconnects);
  EXPECT_FLOAT_EQ(cloudY(output.values()[1]), .001f);
  EXPECT_FLOAT_EQ(cloudY(output.values()[2]), .002f);
}

TEST(Runtime, RejectedDuplicateDoesNotAdvanceTimestampOrSequence) {
  auto cfg = settings();
  cfg.streams.at(Channel::kRawPoint).enabled = true;
  Running device(cfg);
  Inbox<sensor_msgs::PointCloud2> output(device.node, "points_raw");
  ASSERT_TRUE(device.ready());
  device.sdk->emit(Channel::kRawPoint, cloud(10, 10000000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 1; }));
  device.sdk->emit(Channel::kRawPoint, cloud(10, 10900000000ULL));
  device.sdk->emit(Channel::kRawPoint, cloud(11, 10100000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 2; }));
  EXPECT_FLOAT_EQ(cloudY(output.values().back()), .011f);
  device.sdk->emit(Channel::kRawPoint, cloud(12, UINT64_MAX));
  device.sdk->emit(Channel::kRawPoint, cloud(12, 10200000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 3; }));
  EXPECT_FLOAT_EQ(cloudY(output.values().back()), .012f);
}

TEST(Runtime, SequenceWrapAndSmallReorderingDoNotResetEpoch) {
  auto cfg = settings();
  cfg.streams.at(Channel::kRawPoint).enabled = true;
  Running device(cfg);
  Inbox<sensor_msgs::PointCloud2> output(device.node, "points_raw");
  ASSERT_TRUE(device.ready());
  const auto resets = device.status.values().back().clock_resets;
  device.sdk->emit(Channel::kRawPoint, cloud(UINT32_MAX, 10000000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 1; }));
  device.sdk->emit(Channel::kRawPoint, cloud(0, 10100000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 2; }));
  device.sdk->emit(Channel::kRawPoint, cloud(UINT32_MAX, 10050000000ULL));
  device.sdk->emit(Channel::kRawPoint, cloud(1, 10200000000ULL));
  ASSERT_TRUE(until([&] { return output.values().size() == 3; }));
  EXPECT_FLOAT_EQ(cloudY(output.values().back()), .001f);
  EXPECT_EQ(device.status.values().back().clock_resets, resets);
}

decoding::Discovery software() {
  return [](sdk::OdinDataFormat format) {
    auto candidates = decoding::discover(format);
    candidates.erase(std::remove_if(candidates.begin(), candidates.end(),
                                    [](const auto& c) { return c.hardware; }),
                     candidates.end());
    return candidates;
  };
}

// Block inside the decoder boundary while SDK callbacks and other workers can
// invalidate the packet. The guard must die before Running joins its workers.
struct DecodeGate {
  std::atomic<unsigned> entered{0};
  std::atomic<bool> released{false};
};
struct ReleaseDecodeOnExit {
  std::shared_ptr<DecodeGate> gate;
  ~ReleaseDecodeOnExit() {
    gate->released = true;
  }
};
class BlockingDecoder : public decoding::Backend {
 public:
  explicit BlockingDecoder(std::shared_ptr<DecodeGate> gate) : gate_(std::move(gate)) {}
  void send(const std::vector<uint8_t>&, int64_t token) override {
    token_ = token;
  }
  std::vector<decoding::Picture> receive() override {
    if (!token_)
      return {};
    ++gate_->entered;
    while (!gate_->released)
      ros::WallDuration(.001).sleep();
    decoding::Picture picture;
    picture.token = token_;
    picture.image.width = picture.image.height = 2;
    picture.image.encoding = "bgr8";
    picture.image.step = 6;
    picture.image.data.resize(12);
    token_ = 0;
    return {std::move(picture)};
  }

 private:
  std::shared_ptr<DecodeGate> gate_;
  int64_t token_ = 0;
};
decoding::Discovery blockingDecoder(const std::shared_ptr<DecodeGate>& gate) {
  return [gate](sdk::OdinDataFormat) {
    return std::vector<decoding::Candidate>{{"blocking-test", "test", false, [gate] {
                                               return std::make_unique<BlockingDecoder>(gate);
                                             }}};
  };
}
sdk::OdinImagePacket camera(uint32_t sequence, uint64_t timestamp) {
  sdk::OdinImagePacket packet;
  packet.frame_count = sequence;
  packet.timestamp = timestamp == UINT64_MAX ? timestamp : timestamp / 1000;
  packet.payload = {0xff, 0xd8, 0xff, 0xd9};
  return packet;
}

bool diagnosticMatches(const Inbox<diagnostic_msgs::DiagnosticArray>& inbox,
                       const std::string& name, uint8_t level, const std::string& message) {
  const auto arrays = inbox.values();
  for (auto array = arrays.rbegin(); array != arrays.rend(); ++array)
    for (const auto& status : array->status)
      if (status.name.find(name + "/driver") != std::string::npos)
        return status.level == level && status.message.find(message) != std::string::npos &&
               (message.find("decoding on CPU") != std::string::npos ||
                status.message.find("decoding on CPU") == std::string::npos);
  return false;
}

TEST(Runtime, CpuFallbackWarnsAndHardwareRecoveryClearsCurrentWarning) {
  auto cfg = settings();
  cfg.name = "decoder_diagnostics";
  cfg.streams.at(Channel::kRawPoint).enabled = true;
  cfg.streams.at(Channel::kImage0).enabled = true;
  cfg.streams.at(Channel::kImage0).mode.format = sdk::OdinDataFormat::kImageMjpeg;
  auto available = std::make_shared<std::atomic<bool>>(false);
  auto gate = std::make_shared<DecodeGate>();
  gate->released = true;
  decoding::Discovery discovery = [available, gate](sdk::OdinDataFormat) {
    return std::vector<decoding::Candidate>{
        {"jetson/test", "test", true, [available, gate] {
           if (!*available)
             throw std::runtime_error("test hardware unavailable");
           return std::make_unique<BlockingDecoder>(gate);
         }},
        {"cpu/test", "test", false, [gate] { return std::make_unique<BlockingDecoder>(gate); }}};
  };
  Running device(cfg, discovery);
  Inbox<diagnostic_msgs::DiagnosticArray> diagnostics(device.node, "/diagnostics");
  Inbox<sensor_msgs::Image> images(device.node, "camera0/image_raw");
  ASSERT_TRUE(device.ready());
  device.sdk->emit(Channel::kRawPoint, cloud(100000, 100000000000ULL));
  device.sdk->emit(Channel::kImage0, camera(100000, 100000000000ULL));
  ASSERT_TRUE(until([&] { return !images.values().empty(); }));
  ASSERT_TRUE(until([&] { return diagnosticMatches(diagnostics, cfg.name,
      diagnostic_msgs::DiagnosticStatus::WARN, "camera0 decoding on CPU"); }));
  *available = true;
  // A real device-clock epoch reset immediately re-probes hardware without
  // sleeping through the separately covered 30-second candidate cooldown.
  device.sdk->emit(Channel::kRawPoint, cloud(1, 1000000000ULL));
  device.sdk->emit(Channel::kImage0, camera(1, 1000000000ULL));
  ASSERT_TRUE(until([&] { return images.values().size() == 2; }));
  ASSERT_TRUE(until([&] { return diagnosticMatches(diagnostics, cfg.name,
      diagnostic_msgs::DiagnosticStatus::OK, "running"); }));
}

TEST(Runtime, EncodedOnlyAndUninitializedCameraDoNotWarnAboutCpuFallback) {
  auto cfg = settings();
  cfg.name = "encoded_diagnostics";
  cfg.streams.at(Channel::kImage0).enabled = true;
  cfg.streams.at(Channel::kImage0).publish_decoded = false;
  cfg.streams.at(Channel::kImage0).mode.format = sdk::OdinDataFormat::kImageMjpeg;
  cfg.streams.at(Channel::kImage1).enabled = true;
  Running device(cfg, software());
  Inbox<diagnostic_msgs::DiagnosticArray> diagnostics(device.node, "/diagnostics");
  ASSERT_TRUE(device.ready());
  device.sdk->emit(Channel::kImage0, camera(1, 1000000000ULL));
  ASSERT_TRUE(until([&] { return diagnosticMatches(diagnostics, cfg.name,
      diagnostic_msgs::DiagnosticStatus::WARN, "camera1 has no recent data"); }));
}

bool channelMatches(const odin2_ros_driver::DeviceStatus& status, Channel channel,
                    const std::function<bool(const odin2_ros_driver::ChannelStatus&)>& match) {
  const auto found =
      std::find_if(status.channels.begin(), status.channels.end(),
                   [&](const auto& c) { return c.channel == static_cast<uint8_t>(channel); });
  return found != status.channels.end() && match(*found);
}

TEST(Runtime, MjpegCompressedRateDoesNotThrottleEncodedOrDoubleCountPublishedPackets) {
  auto cfg = settings();
  auto& stream = cfg.streams.at(Channel::kImage0);
  stream.enabled = true;
  stream.publish_decoded = false;
  stream.publish_rate = 1;
  Running device(cfg);
  Inbox<odin2_ros_driver::EncodedFrame> encoded(device.node, "camera0/encoded");
  Inbox<sensor_msgs::CompressedImage> compressed(device.node, "camera0/image_raw/compressed");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] {
    return encoded.subscriber.getNumPublishers() && compressed.subscriber.getNumPublishers();
  }));
  for (unsigned i = 0; i < 6; ++i) {
    device.sdk->emit(Channel::kImage0, camera(i + 1, 1000000000ULL + i * 40000000));
    ros::WallDuration(.04).sleep();
  }
  ASSERT_TRUE(until([&] { return encoded.values().size() == 6; }));
  ASSERT_TRUE(until([&] { return !compressed.values().empty(); }));
  EXPECT_EQ(compressed.values().size(), 1u);
  EXPECT_EQ(compressed.values()[0].data, encoded.values()[0].data);
  ASSERT_TRUE(until([&] {
    return channelMatches(device.status.values().back(), Channel::kImage0,
                          [](const auto& c) { return c.published == 6 && c.decoded_frames == 0; });
  }));
}

TEST(Runtime, EpochResetFencesBothInFlightDecodersAndReplacesQueuedRawPacket) {
  auto cfg = settings();
  cfg.worker_threads = 2;
  cfg.streams.at(Channel::kRawPoint).enabled = true;
  for (auto channel : {Channel::kImage0, Channel::kImage1}) {
    auto& stream = cfg.streams.at(channel);
    stream.enabled = true;
    stream.mode.format = sdk::OdinDataFormat::kImageMjpeg;
  }
  auto gate = std::make_shared<DecodeGate>();
  Running device(cfg, blockingDecoder(gate));
  ReleaseDecodeOnExit release{gate};
  Inbox<sensor_msgs::PointCloud2> points(device.node, "points_raw");
  Inbox<sensor_msgs::Image> left(device.node, "camera0/image_raw");
  Inbox<sensor_msgs::Image> right(device.node, "camera1/image_raw");
  Inbox<odin2_ros_driver::EncodedFrame> left_encoded(device.node, "camera0/encoded");
  Inbox<odin2_ros_driver::EncodedFrame> right_encoded(device.node, "camera1/encoded");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] {
    return points.subscriber.getNumPublishers() && left.subscriber.getNumPublishers() &&
           right.subscriber.getNumPublishers() && left_encoded.subscriber.getNumPublishers() &&
           right_encoded.subscriber.getNumPublishers();
  }));
  const auto initial = device.status.values().back();
  device.sdk->emit(Channel::kRawPoint, cloud(100000, 100000000000ULL));
  ASSERT_TRUE(until([&] { return points.values().size() == 1; }));
  device.sdk->emit(Channel::kImage0, camera(100000, 100000000000ULL));
  device.sdk->emit(Channel::kImage1, camera(100000, 100000000000ULL));
  ASSERT_TRUE(until([&] { return gate->entered == 2; }));

  // Both workers are occupied, so this old raw packet must remain queued.
  device.sdk->emit(Channel::kRawPoint, cloud(100001, 100100000000ULL));
  ASSERT_TRUE(until([&] {
    return channelMatches(device.status.values().back(), Channel::kRawPoint,
                          [](const auto& c) { return c.received == 2 && c.queue_depth == 1; });
  }));
  // Ingress commits the reset synchronously without waiting for either worker.
  device.sdk->emit(Channel::kRawPoint, cloud(1, 1000000000ULL));
  ASSERT_TRUE(until([&] {
    const auto latest = device.status.values().back();
    return latest.clock_resets == initial.clock_resets + 1 &&
           channelMatches(latest, Channel::kRawPoint,
                          [](const auto& c) { return c.received == 3 && c.queue_depth == 1; });
  }));
  device.sdk->emit(Channel::kImage0, camera(1, 1000000000ULL));
  device.sdk->emit(Channel::kImage1, camera(1, 1000000000ULL));
  gate->released = true;
  ASSERT_TRUE(until([&] {
    const auto l = left.values(), r = right.values();
    const auto le = left_encoded.values(), re = right_encoded.values();
    const auto p = points.values();
    return !l.empty() && !r.empty() && !le.empty() && le.back().frame_count == 1 && !re.empty() &&
           re.back().frame_count == 1 && l.back().header.stamp == le.back().header.stamp &&
           r.back().header.stamp == re.back().header.stamp && p.size() >= 2 &&
           cloudY(p.back()) == .001f;
  }));
  EXPECT_EQ(left.values().size(), 1u);
  EXPECT_EQ(right.values().size(), 1u);
  EXPECT_EQ(left_encoded.values().size(), 1u);
  EXPECT_EQ(right_encoded.values().size(), 1u);
  ASSERT_EQ(points.values().size(), 2u);
  EXPECT_FLOAT_EQ(cloudY(points.values().back()), .001f);
  EXPECT_EQ(device.status.values().back().clock_resets, initial.clock_resets + 1);
  EXPECT_EQ(device.status.values().back().reconnects, initial.reconnects);
}

TEST(Runtime, ForwardSequenceGapFencesInFlightDecodeAndPublishesFreshIndependentFrame) {
  auto cfg = settings();
  auto& stream = cfg.streams.at(Channel::kImage0);
  stream.enabled = true;
  stream.mode.format = sdk::OdinDataFormat::kImageMjpeg;
  auto gate = std::make_shared<DecodeGate>();
  Running device(cfg, blockingDecoder(gate));
  ReleaseDecodeOnExit release{gate};
  Inbox<sensor_msgs::Image> images(device.node, "camera0/image_raw");
  Inbox<odin2_ros_driver::EncodedFrame> encoded(device.node, "camera0/encoded");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] {
    return images.subscriber.getNumPublishers() && encoded.subscriber.getNumPublishers();
  }));
  const auto initial = device.status.values().back();
  device.sdk->emit(Channel::kImage0, camera(10, 10000000000ULL));
  ASSERT_TRUE(until([&] { return gate->entered == 1; }));
  device.sdk->emit(Channel::kImage0, camera(12, 10100000000ULL));
  ASSERT_TRUE(until([&] {
    return channelMatches(device.status.values().back(), Channel::kImage0,
                          [](const auto& c) { return c.sequence_gaps == 1 && c.queue_depth == 1; });
  }));
  gate->released = true;
  ASSERT_TRUE(until([&] {
    const auto i = images.values();
    const auto e = encoded.values();
    return !i.empty() && !e.empty() && e.back().frame_count == 12 &&
           i.back().header.stamp == e.back().header.stamp;
  }));
  EXPECT_EQ(images.values().size(), 1u);
  EXPECT_EQ(encoded.values().size(), 1u);
  EXPECT_EQ(device.status.values().back().clock_resets, initial.clock_resets);
  EXPECT_EQ(device.status.values().back().reconnects, initial.reconnects);
}

OdomEnvelope odometry(uint8_t source, uint32_t seq, uint64_t us) {
  sdk::OdinOdomPacket p;
  p.frame_count = seq;
  p.timestamp = us;
  p.data_count = 0;
  sdk::OdinOdomData value{};
  value.pos[0] = 1000000;
  value.orient[3] = 1000000;
  value.type = source;
  p.payload.resize(sizeof(value));
  std::memcpy(p.payload.data(), &value, sizeof(value));
  return {p, static_cast<sdk::OdomSourceType>(source)};
}
TEST(Runtime, MultiplexedOdometrySourcesKeepIndependentSequenceAndTime) {
  auto cfg = settings();
  cfg.streams.at(Channel::kOdom).enabled = true;
  Running device(cfg);
  Inbox<nav_msgs::Odometry> lf(device.node, "odom_lf"), hf(device.node, "odom_hf");
  Inbox<nav_msgs::Odometry> cam(device.node, "odom_lidar2cam"), imu(device.node, "odom_lidar2imu");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] {
    return lf.subscriber.getNumPublishers() && hf.subscriber.getNumPublishers() &&
           cam.subscriber.getNumPublishers() && imu.subscriber.getNumPublishers();
  }));
  std::vector<std::thread> feeds;
  for (uint8_t type = 0; type < 5; ++type)
    feeds.emplace_back([&,type] {
      for (uint32_t frame = 1; frame <= 2; ++frame)
        device.sdk->emit(Channel::kOdom, odometry(type, frame, 1000000 + type * 50 + frame * 100));
    });
  for (auto& feed : feeds) feed.join();
  ASSERT_TRUE(until([&] {
    return lf.values().size() == 2 && hf.values().size() == 2 &&
           cam.values().size() == 2 && imu.values().size() == 2;
  }));
  EXPECT_EQ(lf.values()[0].child_frame_id, "odin2/imu");
  EXPECT_EQ(cam.values()[0].header.frame_id, "odin2/lidar");
  EXPECT_EQ(cam.values()[0].child_frame_id, "odin2/camera0");
  EXPECT_EQ(imu.values()[0].child_frame_id, "odin2/imu");
  EXPECT_DOUBLE_EQ(lf.values()[0].pose.pose.position.x, 1);
  ASSERT_TRUE(until([&] {
    return channelMatches(device.status.values().back(), Channel::kOdom,
                          [](const auto& c) { return c.received == 10 && c.out_of_order == 0; });
  }));
}
TEST(Runtime, UnsequencedZeroFrameCountHighFrequencyOdometryAdvancesByTimestamp) {
  auto cfg = settings();
  cfg.streams.at(Channel::kOdom).enabled = true;
  Running device(cfg);
  Inbox<nav_msgs::Odometry> hf(device.node, "odom_hf"), lf(device.node, "odom_lf");
  Inbox<odin2_ros_driver::OdomPacket> hf_sdk(device.node, "odom_hf/sdk");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] {
    return hf.subscriber.getNumPublishers() && hf_sdk.subscriber.getNumPublishers() &&
           lf.subscriber.getNumPublishers();
  }));
  for (uint64_t timestamp : {1000000ULL, 1002500ULL, 1005000ULL})
    device.sdk->emit(Channel::kOdom, odometry(1, 0, timestamp));
  ASSERT_TRUE(until([&] {
    return hf.values().size() == 3 && hf_sdk.values().size() == 3 &&
           channelMatches(device.status.values().back(), Channel::kOdom, [](const auto& c) {
             return c.received == 3 && c.published == 3 && c.out_of_order == 0 &&
                    c.sequence_gaps == 0;
           });
  }));
  const auto messages = hf_sdk.values();
  for (const auto& message : messages) {
    EXPECT_EQ(message.frame_count, 0u);
    EXPECT_EQ(message.source_type, 1u);
  }
  EXPECT_LT(messages[0].header.stamp, messages[1].header.stamp);
  EXPECT_LT(messages[1].header.stamp, messages[2].header.stamp);

  device.sdk->emit(Channel::kOdom, odometry(1, 0, 1005000));  // Exact duplicate.
  device.sdk->emit(Channel::kOdom, odometry(1, 0, 1003000));  // Older timestamp.
  ASSERT_TRUE(until([&] {
    return channelMatches(device.status.values().back(), Channel::kOdom,
                          [](const auto& c) { return c.received == 5 && c.out_of_order == 2; });
  }));
  EXPECT_EQ(hf.values().size(), 3u);
  EXPECT_EQ(hf_sdk.values().size(), 3u);

  device.sdk->emit(Channel::kOdom, odometry(0, 10, 1010000));
  device.sdk->emit(Channel::kOdom, odometry(0, 10, 1020000));  // Nonzero sequence still deduplicated.
  ASSERT_TRUE(until([&] {
    return lf.values().size() == 1 &&
           channelMatches(device.status.values().back(), Channel::kOdom, [](const auto& c) {
             return c.received == 7 && c.published == 4 && c.out_of_order == 3 &&
                    c.sequence_gaps == 0;
           });
  }));
}
TEST(Runtime, OdometryRateGateDoesNotSuppressOtherSources) {
  auto cfg = settings();
  cfg.streams.at(Channel::kOdom).enabled = true;
  cfg.streams.at(Channel::kOdom).publish_rate = 1;
  Running device(cfg);
  Inbox<nav_msgs::Odometry> lf(device.node, "odom_lf"), hf(device.node, "odom_hf");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] { return lf.subscriber.getNumPublishers() && hf.subscriber.getNumPublishers(); }));
  device.sdk->emit(Channel::kOdom, odometry(0,1,1000000));
  device.sdk->emit(Channel::kOdom, odometry(1,1,1000000));
  ASSERT_TRUE(until([&] { return lf.values().size() == 1 && hf.values().size() == 1; }));
}
bool sawTransform(const Inbox<tf2_msgs::TFMessage>& inbox, const std::string& parent,
                  const std::string& child) {
  for (const auto& m : inbox.values())
    for (const auto& t : m.transforms)
      if (t.header.frame_id == parent && t.child_frame_id == child) return true;
  return false;
}
TEST(Runtime, TfBroadcastIsDisabledByDefault) {
  auto cfg = settings();
  ASSERT_FALSE(cfg.broadcast_tf);
  cfg.tf_prefix = "disabled_tf_case";
  cfg.streams.at(Channel::kOdom).enabled = true;
  Running device(cfg);
  Inbox<tf2_msgs::TFMessage> tf(device.node, "/tf");
  Inbox<nav_msgs::Odometry> lf(device.node, "odom_lf");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] { return lf.subscriber.getNumPublishers() && tf.subscriber.getNumPublishers(); }));
  device.sdk->emit(Channel::kOdom, odometry(0,1,1000000));
  device.sdk->emit(Channel::kOdom, odometry(4,1,1000000));
  ASSERT_TRUE(until([&] { return !lf.values().empty(); }));
  ros::WallDuration(.1).sleep();
  EXPECT_FALSE(sawTransform(tf, "disabled_tf_case/odom", "disabled_tf_case/imu"));
  EXPECT_FALSE(sawTransform(tf, "disabled_tf_case/odom", "disabled_tf_case/map"));
}
TEST(Runtime, ExplicitTfBroadcastPublishesOdomToImuAndOdomToMap) {
  auto cfg = settings();
  cfg.broadcast_tf = true;
  cfg.tf_prefix = "enabled_tf_case";
  cfg.streams.at(Channel::kOdom).enabled = true;
  Running device(cfg);
  Inbox<tf2_msgs::TFMessage> tf(device.node, "/tf");
  ASSERT_TRUE(device.ready());
  ASSERT_TRUE(until([&] { return tf.subscriber.getNumPublishers(); }));
  device.sdk->emit(Channel::kOdom, odometry(0,1,1000000));
  device.sdk->emit(Channel::kOdom, odometry(4,1,1000000));
  EXPECT_TRUE(until([&] {
    return sawTransform(tf, "enabled_tf_case/odom", "enabled_tf_case/imu") &&
           sawTransform(tf, "enabled_tf_case/odom", "enabled_tf_case/map");
  }));
}
}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "runtime_regressions");
  ros::AsyncSpinner spinner(4);
  spinner.start();
  return RUN_ALL_TESTS();
}
