#include <dynamic_reconfigure/Reconfigure.h>
#include <gtest/gtest.h>
#include <odin2_ros_driver/GetDeviceInfo.h>
#include <odin2_ros_driver/GetNetwork.h>
#include <odin2_ros_driver/SetMode.h>
#include <odin2_ros_driver/SetNetwork.h>
#include <odin2_ros_driver/SetStream.h>
#include <XmlRpcValue.h>
#include <atomic>
#include <algorithm>
#include <chrono>
#include <thread>
#include "odin2_ros_driver/driver.hpp"
namespace {
using namespace odin_driver;
namespace msg = odin2_ros_driver;
class RecordingSdk final : public SdkFacade {
 public:
  std::mutex mutex;
  std::vector<Command> calls;
  std::atomic<unsigned> connections{0};
  std::atomic<bool> fail_next_start{false}, fail_all_starts{false};
  std::atomic<bool> fail_mode{false}, fail_sensor{false}, fail_network_read{false};
  sdk::NetworkAttribute network;
  std::vector<sdk::DiscoveredDevice> discover(uint32_t) override {
    sdk::DiscoveredDevice d; d.sn = "CONTROL"; return {d};
  }
  uint32_t connect(const sdk::DiscoveredDevice&) override { return ++connections; }
  void disconnect(uint32_t) override {}
  void callbacks(uint32_t, PacketCallback) override {}
  Reply start(uint32_t, Channel, const StreamSettings&, uint32_t) override {
    Reply r;
    if (fail_next_start.exchange(false) || fail_all_starts) {
      r.code = sdk::OdinResult::kCommunicationError;
      r.message = "injected stream failure";
    }
    return r;
  }
  Reply close(uint32_t, Channel) override { return {}; }
  void sync(uint32_t, bool, uint32_t) override {}
  Reply execute(uint32_t, const Command& c) override {
    std::lock_guard<std::mutex> lock(mutex);
    calls.push_back(c);
    Reply r;
    r.firmware = "mock-2.0.3";
    if (c.kind == CommandKind::Capabilities || c.kind == CommandKind::Info) {
      for (auto channel : channels()) {
        sdk::OdinSensorCapability cap;
        cap.channel = channel;
        if (isCamera(channel)) cap.modes.push_back({16,16,10,sdk::OdinDataFormat::kImageMjpeg});
        r.capabilities.push_back(cap);
      }
    }
    if ((c.kind == CommandKind::SetDeviceMode && fail_mode) ||
        (c.kind == CommandKind::SetSensorMode && fail_sensor) ||
        (c.kind == CommandKind::GetNetwork && fail_network_read))
      r.code = sdk::OdinResult::kTimeout;
    if (c.kind == CommandKind::SetNetwork) network = c.network;
    r.network = network;
    return r;
  }
};
class Controls : public testing::Test {
 protected:
  std::shared_ptr<RecordingSdk> sdk = std::make_shared<RecordingSdk>();
  std::unique_ptr<DeviceDriver> driver;
  std::unique_ptr<ros::AsyncSpinner> spinner;
  std::string ns;
  static bool wait(std::function<bool()> predicate) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(6);
    do {
      if (predicate()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    } while (std::chrono::steady_clock::now() < end);
    return false;
  }
  void SetUp() override {
    static unsigned serial = 0;
    ns = "/control_" + std::to_string(++serial);
    auto cfg = defaults(); cfg.sn = "CONTROL";
    for (auto& p : cfg.streams) p.second.enabled = false;
    driver = std::make_unique<DeviceDriver>(ros::NodeHandle(ns), cfg, sdk);
    spinner = std::make_unique<ros::AsyncSpinner>(4);
    spinner->start(); driver->start();
    ASSERT_TRUE(wait([&] {
      msg::GetDeviceInfo info;
      return ros::service::call(ns + "/get_device_info", info) && info.response.result.success;
    }));
  }
  void TearDown() override {
    driver->stop(); driver.reset(); spinner->stop(); ros::param::del(ns);
  }
  msg::SetStream stream(bool enabled, double rate = 0) {
    msg::SetStream c;
    c.request.config.channel = static_cast<uint8_t>(Channel::kRawPoint);
    c.request.config.enabled = enabled;
    c.request.config.format = static_cast<uint8_t>(sdk::OdinDataFormat::kUnknown);
    c.request.config.publish_rate = rate;
    EXPECT_TRUE(ros::service::call(ns + "/set_stream", c));
    return c;
  }
};
TEST_F(Controls, StreamFailureRestoresPreviousConfiguration) {
  auto a = stream(true); ASSERT_TRUE(a.response.result.success);
  sdk->fail_next_start = true;
  auto failed = stream(true, 5);
  EXPECT_FALSE(failed.response.result.success);
  EXPECT_EQ(failed.response.effective.publish_rate, 0);
  EXPECT_NE(failed.response.result.message.find("restored"), std::string::npos);
  EXPECT_TRUE(stream(true, 3).response.result.success);
}
TEST_F(Controls, FailedRollbackBlocksReadyUntilReconnectRecovers) {
  ASSERT_TRUE(stream(true).response.result.success);
  sdk->fail_all_starts = true;
  auto failed = stream(true, 5);
  EXPECT_FALSE(failed.response.result.success);
  EXPECT_NE(failed.response.result.message.find("rollback failed"), std::string::npos);
  msg::GetDeviceInfo info;
  ASSERT_TRUE(ros::service::call(ns + "/get_device_info", info));
  EXPECT_FALSE(info.response.result.success);
  sdk->fail_all_starts = false;
  EXPECT_TRUE(wait([&] { return ros::service::call(ns + "/get_device_info", info) && info.response.result.success; }));
}
TEST_F(Controls, ModeBoundsAndSuccessfulWriteState) {
  for (const auto& item : std::vector<std::pair<std::string,uint8_t>>{{"set_device_mode",2},{"set_sensor_mode",3}}) {
    msg::SetMode c;
    c.request.mode = item.second + 1;
    ASSERT_TRUE(ros::service::call(ns + "/" + item.first, c));
    EXPECT_FALSE(c.response.result.success);
    c.request.mode = item.second;
    ASSERT_TRUE(ros::service::call(ns + "/" + item.first, c));
    EXPECT_TRUE(c.response.result.success);
    EXPECT_EQ(c.response.effective_mode, item.second);
  }
  sdk->fail_sensor = true;
  msg::SetMode c; c.request.mode = 2;
  ASSERT_TRUE(ros::service::call(ns + "/set_sensor_mode", c));
  EXPECT_FALSE(c.response.result.success);
  EXPECT_EQ(c.response.effective_mode, 3);
  for (const auto& name : {"get_device_mode","get_sensor_mode","get_channel_config","get_ptp_status","get_adaptive","set_filters","send_algo_data"})
    EXPECT_FALSE(ros::service::exists(ns + "/" + name, false));
}
TEST_F(Controls, NetworkValidationAndReadbackFailureAreReported) {
  msg::SetNetwork c;
  c.request.network.ip_address = "999.0.0.1";
  ASSERT_TRUE(ros::service::call(ns + "/set_network", c));
  EXPECT_FALSE(c.response.result.success);
  c.request.network.ip_address = "192.168.1.51";
  c.request.network.netmask = "255.255.255.0";
  c.request.network.gateway = "192.168.1.1";
  ASSERT_TRUE(ros::service::call(ns + "/set_network", c));
  EXPECT_TRUE(c.response.result.success);
  EXPECT_TRUE(c.response.reboot_required);
  EXPECT_EQ(c.response.effective.ip_address, c.request.network.ip_address);
  sdk->fail_network_read = true;
  ASSERT_TRUE(ros::service::call(ns + "/set_network", c));
  EXPECT_FALSE(c.response.result.success);
}
TEST_F(Controls, DynamicConfigurationHasSixChannelsAndRollsBackFailedBatch) {
  dynamic_reconfigure::Reconfigure c;
  dynamic_reconfigure::BoolParameter flag; flag.name = "raw_point_enabled"; flag.value = true;
  c.request.config.bools.push_back(flag);
  sdk->fail_next_start = true;
  ASSERT_TRUE(ros::service::call(ns + "/set_parameters", c));
  EXPECT_EQ(c.response.config.bools.size(), 6u);
  for (const auto& p : c.response.config.bools)
    if (p.name == "raw_point_enabled") EXPECT_FALSE(p.value);
  ASSERT_TRUE(ros::service::call(ns + "/set_parameters", c));
  for (const auto& p : c.response.config.bools)
    if (p.name == "raw_point_enabled") EXPECT_TRUE(p.value);
}
TEST_F(Controls, RemovedYamlAndInvalidFormatOrFpsAreRejected) {
  ros::NodeHandle node(ns + "/config");
  for (const auto& key : {"filters","telemetry","h264","fps"}) {
    XmlRpc::XmlRpcValue devices;
    devices[0]["name"] = "configured";
    devices[0]["sn"] = "CONTROL";
    if (std::string(key) == "filters") devices[0]["filters"]["cdf_percentile"] = 7000;
    else if (std::string(key) == "telemetry") devices[0]["streams"]["telemetry"]["enabled"] = true;
    else if (std::string(key) == "h264") devices[0]["streams"]["camera0"]["format"] = "h264";
    else devices[0]["streams"]["camera0"]["fps"] = 256;
    node.setParam("devices", devices);
    EXPECT_THROW(loadConfig(node), std::exception) << key;
  }
}
}  // namespace
int main(int argc, char** argv) {
  ros::init(argc, argv, "control_tests");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
