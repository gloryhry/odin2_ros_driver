#include <arpa/inet.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <sys/socket.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <vector>

#include "OdinProtocol.hpp"
#include "odin_command_channel.h"
#include "odin2_ros_driver/sdk.hpp"

namespace {
class ScopedTcpPortCollision;
thread_local ScopedTcpPortCollision* tcp_port_collision = nullptr;

// Occupy the actual TCP candidate after the SDK's UDP-only availability probe.
// The hook is local to this test thread and never changes production linkage.
class ScopedTcpPortCollision {
 public:
  explicit ScopedTcpPortCollision(unsigned count) : remaining_(count) {
    tcp_port_collision = this;
  }
  ~ScopedTcpPortCollision() {
    tcp_port_collision = nullptr;
    for (int fd : sockets_)
      close(fd);
  }
  ScopedTcpPortCollision(const ScopedTcpPortCollision&) = delete;
  ScopedTcpPortCollision& operator=(const ScopedTcpPortCollision&) = delete;

  void beforeBind(int fd, const sockaddr* address, socklen_t length) {
    if (!remaining_ || !address || length < sizeof(sockaddr_in) || address->sa_family != AF_INET)
      return;
    int type = 0;
    socklen_t size = sizeof(type);
    if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) || type != SOCK_STREAM)
      return;
    ++attempts;
    const auto port = ntohs(reinterpret_cast<const sockaddr_in*>(address)->sin_port);
    for (uint16_t reserved : ports)
      if (reserved == port)
        return;
    int blocker = socket(AF_INET, SOCK_STREAM, 0);
    int reuse = 1;
    if (blocker < 0 || setsockopt(blocker, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse))) {
      if (blocker >= 0)
        close(blocker);
      setup_failed = true;
      return;
    }
    if (syscall(SYS_bind, blocker, address, length)) {
      const int error = errno;
      close(blocker);
      if (error != EADDRINUSE)
        setup_failed = true;
      return;
    }
    if (listen(blocker, 1)) {
      close(blocker);
      setup_failed = true;
      return;
    }
    --remaining_;
    sockets_.push_back(blocker);
    ports.push_back(port);
  }

  bool setup_failed = false;
  unsigned attempts = 0;
  std::vector<uint16_t> ports;

 private:
  unsigned remaining_;
  std::vector<int> sockets_;
};
}  // namespace

// Executable interposition also reaches the SDK inside a shared driver core;
// --wrap=bind on this executable alone would not wrap that shared-library call.
extern "C" int bind(int fd, const sockaddr* address, socklen_t length) noexcept {
  if (tcp_port_collision)
    tcp_port_collision->beforeBind(fd, address, length);
  return static_cast<int>(syscall(SYS_bind, fd, address, length));
}

namespace {
using namespace odin_driver;

// Deliver a complete ACK inside Send(), before it returns to the caller.
// This forces the same ordering as a fast TCP reply without scheduler delays.
class ImmediateReplyTransport final : public sdk::ITransport {
 public:
  int send_result = 0;
  std::chrono::milliseconds send_delay{0};
  bool Open(const sdk::ITransportAddress&) override { return true; }
  void SetRemoteTarget(const sdk::ITransportAddress&) override {}
  void Close() override {}
  bool IsOpen() const override { return true; }
  void SetReceiveCallback(sdk::TransportReceiveCallback callback) override {
    callback_ = std::move(callback);
  }
  bool StartReceiving() override { return true; }
  void StopReceiving() override {}
  const char* GetTransportName() const override { return "immediate-test-reply"; }
  int Send(const uint8_t* data, size_t size) override {
    std::this_thread::sleep_for(send_delay);
    if (send_result < 0)
      return send_result == -1 ? -1 : static_cast<int>(size) - 1;
    sdk::OdinProtocolV1 protocol;
    std::unique_ptr<sdk::IPacket> request;
    if (protocol.Parse(data, size, request) <= 0 || !request)
      return -1;
    const uint8_t payload[]{0, 0x23, 0x45, 0xAB, 0xCD};
    sdk::OdinPacket ack(request->GetCommandId(), request->GetSequence(), 1, 1,
                        payload, sizeof(payload));
    std::vector<uint8_t> output;
    protocol.Pack(ack, output);
    callback_(output.data(), output.size(), sdk::NetworkAddress("127.0.0.1", 60001));
    return static_cast<int>(size);
  }

 private:
  sdk::TransportReceiveCallback callback_;
};

TEST(SdkCommand, ReplyBeforeSendReturnsCompletesRequest) {
  sdk::CommandChannel channel(std::make_unique<sdk::OdinProtocolV1>(),
                              std::make_unique<ImmediateReplyTransport>());
  ASSERT_TRUE(channel.Start({}));
  sdk::OdinCommandSyncResponse response;
  ASSERT_TRUE(channel.SendSync(0x35, {}, response, 1000));
  EXPECT_EQ(response.result, sdk::OdinResult::kOk);
  EXPECT_EQ(response.response.payload, (std::vector<uint8_t>{0, 0x23, 0x45, 0xAB, 0xCD}));
}

TEST(SdkCommand, FailedOrPartialSendDoesNotLeavePendingCallback) {
  for (int failure : {-1, -2}) {
    auto transport = std::make_unique<ImmediateReplyTransport>();
    transport->send_result = failure;
    transport->send_delay = std::chrono::milliseconds(250);
    sdk::CommandChannel channel(std::make_unique<sdk::OdinProtocolV1>(), std::move(transport));
    ASSERT_TRUE(channel.Start({}));
    unsigned callbacks = 0;
    auto callback = [](sdk::OdinResult, const sdk::OdinCommandResponse*, void* user) {
      ++*static_cast<unsigned*>(user);
    };
    EXPECT_FALSE(channel.SendAsync(0x35, {}, callback, &callbacks, 100));
    channel.Stop();
    EXPECT_EQ(callbacks, 0u);
  }
}

int listener(uint16_t port) {
  int fd = socket(AF_INET, SOCK_STREAM, 0);
  int reuse = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  addr.sin_port = htons(port);
  if (bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) || listen(fd, 4)) {
    close(fd);
    throw std::runtime_error("cannot open mock firmware port");
  }
  return fd;
}

// Uses the real SDK command/data sockets. Like the supplied SDK firmware, TCP subscribe
// connects immediately and returns failure if the host is not listening.
class Firmware {
 public:
  std::atomic<bool> reject_camera{false};
  std::atomic<uint16_t> camera_port{0};
  std::atomic<unsigned> camera_connections{0};
  std::atomic<uint16_t> suppress_reply{0xFFFF};
  Firmware() : command_(listener(60001)), heartbeat_(listener(60002)) {
    command_thread_ = std::thread([this] { serve(command_); });
    heartbeat_thread_ = std::thread([this] { serve(heartbeat_); });
  }
  ~Firmware() {
    stopping_ = true;
    command_thread_.join();
    heartbeat_thread_.join();
    close(command_);
    close(heartbeat_);
  }

 private:
  int command_, heartbeat_;
  std::atomic<bool> stopping_{false};
  std::thread command_thread_, heartbeat_thread_;

  bool readable(int fd) {
    pollfd p{fd, POLLIN, 0};
    return poll(&p, 1, 20) > 0;
  }
  void serve(int server) {
    while (!stopping_) {
      if (!readable(server))
        continue;
      int fd = accept(server, nullptr, nullptr);
      if (fd < 0)
        continue;
      sdk::OdinProtocolV1 protocol;
      std::vector<uint8_t> input;
      while (!stopping_) {
        if (!readable(fd))
          continue;
        uint8_t bytes[4096];
        auto size = recv(fd, bytes, sizeof(bytes), 0);
        if (size <= 0)
          break;
        input.insert(input.end(), bytes, bytes + size);
        while (!input.empty()) {
          std::unique_ptr<sdk::IPacket> request;
          int used = protocol.Parse(input.data(), input.size(), request);
          if (used <= 0)
            break;
          input.erase(input.begin(), input.begin() + used);
          std::vector<uint8_t> reply{0};
          if (request->GetCommandId() == 6)
            reply[0] = subscribe(request->GetPayload(), request->GetPayloadSize());
          if (request->GetCommandId() == 2) reply = {0,2,0,3};
          if (request->GetCommandId() == suppress_reply) {
            suppress_reply = 0xFFFF;
            continue;
          }
          sdk::OdinPacket ack(request->GetCommandId(), request->GetSequence(), 1, 1, reply.data(),
                              reply.size());
          std::vector<uint8_t> output;
          protocol.Pack(ack, output);
          send(fd, output.data(), output.size(), MSG_NOSIGNAL);
        }
      }
      close(fd);
    }
  }
  uint8_t subscribe(const uint8_t* data, size_t size) {
    if (!size)
      return 2;
    uint8_t channel = data[0], transport = 0;
    uint16_t port = 0;
    for (size_t i = 1; i + 2 <= size;) {
      uint8_t type = data[i++], length = data[i++];
      if (i + length > size)
        return 2;
      if (type == 1 && length == 2)
        port = (uint16_t(data[i]) << 8) | data[i + 1];
      if (type == 2 && length == 1)
        transport = data[i];
      i += length;
    }
    if (!port)
      return 0;
    if (transport != 1)
      return 0;
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(port);
    bool connected = connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
    close(fd);
    if (channel == 16 || channel == 17) {
      camera_port = port;
      if (connected)
        ++camera_connections;
      if (reject_camera)
        return 1;
    }
    return connected ? 0 : 1;
  }
};

sdk::DiscoveredDevice descriptor() {
  sdk::DiscoveredDevice device;
  device.sn = "TCP-regression";
  device.model = "ODIN2";
  device.network.ip_address = "127.0.0.1";
  device.host_ip = "127.0.0.1";
  return device;
}

TEST(SdkStream, TcpListenerExistsBeforeDeviceAcknowledgesSubscription) {
  Firmware firmware;
  auto sdk = makeLiveSdk();
  auto handle = sdk->connect(descriptor());
  ASSERT_NE(handle, 0u);
  auto settings = defaults().streams.at(Channel::kImage0);
  settings.enabled = true;
  auto reply = sdk->start(handle, Channel::kImage0, settings, 1000);
  EXPECT_TRUE(reply.ok()) << reply.message;
  EXPECT_EQ(firmware.camera_connections, 1u);
  sdk->close(handle, Channel::kImage0);
  sdk->disconnect(handle);
}

TEST(SdkStream, TcpPortCollisionSelectsAnotherPortBeforeSubscribing) {
  Firmware firmware;
  auto sdk = makeLiveSdk();
  auto handle = sdk->connect(descriptor());
  ASSERT_NE(handle, 0u);
  auto settings = defaults().streams.at(Channel::kImage0);
  settings.enabled = true;
  {
    ScopedTcpPortCollision collision(1);
    auto reply = sdk->start(handle, Channel::kImage0, settings, 1000);
    ASSERT_FALSE(collision.setup_failed);
    ASSERT_EQ(collision.ports.size(), 1u);
    EXPECT_TRUE(reply.ok()) << reply.message;
    EXPECT_EQ(firmware.camera_connections, 1u);
    EXPECT_NE(firmware.camera_port, collision.ports.front());
  }
  sdk->close(handle, Channel::kImage0);
  sdk->disconnect(handle);
}

TEST(SdkStream, PersistentTcpPortCollisionsAreBoundedAndAllowRetry) {
  Firmware firmware;
  auto sdk = makeLiveSdk();
  auto handle = sdk->connect(descriptor());
  ASSERT_NE(handle, 0u);
  auto settings = defaults().streams.at(Channel::kImage0);
  settings.enabled = true;
  {
    ScopedTcpPortCollision collision(32);
    auto reply = sdk->start(handle, Channel::kImage0, settings, 1000);
    EXPECT_EQ(reply.code, sdk::OdinResult::kSocketError);
    ASSERT_FALSE(collision.setup_failed);
    EXPECT_GT(collision.attempts, 1u);
    EXPECT_LT(collision.attempts, 32u);
    EXPECT_EQ(firmware.camera_connections, 0u);
  }
  EXPECT_TRUE(sdk->start(handle, Channel::kImage0, settings, 1000).ok());
  EXPECT_EQ(firmware.camera_connections, 1u);
  sdk->close(handle, Channel::kImage0);
  sdk->disconnect(handle);
}

TEST(SdkStream, RejectedSubscriptionClosesListenerAndAllowsRetry) {
  Firmware firmware;
  auto sdk = makeLiveSdk();
  auto handle = sdk->connect(descriptor());
  ASSERT_NE(handle, 0u);
  auto settings = defaults().streams.at(Channel::kImage0);
  settings.enabled = true;
  firmware.reject_camera = true;
  EXPECT_FALSE(sdk->start(handle, Channel::kImage0, settings, 1000).ok());
  EXPECT_EQ(firmware.camera_connections, 1u);
  int released = -1;
  EXPECT_NO_THROW(released = listener(firmware.camera_port));
  if (released >= 0)
    close(released);
  firmware.reject_camera = false;
  EXPECT_TRUE(sdk->start(handle, Channel::kImage0, settings, 1000).ok());
  EXPECT_EQ(firmware.camera_connections, 2u);
  sdk->close(handle, Channel::kImage0);
  sdk->disconnect(handle);
}

TEST(SdkStream, CommandTimeoutPreservesResultForStreamsAndCapability) {
  Firmware firmware;
  auto sdk = makeLiveSdk();
  const auto handle = sdk->connect(descriptor());
  ASSERT_NE(handle, 0u);
  auto settings = defaults().streams.at(Channel::kImage0);
  settings.enabled = true;
  firmware.suppress_reply = 6;
  EXPECT_EQ(sdk->start(handle, Channel::kImage0, settings, 500).code, sdk::OdinResult::kTimeout);
  firmware.suppress_reply = 6;
  EXPECT_EQ(sdk::CloseStream(handle, Channel::kImage0, 500), sdk::OdinResult::kTimeout);
  firmware.suppress_reply = 3;
  std::vector<sdk::OdinSensorCapability> caps;
  EXPECT_EQ(sdk::GetSensorCapability(handle, caps, {}, 500), sdk::OdinResult::kTimeout);
  firmware.suppress_reply = 0xFFFF;
  sdk->disconnect(handle);
}
}  // namespace

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
