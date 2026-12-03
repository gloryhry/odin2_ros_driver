#include "odin2_ros_driver/decoder.hpp"

#include <algorithm>
#include <map>
#include <optional>

namespace {
std::pair<uint16_t, uint16_t> jpegDimensions(const std::vector<uint8_t>& bytes) {
  if (bytes.size() < 4 || bytes[0] != 0xff || bytes[1] != 0xd8) return {};
  size_t i = 2;
  while (i + 3 < bytes.size()) {
    if (bytes[i++] != 0xff) return {};
    while (i < bytes.size() && bytes[i] == 0xff) ++i;
    if (i >= bytes.size()) return {};
    const uint8_t marker = bytes[i++];
    if (marker == 0xd9 || marker == 0xda) return {};
    if (marker == 0x01 || (marker >= 0xd0 && marker <= 0xd7)) continue;
    if (i + 2 > bytes.size()) return {};
    const size_t size = (size_t(bytes[i]) << 8) | bytes[i + 1];
    if (size < 2 || size > bytes.size() - i) return {};
    if ((marker == 0xc0 || marker == 0xc1 || marker == 0xc2) && size >= 8) {
      const auto height = uint16_t((uint16_t(bytes[i + 3]) << 8) | bytes[i + 4]);
      const auto width = uint16_t((uint16_t(bytes[i + 5]) << 8) | bytes[i + 6]);
      return {width, height};
    }
    i += size;
  }
  return {};
}
}  // namespace

namespace odin_driver {
struct Decoder::Impl {
  struct Choice {
    decoding::Candidate candidate;
    bool failed = false;
    std::chrono::steady_clock::time_point retry_at;
  };
  decoding::Discovery discover;
  decoding::Clock clock;
  std::vector<Choice> choices;
  std::unique_ptr<decoding::Backend> backend;
  std::optional<size_t> selected;
  DecoderInfo status;
  const sdk::OdinDataFormat format = sdk::OdinDataFormat::kImageMjpeg;
  uint16_t width = 0, height = 0;
  int64_t next_token = 0;
  std::map<int64_t, DecodeContext> contexts;
  struct Recovery {
    sdk::OdinImagePacket packet;
    DecodeContext context;
    int64_t token;
  };
  std::optional<Recovery> recovery;
  std::optional<std::chrono::steady_clock::time_point> last_progress;
  Impl(decoding::Discovery discovery, decoding::Clock now)
      : discover(std::move(discovery)), clock(std::move(now)) {}
  void reset(bool preserve) {
    backend.reset();  // Stop/join pipeline before discarding its input contexts.
    selected.reset();
    contexts.clear();
    recovery.reset();
    last_progress.reset();
    status.hardware_active = false;
    if (!preserve) {
      choices.clear();
      width = height = 0;
      status = {};
    }
  }
  void fail(size_t index, const std::string& reason) {
    auto& choice = choices.at(index);
    choice.failed = true;
    choice.retry_at = clock() + std::chrono::seconds(30);
    auto message = choice.candidate.name + " [" + choice.candidate.device + "]: " + reason;
    if (message.size() > 1024)
      message.resize(1024);
    if (status.failures.size() == 64)
      status.failures.erase(status.failures.begin());
    status.failures.push_back(message);
    status.fallback_reason = message;
  }
  void choose() {
    if (choices.empty())
      for (auto& candidate : discover(format))
        choices.push_back({std::move(candidate), false, {}});
    for (size_t i = 0; i < choices.size(); ++i) {
      auto& choice = choices[i];
      if (choice.failed && clock() < choice.retry_at)
        continue;
      try {
        auto created = choice.candidate.create();
        if (!created)
          throw std::runtime_error("backend factory returned null");
        backend = std::move(created);
        selected = i;
        choice.failed = false;
        status.backend = choice.candidate.name;
        status.device = choice.candidate.device;
        status.hardware_active = false;  // Confirm only after an actual output frame.
        if (choice.candidate.hardware)
          status.fallback_reason.clear();
        else if (status.failures.empty())
          status.fallback_reason = "no compiled hardware decoder supports this format";
        return;
      } catch (const std::bad_alloc&) {
        throw;
      } catch (const std::exception& error) {
        fail(i, error.what());
      }
    }
    throw std::runtime_error("all camera decoders unavailable");
  }
  bool retryHardware() const {
    if (!selected)
      return false;
    for (size_t i = 0; i < *selected; ++i)
      if (choices[i].candidate.hardware && choices[i].failed && clock() >= choices[i].retry_at)
        return true;
    return false;
  }
  std::vector<DecodedFrame> receive() {
    auto pictures = backend->receive();
    std::vector<DecodedFrame> out;
    for (auto& picture : pictures) {
      auto found = contexts.find(picture.token);
      if (found == contexts.end())
        throw decoding::Error(decoding::Failure::backend,
                              "decoder output lost its input timestamp/context");
      picture.image.header = found->second.header;
      out.push_back({std::move(picture.image), found->second});
      contexts.erase(found);
      if (recovery && recovery->token == picture.token)
        recovery.reset();
      status.hardware_active = choices.at(*selected).candidate.hardware;
      last_progress = clock();
    }
    if (contexts.empty())
      last_progress.reset();
    // Every MJPEG input is independent; even a single tail frame must finish.
    if (backend->asynchronous() && last_progress && !contexts.empty() &&
        clock() - *last_progress >= std::chrono::seconds(5))
      throw decoding::Error(decoding::Failure::backend,
                            "hardware decoder made no progress for 5 s");
    return out;
  }

};
Decoder::Decoder() : Decoder(decoding::discover, [] { return std::chrono::steady_clock::now(); }) {}
Decoder::Decoder(decoding::Discovery discovery, decoding::Clock clock)
    : impl_(new Impl(std::move(discovery), std::move(clock))) {}
Decoder::~Decoder() = default;
void Decoder::reset(bool preserve_candidates) {
  impl_->reset(preserve_candidates);
}
DecoderInfo Decoder::info() const {
  return impl_->status;
}
bool Decoder::active() const {
  return bool(impl_->backend);
}
bool Decoder::pending() const {
  return impl_->backend && impl_->backend->asynchronous() && !impl_->contexts.empty();
}
std::vector<sensor_msgs::Image> Decoder::decode(const sdk::OdinImagePacket& p,
                                                const std_msgs::Header& header) {
  DecodeContext context;
  context.header = header;
  auto frames = submit(p, context);
  std::vector<sensor_msgs::Image> out;
  for (auto& frame : frames)
    out.push_back(std::move(frame.image));
  return out;
}
std::vector<DecodedFrame> Decoder::submit(const sdk::OdinImagePacket& p,
                                          const DecodeContext& context) {
  auto& state = *impl_;
  if (p.payload.empty() || p.payload.size() > 64 * 1024 * 1024)
    throw decoding::Error(decoding::Failure::bitstream, "empty/oversized image payload");
  const auto dimensions = jpegDimensions(p.payload);
  if (dimensions.first && dimensions.second) {
    if (state.width && state.height &&
        (dimensions.first != state.width || dimensions.second != state.height)) {
      state.reset(true);
      state.choices.clear();
      state.status = {};
    }
    state.width = dimensions.first;
    state.height = dimensions.second;
  }
  if (state.retryHardware()) state.reset(true);
  for (;;) {
    if (!state.backend)
      state.choose();
    const auto index = *state.selected;
    try {
      if (state.contexts.size() >= 64)
        throw decoding::Error(decoding::Failure::backend, "decoder exceeded 64 pending frames");
      const auto token = ++state.next_token * 1000000;  // Survives V4L2 microsecond transport.
      if (state.contexts.empty())
        state.last_progress = state.clock();
      state.contexts[token] = context;
      state.backend->send(p.payload, token);
      if (state.backend->asynchronous())
        state.recovery = Impl::Recovery{p, context, token};
      auto frames = state.receive();
      return frames;
    } catch (const decoding::Error& error) {
      const bool recoverable =
          error.kind == decoding::Failure::backend && state.choices.at(index).candidate.hardware;
      if (recoverable)
        state.fail(index, error.what());
      state.reset(true);
      if (!recoverable)
        throw;
      // Retry this independent frame on another hardware decoder, then CPU.
    }
  }
}
std::vector<DecodedFrame> Decoder::poll() {
  auto& state = *impl_;
  if (!state.backend)
    return {};
  try {
    return state.receive();
  } catch (const decoding::Error& error) {
    const bool hardware_failure = error.kind == decoding::Failure::backend &&
                                  state.choices.at(*state.selected).candidate.hardware;
    std::optional<Impl::Recovery> retry;
    if (hardware_failure && state.recovery)
      retry = std::move(state.recovery);
    if (hardware_failure)
      state.fail(*state.selected, error.what());
    state.reset(true);
    if (retry)
      return submit(retry->packet, retry->context);
    throw;
  }
}
}  // namespace odin_driver
