# Build-tree fixes for the supplied 20260518 SDK; never alter vendor sources.
function(_odin_replace_once variable before after)
  set(source "${${variable}}")
  string(LENGTH "${source}" original_length)
  string(REPLACE "${before}" "" remaining "${source}")
  string(LENGTH "${remaining}" remaining_length)
  string(LENGTH "${before}" match_length)
  math(EXPR removed "${original_length} - ${remaining_length}")
  if(NOT removed EQUAL match_length)
    message(FATAL_ERROR "Odin SDK compatibility source mismatch: ${variable}")
  endif()
  string(REPLACE "${before}" "${after}" source "${source}")
  set(${variable} "${source}" PARENT_SCOPE)
endfunction()
get_filename_component(_odin_root "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(_odin_device "${_odin_root}/sdk_api/sdk/device/Odin2/odin2.cpp")
set(_odin_command "${_odin_root}/sdk_api/sdk/command/odin2Command/OdinCommand.cpp")
set(_odin_channel "${_odin_root}/sdk_api/sdk/src/odin_command_channel.cpp")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${_odin_device}" "${_odin_command}" "${_odin_channel}")
file(READ "${_odin_device}" _odin_device_source)
file(READ "${_odin_command}" _odin_command_source)
file(READ "${_odin_channel}" _odin_channel_source)

_odin_replace_once(_odin_device_source [==[  // Step 1: Send start stream command
  OdinResult result = command_->SendStartStream(channel, transport, dst_port, mode, timeout_ms);
  if (result != OdinResult::kOk) {
    LOG_ERROR("StartStream: SendStartStream failed\n");
    return result;
  }

]==] [==[]==])

_odin_replace_once(_odin_device_source [==[  auto capture = std::make_unique<NetworkCapture>(use_tcp);
  auto assembler = std::make_unique<OdinFrameAssembler>(handle_, use_tcp);]==] [==[  auto assembler = std::make_unique<OdinFrameAssembler>(handle_, use_tcp);
  auto capture = std::make_unique<NetworkCapture>(use_tcp);]==])

_odin_replace_once(_odin_device_source [==[  if (!capture->Start(bind_addr, raw_cb)) {
    LOG_ERROR("StartStream: StartCapture failed\n");
    command_->SendCloseStream(channel, timeout_ms);
    return OdinResult::kSocketError;
  }]==] [==[  auto release_port = [&] {
    std::lock_guard<std::mutex> lock(g_port_mutex);
    g_used_ports.erase(dst_port);
    *port_ptr = 0;
  };
  // The SDK probes UDP ports, which can still be occupied by TCP sockets.
  // Retry the actual capture bind before telling the device where to connect.
  constexpr unsigned kMaxCaptureBindAttempts = 16;
  for (unsigned attempt = 1; !capture->Start(bind_addr, raw_cb); ++attempt) {
    release_port();
    dst_port = attempt < kMaxCaptureBindAttempts ? GenerateAvailablePort() : 0;
    if (dst_port == 0) {
      LOG_ERROR("StartStream: StartCapture failed\n");
      return OdinResult::kSocketError;
    }
    *port_ptr = dst_port;
    bind_addr = NetworkAddress(host_ip_, dst_port);
  }
  OdinResult result = command_->SendStartStream(channel, transport, dst_port, mode, timeout_ms);
  if (result != OdinResult::kOk) {
    capture->Stop();
    command_->SendCloseStream(channel, timeout_ms);
    release_port();
    return result;
  }]==])

_odin_replace_once(_odin_device_source [==[  OdinResult result = command_->SendCloseStream(channel, timeout_ms);]==] [==[  OdinResult result = command_->SendCloseStream(channel, timeout_ms);
  uint16_t* port = nullptr;
  switch (channel) {
    case OdinDataChannel::kRawPoint: port = &ports_.raw_point; break;
    case OdinDataChannel::kSlamPoint: port = &ports_.slam; break;
    case OdinDataChannel::kImage0: port = &ports_.jpeg; break;
    case OdinDataChannel::kImage1: port = &ports_.jpeg2; break;
    case OdinDataChannel::kImu: port = &ports_.imu; break;
    case OdinDataChannel::kOdom: port = &ports_.odom; break;
    default: break;
  }
  if (port) {
    std::lock_guard<std::mutex> lock(g_port_mutex);
    g_used_ports.erase(*port);
    *port = 0;
  }]==])

_odin_replace_once(_odin_channel_source [==[  // Send via transport (uses pre-configured remote target)
  int sent = transport_->Send(frame.data(), frame.size());
  if (sent < 0 || static_cast<size_t>(sent) != frame.size()) {
    return false;
  }

]==] [==[]==])

_odin_replace_once(_odin_channel_source [==[  pending.deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);]==] [==[  pending.deadline = std::chrono::steady_clock::time_point::max();]==])

_odin_replace_once(_odin_channel_source [==[    pending_[seq] = pending;
  }

  return true;]==] [==[    pending_[seq] = pending;
  }

  int sent = transport_->Send(frame.data(), frame.size());
  if (sent < 0 || static_cast<size_t>(sent) != frame.size()) {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_.erase(seq);
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    auto it = pending_.find(seq);
    if (it != pending_.end()) {
      it->second.deadline = std::chrono::steady_clock::now() +
                            std::chrono::milliseconds(timeout_ms);
    }
  }
  return true;]==])

_odin_replace_once(_odin_command_source [==[    LOG_ERROR("OdinCommand::SendStartStream: timeout\n");
    return OdinResult::kTimeout;
  }
]==] [==[    LOG_ERROR("OdinCommand::SendStartStream: timeout\n");
    return OdinResult::kTimeout;
  }

  if (response.result != OdinResult::kOk) {
    return response.result;
  }
]==])

_odin_replace_once(_odin_command_source [==[    LOG_ERROR("OdinCommand::SendCloseStream: timeout\n");
    return OdinResult::kTimeout;
  }
]==] [==[    LOG_ERROR("OdinCommand::SendCloseStream: timeout\n");
    return OdinResult::kTimeout;
  }

  if (response.result != OdinResult::kOk) {
    return response.result;
  }
]==])

_odin_replace_once(_odin_command_source [==[    LOG_ERROR("OdinCommand::GetSensorCapability: timeout\n");
    return OdinResult::kTimeout;
  }
]==] [==[    LOG_ERROR("OdinCommand::GetSensorCapability: timeout\n");
    return OdinResult::kTimeout;
  }

  if (response.result != OdinResult::kOk) {
    return response.result;
  }
]==])

set(_odin_compat_dir "${CMAKE_CURRENT_BINARY_DIR}/sdk_stream_compat")
file(MAKE_DIRECTORY "${_odin_compat_dir}")
foreach(name device command channel)
  get_filename_component(filename "${_odin_${name}}" NAME)
  file(WRITE "${_odin_compat_dir}/${filename}.tmp" "${_odin_${name}_source}")
  configure_file("${_odin_compat_dir}/${filename}.tmp" "${_odin_compat_dir}/${filename}" COPYONLY)
  file(REMOVE "${_odin_compat_dir}/${filename}.tmp")
endforeach()
foreach(target odin_device_obj odin_sdk)
  get_target_property(sources ${target} SOURCES)
  get_target_property(source_dir ${target} SOURCE_DIR)
  set(adapted)
  foreach(source IN LISTS sources)
    get_filename_component(absolute "${source}" REALPATH BASE_DIR "${source_dir}")
    if(absolute STREQUAL _odin_device OR absolute STREQUAL _odin_command OR absolute STREQUAL _odin_channel)
      get_filename_component(filename "${absolute}" NAME)
      list(APPEND adapted "${_odin_compat_dir}/${filename}")
    else()
      list(APPEND adapted "${source}")
    endif()
  endforeach()
  set_property(TARGET ${target} PROPERTY SOURCES "${adapted}")
endforeach()
