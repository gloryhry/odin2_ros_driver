# ROS 话题、消息与服务

以下示例使用 `/odin2` 设备命名空间。数据话题支持 ROS remap。驱动状态每 0.5 秒发布并 latch，diagnostic_updater 向标准 `/diagnostics` 发布。当前接口对应 SDK 20260518；迁移会改变部分消息定义，使用自定义消息的订阅端须重新生成并构建。

## 数据话题

| 默认相对路径 | ROS 类型 | 字段与语义 |
|---|---|---|
| `points_raw` | sensor_msgs/PointCloud2 | x/y/z FLOAT32 offset=0/4/8，intensity/confidence UINT8 offset=12/13，offset_time FLOAT32 offset=14（秒），point_step=18 |
| `points_slam` | sensor_msgs/PointCloud2 | x/y/z FLOAT32，rgba UINT32 offset=12，point_step=16；RGBA 值为 AARRGGBB |
| `camera{0,1}/image_raw` | sensor_msgs/Image | bgr8、连续行，step=width×3；header 对应解码帧 |
| `camera{0,1}/encoded` | EncodedFrame | device_timestamp_ns、frame_count、format=0（MJPEG）、width、height、is_keyframe=true、原始 JPEG data |
| `camera{0,1}/image_raw/compressed` | sensor_msgs/CompressedImage | 直接发送 SDK JPEG 字节，无重新编码 |
| `camera{0,1}/camera_info` | sensor_msgs/CameraInfo | 标准标定，header 与图像一致 |
| `imu/data_raw` | sensor_msgs/Imu | SI 单位，orientation_covariance[0]=-1 |
| `odom_lf`、`odom_hf` | nav_msgs/Odometry | 统一 odom 通道的 source type 0／1；默认父 odom、子 imu，采用用户配置的标准 covariance |
| `odom_lf/sdk`、`odom_hf/sdk` | OdomPacket | packet 时间／帧号／source_type，每样本 position、orientation、linear/angular velocity、float32[18] sdk_covariance 和 source_type；整数值已乘 1e-6 |
| `odom_lidar2cam`、`odom_lidar2imu` | nav_msgs/Odometry | source type 2／3 的外参；默认父 lidar、子 camera0／imu |
| `status` | DeviceStatus | name/state/SN/IP/last_error/reconnects/clock_resets、covariance 配置标记、六通道统计；无 PTP 字段 |
| `file_transfer/status` | TransferStatus | job_id、QUEUED/RUNNING/SUCCEEDED/FAILED、progress（0～100）、Result |

odom 的配置 topic 是派生路径的基名，默认 `odom`；若设置为 `localization`，对应输出为 `localization_lf`、`localization_hf`、两者的 `/sdk`、`localization_lidar2cam`、`localization_lidar2imu`。没有独立 LF／HF／TF SDK 通道或局部 `transforms` 话题。`broadcast_tf` 默认 false；设为 true 且 odom 输出启用时，仅 source type 0 广播 `<prefix>/odom`→`<prefix>/imu`，type 4 广播 `<prefix>/odom`→`<prefix>/map`。type 1/2/3 不广播 TF，type 4 没有额外 Odometry 话题。父子 frame 取对应配置并统一加设备前缀。

原始点云的 offset_time 相对帧时间，按原始点索引每 1536 点一组、组间隔 1/328.5 秒计算。无效点保留位置并写 NaN，不改变后续点的扫描时间。固定 20 字节步长或 FLOAT32 intensity 的旧订阅端须迁移到上述 18 字节布局。

SDK 包时间戳为微秒；驱动进入 TimeMapper 前乘 1000，所有自定义 `device_timestamp_ns` 字段仍为纳秒。EncodedFrame 的 width/height 来自所请求的相机模式，自动模式可为 0；解码 Image 使用 JPEG 实际尺寸。每张 JPEG 独立，is_keyframe 为 true。EncodedFrame 不受 publish_rate 限制，图像／CameraInfo／CompressedImage 受其限制；降低编码带宽须调整设备采集 FPS。队列溢出和网络丢包仍可能造成缺帧。

`ChannelStatus` 区分 received、published（发布过输出的 SDK 包数）、decoded_frames（硬件或 CPU 解码完成帧数）、sequence_gaps（SDK 帧号缺口）、queue_drops、decode_errors、invalid_packets、out_of_order、queue_depth、queue_bytes、last_receive_age 和 last_publish_latency_ms。odom 按 source type 独立检查时间与序号，统计汇总到统一 odom 通道；当某 odom source type 固件固定发送 `frame_count=0`（如高频 `odom_hf`）时，允许时间戳严格递增的后续包通过，仍拒绝同时间戳重复或倒序包。`reconnects` 记录成功建立连接次数，包含首次连接；重复／倒序帧计入 out_of_order，last_receive_age=-1 表示本连接尚未收到数据。SDK 未暴露完整网络丢包统计，sequence_gaps 不等于所有 UDP 丢包。

## 服务约定

每个服务返回 `Result {success, sdk_code, message}`。结果码对齐 SDK：0 OK、1 NOT_INITIALIZED、2 INVALID_ARGUMENT、3 SOCKET_ERROR、4 TIMEOUT、5 STOPPED、6 FIRMWARE_ILLEGAL、7 COMMUNICATION_ERROR、8 UNKNOWN_ERROR。ROS 服务正常返回不代表 Result 成功；控制调用等待实际完成，不因客户端等待结束而声称动作已取消。

| 相对服务 | srv 类型 | 输入／返回 |
|---|---|---|
| `get_device_info` | GetDeviceInfo | 空 → SN/model/SDK 版本/固件版本/network/capabilities |
| `set_stream` | SetStream | 完整 StreamConfig → Result 和已接受的 effective；保留该通道 YAML 的 topic/frame/queue/解码策略 |
| `set_device_mode` | SetMode | 0 standby、1 normal、2 upgrade → Result 与 effective_mode |
| `set_sensor_mode` | SetMode | 0 HDR、1 high_peak、2 low_peak、3 adaptive → Result 与 effective_mode |
| `get_network`、`set_network` | GetNetwork／SetNetwork | NetworkConfig 的 ip_address/gateway/netmask/mac/dhcp/ptp；成功设置后提示 reboot_required |
| `reboot` | DeviceCommand | 空 → Result；随后清队列、断开并自动重连 |
| `start_file_transfer` | StartFileTransfer | direction、file_type、绝对 path → 立即返回 job_id；完成由任务状态确认 |
| `get_transfer_status` | GetTransferStatus | job_id → TransferStatus；保留最近 64 个任务 |

仅提供表中的具名管理服务。旧 `get_channel_config`、全部 `get_*_mode`、同步管理、滤波／adaptive、PTP 状态、reset_initial_pose、restore_defaults 和 send_algo_data 已移除。SDK 没有模式 getter；SetMode 的 effective_mode 是驱动成功接受并记录的值，不是独立读回结果。sensor_mode 的 `adaptive` 枚举仍可选择，但不提供其算法参数管理。

通道 ID 为 StreamConfig 中的具名常量：RAW_POINT=0、SLAM_POINT=1、CAMERA0=16、CAMERA1=17、IMU=32、ODOM=48。非相机请求 format 必须为 SDK UNKNOWN=255，width/height/fps 为 0。相机只接受 MJPEG=0；format 是枚举值，不是旧 SDK 的位掩码。StreamConfig 和 StreamMode 的 fps 为 uint8（0～255），0 为自动；非零 FPS 必须同时给出能力表支持的宽高。

`get_device_info.sdk_version` 原样返回该 SDK 的 `2.0.2_20260518`；供应商 changelog 标为 `V2.0.3_20260518`，镜像元数据采用后者，不能仅凭这两个字符串的差异判断加载了另一套 SDK。

### 常用调用

```bash
rosservice call /odin2/get_device_info '{}'
# set_stream 是完整通道请求；相机模式应先核对返回的 capabilities
rosservice call /odin2/set_stream '{config: {channel: 0, enabled: true, transport: 0, width: 0, height: 0, fps: 0, format: 255, publish_rate: 10}}'
rosservice call /odin2/set_stream '{config: {channel: 16, enabled: true, transport: 1, width: 0, height: 0, fps: 0, format: 0, publish_rate: 0}}'
rosservice call /odin2/set_sensor_mode '{mode: 3}'
rosservice call /odin2/set_device_mode '{mode: 0}'
rosservice call /odin2/set_device_mode '{mode: 1}'
```

通道启停／相机模式／限频通过同一个配置控制流程调整，并同步 dynamic_reconfigure。调整时会重连，短时中断该设备全部通道。publish_rate 使用墙钟，不改变设备采样；相机编码透传不受主机限频影响。单设备文件任务独占控制通道，其他管理服务返回 busy，数据转换继续运行。

### 网络变更

```bash
rosservice call /odin2/get_network '{}'
rosservice call /odin2/set_network '{network: {ip_address: "192.168.1.11", gateway: "192.168.1.1", netmask: "255.255.255.0", mac: "", dhcp: false, ptp: true}}'
# 此动作将重启真实设备，请在允许中断采集的维护窗口执行
rosservice call /odin2/reboot '{}'
```

成功设置后持久化网络；显式调用 reboot 后，驱动将当前进程连接目标切换到新 IP。DHCP 需配置或已发现的 SN，并在 reboot 后通过 SN 重新发现。host_ip 和主机路由必须适合新子网；跨子网变更应同步维护网卡和 YAML。进程重启后仍以 YAML 为准。空 mac 是否可用由固件校验，建议基于 get_network 返回值修改。NetworkConfig 的 ptp 字段仍由 SDK 网络接口保留，当前驱动没有 PTP 状态或同步模式管理服务。

### 异步文件任务

```bash
# 0=下载，1=上传；file_type 0重定位地图、1标定、2日志、3固件
rosservice call /odin2/start_file_transfer '{direction: 0, file_type: 1, path: "/output/calibration.bin"}'
# 使用返回的 job_id
rosservice call /odin2/get_transfer_status '{job_id: 1}'
rostopic echo /odin2/file_transfer/status
# 上传文件必须已存在于容器中；SDK 不支持固件下载
rosservice call /odin2/start_file_transfer '{direction: 1, file_type: 0, path: "/output/map.bin"}'
```

任务进度来自 SDK，只有 SUCCEEDED 表示成功。当前 SDK 文件接口没有外部 timeout 或取消 API，StartFileTransfer 请求不含 timeout_ms；command_timeout_ms 也不控制文件任务。固件上传完成或 SDK 失败后受控重连。正常退出可能等待正在进行的 SDK 文件调用，Compose 留出 120 秒关闭窗口。路径是驱动所在机器／容器文件系统中的绝对路径，下载父目录需已存在。
