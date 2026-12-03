# 参数、数据单位与坐标

启动参数位于节点私有空间 `~devices`，它是非空数组。每项产生一个 `/设备名称` 命名空间；通过 ROS namespace 启动时，设备命名空间随节点 namespace。未知设备／通道参数直接报错，不会被忽略。修改 YAML 后须重启节点；运行时更改只保留在当前进程，不自动写回 YAML。当前配置对应 SDK 20260518，不再接受旧 telemetry、独立 odom_lf／odom_hf／tf 或 filters 配置。

## 设备参数

| 参数 | 默认 | 约束与含义 |
|---|---|---|
| `name` | `odin2` | 合法 ROS 名称，只含字母、数字、下划线；设备间唯一 |
| `sn` | 空 | 发现过滤；多设备推荐配置真实序列号 |
| `device_ip` | 空 | 设备查询结果中的目标 IPv4 过滤；与 SN／host_ip 同时匹配且须唯一；非空也执行 SDK 发现握手 |
| `host_ip` | 空 | 数据回传网卡 IPv4 和发现结果过滤；指定 device_ip 时为空则按路由确定 |
| `tf_prefix` | `name` | 非空相对前缀，设备间唯一；所有输出 frame 加此前缀 |
| `time_mode` | `mapped` | `mapped`／`receive`／`offset`，详见下文 |
| `time_offset_ns` | 字符串 `"0"` | 有符号 64 位纳秒偏移；必须加引号，ROS XMLRPC 整数仅有 32 位 |
| `slam_world` | `false` | SDK SLAM／Odom 内部同步；开启时 SLAM frame 强制为 `odom`，SLAM 启用时自动订阅统一 odom 作为内部依赖 |
| `broadcast_tf` | `false` | odom 输出启用时，type 0 广播 odom→imu，type 4 广播 odom→map；不发布 transforms 话题 |
| `sensor_mode` | 不设置 | `hdr`、`high_peak`、`low_peak`、`adaptive`；设置后在重连恢复；当前 SDK 不提供 adaptive 算法参数接口 |
| `sync_lag` | `10` | SDK SLAM／Odom 内部同步容忍帧数，1～1000；不是设备 PTP／同步模式控制 |
| `command_timeout_ms` | `1000` | 支持超时的 SDK 命令，1～60000 ms；不控制没有 timeout 参数的文件传输 |
| `worker_threads` | `2` | 每设备转换／解码工作线程 1～32，另有一个控制线程 |
| `cpu_affinity` | `[]` | Linux CPU 编号列表；控制和工作线程使用该集合，SDK 自有线程不受此项控制 |
| `pose_covariance` | 对角线 `1e6` | 标准里程计 36 项行优先数组；所有值有限且对角线非负 |
| `twist_covariance` | 对角线 `1e6` | 与 pose 必须一起配置；占位值触发诊断警告 |
| `streams` | 下列默认通道表 | 仅支持六个具名通道 |

```yaml
devices:
  - name: front
    sn: YOUR_SERIAL_NUMBER
    device_ip: 192.168.1.10
    host_ip: 192.168.1.100
    sensor_mode: hdr
    time_mode: mapped
    tf_prefix: front
    worker_threads: 2
    broadcast_tf: false
    streams:
      raw_point: {enabled: true, queue_size: 4, publish_rate: 10}
      imu: {enabled: true}
      odom: {enabled: false}
      camera0:
        enabled: true
        transport: tcp
        format: mjpeg
        # 非零模式必须在设备能力表中；0 表示 SDK 自动选模式
        width: 0
        height: 0
        fps: 0
        camera_info_url: file:///calibration/front_camera0.yaml
```

## 通道默认值

所有通道默认 `publish_rate: 0`（不作主机限频）、`queue_bytes: 33554432`（32 MiB）。只对已启用的输出发布数据；关闭的通道仍可能注册 ROS publisher。世界 SLAM 所需的内部 odom 订阅不改变 odom 的 ROS 输出开关。

| 通道名 | SDK ID | enabled | topic | frame_id | transport | queue_size |
|---|---:|---|---|---|---|---:|
| `raw_point` | 0 | true | `points_raw` | `lidar` | udp | 4 |
| `slam_point` | 1 | false | `points_slam` | `imu` | udp | 4 |
| `camera0` | 16 | false | `camera0/image_raw` | `camera0` | tcp | 4 |
| `camera1` | 17 | false | `camera1/image_raw` | `camera1` | tcp | 4 |
| `imu` | 32 | true | `imu/data_raw` | `imu` | udp | 2000 |
| `odom` | 48 | false | `odom` | `odom` | udp | 512 |

统一 odom topic 派生 `<topic>_lf`、`<topic>_hf`、两者的 `/sdk`、`<topic>_lidar2cam`、`<topic>_lidar2imu`，不向基名本身发布。LF／HF、外参及可选 TF 来自同一 SDK 订阅；不能单独配置各 source type 的启停、transport 或队列。时间、序号和 publish_rate 按 source type 独立检查，通道统计汇总到 odom。

通用通道参数：

| 参数 | 类型／约束 | 行为 |
|---|---|---|
| `enabled` | bool | 开启 SDK 订阅与 ROS 输出；SLAM 世界模式可额外请求内部 odom 依赖 |
| `topic` | 非空相对 ROS topic | 不允许绝对路径，同设备主话题不能重复，支持 launch remap |
| `frame_id` | 非空字符串，无空白 | 加设备 TF 前缀；odom 外参的父子 frame 来自对应传感器配置 |
| `transport` | `udp`／`tcp` | 选择 SDK 传输方式，相机默认 tcp |
| `publish_rate` | 有限非负数 | 以墙钟限制 ROS 发布 Hz；相机限制 Image／CameraInfo／CompressedImage，EncodedFrame 不受限制，仍处理全部 JPEG |
| `queue_size` | 1～1000000 | 待处理 SDK 包数量上限，不等于点数／字节数 |
| `queue_bytes` | 1～1073741824 | 待处理包估计内存上限；超限丢旧包，单包超限丢该包 |

相机额外参数：

| 参数 | 默认 | 约束 |
|---|---|---|
| `format` | `mjpeg` | 仅接受 `mjpeg`（SDK enum code 0）；不接受旧位掩码或其他压缩／原始格式 |
| `width`、`height` | `0`、`0` | 0～65535；同时为 0 或同时非零，非零必须精确匹配能力模式 |
| `fps` | `0` | uint8，0～255；非零时必须设置宽高并匹配能力表 |
| `publish_decoded` | `true` | 自动优先硬件解码为 bgr8，无可用硬解时回退 CPU；发布匹配尺寸的 CameraInfo |
| `publish_encoded` | `true` | 发布保留原始 JPEG 字节的 EncodedFrame |
| `camera_info_url` | 空 | camera_info_manager 的标准 ROS 标定 YAML URL |

解码尺寸上限为 8192×8192，编码包上限为 64 MiB。MJPEG 自动发布 JPEG CompressedImage，无重新编码，该输出随相机 enabled／publish_rate 控制，与 publish_decoded／publish_encoded 各自独立。相机 topic 的父路径决定 encoded 和 camera_info 路径；例如 `left/image_raw` 派生 `left/encoded`、`left/camera_info` 和 `left/image_raw/compressed`。自动模式下 EncodedFrame 尺寸可为 0，解码输出使用 JPEG 实际尺寸。

非相机 YAML 不接受 format 或非零宽高／设备 FPS；SetStream 中非相机 format 须为 UNKNOWN=255。publish_rate 是主机限频，不改变传感器采样。队列内存上限不包含正在处理的包、ROS publisher 队列、SDK 内部缓冲和解码帧。

## 单位、坐标与标定

原始及 SLAM 回调坐标为毫米，转换一次 `× 0.001`。SDK 已对 Y/Z 减去 30000，驱动不重复偏移、不交换轴。原始 x≤0 或非有限点设 NaN；SLAM 非有限或全零坐标设 NaN，世界坐标负 x 保留。PointCloud2 为非组织化点云，height=1，空数据 width=0。原始布局保持 18 字节：x/y/z FLOAT32、intensity/confidence UINT8、offset_time FLOAT32 秒。

`slam_world=false` 关闭 SDK 内部同步，SLAM 使用 IMU 坐标。true 开启同步，SLAM 启用时自动订阅统一 odom，世界 frame 为 `<prefix>/odom`。SDK 缺失点补零可能经过偏移／世界变换，回调没有逐点有效标记，驱动无法识别所有失效 SLAM 补点。

SDK Odom 的 position、orientation（x,y,z,w）、linear_velocity、angular_velocity、18 项 covariance 均为 int64 定点值，转换时乘 `1e-6`。标准 Odometry／TF 四元数校验并归一化，自定义 OdomSample 保留缩放后原四元数。18 项 SDK covariance 无明确到 ROS 6×6 的映射，故缩放后保存在 sdk_covariance，标准消息采用用户配置的 36 项 covariance。默认 LF／HF 父 frame 为 `<prefix>/odom`、子为 `<prefix>/imu`；外参默认为 lidar→camera0 和 lidar→imu。IMU 使用 rad/s 与 m/s²，不额外缩放，且无姿态估计，orientation_covariance[0]=-1。

CameraInfo 仅接受标准 ROS YAML，[camera_info_example.yaml](../config/camera_info_example.yaml) 提供未标定模板（K=0），请用实际标定替换；没有标定时 K=0，并填当前图像尺寸。尺寸不匹配时抑制 CameraInfo 并告警，图像仍输出。SDK 下载的标定 bin 是文件交付，不猜测内部格式。相机 frame 应按实际设备定义；有明确外参时可通过 static_transform_publisher 发布 optical frame，驱动不凭空生成旋转关系。

## 时间映射

SDK 包时间戳和逐样本 IMU 时间是微秒，进入 TimeMapper 前乘 1000 转为纳秒；自定义消息的 device_timestamp_ns 仍为纳秒。IMU 使用 SDK 已重建的逐样本时间，不重复推算采样间隔。

- `mapped`：首个有效包建立设备纳秒与 ROS 时间锚点，后续全部通道共用偏移。
- `receive`：采用回调接收 ROS 时间，保留设备时间的乱序／回退检查。
- `offset`：ROS ns = device ns + 明确的有符号 time_offset_ns。仅在已确认设备时基时使用。

设备重连、同通道／odom source type 的设备时间回退超过 1 秒、ROS 时间回退或相对于墙钟前跳超过 5 秒时重建锚点、清队列并重置解码器；小幅设备乱序丢弃。`/use_sim_time` 下没有有效 `/clock` 时不发布数据，计入 invalid_packets。当前 SDK 不提供 PTP 状态查询，网络 ptp 字段也不能证明 timestamp 是 UNIX 时间；驱动不自动切换 offset 模式。

## 运行时动态配置

每台设备 `/name/set_parameters` 为独立 dynamic_reconfigure server，可调六个 `*_enabled` 和六个 `*_publish_rate`（0～2000 Hz），名称为 raw_point、slam_point、camera0、camera1、imu、odom。通道调整通过受控重连完成；失败尝试恢复上一次接受的配置，恢复失败进入 retrying。没有 filters／adaptive 参数控件，也没有独立 LF／HF／TF 开关。

硬件探测、后端优先级、30 秒重试与容器设备传入见 [硬件解码](hardware-decoding.md)。
