# 架构与 SDK 差异

## SDK 基线与模块边界

当前供应商源码包为 **20260518**。其 changelog 标为 **V2.0.3_20260518**，`GetSdkVersion()` 实际返回 **2.0.2_20260518**；这是包内版本字符串差异。镜像元数据按 changelog 标记 `2.0.3_20260518`，`get_device_info.sdk_version` 原样报告 SDK 返回值。

```mermaid
flowchart LR
  YAML["YAML 与 ROS 管理接口"] --> C["每设备控制线程"]
  C --> F["SdkFacade 封装"]
  F --> SDK["SDK 20260518 与构建目录适配"]
  SDK --> CB["复制 SDK 回调与微秒转纳秒"]
  CB --> Q["每设备每通道有界队列"]
  Q --> W["工作线程与独立双目 MJPEG 解码器"]
  W --> ROS["ROS 消息与可选 TF 广播"]
  CB --> T["设备共享时间映射"]
  C --> D["状态与诊断"]
  W --> D
```

- `core.hpp/config.cpp`：六个通道的配置与能力验证、有界队列、时间映射。
- `sdk.hpp/sdk.cpp`：SDK 调用集中在 SdkFacade；生产用 LiveSdk，测试可注入 MockSdk。
- `cmake/OdinSdkStreamCompat.cmake`：从 SDK 的 `odin2.cpp`、`OdinCommand.cpp`、`odin_command_channel.cpp` 生成构建目录副本，修复监听／应答时序与错误处理。每处适配必须精确匹配一次，否则配置失败；供应商源码保持不变。
- `conversion.cpp`：直接构建 PointCloud2，避免运行时引入 PCL；转换 SDK 数据单位、消息字段与 frame。
- `decoder.cpp`、FFmpeg 与 Jetson GStreamer 后端：只接收 MJPEG，自动优先硬件，失败后回退 CPU；各相机持有独立上下文。
- `driver.cpp`：设备生命周期、具名管理服务、动态配置、队列调度、状态／诊断与异步文件任务。

## 生命周期与线程

每设备状态：disconnected → discovering → connecting → configuring → running；失败进入 retrying，退出进入 stopped。重试间隔为 1、2、4、8、16、30 秒，成功后重置。所有连接（含指定 IP 和重连）先完成 SDK DeviceQuery，向设备提供数据回传主机地址，再按 IP、SN 和 host_ip 选择唯一匹配；不构造描述符绕过设备查询。

配置阶段查询能力，按枚举值验证相机格式、尺寸和帧率；先 standby，再设置 SLAM／里程计内部同步和可选传感器模式，订阅选中的流及内部依赖，最后恢复期望设备模式。当前 SDK 没有设备／传感器模式查询 API，模式 setter 成功后记录已接受值，不声称独立读回。每 2 秒查询固件版本检查命令通信。在 normal 模式下，启动宽限 10 秒后，任一已启用通道或世界 SLAM 依赖的 odom 通道 10 秒无数据，会触发受控重连；standby／upgrade 不因无采集数据而重连。

SDK 回调只复制包、记录统计、将设备微秒时间转为纳秒、映射 ROS 时间并入队，不作解码和控制调用。队列按数量和估计字节数双限，超限丢旧包，单包过大直接丢弃。同通道最多一个工作任务，不同通道可并行，轮询避免某个流独占处理。最终发布在短锁内重验 ready、generation 和 enabled，确保配置／重连失效后旧数据不再发送。

断开先停止接收、使 generation 失效并清旧队列，再调用 SDK DisconnectDevice 加入接收线程，最后释放回调上下文。工作线程尚未完成的解码结果因 generation 失效而不发布。退出先停状态 timer，通知控制／工作线程，控制线程关闭 SDK，待所有线程退出后销毁服务和上下文；不在 SDK 回调线程关闭设备。

服务与 dynamic_reconfigure 共用控制队列。设置通道会完整受控重连；失败尝试恢复上一次设备配置，恢复失败则断开并报告未就绪。异步文件任务立即返回任务 ID，实际 SDK 调用在设备控制线程执行，不阻塞数据转换；单设备传输期间其他管理服务返回 busy。SDK 内部全局锁可能使另一设备的控制命令等待。

## 六通道数据路径

SDK 通道为 raw_point=0、slam_point=1、camera0=16、camera1=17、imu=32、odom=48；默认只启用 raw_point 和 imu。旧 telemetry、独立 odom_lf／odom_hf／tf 通道、滤波／adaptive 管理、PTP／同步管理服务、重置／恢复默认和算法下行接口不属于当前 SDK 接口。

统一 odom 回调保留独立 `OdomSourceType`，队列接纳与时间／序号检查按 source type 区分。配置的 odom topic 派生 `_lf`、`_hf`、`_lf/sdk`、`_hf/sdk`、`_lidar2cam`、`_lidar2imu`。type 0/1 分别输出低／高频里程计；type 2/3 输出 lidar→camera0／imu 外参。`broadcast_tf=false` 为默认；开启且 odom 输出启用时，仅 type 0 广播 odom→imu，type 4 广播 odom→map，不发布局部 `transforms` 话题。所有 frame 使用设备前缀。

相机每个 SDK 包是一张独立 JPEG。EncodedFrame 保留原始 JPEG 字节，format 固定为 0、is_keyframe 为 true，尺寸来自请求模式（自动模式可为 0）；解码 Image 使用实际 JPEG 尺寸。解码结果通过输入 token 保留原 header 和 generation，未完成映射有界，无新包时仍轮询异步结果。图像及 MJPEG CompressedImage 按 publish_rate 限频，EncodedFrame 逐包发布。解码一次可能输出 0 或多帧，因此 published 与 decoded_frames 含义不同。硬件候选顺序、30 秒冷却与恢复见 [硬件解码](hardware-decoding.md)。

数据接纳在锁内对 TimeMapper 副本预计算，只有时间及序号检查同时通过才提交。epoch 重启允许建立新序号基线，并原子失效全部流的队列、解码 generation 及发布计时；被拒绝的包不推进时钟或序号。设备时间大幅回退使用超过 1 秒的判据，不能据此区分长延迟旧包与实际重启。

## SDK 行为与封装处理

| SDK 20260518 行为 | 驱动处理 |
|---|---|
| SDK handle=0 会隐式选择默认设备 | 封装拒绝零句柄，控制任务执行前重新验证就绪状态，避免多设备误操作 |
| SDK logger 使用配置的回调 | LiveSdk 初始化时先调用 log_config，再允许发现／连接操作 |
| 包时间戳及逐样本 IMU 时间为微秒 | 进入 TimeMapper 前乘 1000，ROS 自定义 device_timestamp_ns 字段仍为纳秒；不重复推算 IMU 间隔 |
| 点云转换为 float 后仍为 mm，Y/Z 已减 30000 | 仅乘 0.001，保留设备轴；原始点布局仍为 18 字节 |
| SLAM／Odom 同步可按设备开关 | 默认关闭；slam_world 开启且 SLAM 输出启用时，内部订阅统一 odom，SLAM frame 为 odom |
| Odom 的 position／orientation／velocity／18 项 covariance 为 int64 定点值 | 统一乘 1e-6；标准四元数校验并归一化，自定义消息保留缩放后原值；标准 covariance 采用用户 36 项配置 |
| 图像包不再带格式／宽高字段，当前相机路径为 MJPEG | 只允许 MJPEG code 0，模式按能力表精确匹配；不使用旧格式位掩码 |
| StartStream 原顺序先订阅、后监听 | 构建适配先建立数据监听；订阅失败停止监听并释放端口，StopStream 同样释放端口 |
| 命令原顺序可能发送后才注册应答等待器 | 构建适配先注册等待器再发送，发送期间不提前过期，发送失败删除等待器 |
| 订阅／退订／能力查询可能忽略 response.result | 构建适配保留 SDK 错误码，避免失败 ACK 被当作成功 |
| SDK 标定 bin 没有到 ROS YAML 的一一映射 | 文件交付；CameraInfo 单独使用标准 ROS YAML |
| 文件调用同步、无取消和外部 timeout 参数 | ROS 异步任务状态；StartFileTransfer 不接受 timeout_ms，不承诺取消或可控超时 |

## 构建与交付

根 CMake 通过 `add_subdirectory(sdk_api/sdk ...)` 直接构建 SDK 库，绕过供应商顶层示例构建，设置 PIC 并安装静态 `libodin_sdk.a` 及公共头文件。驱动／节点保留相对 `$ORIGIN` RPATH 和标准 Catkin setup，安装空间 smoke 在 `/opt/odin2` 检查动态依赖、Python 消息和真实 SDK 节点状态发布。

三份兼容源码只生成在 build 目录，最终编入静态 SDK。镜像同时携带原始 SDK 源码包、驱动源码包、适配 CMake、LICENSE、第三方声明、GPL-2 文本及 build-info.txt。CI OCI revision 标签保存提交版本，provenance／SBOM 保存构建来源与依赖。SDK 原许可缺失不由驱动代为授权，详见 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)。

已有 [验证记录](validation.md) 及 JSON／日志保留为旧 SDK 历史证据；其中通过数量、旧编解码格式与平台结论不适用于本次迁移。20260518 的编译、模拟 SDK、回环协议、安装空间 smoke 和硬件验收须以迁移后的新运行结果为准。
