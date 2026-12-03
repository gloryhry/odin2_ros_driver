# Odin2 ROS1 驱动

`odin2_ros_driver` 基于随仓库提供的 Odin SDK **20260518**，使用 ROS Noetic 和 C++17。供应商 changelog 标为 **V2.0.3_20260518**，但该包的 `GetSdkVersion()` 实际返回 **2.0.2_20260518**；镜像元数据按 changelog 标记 `2.0.3_20260518`，设备信息服务保留 SDK 返回值。支持 x86_64、ARM64、Jetson Orin JetPack 5/6。SDK 适配在构建目录生成源码副本，MJPEG 图像自动优先硬件解码，全部硬解不可用时回退 CPU；Jetson 提供与 JetPack 匹配的专用镜像，见 [硬件解码与部署](docs/hardware-decoding.md)。

每台设备具有独立命名空间、连接状态机、有界队列、时间映射、解码器和动态配置。六个 SDK 通道为原始点云、SLAM 点云、左右 MJPEG 相机、IMU 和统一里程计；里程计按 source type 派生高低频与外参话题，可选广播 TF。默认仅启用原始点云和 IMU，另发布状态与诊断。提供具名管理服务及异步文件任务。本次 SDK 迁移的测试结果须重新生成；[验证记录](docs/validation.md) 及既有硬解、Jetson 记录属于旧 SDK，不能作为 20260518 的验收结果。设备固件兼容性、真实网络和 ARM／Orin 性能仍须实机验收。

## 快速启动

```bash
# 在仓库根目录构建；镜像构建会先执行自动化测试
 docker build -f docker/Dockerfile --build-arg BUILD_JOBS=4 -t odin2-ros-driver:local .
 mkdir -p calibration output
 # 修改 config/default.yaml，填写 SN，或填写 device_ip 和 host_ip
 export ROS_IP=192.168.1.100
 docker compose -f docker/compose.yaml up -d
```

单设备自动发现只接受唯一匹配。多设备必须各自指定 SN 或 IP，推荐填写两者。指定 IP 同样先执行 SDK 设备查询以建立回传地址，再筛选目标；须允许 UDP 60001 的发现广播和应答。`host_ip` 是传感器可回连的网卡地址，与 ROS 远程通信使用的 `ROS_IP` 各有用途。

```bash
# 通用镜像自动匹配 amd64 / arm64
export ODIN2_IMAGE=ghcr.io/gloryhry/odin2_ros_driver:latest
export ROS_MASTER_URI=http://192.168.1.100:11311
export ROS_IP=192.168.1.100
docker compose -f docker/compose.yaml up -d
```

没有外部 Master 时，`roslaunch` 自动启动本机 Master。SDK 使用广播发现和动态回传端口，Linux 上推荐 host 网络。容器中的配置文件、标定与设备文件分别挂载到 `/config`、`/calibration`、`/output`。

## 原生 Catkin 构建

在已安装 ROS Noetic 的 Ubuntu 20.04 上：

```bash
sudo apt-get update
sudo apt-get install build-essential cmake pkg-config libeigen3-dev libssl-dev libpcl-dev \
  libavcodec-dev libavutil-dev libswscale-dev ffmpeg \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
  gstreamer1.0-plugins-base gstreamer1.0-plugins-bad \
  ros-noetic-camera-info-manager ros-noetic-diagnostic-updater \
  ros-noetic-dynamic-reconfigure ros-noetic-tf2-ros ros-noetic-rostest
mkdir -p ~/odin2_ws/src
# 将当前仓库放在 ~/odin2_ws/src/odin2_ros_driver
cd ~/odin2_ws
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -j4 -DCMAKE_BUILD_TYPE=Release -DODIN_DRIVER_NATIVE=OFF
source devel/setup.bash
roslaunch odin2_ros_driver driver.launch config:=$(rospack find odin2_ros_driver)/config/default.yaml
# 安装空间也可启动，无需源码路径
catkin_make install
source install/setup.bash
```

根 CMake 直接构建 `sdk_api/sdk`，不运行供应商顶层构建或示例程序；SDK 为启用 PIC 的静态 `libodin_sdk.a`，随驱动安装到 Catkin 的 `lib`。构建目录适配修复数据监听先于订阅、命令应答等待器注册顺序及 SDK 错误码保留，供应商源码保持不变。本机专用构建可启用 `-DODIN_DRIVER_NATIVE=ON`，可选 `-DODIN_DRIVER_LTO=ON`；发布镜像禁止使用本机指令集和 fast-math。ARM32 不在支持范围内。

默认测试构建使用 PCL 验证点云订阅兼容性，`libpcl-dev` 仅用于测试，不增加运行时依赖。

## 配置与接口

现有部署升级时须同步检查订阅端：原始点云使用官方 18 字节布局，`intensity` 与 `confidence` 为 UINT8，并提供逐点 `offset_time`。设备时间戳按 SDK 微秒转换为 ROS 纳秒；里程计整数值按 `1e-6` 转换，SDK covariance 保留 18 项。相机只接受 MJPEG（format code 0），`publish_rate` 仅限制解码图像和 MJPEG 压缩图像，编码消息逐包透传；设备 FPS 通过受支持的相机模式配置。滤波参数、PTP／设备同步管理、算法下行和独立 telemetry 配置已从当前接口移除；SLAM／Odom 内部同步仍由 slam_world 控制。迁移步骤见 [升级兼容性](docs/deployment.md#升级兼容性)。

配置示例：

| 文件 | 用途 |
|---|---|
| [default.yaml](config/default.yaml) | 原始点云与 IMU（默认通道） |
| [all_channels.yaml](config/all_channels.yaml) | 六个 SDK 通道；需能力表支持 |
| [stereo.yaml](config/stereo.yaml) | 双目 MJPEG 与基本传感器输出 |
| [multi_device.yaml](config/multi_device.yaml) | 两台独立设备；必须替换 SN |
| [orin.yaml](config/orin.yaml) | 有界小队列、MJPEG 编码透传，按负载启用相机 |

```bash
rosservice call /odin2/get_device_info '{}'
# get_device_info 返回支持的通道和相机模式；set_stream 使用完整请求
rosservice call /odin2/set_stream '{config: {channel: 0, enabled: true, transport: 0, width: 0, height: 0, fps: 0, format: 255, publish_rate: 10}}'
rostopic echo /odin2/status
rosrun rqt_reconfigure rqt_reconfigure
sudo apt-get install ros-noetic-rviz
roslaunch odin2_ros_driver rviz.launch
```

完整说明：

- [全部参数与时间／坐标约定](docs/parameters.md)
- [话题、消息和全部服务调用](docs/interfaces.md)
- [架构、SDK 差异与生命周期](docs/architecture.md)
- [多平台、容器、GHCR 和性能测量](docs/deployment.md)
- [自动化验证与实机验收清单](docs/validation.md)

## CI 与版权

GitHub Actions 在 PR 上构建两种架构；`main`／`master`、版本标签和手动触发发布 GHCR 镜像。通用入口 `ghcr.io/gloryhry/odin2_ros_driver:latest` 自动匹配 `linux/amd64`／`linux/arm64`；各平台镜像为同名前缀加 `-amd64:latest`、`-arm64:latest`、`-jetpack5:latest`、`-jetpack6:latest`。通用镜像更新对应 `latest`；Jetson 覆盖 18 个正式 L4T，提供明确 L4T／发布版本／提交号标签，旧 `latest` 别名保留在 35.4.1／36.4.0。Jetson 部署先选择宿主对应的标签及 digest 并运行环境预检，详见 [Jetson 部署与回滚](docs/jetson-deployment.md) 和 [部署文档](docs/deployment.md)。

[LICENSE](LICENSE) 仅覆盖新增驱动。供应商 SDK 和第三方版权保持原声明，详见 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)。镜像携带对应 SDK／驱动源码、构建信息和第三方说明。`package.xml` 维护者地址是占位值，公开发布前请维护者填写真实联系方式；本项目不重新授予 SDK 许可。
