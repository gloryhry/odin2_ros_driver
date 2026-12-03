# 自动硬件解码

当前 SDK 20260518 的相机路径只使用 **MJPEG（format code 0）**。编码由 Odin2 完成，驱动自动尝试硬件 MJPEG 解码，全部候选不可用时使用 FFmpeg CPU 解码。EncodedFrame 与 CompressedImage 保留原始 JPEG 字节。默认配置即可使用此行为，无需选择后端；旧 H264／H265 和原始像素格式不属于本次迁移后的驱动接口。

## 选择与恢复

顺序为 Jetson nvv4l2decoder、CUDA/NVDEC、VAAPI、QSV、V4L2 M2M、VDPAU、CPU。FFmpeg 只枚举 MJPEG 解码器，还须通过设备初始化和实际 JPEG 的分辨率、像素格式协商。专用 V4L2 解码器在解析实际尺寸后初始化，避免默认尺寸造成误判。硬件候选拒绝静默软件输出，hardware_active 仅在实际产出硬件解码帧后为 true。硬件帧下载保留色彩范围和矩阵元数据，再转换为 bgr8；CPU 内存下载和 BGR 转换不属于 CPU 码流解码。

CUDA 设备按编号、DRM render 节点按数字顺序尝试。旧版 FFmpeg 的 V4L2 M2M wrapper 自行扫描设备，没有可指定设备的公开参数，因此诊断显示 device=auto。QSV 等后端只有在所链接 FFmpeg 编译了对应接口且支持 MJPEG 时才会被枚举；Ubuntu20 默认 FFmpeg 没有 QSV 时，Intel 使用 VAAPI。

设备、硬件格式协商或硬件帧下载失败后尝试其余硬解，再回退 CPU。失败候选冷却 30 秒，在后续 JPEG 到达时重新尝试；JPEG 分辨率变化和设备／时钟重连触发重新探测。每张 JPEG 独立，硬件失败可以将同一帧交给下一个后端。损坏 JPEG 计为码流错误并重置上下文，不将该硬件误判为不可用。双目各自维护后端、冷却、输入 token 和未完成任务。

Jetson 使用 appsrc → jpegparse → nvv4l2decoder（mjpeg=true）→ nvvidconv → appsink，BGRx 主机帧转为 bgr8。工作线程每 5 ms 轮询未完成任务。输出携带原始 header、接收时间和两级 generation，重新配置后旧任务不会发布。publish_rate 分别限制解码图像与 CompressedImage，EncodedFrame 逐包透传。

输入包上限 64 MiB，解码尺寸上限 8192×8192，未完成上下文上限 64 个；GStreamer appsrc 限制 64 MiB，appsink 最多 8 帧，另保留最多一张独立 JPEG 用于异步故障后重试。只要有 pending 任务，5 秒无输出就判定后端停滞。计时从 pending 由空变为非空开始，实际输出刷新，清空后取消；长期空闲不消耗新任务的预算。重置先停止后端再丢弃旧缓冲，按其他硬件、CPU 顺序恢复可重试帧并保留其原始上下文。

## 构建与容器

原生构建需要 libgstreamer1.0-dev、libgstreamer-plugins-base1.0-dev，以及 gstreamer1.0-plugins-base/bad。可用 `-DODIN_DRIVER_GSTREAMER=OFF` 构建仅 FFmpeg 版本。硬件选择只看到当前进程可访问的设备，容器须显式传入设备。

```bash
# NVIDIA 桌面 GPU：主机安装 NVIDIA Container Toolkit。
docker compose -f docker/compose.yaml -f docker/compose.nvidia.yaml up -d
# Intel/AMD VAAPI：传入 DRM 设备；镜像含 Mesa，amd64 额外含 Intel media driver。
docker compose -f docker/compose.yaml -f docker/compose.vaapi.yaml up -d
# ARM 等 V4L2 M2M 设备。
ODIN2_VIDEO_DEVICE=/dev/video0 docker compose -f docker/compose.yaml -f docker/compose.v4l2.yaml up -d
```

Jetson 专用镜像按明确的 18 个 JetPack 5／6 正式 L4T 版本构建。它们使用 digest 固定的 Ubuntu Focal／Jammy 基础层，以及目标 L4T 的校验锁定 NVIDIA GStreamer 插件；BSP 库和设备由宿主 NVIDIA Runtime CSV 注入。入口交叉检查宿主版本文件、nvidia-l4t-core 与镜像目标，不从 Ubuntu 基础标签推断 L4T。通用 ARM64 镜像可以回退 CPU。

36.4.3 主机应选择 `ghcr.io/gloryhry/odin2_ros_driver-jetpack6:l4t36.4.3` 并固定其 digest，先执行 `scripts/jetson-preflight.sh --image REF`，再按现有项目重建 odin2。旧 latest 别名仍对应 35.4.1／36.4.0。完整版本表、构建参数、Runtime 检查、保留双目配置的切换／回滚及真机验收见 [Jetson 部署手册](jetson-deployment.md)。其中 [jetson-validation.json](jetson-validation.json) 记录的是迁移前构建，不能证明当前 SDK 通过 Jetson 验收。

## 诊断与验收

在 `/diagnostics` 查看各相机 decoder_backend、decoder_device、hardware_active、cpu_fallback_reason、decoder_failures。后端选择、硬解确认和回退写入 ROS 日志。启用 MJPEG 解码后，实际 CPU 回退合并为 WARN，硬解恢复后清除当前回退告警；不覆盖 ERROR，未启用或仅透传不误报。ChannelStatus 的 published 按发布过输出的 SDK 包去重，decoded_frames 包含解码完成但因限频未发布的帧。

迁移后的无设备测试应覆盖故障注入、30 秒冷却、独立相机、延迟最后一帧与旧 generation 阻止发布。实际硬解测试须显式要求 hardware_active=true，避免把 CPU 回退当作硬解成功：

```bash
docker build --target test -f docker/Dockerfile -t odin2-driver-hw-test .
docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=compute,video,utility \
  -e ODIN_TEST_REQUIRE_HARDWARE=1 odin2-driver-hw-test bash -c \
  'source /ws/devel/setup.bash && /ws/devel/lib/odin2_ros_driver/driver_tests --gtest_filter=HardwareDecoder.RealHardwareWhenExplicitlyRequested'
```

Docker 只生成 16×16 的 mjpeg.jpg 和 256×256 YUV420 的 hw-mjpeg.jpg，分别用于小尺寸 CPU 回退与可用硬件解码路径。实机还须验证实际 Odin2 JPEG 尺寸、双目、丢包、故障切换、长期负载及资源释放；合成样例不代表固件兼容性或实际吞吐验收。本页没有声明 SDK 20260518 的上述测试已经通过。

## 历史验证记录（2026-10-14，旧 SDK）

[hardware-decoding-validation.json](hardware-decoding-validation.json)、[validation.md](validation.md)／[validation-results.json](validation-results.json) 及已有日志保留迁移前的原始证据。旧记录中的测试数量、MJPEG／H264／H265 CUDA 结果、QEMU ARM64 结果和 Ubuntu22 Noetic 结果均只针对当时 SDK 与代码，**不适用于当前 20260518 迁移验收**。

旧 [gpu-ros-validation.py](evidence/gpu-ros-validation.py) 同样保留为历史复现材料，它使用旧模拟 SDK 的能力表和三格式载荷；当前接口只允许 MJPEG，不能将旧脚本或旧输出直接当作当前验证。Intel／AMD VAAPI、QSV、V4L2 M2M、VDPAU、JetPack5/6、真实 Odin2 双目与长时间运行仍须在对应设备上重新验收。
