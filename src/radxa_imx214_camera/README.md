# Radxa 13M 214 · ROS 2 Humble

适用于 Cubie A7Z 的 CSI1/TWI3、IMX214 和 AD5820。宿主机需要启用 13M 214 overlay 并加载 vin_v4l2。项目 Compose 已放行 video 和 /dev/i2c-3。一次由一个进程使用相机。

在容器内构建并运行：

```bash
cd /ws
source /opt/ros/humble/setup.bash
colcon build --packages-select radxa_imx214_camera --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch radxa_imx214_camera imx214.launch.py
```

随包的 `config/imx214.yaml` 以 640×480 采集 mono8 灰度图，`publish_fps: 0` 表示随相机出帧。直接执行 `ros2 run radxa_imx214_camera camera_node` 时，节点默认限 15 FPS。驱动按 sysfs 名称 vin_video0 选择设备。采集线程使用 V4L2 多平面 NV12M 和 MMAP；没有图像订阅者时跳过图像拷贝。独立进程发布时复用消息缓冲。驱动也可作为组件 `radxa_imx214::CameraNode` 加载，在同一进程启用 intra-process 后可转移消息所有权。

| 话题 | 内容 |
|---|---|
| /imx214/image_raw | sensor_msgs/msg/Image，SensorDataQoS，深度 1 |
| /imx214/camera_info | sensor_msgs/msg/CameraInfo，与图像相同的 frame_id 和时间戳；未标定时 K 为零 |

修改容器内的源码配置再启动，可以直接读取改好的 YAML：

```bash
ros2 launch radxa_imx214_camera imx214.launch.py params_file:=/ws/src/radxa_imx214_camera/config/imx214.yaml
```

launch 在启动时读取 YAML。取流中使用第二个容器终端执行下方的调参命令；要在下次启动时复用数值，把它们写入所选 YAML。分辨率、编码和发布帧率在重启节点后生效。下表列出直接运行节点的默认值。

| 参数 | 默认值 | 含义 |
|---|---|---|
| width、height | 640、480 | 支持 640×480、1280×720、1920×1080 |
| encoding | mono8 | mono8 仅复制 Y 平面。nv12 保留原始彩色，Y 后紧接交错 UV，step=宽，height=实际图像高，数据长为宽×高×1.5；订阅端需支持此布局。bgr8 适用于 Humble 的 cv_bridge、RViz 等通用彩色工具，有颜色转换开销 |
| publish_fps | 15 | 0 随相机出帧，可限制发布帧率以减少拷贝和 DDS 流量；不改变传感器采样时序 |
| device、i2c_device | auto、/dev/i2c-3 | 视频设备及控制总线 |
| frame_id、camera_info_url | imx214_optical_frame、空 | 光学坐标系及可选标定 YAML URL，标定尺寸应与采集一致 |

## 时间戳参考点

A7Z 的 `vin_v4l2` 驱动把每个 buffer 的时间戳打在**帧结束（`V4L2_BUF_FLAG_TSTAMP_SRC_EOF`）**，比曝光/帧起始晚约一帧（30 fps 下约 33.3 ms）。本驱动新增两个参数：

| 参数 | 默认 | 含义 |
|---|---|---|
| `timestamp_mode` | `start_of_frame` | `start_of_frame`：把时间戳前移一个实测帧周期，对齐到帧/曝光起始；`end_of_frame`：保留驱动原始 EOF 时间戳（旧行为） |
| `timestamp_offset_sec` | `0.0` | 额外固定偏移（秒），加到最终 `header.stamp`，用于微调残余误差（可正可负） |

节点启动后日志会打印 `timestamp_mode=... frame_period=... ms`。修改时间戳参考点后，若已有相机-IMU 标定，需要重新标定或相应更新 VIO 的 `td`。

曝光、增益和焦位支持启动赋值和取流中调整。曝光单位为传感器行，实际积分上限取决于当前模式。gain=16 为约 1×。自动对焦按图像清晰度粗扫再细扫，执行期间继续发布，服务返回选中的焦位并更新 focus 参数。

```bash
ros2 param set /imx214 exposure 800   # 1..2000，默认 800
ros2 param set /imx214 gain 32        # 16..256，默认 16
ros2 param set /imx214 focus 336      # 0..1023，默认 336
ros2 service call /imx214/autofocus std_srvs/srv/Trigger '{}'
ros2 topic hz /imx214/image_raw
```

## A7Z 容器实测

使用板上独立 ROS 2 订阅进程同时接收 image_raw 和 camera_info。按驱动进程全部线程的 CPU 时间除以墙钟时间统计，100% 表示一个逻辑核。下表是短时测量，DDS 配置、订阅者和板端负载会影响结果。

| 采集与输出 | 订阅端帧率 | 驱动 CPU |
|---|---:|---:|
| 640×480 mono8，限 15 FPS | 15.01 Hz | 7.3% |
| 640×480 bgr8，限 15 FPS | 15.01 Hz | 29.4% |
| 1280×720 mono8，不限发布率 | 30.03 Hz | 32.4% |

在同一次测试中，无订阅者时灰度模式占单核约 0.5%～0.7%。要提高灰度帧率，可在 YAML 中设置 `publish_fps: 0`。

无参数启动的 60 秒复测收到 900 帧灰度图，15.01 Hz，驱动单核占用 7.5%，订阅端帧间隔 P95 为 68.9 ms。曝光从 32 行调到 1200 行时，采样平均亮度从 34.25 升至 42.36；增益从 16 调到 64 后升至 68.22。该场景单次自动对焦返回 224，与 focus 参数一致。曝光效果和最佳焦位随场景而变。
