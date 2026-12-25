# TOFSense-M ROS 2 驱动

空循环（Nooploop）TOFSense-M / TOFSense-M S 多像素 ToF 测距传感器的 ROS 2 Humble
UART 驱动。直接按 NLink 原始协议解析，不依赖官方的 `nlink_unpack` 或 `nlink_parser2`。

- 支持 8×8（64 像素，400 字节/帧）和 4×4（16 像素，112 字节/帧）
- 支持 UART 主动输出（单模块）和 UART 查询输出（单模块/级联单 ID）
- 发布原始帧 `TofsenseMFrame`、8×8/4×4 深度图（`sensor_msgs/Image`，32FC1，单位 m）
  和最小有效距离（`std_msgs/Float32`）
- 带帧头重同步、校验和检查，串口分片/粘包都能处理
- 已在 x86_64 主机通过样例帧单元测试、PTY 端到端测试，并在实机 8×8 / 921600 模式下验证 15 Hz 连续输出

## 1. 官方资料

| 内容 | 链接 |
| --- | --- |
| 支持中心首页 | https://support.nooploop.com/cn/tofsense/ |
| 协议说明（中文） | https://support.nooploop.com/cn/tofsense/protocol/ |
| 用户手册 V3.0（本地） | [TOFSense-M_User_Manual_V3.0_zh.pdf](../../docs/tofsense_m/TOFSense-M_User_Manual_V3.0_zh.pdf) |
| 数据手册 V3.0（本地） | [TOFSense-M_Datasheet_V3.0_zh.pdf](../../docs/tofsense_m/TOFSense-M_Datasheet_V3.0_zh.pdf) |
| 用户手册 V3.0（官方） | https://ftp.nooploop.com/downloads/tofsense/TOFSense-M_User_Manual_V3.0_zh.pdf |
| 数据手册 V3.0（官方） | https://ftp.nooploop.com/downloads/tofsense/TOFSense-M_Datasheet_V3.0_zh.pdf |
| NAssistant 上位机 V4.11.0（Windows） | https://ftp.nooploop.com/downloads/tofsense/nassistant_v4.11.0_win_x64.zip |
| 官方示例代码 | https://support.nooploop.com/cn/tofsense/example-code/ |
| 官方纯 C 解析包 `nlink_unpack` | https://github.com/nooploop-dev/nlink_unpack |
| 官方 ROS 2 图文教程 | https://support.nooploop.com/cn/tofsense/ROS2_Drive/ |
| ROS 2 驱动 `nlink_parser2` | https://github.com/learnsyslab/nlink_parser2 |
| TOFSense FAQ | https://support.nooploop.com/cn/tofsense/FAQ-for-tOfsense/ |

> 手册版本：用户手册 V3.0（固件 V2.0.2、NAssistant V4.11.0）。固件版本不同，
> 帧格式可能有差异，实机调试时请以 NAssistant 当前读取到的协议和手册为准。

## 2. 主要规格

| 项目 | 参数 |
| --- | --- |
| 测距范围 | 1.5 cm～4 m @ 600 LUX；1.5 cm～2 m @ 60K LUX；1.5 cm～1.2 m @ 100K LUX |
| 分辨率 / 精度 | 1 mm / 典型 ±1.5 cm |
| 点阵与刷新率 | 8×8 最大 15 Hz；4×4 最大 60 Hz（UART 主动输出） |
| 视场角 | 水平/垂直 45°，对角 65° |
| 通信 | UART：TTL 3.3 V 电平，默认 921600 8N1；CAN：默认 1 Mbps |
| 供电 | UART：3.7～5.2 V；CAN：4.2～5.2 V；典型 670 mW（5 V 时约 134 mA） |
| 接口 | GH1.25 4P，UART 线序 `V G R T` = VCC/GND/RX/TX；CAN 线序 `V G H L` |
| 级联 | UART 最多 8 个，CAN 最多 7 个；UART 主动输出仅支持单模块 |

数据手册：TOFSense-M 尺寸约 35.8×13.3×8.3 mm；TOFSense-M S 约 35.6×13.0×7.0 mm。

### 2.1 接线

使用 **3.3 V 逻辑电平**的 USB 转 TTL（CH343、CP2102、FTDI 等，不要用 RS232）：

```text
TOFSense-M (V G R T)        USB-TTL
     VCC  -----------------   5V
     GND  -----------------   GND
     RX   -----------------   TX
     TX   -----------------   RX
```

- 模块 RX/TX 与 USB-TTL 的 TX/RX **交叉**连接。
- 建议给模块单独提供稳定的 5 V 电源（UART 模式电流约 134 mA）；部分 USB-TTL
  的 5 V 引脚带载能力不足。
- 串口设备通常枚举为 `/dev/ttyUSB0`、`/dev/ttyACM0`，CH343 也可能出现在
  `/dev/ttyCH343USB0`。可用 `ls -l /dev/serial/by-id/` 找稳定路径。
- 主机用户需要串口权限：`sudo usermod -aG dialout $USER`，重新登录后生效。
- 本项目 Docker 已绑定 `/dev` 并放行 `ttyUSB`/`ttyACM` 设备。

### 2.2 用 NAssistant 配置模块

1. 用 USB 转 TTL 连接模块，打开 NAssistant。
2. 接口类型选择 `UART`，数据输出方式选择：
   - `ACTIVE`：单模块连续输出，默认推荐；
   - `INQUIRE`：查询输出，级联时使用。
3. 选择协议 `NLink_TOFSense_M_Frame0`，波特率默认 `921600`，点阵选择 8×8 或 4×4。
4. 点击“写入参数”，等待模块重启后回读确认。
5. 如果模块之前被配成 CAN/IO 模式，先断电、按住按键再上电，等指示灯由快闪变慢闪
   后松开，进入临时 UART 模式改回 UART。TOFSense-M S 无按键，按 FAQ 处理。

## 3. UART 协议（NLink_TOFSense_M_Frame0）

默认 8 数据位、1 停止位、无奇偶校验、无流控，小端序。一帧 = 400 字节（8×8）
或 112 字节（4×4）。

| 偏移 | 字节 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | 1 | Frame Header | 固定 `0x57` |
| 1 | 1 | Function Mark | 输出帧固定 `0x01`；查询帧为 `0x10` |
| 2 | 1 | reserved | 保留 |
| 3 | 1 | id | 模块 ID |
| 4 | 4 | system_time | 模块上电后的毫秒数，uint32 LE |
| 8 | 1 | zone_map / pixel_count | `0x40`（64）或 `0x10`（16） |
| 9 | 6×N | pixels | N 个像素，每个 6 字节，见下表 |
| 9+6N | 6 | reserved | 保留 |
| 15+6N | 1 | sumcheck | 前面所有字节求和的低 8 位 |

单个像素 6 字节：

| 像素内偏移 | 字节 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | 3 | dis | int24 LE，**原始单位 0.001 mm（1 µm）** |
| 3 | 1 | dis_status | 距离状态，见下表 |
| 4 | 2 | signal_strength | uint16 LE，0～65535 |

距离换算：`distance_m = signed_int24(dis) / 1000000.0`。
手册示例 `e0 81 07` = `0x0781e0` = 492000，除以 1000 得 **492 mm**，所以再除以
1000 才是米（0.492 m）。

校验和：`sum(frame[0 .. len-2]) & 0xFF == frame[len-1]`。

### 3.1 查询帧

查询模式下模块不主动发数据，需发送 8 字节查询帧：

```text
57 10 FF FF <id> FF FF <checksum>
```

- id = 0：`57 10 FF FF 00 FF FF 63`
- id = 3：`57 10 FF FF 03 FF FF 66`
- checksum 同样是前面所有字节求和的低 8 位。

模块收到查询后回复一帧 `NLink_TOFSense_M_Frame0` 数据帧。

### 3.2 距离状态 dis_status

| 值 | 含义 | 值 | 含义 |
| --- | --- | --- | --- |
| 0 | 测量数据可用 | 8 | 当前目标信号强度低 |
| 1 | 信号强度过低 | 9 | 大脉冲有效范围（可能是由于合并的目标） |
| 2 | 阶段目标 | 10 | 测量数据可用，但之前的检测未检测到目标 |
| 3 | 目标噪声估值过高 | 11 | 测量结果不一致 |
| 4 | 目标一致性检测失败 | 12 | 目标被模糊 |
| 5 | 测量数据未更新 | 13 | 检测到目标但数据不一致，通常存在次要目标 |
| 6 | 未执行环绕操作（通常为第一次测量） | 255 | 未检测到目标 |
| 7 | 速率不一致 | | |

本驱动只在 `dis_status == 0 && distance > 0` 时认为像素有效：深度图无效像素填 NaN，
最小距离只统计有效像素。原始帧消息里保留所有像素和状态，下游可按需自行处理其他状态。

### 3.3 CAN 协议

仅作资料记录，本驱动不实现 CAN。

- 波特率默认 1 Mbps，模块输出 ID 为 `0x200 + 模块ID`，数据帧 DLC=8：
  `dis(int24 LE, µm)` + `dis_status(uint8)` + `signal_strength(uint16 LE)` +
  `index(uint8)` + `reserved(uint8)`。
- 8×8 / 4×4 模式一次连续发送 64 / 16 帧，`index` 为像素序号。
- 查询帧：主机发 StdID `0x402`，Data `FF FF FF <id> FF FF FF FF`。
- CAN 主动输出模式下，手册标注输出频率为 10 Hz（每周期连续 64/16 帧）。

## 4. ROS 2 驱动用法

### 4.1 编译

在仓库根目录：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select tofsense_m_driver
source install/setup.bash
```

> 如果主机上同时装了 conda，建议加 `--cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`，
> 否则生成的消息 Python 绑定可能使用 conda 的 Python，导致 `rclpy` 订阅自定义消息时报
> `UnsupportedTypeSupport`。

### 4.2 运行

```bash
# 单模块 UART 主动输出
ros2 launch tofsense_m_driver tofsense_m.launch.py \
  serial_port:=/dev/ttyUSB0 baud_rate:=921600 output_mode:=active

# 单模块 UART 查询输出（模块需在 NAssistant 里设为 INQUIRE）
ros2 launch tofsense_m_driver tofsense_m.launch.py \
  serial_port:=/dev/ttyUSB0 output_mode:=inquire module_id:=0 query_rate_hz:=10.0
```

也可以直接 `ros2 run`：

```bash
ros2 run tofsense_m_driver tofsense_m_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 -p baud_rate:=921600 -p output_mode:=active
```

### 4.3 话题

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/tofsense_m/frame` | `tofsense_m_driver/msg/TofsenseMFrame` | 原始解析帧，包含所有像素和状态 |
| `/tofsense_m/depth_image` | `sensor_msgs/msg/Image` | 32FC1 深度图，8×8 或 4×4，单位 m，无效像素 NaN |
| `/tofsense_m/min_distance` | `std_msgs/msg/Float32` | 有效像素最小距离，单位 m；无有效像素时为 NaN |

说明：

- `depth_image` 是把协议里 `pixel 0..N-1` 按行优先直接重排成 N×N 的原始点阵图，
  数值是传感器输出的 z 距离；像素行列方向见用户手册图 6。内参与点云换算见
  [4.4 深度图距离与内参](#44-深度图距离与内参)。
- `header.stamp` 是驱动收到该帧时的 ROS 时间；`TofsenseMFrame.system_time_ms` 保留
  模块返回的上电毫秒计数。`header.frame_id` 默认 `tofsense_m_link`。
- 当前节点在查询模式下只轮询一个 `module_id`；同一串口上级联多个模块时需要扩展为
  多 ID 轮询，或在总线上分别配置后自行实现调度。

消息定义：

```text
# TofsenseMFrame.msg
std_msgs/Header header
uint8 id
uint32 system_time_ms
uint8 pixel_count
TofsenseMPixel[] pixels

# TofsenseMPixel.msg
float32 distance        # metres
uint8 status            # dis_status
uint16 signal_strength
```

### 4.4 深度图距离与内参

**距离语义**：`dis`（即 `/tofsense_m/frame` 中的 `distance` 和深度图中的值）是每个像素沿
传感器光学主轴方向的**垂直/平行轴距离 `z`**，不是从发射窗口到目标点的射线斜距。

依据：TOFSense-M 的 8×8/4×4、约 65° 对角 FOV、15/60 Hz、4 m 量程等规格与 ST
VL53L5CX 多区 dToF 一致；ST 官方论坛明确说明 VL53L5CX 在芯片内完成了 radial 到
perpendicular 的转换，正对 1 m 垂直墙面时所有 zone 都应读到接近 1 m
（[ST 社区答复](https://community.st.com/t5/mems-sensors/for-vl53l5cx-what-does-quot-resultsdata-gt-distance-mm-zonenum/m-p/77399/highlight/true)）。
Nooploop 手册没有逐字写明这一点，若需要 100% 确认可做平面墙实测：中心像素和边角像素
都接近 1 m 就是 `z`；若边角明显大于中心（约 1.08～1.12 m）则是射线距离。

**名义内参**：手册给出横向/纵向 FOV 各 45°（总视场），8×8 和 4×4 相同。把点阵视为
带半像素内缩的针孔相机，名义参数如下（无畸变系数、未做逐像素标定）：

| 模式 | fx = fy | cx = cy |
| --- | --- | --- |
| 8×8 | `(8/2) / tan(22.5°) = 9.6569 px` | `3.5 px` |
| 4×4 | `(4/2) / tan(22.5°) = 4.8284 px` | `1.5 px` |

```text
# 8x8
K = [9.6569, 0,      3.5;
     0,      9.6569, 3.5;
     0,      0,      1  ]

# 4x4
K = [4.8284, 0,      1.5;
     0,      4.8284, 1.5;
     0,      0,      1  ]
```

像素坐标 `(u, v)` 以左上角为 `(0,0)`，`u` 向右、`v` 向下。因为是 `z` 距离，点云直接按
针孔模型计算，不需要再除以 `cos`：

```text
z = pixel.distance
x = (u - cx) / fx * z
y = (v - cy) / fy * z
```

注意：

- 手册同时给出“横向/纵向 45°、对角 65°”，但 45°×45° 对应的对角约 60.7°，两个数是
  标称/最大值，并不完全自洽。不要用 65° 对角反推焦距（会得到约 8.9 px，和 45° H/V
  的 9.66 px 冲突）；上表以手册的 H/V 45° 为准。
- 按等角度 zone 网格近似时，8×8 的像素中心角为
  `(i - 3.5) × 5.625°`，即 ±2.8125°、±8.4375°、±14.0625°、±19.6875°；4×4 为
  `(i - 1.5) × 11.25°`。它与上面的针孔 K 在最外圈相差约 0.3° 以内，近似点云可直接
  用 K；精确用途建议用平面/标定板实测标定。
- 当前驱动不发布 `CameraInfo` 和 `PointCloud2`；如果下游需要，可按上面的 K 增加。
- 像素顺序是协议 `pixel 0..N-1` 行优先；当前 `depth_image` 的第 0 行是像素 0..N-1。
  行列方向请结合手册图 6 确认，或用遮挡一个角的方法实测。

### 4.5 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `serial_port` | `/dev/ttyUSB0` | 串口设备路径 |
| `baud_rate` | `921600` | 波特率，支持 9600～3000000 的常用标准值（不含手册中的 1200000） |
| `output_mode` | `active` | `active` 或 `inquire` |
| `module_id` | `0` | 查询模式下的目标模块 ID，0～255 |
| `query_rate_hz` | `10.0` | 查询模式下每秒发送查询帧次数 |
| `frame_id` | `tofsense_m_link` | 消息 `header.frame_id` |
| `frame_topic` | `tofsense_m/frame` | 相对话题名，最终为 `/tofsense_m/frame` |
| `depth_image_topic` | `tofsense_m/depth_image` | 深度图话题 |
| `min_distance_topic` | `tofsense_m/min_distance` | 最小距离话题 |
| `publish_depth_image` | `true` | 是否发布深度图 |
| `publish_min_distance` | `true` | 是否发布最小距离 |

完整配置见 [config/tofsense_m.yaml](config/tofsense_m.yaml)。

### 4.6 验证

```bash
ros2 topic list
ros2 topic hz /tofsense_m/frame
ros2 topic echo /tofsense_m/frame --once
ros2 topic echo /tofsense_m/min_distance --once
```

单元测试（使用手册 7.3.1 的 400 字节样例帧，以及合成的 4×4 帧、坏校验、粘包/分片、
查询帧校验）：

```bash
colcon test --packages-select tofsense_m_driver --event-handlers console_direct+
colcon test-result --verbose
```

### 4.7 排障

- **打不开串口 / Permission denied**：确认设备路径、`dialout` 组权限，以及容器里能看到
  `/dev/ttyUSB*`。
- **5 秒无帧告警**：确认模块供电、TX/RX 交叉、波特率 921600，且 NAssistant 里是
  UART + 与驱动一致的 `ACTIVE`/`INQUIRE` 模式、协议为 `NLink_TOFSense_M_Frame0`。
- **数据时有时无或完全无帧**：优先检查供电。模块 UART 模式要求 3.7～5.2 V，接 USB-TTL 的 3.3 V 脚会导致无有效帧、时好时坏；VCC 必须接 5 V，GND 共地。抓包如果只有大量 `0x00`、没有 `57 01` 帧头，基本就是适配器 RX 没有收到有效 UART 信号。
- **能收到帧但 distance 全是 0**：检查 `pixel_count` 是否为 64/16，确认手册协议版本与
  固件一致；原始帧消息里可直接看字节解析结果。
- **深度图里全是 NaN**：本驱动只接受 `status == 0`。若实机常用状态 10，可在
  `tofsense_m_node.cpp` 的 `valid` 判断里加入 `pixel.status == 10`。

## 5. 与官方 `nlink_parser2` 的关系

官方 `nlink_parser2` 也提供 TOFSense-M 节点，话题为 `/nlink_tofsensem_frame0`
（`nlink_parser2/msg/TofsenseMFrame0`）。它的 `dis` 由 `nlink_unpack` 直接
`raw / 1000` 得到，按 V3.0 手册示例数值是 **mm**；本驱动的 `distance` 已换算成
**m**。如果只是快速验证官方驱动，可以：

```bash
git clone --recursive https://github.com/learnsyslab/nlink_parser2.git src/nlink_parser2
source /opt/ros/humble/setup.bash
colcon build --packages-select nlink_parser2
source install/setup.bash
ros2 launch nlink_parser2 tofsensem.launch.py port_name:=/dev/ttyUSB0 baud_rate:=921600
```

官方节点只读取串口主动输出，不支持在查询模式下主动发查询帧；需要 UART 查询/级联时
使用本驱动或自行补发查询帧。

## 6. 许可

BSD-3-Clause，见 [LICENSE](LICENSE)。
