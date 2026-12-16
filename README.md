# 步兵云台姿态跟踪

这是一个 Linux 下运行的 C++17 工程，用海康机器人 MVS 相机、UART 和独立装甲板检测器构成步兵云台姿态跟踪系统。主程序每帧从检测到的多个装甲板中选择一个目标，在图像平面做轨迹预测，再向电控发送云台 yaw、pitch 的相对运动角度和角速度；程序不包含发射、开火或射击控制。

工程的层级参考了 `awakening-main` 的运行时、设备驱动和任务分层，以及 `sp_vision_25-main` 的配置、海康相机和独立测试程序组织。检测器重构为参考 `XTYF-AutoAim-main` 的统一接口和工厂装配方式：构建配置只选择一个后端，主流程永远只依赖 `ArmorDetector`。

## 数据流

```text
电控 UART ── VisionState ──┐
                            ├─ GimbalController ── AimCommand ── UART 电控
海康 MVS ── BGR 图像 ── ArmorDetector ── 全部检测 ── TargetSelector ── 选中检测 ── ArmorTrajectoryPredictor ┘
```

`ArmorDetector` 返回当前帧全部装甲板；`TargetSelector` 从中选择一个锁定目标；`ArmorTrajectoryPredictor` 对选中目标做图像平面 Alpha-Beta 滤波并外推；`GimbalController` 结合电控状态生成发送给电控的云台指令。

电控数据仅在 `mode=2`、`data_valid=1` 且四元数有效时用于生成有效的云台命令。`mode` 或 `data_valid` 无效时，主循环会复位目标选择器、预测器和控制器并发送四个零值；四元数无效或预测器不再保留目标轨迹时，控制器也返回零命令并把 `target_valid` 清零。

相机坐标约定为图像右侧对应正 yaw、图像上侧对应正 pitch。角度由 `atan((u-cx)/fx)` 和 `-atan((v-cy)/fy)` 计算。装机后的 yaw、pitch 符号与机械坐标系不一致时，应在电控协议适配层统一转换，保持检测器和控制器的像素坐标约定不变。

## 目录和文件说明

| 路径 | 功能 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 项目、依赖、MVS SDK 探测、库与测试目标定义 |
| [configs/infantry.yaml](configs/infantry.yaml) | 相机、串口、检测器、预测器、目标选择器和控制器配置 |
| [include/infantry_aim/types.hpp](include/infantry_aim/types.hpp) | 跨模块数据模型，包含电控状态、云台命令和装甲板观测 |
| [include/infantry_aim/protocol.hpp](include/infantry_aim/protocol.hpp) | UART 帧格式、CRC 和流式解码器接口 |
| [src/protocol.cpp](src/protocol.cpp) | UART 帧序列化、CRC16-CCITT 和抗粘包拆包解析 |
| [src/serial_port.cpp](src/serial_port.cpp) | Linux termios UART 驱动，配置为 8N1、无硬件流控 |
| [src/hik_camera.cpp](src/hik_camera.cpp) | 海康机器人 MVS 单相机取流，输出 BGR 图像 |
| [include/infantry_aim/armor_detector.hpp](include/infantry_aim/armor_detector.hpp) | 装甲板检测器的唯一替换接口和工厂入口 |
| [src/armor_detector_factory.cpp](src/armor_detector_factory.cpp) | 按 CMake 所选后端创建检测器，不允许静默回退 |
| [src/traditional_armor_detector.cpp](src/traditional_armor_detector.cpp) | BGR 通道差、亮度阈值、灯条和几何配对检测器，来自哨兵工程传统路线 |
| [src/traditional_hsv_armor_detector.cpp](src/traditional_hsv_armor_detector.cpp) | HSV 色相、饱和度和值阈值、灯条和几何配对检测器，适合与 BGR 方法对比调试 |
| [src/yolo_armor_detector.cpp](src/yolo_armor_detector.cpp) | YOLOv5/v8/v11 常规框输出的预处理、推理、NMS 与统一装甲板观测输出。可用 OpenCV-DNN 或 OpenVINO 后端 |
| [include/infantry_aim/target_selector.hpp](include/infantry_aim/target_selector.hpp) | 多目标选择器接口，定义选中检测与下游复位标志 |
| [src/target_selector.cpp](src/target_selector.cpp) | 锁定、预测位置关联、短时丢失保持和重新捕获 |
| [src/armor_trajectory_predictor.cpp](src/armor_trajectory_predictor.cpp) | 图像平面 Alpha-Beta 装甲板轨迹预测器，以及供选择器关联的 `match_prediction()` |
| [docs/target_selection_tuning.md](docs/target_selection_tuning.md) | 多目标选择的原理、参数说明和调参流程 |
| [src/gimbal_controller.cpp](src/gimbal_controller.cpp) | 从像素中心生成 yaw、pitch 相对角度与限幅角速度 |
| [src/config.cpp](src/config.cpp) | YAML 严格读取和配置校验 |
| [src/main.cpp](src/main.cpp) | 应用入口，接收电控状态、取图、检测、目标选择、预测、控制和发送 |
| [tests](tests) | 协议、UART 帧、控制器、配置、检测器、预测器、目标选择器和相机的独立测试程序 |
| [diagnostics](diagnostics) | 相机帧保存回放与 UART 原始字节诊断工具 |

## 模块隔离与替换检测器

`armor_detector` 是独立静态库。主程序仅通过 `ArmorDetector::detect(const cv::Mat&)` 获取 `ArmorDetection` 列表，不依赖颜色分割、灯条几何或模型推理细节。`TargetSelector`、`ArmorTrajectoryPredictor`、控制器、相机和 UART 都不会包含检测器实现头文件。

每次切换方法必须重新执行 CMake 配置命令。这样构建产物只链接一个检测器实现，避免多个算法同时参与而造成调试结果混淆。具体配置和编译命令见下文“Linux 环境与构建”。

| `INFANTRY_AIM_DETECTOR` 值 | 编译的实现 | 参考来源和适用场景 |
| --- | --- | --- |
| `TRADITIONAL_BGR` | `traditional_armor_detector.cpp` | `sp_vision_25-main` 与哨兵工程的颜色差分、灯条配对路线。无模型依赖，默认选项 |
| `TRADITIONAL_HSV` | `traditional_hsv_armor_detector.cpp` | XTYF 风格传统 CV 的颜色阈值、灯条与装甲板组合路线。适合光照和色相调参对比 |
| `YOLO_OPENCV_DNN` | `yolo_armor_detector.cpp`，OpenCV DNN | 收集参考工程中的 YOLOv5、YOLOv8、YOLO11 推理路线。使用 `.onnx` 模型 |
| `YOLO_OPENVINO` | `yolo_armor_detector.cpp`，OpenVINO DNN 后端 | XTYF 的 OpenVINO 路线。使用 `.xml` IR 文件及同目录 `.bin`，要求系统 OpenCV 启用了 OpenVINO |

识别的敌方颜色只在检测器配置中修改。

```yaml
detector:
  enemy_color: red
```

可修改为 `blue`，有效值仅为 `red` 和 `blue`。控制器配置中的 `fx`、`fy`、`cx`、`cy` 必须替换为相机标定值。

YOLO 后端仍然从同一个 `detector.enemy_color` 获取敌方颜色。把训练模型中的类别号填入下方两个列表。空列表表示该颜色接收全部类别，仅适合模型本身已限定为单颜色目标。`YOLO_OPENCV_DNN` 使用 ONNX 路径，`YOLO_OPENVINO` 使用 XTYF 类似的 OpenVINO `.xml` 路径，权重 `.bin` 必须与它相邻。

传统后端不读取 `yolo` 节点。[configs/infantry.yaml](configs/infantry.yaml) 中该节点目前已经注释掉；以后切回 YOLO 后端时再取消注释，并提供实际存在的模型文件。

```yaml
yolo:
  model_path: models/armor.onnx
  input_width: 640
  input_height: 640
  confidence_threshold: 0.50
  nms_iou_threshold: 0.45
  red_class_ids: [0, 1]
  blue_class_ids: [2, 3]
```

当前通用 YOLO 适配器接受标准检测框输出：YOLOv5 的 `xywh + objectness + class scores`，或 YOLOv8/YOLO11 的 `xywh + class scores`。若使用的是带关键点或自定义角点输出的模型，应在新增的独立检测器源文件中完成解析，再把四个角点填入 `ArmorDetection`，不能修改预测或控制模块。

## 装甲板轨迹预测

检测器每帧输出若干装甲板观测。`TargetSelector` 从全部检测中选择当前目标，主程序把选中的观测和取图时间传给 `ArmorTrajectoryPredictor`，再把预测结果而非当前帧观测传给 `GimbalController`。

预测器在图像平面使用恒速 Alpha-Beta 滤波。它依据相邻帧的装甲板中心估计像素速度，并向前外推 `predictor.prediction_delay_s` 秒。四个角点会以相同位移平移，方便之后的位姿估计模块继续使用预测结果。

预测器还提供 `match_prediction(timestamp_s)`，返回把滤波位置外推到 `timestamp_s`、但不加 `prediction_delay_s` 的预测结果，并在超过 `max_lost_s` 后返回空。`TargetSelector` 使用这个结果做已锁定目标的关联；最终瞄准仍使用带预测延迟的结果。

```yaml
predictor:
  prediction_delay_s: 0.03
  max_lost_s: 0.10
  alpha: 1.0
  beta: 1.0
  max_match_distance_px: 160.0
```

`prediction_delay_s` 应覆盖相机曝光、图像传输、识别、UART 传输和电控执行的总延迟。短时丢失目标时，预测器最多按最后的恒速运动外推 `max_lost_s` 秒。超过该时间或检测中心跳变超过 `max_match_distance_px` 时，旧轨迹失效或重新初始化。

## 多目标选择

`TargetSelector` 在图像平面维护一个锁定目标：

- 搜索阶段按画面中心距离与置信度的加权得分选择候选，候选需要通过 `acquire_score_threshold`，并在连续 `acquire_confirm_frames` 帧内保持在 `candidate_stability_distance_px` 以内。
- 锁定阶段使用 `match_prediction()`（不含 `prediction_delay_s`）做最近邻关联；关联门限的上限是 `predictor.max_match_distance_px`，只要目标仍在关联门限内，不会因其他检测置信度更高而切换。
- 短时漏检由预测器外推，预测器超过 `max_lost_s` 后选择器才释放锁定并重新搜索。
- 捕获、释放锁定或切换目标时，选择器通过 `TargetSelection` 的 `reset_predictor` / `reset_controller` 通知主程序复位下游历史状态。
- `mode` 或 `data_valid` 无效时，目标选择器、预测器和控制器一起复位。

`selector` 节点可以省略，省略时使用默认值：

```yaml
selector:
  center_weight: 0.7
  confidence_weight: 0.3
  acquire_score_threshold: 0.20
  acquire_confirm_frames: 2
  candidate_stability_distance_px: 80.0
  association_gate_base_px: 48.0
  association_gate_speed_factor: 1.5
  association_gate_size_factor: 0.5
```

参数含义、评分/门限公式、调参步骤和已知限制见 [docs/target_selection_tuning.md](docs/target_selection_tuning.md)。

## UART 协议

所有数值采用 IEEE-754 单精度浮点数和小端字节序。帧不依赖 UART 读取边界，接收端应像 `PacketParser` 一样按字节持续喂入。

```text
+--------+--------+---------+------+---------+-------------+------+------+
| 0xA5   | 0x5A   | version | type | length  | payload     | CRC  | tail |
+--------+--------+---------+------+---------+-------------+------+------+
  1 byte   1 byte   1 byte   1 byte  1 byte      N bytes      2 bytes 0D 0A
```

`0xA5 0x5A` 是帧头，`0x0D 0x0A` 是固定帧尾。CRC16-CCITT 的初始值为 `0xFFFF`，覆盖帧头、版本、类型、长度和 payload，CRC 与帧尾不参与计算。CRC 低字节先发送。版本固定为 `1`。

### 电控到视觉，type 0x01，payload 26 字节

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | uint8 | mode | `1` 空闲，`2` 自瞄 |
| 1 | float32 | bullet_speed_mps | 弹速，单位 m/s |
| 5 | float32 | quaternion_w | 云台姿态四元数 w |
| 9 | float32 | quaternion_x | 云台姿态四元数 x |
| 13 | float32 | quaternion_y | 云台姿态四元数 y |
| 17 | float32 | quaternion_z | 云台姿态四元数 z |
| 21 | uint32 | controller_time_us | 电控发送时间，单位微秒，允许自然溢出 |
| 25 | uint8 | data_valid | `0x01` 表示姿态和弹速均有效。`0x00` 表示至少一项无效，视觉立即清空目标选择、预测和控制状态，只发送零值云台指令 |

### 视觉到电控，type 0x02，payload 17 字节

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | float32 | yaw_relative_rad | 相对 yaw 运动角度，单位 rad |
| 4 | float32 | pitch_relative_rad | 相对 pitch 运动角度，单位 rad |
| 8 | float32 | yaw_velocity_rad_s | yaw 角速度，单位 rad/s |
| 12 | float32 | pitch_velocity_rad_s | pitch 角速度，单位 rad/s |
| 16 | uint8 | target_valid | `1` 表示目标有效，`0` 表示零命令 |

弹速按协议完整接收并保留。当前工程只控制云台姿态，因此控制器不基于弹速生成弹道或发射相关行为。

### 完整通信示例

下例全部使用小端字节序。电控在姿态和弹速都有效时发送 `mode=2`、弹速 `25.0 m/s`、四元数 `(1, 0, 0, 0)`、发送时间 `0x12345678` 和 `data_valid=1`。

```text
电控 -> 视觉
A5 5A 01 01 1A 02 00 00 C8 41 00 00 80 3F 00 00 00 00
00 00 00 00 00 00 00 00 00 78 56 34 12 01 13 0D 0D 0A
|----- 帧头 -----| | |  |                                   |--| |-- 帧尾 --|
                   | |  |                                   |  |
                 版本 类型 长度=26                         CRC=0x0D13
```

视觉解析该帧后，以示例云台指令 yaw `0.1 rad`、pitch `-0.05 rad`、yaw 角速度 `0.2 rad/s`、pitch 角速度 `-0.1 rad/s`、目标有效为 `1` 回复。

```text
视觉 -> 电控
A5 5A 01 02 11 CD CC CC 3D CD CC 4C BD CD CC 4C 3E CD CC CC BD 01 21 B0 0D 0A
|----- 帧头 -----| | |  |                                                 |--| |-- 帧尾 --|
                   | |  |                                                 |  |
                 版本 类型 长度=17                                       CRC=0xB021
```

若电控发送第一类帧时把 `data_valid` 改为 `00`，CRC 也必须按新 payload 重新计算。视觉会跳过图像采集、检测、预测和控制计算，重置目标选择器、预测器与控制器，再回复 `target_valid=0`、四个浮点字段均为零的视觉到电控帧。

## Linux 环境与构建

部署基线为 Ubuntu 22.04。安装编译和运行依赖。

```bash
sudo apt update
sudo apt install build-essential cmake pkg-config libopencv-dev libeigen3-dev libyaml-cpp-dev python3-opencv python3-numpy python3-serial
```

安装与主机架构匹配的海康机器人 MVS Linux SDK。建议用 MVS 客户端先确认相机可枚举、能预览图像，并在运行本程序前关闭客户端。MVS 默认安装路径为 `/opt/MVS`。

设置 UART 的稳定设备名。将下面三项替换为 `udevadm info -a -n /dev/ttyUSB0` 查询到的实际值。

```bash
sudo tee /etc/udev/rules.d/99-infantry-gimbal.rules >/dev/null <<'EOF'
SUBSYSTEM=="tty", ATTRS{idVendor}=="1234", ATTRS{idProduct}=="5678", ATTRS{serial}=="YOUR_SERIAL", SYMLINK+="gimbal"
EOF
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG dialout "$USER"
```

重新登录后，`id -nG` 应包含 `dialout`，并确认 `/dev/gimbal` 指向预期串口。若相机 SDK 动态库不在系统链接器路径中，按 MVS 安装包说明配置动态库路径，再用 `ldd build/infantry_auto_aim` 检查没有 `not found`。

### 选择检测器并构建

从仓库根目录执行。`INFANTRY_AIM_DETECTOR` 在配置时选择一个检测器后端；切换后必须重新配置 CMake。

只使用传统视觉时可以直接使用无模型预设，不需要任何 ONNX/OpenVINO 模型文件：

```bash
# BGR 传统检测（无模型）
cmake --preset traditional-bgr
cmake --build --preset traditional-bgr

# HSV 传统检测（无模型）
cmake --preset traditional-hsv
cmake --build --preset traditional-hsv
```

CMake 预设需要 CMake 3.21 及以上；更低版本请使用下面的手动命令。

也可以手动指定构建目录和后端：

```bash
# 默认，BGR 传统检测
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_ROOT=/opt/MVS \
  -DINFANTRY_AIM_DETECTOR=TRADITIONAL_BGR

# HSV 传统检测
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_ROOT=/opt/MVS \
  -DINFANTRY_AIM_DETECTOR=TRADITIONAL_HSV

# YOLO 的 ONNX / OpenCV-DNN 路线
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_ROOT=/opt/MVS \
  -DINFANTRY_AIM_DETECTOR=YOLO_OPENCV_DNN

# XTYF 对应的 OpenVINO IR 路线
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DMVS_ROOT=/opt/MVS \
  -DINFANTRY_AIM_DETECTOR=YOLO_OPENVINO

cmake --build build -j
```

配置输出会显示 `Armor detector selected: ...`。若拼写错误，CMake 会直接停止而不是回退到其他算法。YOLO 构建会额外要求 OpenCV 的 `dnn` 组件。`YOLO_OPENVINO` 需要发行版 OpenCV 编译时已启用 Inference Engine，否则应选择 `YOLO_OPENCV_DNN`。

`Release` 构建用于实际运行和可视化；单元测试必须使用 Debug 构建，见下文“测试和调试”。

将标定内参、串口路径、波特率、曝光、敌方颜色以及预测器和目标选择器参数更新到 [configs/infantry.yaml](configs/infantry.yaml)，再启动。

```bash
./build/infantry_auto_aim --config configs/infantry.yaml
```

程序要求系统只连接一台可枚举的海康 USB3 Vision 或 GigE 相机。标准输出之外若出现 MVS 或 UART 异常，程序以非零状态退出，方便由 systemd 或启动脚本处理。

## 测试和调试

工程在 Linux 上运行；单元测试不需要相机或电控，没有 MVS SDK 时可以用 `-DINFANTRY_AIM_ENABLE_HIK=OFF` 只构建纯逻辑部分。检测和预测可视化程序只计算并显示 UART `0x02` 帧会用到的控制字段；这些程序都不打开串口，也不会向电控发送数据。

> 单测使用 `assert`。`Release` 构建会定义 `NDEBUG` 把断言编译掉，测试即使显示通过也不会真正检查。逻辑测试必须使用 `Debug` 构建；`Release` 只用于可视化和实机性能测试。

`camera_predictor_test` 和 `offline_video_predictor_test` 使用 `TargetSelector`；`camera_detector_test` 和 `offline_image_detector_test` 仍只显示置信度最高的检测，不使用目标选择器。检测和预测显示窗口中的绿色框表示当前选中的检测，黄色框表示未来预测位置；窗口可按 Esc 或 Q 退出（`camera_capture_display_test` 可任意按键关闭）。下文单测命令使用 `build-debug`，可视化和运行命令使用 `build`；只构建其中一个目录时请相应替换路径。

### 单元测试

Debug 构建并运行全部测试：

```bash
cmake -S . -B build-debug \
  -DCMAKE_BUILD_TYPE=Debug \
  -DMVS_ROOT=/opt/MVS \
  -DINFANTRY_AIM_DETECTOR=TRADITIONAL_BGR \
  -DINFANTRY_AIM_BUILD_TESTS=ON

cmake --build build-debug -j

ctest --test-dir build-debug --output-on-failure
```

没有 MVS 或只验证纯逻辑时：

```bash
cmake -S . -B build-debug \
  -DCMAKE_BUILD_TYPE=Debug \
  -DINFANTRY_AIM_ENABLE_HIK=OFF \
  -DINFANTRY_AIM_DETECTOR=TRADITIONAL_BGR
cmake --build build-debug -j
ctest --test-dir build-debug --output-on-failure
```

只运行目标选择和预测相关测试：

```bash
ctest --test-dir build-debug --output-on-failure \
  -R "target_selector_test|armor_trajectory_predictor_test|config_test"
```

单独运行测试程序时，成功一般没有输出、退出码为 0；断言失败会中止进程，`ctest` 会显示失败。各自动测试程序：

| 程序 | 覆盖范围 | 运行方式 |
| --- | --- | --- |
| `protocol_test` | 电控状态编码、分段输入、字段还原、CRC 错帧 | `./build-debug/protocol_test` |
| `uart_parser_test` | 视觉到电控帧长度、类型、payload 长度和 CRC | `./build-debug/uart_parser_test` |
| `gimbal_controller_test` | 像素到相对角度、零角速度和空闲模式禁用 | `./build-debug/gimbal_controller_test` |
| `config_test` | YAML 配置读取、颜色枚举和相机内参 | `./build-debug/config_test`，从项目根目录运行 |
| `armor_detector_test` | 传统后端下合成红色双灯条图像的检测中心和置信度。YOLO 构建下用于确认测试程序可执行，实测由离线图片和视频程序完成 | `./build-debug/armor_detector_test` |
| `detector_selection_test` | YAML 的 YOLO 参数与当前构建检测器标签一致，确认工厂装配选择 | `./build-debug/detector_selection_test`，从项目根目录运行 |
| `armor_trajectory_predictor_test` | 匀速外推、预测角点平移、短时丢失、目标跳变重置，以及 `match_prediction()` 的关联预测和过期判断 | `./build-debug/armor_trajectory_predictor_test` |
| `target_selector_test` | 连续确认捕获、门限内最近邻关联、锁定后不因置信度切换、短暂丢失保持、预测器过期后重新捕获、候选稳定性和捕获分数阈值 | `./build-debug/target_selector_test` |
| `debug_overlay_test` | 当前框、预测框和电控信息叠加绘制 | `./build-debug/debug_overlay_test` |
| `csv_export_test` | 逐帧 CSV 表头、数值字段、缺失检测时的空字段和目标有效标志 | `./build-debug/csv_export_test` |

### 配置校验

复制一份临时配置，把 `acquire_confirm_frames` 改为 0：

```bash
cp configs/infantry.yaml /tmp/bad-selector.yaml
sed -i 's/^  acquire_confirm_frames: 2$/  acquire_confirm_frames: 0/' /tmp/bad-selector.yaml
./build-debug/infantry_auto_aim --config /tmp/bad-selector.yaml
```

预期在打开串口和相机之前报错退出，并输出：

```text
Configuration contains invalid target selector values
```

也可以测试 `acquire_score_threshold: 1.5`、`association_gate_base_px: 0`、两个权重都为 0 等非法值。

### 可选 Sanitizer

可选启用 AddressSanitizer 和 UndefinedBehaviorSanitizer 检查目标选择器逻辑：

```bash
cmake -S . -B build-asan \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
  -DMVS_ROOT=/opt/MVS \
  -DINFANTRY_AIM_DETECTOR=TRADITIONAL_BGR
cmake --build build-asan -j
ctest --test-dir build-asan --output-on-failure \
  -R "target_selector_test|armor_trajectory_predictor_test"
```

### 可视化测试

可视化测试需要图形显示环境（本机桌面或 `ssh -X`）。

#### 有相机连接

以下程序需要已安装 MVS，并且只连接一台海康相机；`hik_camera_test` 使用默认相机参数，其余程序使用 [configs/infantry.yaml](configs/infantry.yaml) 中的相机参数。

| 程序 | 功能 | 运行方式 |
| --- | --- | --- |
| `hik_camera_test` | 海康 MVS 打开、取一张 BGR 图并输出尺寸（使用默认相机参数） | `./build/hik_camera_test` |
| `camera_capture_display_test` | 捕获一张 BGR 图像并显示，任意按键关闭 | `./build/camera_capture_display_test --config configs/infantry.yaml` |
| `camera_live_display_test` | 持续采集并播放实时图像 | `./build/camera_live_display_test --config configs/infantry.yaml` |
| `camera_detector_test` | 用当前帧检测器框出置信度最高的装甲板，显示中心坐标与待发控制信息（不使用目标选择器） | `./build/camera_detector_test --config configs/infantry.yaml` |
| `camera_predictor_test` | 用当前帧检测器和目标选择器锁定目标，同时绘制选中装甲板和预测位置，控制信息基于预测位置；可附加 `--csv OUT.csv` 实时导出逐帧结果 | `./build/camera_predictor_test --config configs/infantry.yaml` |

#### 无相机连接

离线图片放在 [testdata/images](testdata/images)，视频可放在 [testdata/videos](testdata/videos)，也可直接传入其他路径。

| 程序 | 功能 | 运行方式 |
| --- | --- | --- |
| `offline_image_detector_test` | 遍历一张图片或目录中的图片，框出置信度最高的装甲板并显示中心和待发控制信息（不使用目标选择器）。Space 或 N 切换下一张 | `./build/offline_image_detector_test --config configs/infantry.yaml testdata/images` |
| `offline_video_predictor_test` | 播放测试视频，用检测器和目标选择器锁定目标，框出选中装甲板和未来预测位置，显示以预测位置计算的控制信息。Space 暂停或继续；可附加 `--csv OUT.csv` 导出逐帧结果 | `./build/offline_video_predictor_test --config configs/infantry.yaml PATH_TO_VIDEO` |

准备包含两个以上装甲板、置信度或遮挡会变化的视频，可以用 `offline_video_predictor_test` 检查目标选择行为：

```bash
./build/offline_video_predictor_test \
  --config configs/infantry.yaml \
  testdata/videos/multi_target.mp4
```

观察要点：

- 绿色框表示当前被选中的目标，黄色框表示预测位置；
- 当前目标仍在关联门限内时，不会因为另一个目标置信度更高而切换；
- 当前目标短暂漏检时，绿色框消失，但黄色框继续外推；
- 超过 `predictor.max_lost_s` 并完成 `selector.acquire_confirm_frames` 帧确认后，才会出现新的绿色锁定目标；
- 捕获或切换目标的那一帧，控制角速度应接近 0，而不是直接达到限幅值。

#### 导出逐帧 CSV（Visokio Omniscope 等工具）

`offline_video_predictor_test` 和 `camera_predictor_test` 都可以把每一帧的检测结果、目标选择、预测位置和控制输出写入 CSV，供 Visokio Omniscope 等数据分析工具读取。程序仍需要图形显示环境：

```bash
mkdir -p out

# 离线视频
./build/offline_video_predictor_test \
  --config configs/infantry.yaml \
  testdata/videos/multi_target.mp4 \
  --csv out/tracking.csv

# 实时海康相机
./build/camera_predictor_test \
  --config configs/infantry.yaml \
  --csv out/live_frames.csv
```

CSV 字段依次为：

```text
timestamp_s,detection_count,selected_confidence,center_x,center_y,
predicted_x,predicted_y,yaw_rad,pitch_rad,yaw_rate_rad_s,
pitch_rate_rad_s,target_valid
```

`selected_*` 字段表示目标选择器当前选中的检测，`predicted_*` 表示预测位置；当该帧没有选中检测或没有预测时，对应字段留空。`target_valid` 为 `1` 表示当前控制命令有效，`0` 表示无效。原始串口帧仍只是二进制协议数据，不会自动转换为 CSV。

实时相机导出的 `timestamp_s` 从程序开始测试的时刻计为 0；每帧写完后会立即刷新文件，因此可以在采集过程中用 Omniscope 打开并刷新查看。`--csv` 每次启动都会覆盖同名文件，不会追加；按 Esc/Q 退出后完成写入。`camera_predictor_test` 不打开串口，使用的是固定的有效 `VisionState`，因此实时 CSV 记录的是相机视觉链路，而不是真实电控反馈。

### 诊断工具

| 工具 | 功能 | 运行方式 |
| --- | --- | --- |
| `diagnostics/test_camera.sh` | 实机连续采三张图并离线解码 | `bash diagnostics/test_camera.sh ./build/diagnostics/camera_capture_test` |
| `diagnostics/replay.py` | 采集目录的顺序、分辨率、损坏帧与可视化 | `python3 diagnostics/replay.py DIR --show` |
| `diagnostics/uart_rx.py` | 原始串口字节及收数状态 | `python3 diagnostics/uart_rx.py /dev/gimbal --baud 115200 --seconds 5` |

### 实机相机与电控闭环

完成相机验证后，可以运行主程序检查完整闭环：

```bash
# 先用诊断脚本确认电控正在发送数据；运行主程序前必须停止该脚本以释放串口
python3 diagnostics/uart_rx.py /dev/gimbal --baud 115200 --seconds 5

./build/infantry_auto_aim --config configs/infantry.yaml
```

主程序只有在电控发送 `mode=2` 且 `data_valid=1` 的帧时才进入自瞄。测试时建议取下发射机构并做好安全限位和急停，然后依次检查：

1. 电控发送 `mode=1` 或 `data_valid=0`：视觉应发送四个零值和 `target_valid=0`。
2. `mode=2`、画面无目标：同样发送零值和 `target_valid=0`。
3. 画面只有一个目标：目标在右侧时 yaw 为正，目标在上方时 pitch 为正。
4. 画面出现两个目标并改变其中一个的光照或遮挡：保持锁定目标，不随置信度波动切换。
5. 当前目标丢失超过 `max_lost_s` 后新目标出现：经过确认帧后切换到新目标，切换瞬间角速度不应突然饱和到限幅值。
6. 切换或重新捕获后，确认云台方向和稳定性正常。

主程序会占用 `/dev/gimbal`，不能在运行它的同时用 `uart_rx.py` 读取同一串口；需要用第二路 USB-UART 或电控调试界面观察视觉到电控的 `0x02` 帧。

### 目标选择验收清单

| 验证内容 | 方法 |
| --- | --- |
| 置信度波动不再切换目标 | `target_selector_test` + 离线/实机多目标场景 |
| 门限内选择离预测位置最近的检测 | `target_selector_test` |
| 短暂丢失保持锁定 | `target_selector_test` + 离线视频 |
| 预测器过期后重新捕获 | `target_selector_test` |
| 捕获需要连续确认帧 | `target_selector_test` + 离线视频启动阶段 |
| 目标切换时复位预测器和控制器 | 实机观察切换瞬间的角速度 |
| `selector` 配置解析与非法值校验 | `config_test` + 临时非法配置启动主程序 |
| 单目标行为不回归 | `armor_detector_test` + `camera_predictor_test` + 实机单目标场景 |

## 常见问题

- MVS 枚举到多台相机时，断开无关设备或扩展 `HikCamera` 的设备选择配置。
- 无法打开 `/dev/gimbal` 时，检查 udev 规则、`dialout` 组和是否有其他进程已占用端口。
- 检测方向或角度不正确时，先核对标定内参和相机安装方向，再在检测器单测基础上录制图像离线调节 `detector` 节点。
- `Release` 构建会移除断言，单测必须使用 `Debug`；新增源文件或测试目标后请重新配置 CMake，建议新建 `build-debug` 目录。
- 直接运行 `config_test` 和 `detector_selection_test` 需要从项目根目录执行；使用 `ctest` 时工作目录已由 CMake 设置。
- 可视化测试需要图形显示环境；无显示器的服务器请使用本机桌面或 `ssh -X`。
- 启动时出现 `Can't read ONNX file` 表示当前构建选择了 YOLO 后端，但 `yolo.model_path` 指向的文件不存在或格式不符。仅使用传统视觉时按“选择检测器并构建”中的无模型预设重新配置并编译即可。
- 使用 YOLO 后端时，先确认 `yolo.model_path`、输入尺寸和 `red_class_ids` / `blue_class_ids` 配置；目标选择器单测本身不依赖检测器后端。
- 旧 YAML 没有 `selector` 节点时使用默认值；要调参请在配置中加入 `selector` 块，参数说明和调参流程见 [docs/target_selection_tuning.md](docs/target_selection_tuning.md)。
