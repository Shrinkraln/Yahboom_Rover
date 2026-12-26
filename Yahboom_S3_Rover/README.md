# 亚博 ESP32-S3 四轮麦克纳姆小车 · Stage3 电机诊断版

[建图后定点导航](docs/NAVIGATION.md) · 无需 ROS 即可先运行 `bash tools/navigate.sh demo`，在原看板上选点、预览和模拟绕障。

**能连接但不转或方向异常，请先看 [电机排查步骤](docs/MOTOR_CHECK.md)。** 四轮默认前馈补偿调整为 512，上限保持 650。已有工程需核对实际 sdkconfig。新增串口 wheel_diag 和看板中文状态提示。

默认配置为 lab2 四路独立电机和四路编码器，按 X 型滚子安装。ESP32-S3 负责轮速、里程计、X3 Pro 和停车保护。独立 WiFi 相机继续发原来的 ROS 2 图像话题。上位机运行 micro-ROS Agent 和网关，通过浏览器或 MCP 提交单步指令。API Key 只在上位机读取。

**第一次出图请看[原看板建图四步](docs/MAPPING.md)，需要提高精度时再看[校准与排障](docs/MAPPING_REFERENCE.md)。** 当前四轮预设允许通过保护检查且收到零速后的 PWM 输出。雷达 M_CTR 会启动。先把车轮架空，核对主板丝印和雷达接口，准备可直接切断驱动电源的开关。首次烧录前备份原固件和设备配置。原仓库的两路 V2 板与这里选用的四路板引脚不同，不能混刷。

## 1　先在电脑上试运行

解压后在包含本文件的目录运行。主界面为你原有的 stage3/final/dashboard.html。安装 Flask 和 Socket.IO 后即可用 Python 3.10+ 在模拟模式操作，无需 ROS、API Key 或开发板。详见 [Stage3 模式与接口](stage3/final/README.md)。

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r stage3/final/requirements.txt
.venv/bin/python stage3/final/web_bridge.py
```

打开 <http://127.0.0.1:5000/>。输入“左移 500 毫秒”，点击“发送指令”，核对左移、0.08 m/s、500 ms 后点击确认按钮。离线模式只识别前进、后退、左移、右移、左转、右转加整数毫秒，以及停车和急停。模拟模式只记录命令。

![原版离线模拟控制台](docs/dashboard.png)

## 2　编译和接线

推荐 ESP-IDF 5.4.4，目标 ESP32-S3，Flash 4 MB，DIO 80 MHz。先核实模组规格。工程已带本次交叉编译的 micro-ROS Humble 静态库与匹配头文件。普通构建不需要再拉取 ROS 源码或安装 colcon。可在 VS Code 的 ESP-IDF 扩展中直接打开本目录。

```bash
. "$HOME/esp/esp-idf/export.sh"
idf.py set-target esp32s3
idf.py menuconfig
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

按实际安装路径和端口替换，Windows 可用 COM7 等端口。set-target 只在第一次执行，重新执行可能重置配置。不要把含凭据的 sdkconfig 或联网固件上传到公开仓库。

| menuconfig 菜单 | 首次配置 |
|---|---|
| Yahboom rover → Wiring | lab2，四轮 X 型。另一项是两轮差速，拒绝横移 |
| Yahboom rover → Allow wheel PWM | 先保持关闭。校准前仅手转轮子观察计数 |
| micro-ROS Settings → WiFi Configuration | 填 2.4 GHz WiFi 名称和密码。SSID 为空时只做串口诊断 |
| micro-ROS Settings → Agent IP / Port | 改为上位机能被小车访问的局域网 IPv4。初始值沿用源码的 10.197.238.59 / 9999 |
| Yahboom rover → ROS_DOMAIN_ID | 默认 20，主控、相机、Agent、上位机统一 |

如暂不装开发环境，diagnostic 里有同一份默认配置的三个分片，均为四轮版。用 ESP32-S3 下载工具同时写入 bootloader.bin 到 0x0、partition-table.bin 到 0x8000、yahboom_rover.bin 到 0x10000。应用分片不能单独烧到 0x0。该版本未填 SSID，只有雷达和手转编码器诊断，不会联网控制。配置联网时重新编译。

| 车轮 | 电机 A/B | 正转 PWM / 反转 PWM | 编码器 A/B | PCNT 实际顺序 | LEDC |
|---|---|---|---|---|---|
| M1 左前 | 4 / 5 | 5 / 4 | 6 / 7 | 6 / 7 | 0、1 |
| M2 左后 | 15 / 16 | 16 / 15 | 47 / 48 | 47 / 48 | 2、3 |
| M3 右前 | 9 / 10 | 9 / 10 | 11 / 12 | 12 / 11 | 4、5 |
| M4 右后 | 13 / 14 | 13 / 14 | 1 / 2 | 2 / 1 | 6、7 |

- 右侧编码器在 PCNT 中反相一次，物理 A/B 接线照旧。电机使用 25 kHz、10 bit、每轮双路 PWM。未启用开机转轮或扫死区。
- X3 Pro 的 TX 接 GPIO18，UART1 RX，115200 8N1。M_CTR 接 GPIO17，10 kHz、37%。四轮模式用 MCPWM，避免占用 M3 的 LEDC 4。UART1 不分配 TX，不发启动命令。按实物丝印核对供电、地线和逻辑电平。硬件仓库实测来自 V2，须在四路主板确认 GPIO17/18 确实引到该接口。
- 图传相机运行原有固件，独立联网。勿向相机烧本工程。主控未占用 GPIO35/36，没有把相机改成并口或 USB 视频设备。
- 备选 V2 使用 M1 13/14、M2 11/12、H1 5/4、H2 7/6、GPIO17 LEDC TIMER1 CH4。该模式只能前后及转向。

## 3　接通 ROS 2 和相机

手机热点直连 Ubuntu 请看 [Lab5 相机接入与验帧](docs/CAMERA_LAB5.md)。现有看板可直接显示相机 JPEG。运行 `python3 host/wifi_cam_bridge.py --check` 只验帧，去掉 `--check` 后为检测和建图提供 `/image_raw`、`/camera_info`。

在上位机新终端加载 ROS 2 Humble 和已安装的 micro_ros_agent。原生 Ubuntu 可直接用以下命令。每个新 ROS 终端都设同一个域。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
bash tools/agent.sh 9999
```

脚本会在存在时加载 ~/microros_ws/install/setup.bash。若缺少 Agent，可在已安装 Docker 的 Linux 上用以下命令替代上面的脚本。

```bash
docker run --rm --net=host -e ROS_DOMAIN_ID=20 microros/micro-ros-agent:humble udp4 --port 9999
```

独立相机沿用它已配置的 Agent 地址和端口。采用硬件仓库的 Windows 转发和 WSL 分流时，外部仍是 UDP 9999，WSL 内部分别为相机 10001、主控 10002。保留原有中转进程，在两个终端分别执行 bash tools/agent.sh 10001 和 bash tools/agent.sh 10002。直连与转发方式选其一。不要再启动旧 lab2 串口 Agent 或第二个 /scan 驱动。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
ros2 node list
ros2 topic list -t
ros2 topic info /cmd_vel -v
ros2 topic hz /odom
# Ctrl+C 后再执行下一项
python3 tools/check_scan.py
# 单独查看原相机网页，依赖系统 python3-opencv 和 python3-numpy
python3 host/cam_mjpeg_server.py --port 8080 --rotate 180
```

相机网页沿用 /、/stream、/snapshot、/stats，默认只监听本机。需要时显式指定 --bind。软件旋转 180° 可关闭。host/set_cam_flip.py 保留 TCP 8888 和原 @vflip / @mirror 指令，使用时显式传入相机 IP 与两个 0/1 参数，避免重复翻转。

## 4　自然语言控制

在已加载 ROS 环境的终端中设置模型。接口采用兼容 Chat Completions 的 HTTPS 服务，根地址含 /v1 时不要重复填写。把模型名换成你的账号可用的模型。

```bash
export ROS_DOMAIN_ID=20
export ROVER_API_BASE='https://api.openai.com/v1'
export ROVER_MODEL='替换为可用的模型名'
read -rsp "API Key " ROVER_API_KEY && echo
export ROVER_API_KEY
.venv/bin/python stage3/final/web_bridge.py --cloud
```

先在模拟模式试“请向右平移半秒”。上位机只将指令文字发给模型，校验动作、速度和持续时间后生成 10 秒有效的一次性提案。确认后以 20 Hz 发送，结束补零。取消、急停和包含“停”的指令不调用云端。遇到提案不符合预期，直接停车。网络错误或模型输出异常时不自动切换到离线执行。

完成 [联调检查](docs/BRINGUP.md) 后，在 menuconfig 开启车轮输出，重新编译烧录。关闭模拟进程，再选择以下一种入口。**同一时间只运行一个实车网关**。

```bash
# 使用固定语法验证实车，不请求模型
.venv/bin/python stage3/final/web_bridge.py --live
# 或使用云端翻译，浏览器操作
.venv/bin/python stage3/final/web_bridge.py --live --cloud
```

急停会锁定本地网关并发送 /car/estop。网络断开时无法保证该消息到达，应立即使用实体开关。关闭网页不会撤回已经确认的动作。软件停车使电机两输入归零，车辆仍可能滑行。

## 5　MCP 客户端

MCP 采用 stdio，和网页共用控制代码。Ubuntu 22.04 下用能导入 rclpy 的系统 Python 建虚拟环境。只使用网页功能不需要安装 MCP SDK。

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r host/requirements.txt -r stage3/final/requirements.txt
.venv/bin/python tests/dashboard_mcp.py
```

按 host/mcp.example.json 配置客户端，换成绝对路径。--mcp 同时运行看板和 stdio，先关闭单独启动的看板进程，避免端口和 ROS 发布者冲突。默认仅离线模拟。添加 --cloud 并让客户端进程继承上面的模型环境变量即可调用云端。只有加 --live 且客户端继承 ROS 环境时才会实际发布。避免将 Key 写入可分享的配置。

| 工具 | 用途 |
|---|---|
| propose(text) | 请求单步提案，返回动作、Twist 和一次性 token。--cloud 时由云端模型翻译 |
| execute(token) | 核准提案后发送，过期或重复调用拒绝 |
| status() | 读取保护原因、最近回波、里程计和相机更新情况 |
| stop() / emergency_stop() | 取消并发零速 / 锁定急停 |
| camera_snapshot() | 向调用客户端返回 1.5 秒内 JPEG。客户端可能把图像发至其模型 |
| places() | 列出地图中的地点名、别名与坐标（导航模式） |
| preview_route(place 或 x,y) | 从当前车位规划路线，返回一次性 token，不动车 |
| navigate(token) | 确认并执行已预览的路线，行驶中由 MCP 侧心跳维持，stop 可中断 |
| detect_objects() | 对最新相机帧运行本地检测模型，返回目标列表，不依赖云端 |

本地检测默认关闭：把 YOLOv8 导出格式 ONNX 放到 `models/yolov8n.onnx` 或用环境变量 `ROVER_DETECT_MODEL` 指定路径，阈值可用 `ROVER_DETECT_CONF`、`ROVER_DETECT_NMS` 调整。离线演示和测试用 `ROVER_DETECT_STUB="person 0.9 0 0 .5 .5"` 注入固定结果，模拟模式自带合成相机帧（`ROVER_SIM_CAMERA=0` 关闭）。导航模式与 MCP 可同时启用：`web_bridge.py --navigate 地图目录 --footprint R M --mcp`，模拟或加 `--live` 实车均可。自然语言导航走客户端编排（路线 A）：参考客户端 `tools/nl_agent.py` 启动服务端并让云端模型规划工具序列（places → preview_route → 人工确认 → navigate），移动类工具执行前强制确认。

请在 MCP 客户端对 execute 与 navigate 启用人工确认。令牌用于绑定提案，不能鉴别操作者。ROS 域内其他发布者仍能向 /cmd_vel 发指令。使用隔离可信的局域网，不向公网开放 Agent 或图传服务。

详细接口、状态码、标定与限制见 [联调检查](docs/BRINGUP.md)。测试和源码版本见 [验证记录](docs/VERIFY.md)。
