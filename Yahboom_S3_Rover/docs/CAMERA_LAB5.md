# Lab5 相机接入 · Ubuntu 22.04 / ROS 2 Humble

车上的图传模块有自己的 ESP32、Wi-Fi 配置和固件。主控负责电机和雷达，无需重新烧录。以下命令都在包含 `host/`、`stage3/` 的 `Yahboom_S3_Rover` 目录运行。

## 1　先看图传模块有没有加入热点

电脑、图传模块和主控连同一个允许设备互访的 2.4 GHz 热点。在电脑上查看无线网卡地址。

```bash
ip -4 -br addr
```

如果图传模块还记着旧热点或旧电脑地址，按 [Lab5 图传模块使用前提](https://github.com/WaitBlossom/Embodied-AI-Audit/tree/06e64011716bf6e383af7134751f11443f9096ed/lab5) 单独接相机串口，使用 115200、8N1、无流控，关闭自动附加 CR 和 LF。下面每条单独发，等待 OK 或模块重启完成，再发下一条。替换尖括号内的示例，不要在 Bash 或底盘监视器里运行。

```text
wifi_mode:2
sta_ssid:<热点名>
sta_pd:<热点密码>
ros2_ip:<Ubuntu 无线网卡的 IPv4 地址>
```

模块的目标是运行 Agent 的电脑。手机网关、相机和底盘各有自己的 IP。项目用 ROS 域 20，Agent 用 UDP 9999。不要把密码或完整串口回显提交到 Git。仅电脑 IP 变动时可单独更新 ros2_ip。

## 2　只读验帧

先保持现有 Agent 运行。若尚未启动，在单独的终端执行 `bash tools/agent.sh 9999`。同一个端口只启动一个 Agent。启动 Agent 后给图传模块重新上电。原生 Ubuntu 无需 Windows / WSL 中转。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
sudo apt install python3-pil python3-yaml
ros2 topic info /espRos/esp32camera -v
python3 host/wifi_cam_bridge.py --check
```

验帧命令不发布 ROS 消息，10 秒内连续解码三帧才返回成功。计数指本次运行收到的帧。只检查相机，无需运行 Dashboard 或发车轮指令。

| 结果 | 下一步 |
|---|---|
| publishers=0 | 核对域、热点、ros2_ip 和 Agent。重启过 Agent 时重新给图传模块上电 |
| 有发布者但 good=0、bad=0 | 核对消息类型为 sensor_msgs/msg/CompressedImage，查看 Agent 日志和设备间连通性 |
| bad 持续增长 | 检查 JPEG 是否完整，先拉近手机与相机距离，观察更换位置前后差异 |
| 验帧通过但网页没有画面 | 检查运行的是实车模式，默认模式省略 --raw，确认 JPEG_TOPIC 没被错误覆盖 |

## 3　用现有看板或单独预览

已有实车看板时直接看“机载相机”栏。默认用 BEST_EFFORT 订阅 `/espRos/esp32camera`。看板展示频率上限约 2 Hz。若首次启动，按 [看板说明](../stage3/final/README.md) 配好虚拟环境，在已加载 ROS 和域 20 的终端运行以下命令。实车模式有控制权限，避免同时启动多个网关。

```bash
.venv/bin/python stage3/final/web_bridge.py --live
```

打开 <http://127.0.0.1:5000/>。若画面倒置，重启看板时在命令前加 `CAM_ROTATE=0` 关闭默认 180° 旋转。看板的 `/jpeg` 和 MCP 的 camera_snapshot 保留原始 JPEG 方向。

只预览相机可独立运行以下服务，不需要启动控制网关。

```bash
sudo apt install python3-opencv python3-numpy
python3 host/cam_mjpeg_server.py --port 8080 --rotate 180
```

- <http://127.0.0.1:8080/> 展示 MJPEG，也可直接访问 `/stream`。
- <http://127.0.0.1:8080/snapshot.jpg> 对应 Lab5 单帧接口。未收到图像或帧龄超过 2 秒时返回 HTTP 503。旧 `/snapshot` 仍返回缓存的最后一帧。
- <http://127.0.0.1:8080/stats> 显示帧计数、图像尺寸和最近帧年龄。

## 4　需要检测、标定或语义地图时启用桥接

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
python3 host/wifi_cam_bridge.py
```

桥接沿用 [Lab5 WiFi 接口](https://github.com/WaitBlossom/Embodied-AI-Audit/blob/06e64011716bf6e383af7134751f11443f9096ed/lab5/wifi_cam_bridge.py)，订阅只保留最新一帧，发布 `/image_raw`（bgr8）和 `/camera_info`，两者共享原时间戳和 camera_optical 坐标系。避免与另一份 Lab5 桥或 USB 相机同时发布同名话题。另开加载了 ROS、域为 20 的终端执行 `ros2 topic hz /image_raw` 和 `ros2 topic echo /camera_info --once`。

有标定文件时，改用以下命令。标定分辨率、方向须与输出一致。未提供文件时 K 为零，表示未标定。支持 Lab5 的 camera_matrix YAML 和 fx/fy/cx/cy 格式。flip 为 -1 时旋转 180°，0 保持原图，1 水平镜像。

```bash
python3 host/wifi_cam_bridge.py --ros-args -p calib:=camera_info.yaml -p flip:=-1
```

若想在看板上验证桥接后的图像，给原启动命令加 `--raw`，需安装 python3-opencv 和 python3-numpy。此时由桥负责翻转。压缩话题可通过 JPEG_TOPIC 或桥的 sub_topic 参数指定。MCP 快照继续使用压缩话题。
