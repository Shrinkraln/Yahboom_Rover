# 建图数据中断的处理

从 Yahboom_S3_Rover 目录执行。此改动只涉及上位机。原有地图、坐标约定、固件、频率和 Survey 运动保护阈值不变。

## 静止诊断

保持 Agent 和小车在线。先停车，避免在通信不稳定时点动。另开终端，使用与 Agent 相同的 ROS 域。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
/usr/bin/python3 tools/check_mapping_link.py --seconds 60
```

脚本只订阅 /odom、/scan、/imu、/car/status。它用同一段时间对比四个话题。接收空档按上位机单调时钟计算，源间隔按连续两条消息的时间戳计算，帧龄为上位机 ROS 时间减去消息时间戳。/car/status 无时间戳。/scan 时间戳取扫描开始时刻，包含扫描用时。首尾静默也计入最长接收空档。

- 四路同时停更时，检查供电、无线连接、Agent 重连和主机负载。若原始 UDP 诊断心跳仍在，优先对照 Agent 和 ROS 接收链路。
- 只有 /odom 和 /scan 间歇中断时，对照固件 link_diag、scan_diag、Agent 日志和消息发布端。这两路在当前固件上使用可靠发布，/imu 和 /car/status 为尽力发布。接收侧的统计本身不能证明具体丢包点。
- 如有 sequence size exceeds remaining buffer，记录出现时间并检查 ros2 topic info /scan -v 和 ros2 topic info /odom -v 的类型、来源及端点数量。反序列化失败可能发生在 Python 回调之前。脚本只能统计已收到的消息，不能修复损坏的数据。

## 恢复建图

运行 `bash tools/map.sh`。对单个超过 500 ms、提前超过 100 ms 的里程计消息，跳过且不重写原始时间戳。重复和小范围乱序也不积分。/scan 仍限制在提前 100 ms 到滞后 550 ms，恢复前一段的雷达帧不补发。暂停期间不输出新的 /survey/odom、/mapping_pose 或建图扫描。保留进程和已有地图，显示底图不代表允许移动。

1. 里程计源间隔或本机接收间隔超过 0.5 s 时暂停。只有原始位置与朝向未变化，连续三帧足够新且紧邻，才允许恢复。自动恢复的等待上限为 2 s。
2. 超过 2 s 后须人工确认。仅当终端提示可确认，且现场核实车体全程没有移动、主控没有复位、时间与姿态正常时，在同一域执行下方命令。服务不发送运动指令。仍须等待后续静止帧与新的地图、定位和扫描。若无法确认，请结束本轮并重新建图。

```bash
ros2 service call /rover/resume_mapping std_srvs/srv/Trigger '{}'
```

3. 中断期间原始位姿改变、位姿跳变或严重时间回退，禁止继续拼接。停止操作，在建图终端按 Ctrl+C 保存已有结果，检查现场后回到起点重新开始。不要用假时间戳、额外的速度发布者或放宽围栏来恢复运动。

## 离线检查

```bash
python3 tests/test_odom_stream.py -v
```
