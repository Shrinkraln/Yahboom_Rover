# 建图数据中断的处理

从 Yahboom_S3_Rover 目录执行。此改动只涉及上位机。原有地图、坐标约定、固件、频率和 Survey 运动保护阈值不变。

## 静止诊断

保持 Agent 和小车在线。先停车，避免在通信不稳定时点动。另开终端，使用与 Agent 相同的 ROS 域。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
/usr/bin/python3 tools/check_mapping_link.py --seconds 60
```

默认模式只订阅 /odom、/scan、/imu、/car/status。它用同一段时间对比四个话题。接收空档按上位机单调时钟计算，源间隔按连续两条消息的时间戳计算，帧龄为上位机 ROS 时间减去消息时间戳。/car/status 无时间戳。/scan 时间戳取扫描开始时刻，包含扫描用时。首尾静默也计入最长接收空档。

- 四路同时停更时，检查供电、无线连接、Agent 重连和主机负载。若原始 UDP 诊断心跳仍在，优先对照 Agent 和 ROS 接收链路。
- 只有 /odom 和 /scan 间歇中断时，对照固件 link_diag、scan_diag、Agent 日志和消息发布端。这两路在当前固件上使用可靠发布，/imu 和 /car/status 为尽力发布。接收侧的统计本身不能证明具体丢包点。
- 如有 sequence size exceeds remaining buffer，记录出现时间并检查 ros2 topic info /scan -v 和 ros2 topic info /odom -v 的类型、来源及端点数量。反序列化失败可能发生在 Python 回调之前。脚本只能统计已收到的消息，不能修复损坏的数据。

## 检查成对消息和雷达长度

在同一终端执行 `/usr/bin/python3 tools/check_mapping_link.py --seconds 60 --detail`。详细模式增加一个只读的 /scan 原始订阅，最多采集 600 秒。先核对结束时每个话题是否恰有一个预期发布者。

- 固件 publish_motion 使用同一份状态给 /odom 和 /imu 填入完全相同的秒、纳秒。按时间戳去重后，“仅 /imu”表示同时间戳的 /odom 没被这个订阅者观察到。两个话题分别发送，不能将差值直接解释为无线丢包率。
- raw_scan 是上位机取得的序列化 ROS 消息，不是 Wi-Fi 或 XRCE 原始分片。laser_frame 无强度时，361 槽为 1508 字节，721 槽为 2948 字节，后者强度长度位于偏移 2944。expected 只确认结构和长度。short_ranges 等表示声明长度大于剩余数据，other_layout 可能表示其他驱动，unsupported_cdr 表示此检查器不支持相应编码。
- raw_scan 和普通 /scan 是两个独立订阅者。未配对可能源自接收窗口、队列、调度或解析差异，不能单独证明损坏。若两者都没收到，无法据此排除 Agent 上游或 DDS 接收层的问题。若出现异常布局，保留摘要与前五条样例以供对照。

### 总字节数正确，为什么仍有 short_intensities？

在旧版 1508 字节帧中，距离数组长度位于字节偏移 56，361 个 float32 之后，偏移 1504 处是强度数组长度。若前面的字段和偏移都正确，末尾应声明 0 个强度值。详细模式会打印两个数组的实际声明数量、字段偏移和剩余字节。请同时检查 ranges 是否为 361，不能只凭总长度判定末尾损坏。摘要中的“其中普通 /scan 未收到”基于异常帧时间戳与普通订阅时间戳的集合差。

建图节点现在用原始订阅先检查 CDR1 帧结构，再由 ROS 解析。检查失败时整帧丢弃，不填补回波、不改时间戳、不复用上一帧。后续合法帧仍需通过原来的时效、姿态和扫描检查。校验只覆盖本车的建图入口，其他直接订阅 /scan 的程序（包括本诊断的普通订阅）仍可能打印中间件报错。长度合法不能证明每个测距值都正确。

## 排查 Web 的 /mapping_pose 提示

保持小车静止、Agent 在线并运行一套 `bash tools/map.sh`。建图终端按 Ctrl+C 会保存并结束，保存后的地图文件不能持续发布位姿。另开同域终端，等待脚本自然结束。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
/usr/bin/python3 tools/check_mapping_link.py --mapping --seconds 10
```

单用 `--mapping` 只检查建图输出与 TF。需要同时检查车端输入时加 `--detail`。单用 `--detail` 看不到建图输出。详细模式对异常帧尾给出的 float32 仅为相同四字节的另一种读法，不能证明损坏的位置或用于修补帧。

- 无发布者时检查建图终端是否退出、域是否一致。多源时用 `ros2 topic info /mapping_pose -v` 核对重复节点。仅保留一套建图进程。
- 有一个发布者但没有消息时，先看 /survey/odom 和 /mapping_scan，再看 slam_map → odom、map → slam_map 和 map → base_footprint。建图终端会报告里程计暂停、TF 查询失败、时间越界以及首次发布。初始阶段可能短暂等待 TF。
- 若诊断收到新鲜位姿但 Web 持续未收到首帧，核对 Web 进程的 ROS 域、Survey 模式和 /rover_gateway 的订阅。脚本与 Web 独立接收数据。端点数和 TF 仅为采集结束时的快照。
- 过期提示同时给出消息帧龄与本机距上次接收的时间。四路新鲜也仍需通过原有的位姿、围栏、雷达和车端检查。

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
