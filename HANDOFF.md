# Yahboom S3 小车交接 · 2026-12-26

**接手时先查左后轮 M2。** 最后一次实车记录显示 FEEDBACK 锁存，输出已关闭。静止建图链路短测通过，行驶建图、坐标实测和导航闭环仍待验收。不要解除保护来验证导航。

## 统一开发入口

日常开发和交接使用 `main`。以下分支保留历史，表中提交为本次整合时的版本。旧分支不会随 main 自动更新。

| 来源 | 提交 | 整合情况 |
|---|---|---|
| main | 16766b5 | 整合前的基线，已含建图修复和 M2 四轮诊断 |
| feature/map-navigation | 007acfe | 导航、检测和自然语言工具已随坐标任务分支纳入 |
| feature/coordinate-actions | fe774c7 | 坐标转圈、目标点拍照、Web 控制和新版地图 |
| fix/wheel-feedback-report | f6933c5 | 轮速判读、WiFi 信标、测试与排查文档 |
| fix/mapping-odom-gaps | 8875223 | 运行代码此前已拣选到主线，旧分支专属的 CI 配置未引入 |
| handoff/rover-20261226 | 7e2e849 | 保留早期交接快照，勿用旧版覆盖当前代码 |

每次换 AI 前先查看 `git status -sb`，确认没有未保存的源码改动。运行日志、私有配置和本机地图留在本地。以下命令适用于本地已有 main 的工作副本，若提示分叉或文件冲突，保留现场核对，避免强制重置。

```bash
git fetch origin && git switch main && git merge --ff-only origin/main
```

从仓库根目录进入 `Yahboom_S3_Rover`。以下路径和操作均以该目录为准。运行不同模式前先退出旧控制端，避免重复发布速度。

## 文件索引

| 路径 | 负责内容 |
|---|---|
| main/main.c、board.c | 10 ms 控制任务、故障首帧和 UDP 日志、硬件接口 |
| main/drive.c、drive.h | 麦轮正逆解、速度控制、锁存和停机条件 |
| main/x3.c、bridge.c | 解析雷达、micro-ROS 通信。此车 /imu 诊断字段携带四轮编码器增量 |
| tools/agent.sh、tools/map.sh、config/rover_slam.yaml | Agent、建图进程编排、SLAM 参数 |
| host/map_tf.py、calibrate.py | 里程计时序、雷达 CDR 校验、TF、位姿转发和校准 |
| host/arena.py、costmap.py | 场地坐标、裁剪、代价层与保存 |
| host/control.py、survey.py、explore.py | ROS 控制接口、限域运动检查、探索逻辑 |
| stage3/final/web_bridge.py、panel_bridge.js | Web 服务、模式、地图绘制和交互 |
| tools/check_mapping_link.py、wheel_wifi_log.py | 建图时序与 TF 检查、车轮故障记录。两者均只读 |
| tests/test_odom_stream.py、test_mapping.py、test_survey.py、dashboard_panels.py | 时序、建图、场地保护、看板回归 |
| tools/navigate.sh、host/route.py、host/navigation.py | 导航入口、路线规划、导航执行 |
| host/mission.py、photo.py、vision_mcp.py | 坐标指令、取景与视觉工具 |
| tools/nl_agent.py、host/gateway.py | 自然语言客户端与 MCP 工具 |

安装与硬件见 [BRINGUP](Yahboom_S3_Rover/docs/BRINGUP.md)、[MOTOR_CHECK](Yahboom_S3_Rover/docs/MOTOR_CHECK.md)。建图细节见 [MAPPING](Yahboom_S3_Rover/docs/MAPPING.md) 和 [MAPPING_LINK](Yahboom_S3_Rover/docs/MAPPING_LINK.md)。

导航与任务示例参见 [NAVIGATION](Yahboom_S3_Rover/docs/NAVIGATION.md) 和 [INTERFACES](Yahboom_S3_Rover/docs/INTERFACES.md)。离线看板可运行 `bash tools/navigate.sh demo`。

## 复现和操作

Ubuntu 22.04、ROS 2 Humble。以下命令在 Yahboom_S3_Rover 下执行。每个终端先加载环境。新工作区需另行准备 .venv 和本机配置。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
```

1. 保持停车。终端一运行 `bash tools/agent.sh 9999`，已有 Agent 则复用。
2. 故障仍在时先运行 `/usr/bin/python3 wheel_wifi_log.py --domain 20 --duration 20`。文件写入 ~/rover_logs/wheel_*.jsonl。补丁固件通过 UDP 10001 每约 3 秒重报首个故障，断电前留存。仅接收 UDP 用 --udp-only。
3. 终端二运行 `bash tools/map.sh`，只开一套。每次开始新图，等锁定起点和位姿首帧。保持终端运行。停车后 Ctrl+C 保存并退出，查看 maps_local/本轮目录的 map.npz、map.pgm、map.yaml。没有有效底图时检查保存结果。
4. 终端三运行 `python3 tools/check_mapping_link.py --mapping --seconds 10`。车端输入用 `python3 tools/check_mapping_link.py --detail --seconds 60`。两个参数可组合。
5. 只看图用 `.venv/bin/python stage3/final/web_bridge.py --observe`，浏览器打开 http://127.0.0.1:5000/ 。排除底盘故障并复核停车能力后，关闭只读看板，按 MAPPING.md 使用 --live --survey 和实测外廓半径、停车余量（mm）。不使用普通 live 模式替代 Survey。

场地 2 m × 2 m，新版 100 × 100 格，分辨率 0.02 m，旧版为 40 × 40 格。左下角原点，右为 +X，上为 +Y。车心 (0.80, 0.80) m，车头初始朝 +Y。车前障碍应在车标上方，车左障碍在左侧。旧坐标地图与新图分开。不要仅凭底图可见判断是否允许移动。

## 最后一次实测与后续顺序

- 静止采集 10 秒，/survey/odom 18.7 Hz、/mapping_scan 7.7 Hz、/mapping_pose 10 Hz、/survey/map 1 Hz。结束各一个发布者，四路过期均 0。位姿重复或乱序计数 9。map → slam_map → odom → base_footprint 可查询。此前 Web 报错本轮未复现，仍需带 Web 复测。
- 另一轮原始 /scan 有 8/374 帧 short_intensities。1508 字节帧的偏移 1504 应为 0，异常末字按浮点解读近似距离。建图入口丢弃坏帧，损坏发生位置仍未知。不能据此判定 WiFi 丢包或底盘故障原因。
- 实车文件 wheel_20261226_144135_182445.jsonl。trip_ms=681183 的多条记录为同一次锁存。M2 左后首先触发 LOW_OR_REVERSE，目标 -80 mm/s，原始和滤波值 0，低反馈 410 ms，控制周期 9770 μs。上周期 PWM [635,-637,-636,636]，触发周期四轮增量 [0,0,0,0]。状态 523，四轮模式，输出已停。单周期全零不能推出四轮持续堵转。
- 先核对断电状态下的 M2 接线、滚子及机械阻力，再按电机检查文档核验编码器、方向和驱动输出。保留 400 ms 保护阈值。区分车轮实际未动与车轮转动但反馈缺失。故障原因排除后再整车断电重启，复测四轮、静止建图、坐标、限域点动、保存回放，最后评估导航。

## 离线回归

在项目目录执行。实车闭环、真实相机和外部视觉服务需分别验收。

```bash
bash tests/run.sh
node --check stage3/final/panel_bridge.js
python3 tests/dashboard_panels.py
python3 tests/dashboard_bridge.py
python3 tests/dashboard_navigation.py
python3 tests/dashboard_mcp.py
python3 tests/dashboard_navigation_mcp.py
```
