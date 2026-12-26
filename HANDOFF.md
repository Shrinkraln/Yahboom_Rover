# Yahboom S3 小车交接 · 2026-12-26

**接手时先查左后轮 M2。** 最后一次实车记录显示 FEEDBACK 锁存，输出已关闭。静止建图链路短测通过，行驶建图、坐标实测和导航闭环仍待验收。不要解除保护来验证导航。

## Git 版本与边界

以下为交接时快照。所有路径除特别说明外均相对 [Yahboom_S3_Rover](Yahboom_S3_Rover/)。

| 分支 | 基线 | 用途 |
|---|---|---|
| main | 593beda | 远端默认分支，包含按轮次建图和退出保存 |
| fix/mapping-odom-gaps | 8875223 | [PR #1](https://github.com/Shrinkraln/Yahboom_Rover/pull/1)，里程计中断、坏帧隔离、位姿诊断和 CI，交接时未合并 |
| feature/map-navigation | e3acbdd | 比当时 main 多 4 个提交。独立的路线、导航和看板功能，见[导航说明](https://github.com/Shrinkraln/Yahboom_Rover/blob/e3acbdd/Yahboom_S3_Rover/docs/NAVIGATION.md) |
| handoff/rover-20261226 | 从 8875223 分出 | 本次交接版，包含已有坐标补丁、WiFi 故障上报与记录器。建议先在此复核实车 |

实车电脑最后显示本地 main 领先 origin/main 4 个提交，末次 cherry-pick 为 23f84c1。其余提交的对应关系待核对。另有 9 个修改文件，涉及 docs/MAPPING.md、docs/MAPPING_REFERENCE.md、host/arena.py、host/survey.py、main/main.c、stage3/final/panel_bridge.js、stage3/final/web_bridge.py、tests/dashboard_panels.py、tests/test_survey.py，以及未跟踪的 wheel_wifi_log.py。本分支用已有补丁重建这十项，未直接读取实车工作区。未收录私有配置、实车日志或本次地图。不要把本机 main 的提交全部再次拣选到交接分支。

### 实车电脑核对，保留原工作区

2026-12-26 实车电脑已对比交接提交 `401f002`。在 Yahboom_S3_Rover 子目录中，9 个本地修改的已跟踪文件与交接版均无差异。git status 中的 M 表示相对本地 main 有修改。此结论只覆盖该子目录，不涉及本机提交历史或运行环境。

唯一待核对的是 `wheel_wifi_log.py`。交接分支有 226 行，本地为未跟踪文件。git diff --stat 将其列为删除，无法据此判断本地内容是否相同。实车电脑可直接在 Yahboom_S3_Rover 目录执行以下只读检查，无需切换分支。

```bash
git rev-parse 401f002:Yahboom_S3_Rover/wheel_wifi_log.py
git hash-object --no-filters -- wheel_wifi_log.py
```

两行均为 `2d6c12d2296de63de9209409937aff7cee21a02a` 即字节一致。若不同，用以下命令查看差异，保留本机文件。

```bash
git show 401f002:Yahboom_S3_Rover/wheel_wifi_log.py | diff -u - wheel_wifi_log.py
```

若有本机独有修改，先在原目录新建本地保留分支，逐项审查并按文件提交。不要批量加入 rover_*.log、密钥或本地地图。合并导航时先对照两边的坐标约定和看板逻辑，重点检查 control.py、web_bridge.py、panel_bridge.js 及地图点击坐标。两套控制端不要同时运行。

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
| 导航分支独有的 tools/navigate.sh、host/route.py、host/navigation.py | 导航入口、路线规划、导航执行 |

安装与硬件见 [BRINGUP](Yahboom_S3_Rover/docs/BRINGUP.md)、[MOTOR_CHECK](Yahboom_S3_Rover/docs/MOTOR_CHECK.md)。建图细节见 [MAPPING](Yahboom_S3_Rover/docs/MAPPING.md) 和 [MAPPING_LINK](Yahboom_S3_Rover/docs/MAPPING_LINK.md)。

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

场地 2 m × 2 m，40 × 40 格，分辨率 0.05 m。左下角原点，右为 +X，上为 +Y。车心 (0.80, 0.80) m，车头初始朝 +Y。车前障碍应在车标上方，车左障碍在左侧。旧坐标地图与新图分开。不要仅凭底图可见判断是否允许移动。

## 最后一次实测与后续顺序

- 静止采集 10 秒，/survey/odom 18.7 Hz、/mapping_scan 7.7 Hz、/mapping_pose 10 Hz、/survey/map 1 Hz。结束各一个发布者，四路过期均 0。位姿重复或乱序计数 9。map → slam_map → odom → base_footprint 可查询。此前 Web 报错本轮未复现，仍需带 Web 复测。
- 另一轮原始 /scan 有 8/374 帧 short_intensities。1508 字节帧的偏移 1504 应为 0，异常末字按浮点解读近似距离。建图入口丢弃坏帧，损坏发生位置仍未知。不能据此判定 WiFi 丢包或底盘故障原因。
- 实车文件 wheel_20261226_144135_182445.jsonl。trip_ms=681183 的多条记录为同一次锁存。M2 左后首先触发 LOW_OR_REVERSE，目标 -80 mm/s，原始和滤波值 0，低反馈 410 ms，控制周期 9770 μs。上周期 PWM [635,-637,-636,636]，触发周期四轮增量 [0,0,0,0]。状态 523，四轮模式，输出已停。单周期全零不能推出四轮持续堵转。
- 先核对断电状态下的 M2 接线、滚子及机械阻力，再按电机检查文档核验编码器、方向和驱动输出。保留 400 ms 保护阈值。区分车轮实际未动与车轮转动但反馈缺失。故障原因排除后再整车断电重启，复测四轮、静止建图、坐标、限域点动、保存回放，最后评估导航。
- 本次整合验证覆盖 test_mapping.py、test_odom_stream.py、test_survey.py 共 50 个离线用例，另做 JS 语法检查和 WiFi 日志模拟。未在实车运行此交接提交。可用以下命令复查。

```bash
python3 -m unittest discover -s tests -p 'test_mapping.py'
python3 -m unittest discover -s tests -p 'test_odom_stream.py'
python3 -m unittest discover -s tests -p 'test_survey.py'
node --check stage3/final/panel_bridge.js
```
