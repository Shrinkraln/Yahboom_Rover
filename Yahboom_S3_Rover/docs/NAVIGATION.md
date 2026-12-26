# 建图后在原看板上定点导航

从 `Yahboom_S3_Rover` 目录运行。上位机使用现有四轮麦克纳姆固件，模拟不依赖 ROS，实车使用 ROS 2 Humble。默认只模拟，点击地图仅预览。每次确认一条路线，行驶期间可用左侧停车键或 Esc 中断。

## 1　建图还在运行时，先试模拟

已装过看板依赖和 NumPy 可跳过安装。模拟与建图看板分开端口，实际建图时不要切换正在控制小车的工作目录或分支，可以用另一个 git worktree。

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r stage3/final/requirements.txt
.venv/bin/python -c "import numpy" || .venv/bin/python -m pip install numpy
BRIDGE_PORT=5001 bash tools/navigate.sh demo
```

打开 [模拟看板](http://127.0.0.1:5001)。输入 `A`，点「预览路线」，再点「开始模拟」。从白十字 (0.80, 0.80) 到近点 (0.80, 1.00) 应向上平移。输入 `B` 可看到绕过红色障碍的路径。点击红色障碍或贴近边界会提示拒绝。模拟按下发速度与时间积分，不包含轮滑、制动、丢帧或真实雷达。退出时丢弃临时示例图，不写入 maps_local。

## 2　用刚建好的地图预演

按[建图步骤](MAPPING.md)停车，在建图终端按 Ctrl+C，等出现「本轮已保存」。复制打印出的目录，里面应有 map.npz。停掉旧看板和示例进程。

```bash
read -erp "本轮地图目录 " D
read -rp "外廓半径和停车余量（mm，空格分隔） " R M
bash tools/navigate.sh "$D" "$R" "$M"
```

打开 [看板](http://127.0.0.1:5000)。底图固定为 2 m × 2 m，左下角是 (0, 0)，向右为 +X，向上为 +Y。坐标单位为米。只地图或叠加视图都可点选。也可输入 [places.json](MAPPING_REFERENCE.md) 中的完整地点名称或别名。青线为路径，圆环为目标。换点、停车或预览超出 10 秒都要重新确认。

程序读取 map.npz 中的静态 grid，重算净空。上次停车时的动态代价不会作为当前障碍。黑色未知格、占用值超过 25 的格子和场地边界均限制通行。若起点被拒或通路过窄，核对物理环境并补图。不要缩小实测外廓和停车余量来消除提示。

## 3　实车短距离验证

1. 先在原点动模式验证四轮方向、编码器、零速停车、急停、制动距离和雷达左右。确认现场平整、无台阶和人员，随时能切断驱动电源。只保留一个 Agent，退出旧看板、建图、回放和其他速度源。
2. **每次启动实车导航前把车心放回 (0.80, 0.80) m，车头朝右即 +X，保持静止。** 首帧里程计对应这个起点。不要从建图结束位置直接启动。启动后不要搬动车辆。
3. 使用建图时相同的安装参数和扫描方向。R 要覆盖车心和雷达中心各自到车体最远边缘的距离，M 要覆盖控制和通信延迟、滑行、定位与打滑误差。沿用原有限制，R 至少 185 mm，M 至少 50 mm，合计小于 800 mm。下限不是实测值。
4. 在上一步终端退出模拟，保留 D、R、M。Agent 已运行就跳过第一条命令。

```bash
# 独立终端，保持运行
bash tools/agent.sh 9999
```

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
read -rp "雷达相对车心 X Y Z（mm）和偏航角（度） " X Y Z A
bash tools/navigate.sh "$D" "$R" "$M" --live --laser "$X" "$Y" "$Z" "$A"
```

有标定文件时追加 `--profile calibration_local/地面标签/scales.json`，默认 preview 使用单位系数。仅在建图同样禁用了原始 X3 左右修正时追加 `--no-reverse-scan`。

5. 刷新看板，确认「实车 · 定点导航」。检查车标、雷达点与纸箱位置，先在净空充足处选前方约 10 cm 的点，复核目标后点「确认实车导航」。观察第一段，实测停车位置。方向或距离异常立即停车。网页断开时不要依赖屏幕显示判断是否停车。

## 4　执行逻辑与限制

- 只用已知起点及增量里程计估算车位。雷达核对底图一致性，不会自动寻找初始位姿或纠正累计漂移。重复结构可能误匹配，稀疏场地可能拒绝启动。到达判据是里程计距目标不超过 4 cm，实际误差需实测。
- 先尝试直达，否则用八邻域 A* 绕障，禁止对角切角，再逐段复核车体扫过的区域。四轮保持原朝向平移，以 0.08 m/s 走 100～500 ms，段间发零速并重新读取位置。2 分钟超时。没有自动旋转到指定朝向。
- 实车确认前，把当次雷达回波纳入规划。每次下发非零速度前复核主控、话题、里程计、全周覆盖、地图吻合度和前瞻净空。若路线受阻，停车后检查环境，重新选点规划。不会自动绕开新障碍后继续。
- 预览仅原浏览器可以确认。控制页断开、心跳超过 0.8 秒未更新、里程计跳变、车头偏转超过 15° 或未向目标前进都会中止。急停锁存后按原固件流程现场检查。软件停车仍依赖通信和主控保护。
- 雷达与底图吻合不足时，先检查起点、车头、外参、地图目录和纸箱是否移动。全周回波仍需满足原有 12 扇区覆盖。底图范围内至少 10 束且至少 35% 的有效回波应靠近已知障碍，匹配方向需有足够角度跨度。这些是首版检查阈值，尚未实车标定。

## MCP 接入（浏览器之外的控制端）

导航模式可与 MCP 同时启用，网页与 MCP 共用同一份路线状态：同一时间只允许一个客户端持有已确认的路线。

```bash
# 模拟（与看板同进程，看板仍在 5000/5001 端口）
.venv/bin/python stage3/final/web_bridge.py --navigate "$D" --footprint 200 50 --mcp
# 实车：在末尾追加 --live --laser X Y Z A，其余要求与第 3 节相同
```

MCP 工具按顺序使用：`places()` 列出可导航地点；`preview_route(place=…)` 或 `preview_route(x=…, y=…)` 规划并返回一次性 token；确认后调用 `navigate(token)`，阻塞至到达、故障或 stop。行驶期间网关内部的心跳线程代替浏览器心跳，预览超过 10 秒或执行出错都要重新选点。`stop()` / `emergency_stop()` 随时可用。检测工具 `detect_objects()` 对最新相机帧运行本地模型（`host/detect.py`，模型与阈值配置见根 README），结果同时写入看板事件链；未配置模型时返回 available=False，不影响导航。云端 AI 走原有 `propose`/`execute`（--cloud 模式）以及客户端自行把 `camera_snapshot()` 图像发给多模态模型。

自然语言导航用参考客户端（路线 A，云端模型负责编排工具序列，移动前强制人工确认）：

```bash
export ROVER_API_BASE='https://…/v1' ROVER_MODEL='…' ROVER_API_KEY='…'
.venv/bin/python tools/nl_agent.py --server .venv/bin/python \
    stage3/final/web_bridge.py --navigate "$D" --footprint 200 50 --mcp
```

交互输入如「去近点」「左移 200 毫秒」「看看周围有什么」；`navigate`/`execute` 执行前
逐次确认，急停关键词直接走确定路径。非交互终端（脚本/无人值守）需显式 `--yes`。
模块接口清单见 [INTERFACES.md](INTERFACES.md)。

## 离线回归

```bash
.venv/bin/python -m unittest discover -s tests
.venv/bin/python tests/dashboard_navigation.py
.venv/bin/python tests/dashboard_bridge.py
.venv/bin/python tests/dashboard_panels.py
```
