# 各模块对接接口清单（task10/11 部署）

坐标系与安全阈值沿用既有约定：2 m × 2 m 场地左下原点，+X 右 +Y 上，车心起点
(0.8, 0.8) m，建图和导航初始车头均为 +Y。未经确认不得改动坐标系或降低保护阈值。

标注约定：**已对齐** = 代码与测试已落地；**待定** = 接口设计待确认，内部代码已预留。

## 1　MCU ↔ 主机（ROS 2 话题）——已对齐，MCP 导航无需改 MCU

MCP、导航、看板全部运行在上位机，复用现有固件接口。**不需要修改 MCU 订阅或发布的话题**，
旧 361 槽固件可继续工作，721 槽模式需要重新编译并烧录。

| 话题 | 方向 | 约定 | 导航使用 |
|---|---|---|---|
| /cmd_vel | 主机→MCU 订阅 | 可靠，深度 1。linear.x/y ≤ 0.2 m/s，angular.z ≤ 0.6 rad/s，其余分量为 0。网关 20 Hz 刷新，先发零速握手 | 导航段脉冲（≤0.08 m/s、100–500 ms）|
| /car/estop | 主机→MCU 订阅 | 可靠。true 锁存，false 不解锁，需整车断电重启 | 急停 |
| /odom | MCU→主机发布 | 可靠，目标 20 Hz，odom→base_footprint，速度来自编码器 | 增量里程计（固定起点注册，不做全局定位）|
| /imu | MCU→主机发布 | best effort，base_link，诊断四路编码器增量（linear_acceleration.x/y、angular_velocity.x/y），协方差首项 -1 | 车轮故障记录（只读）|
| /scan | MCU→主机发布 | 可靠，最多 10 Hz，361 或 721 槽 −π～π，0.05～12 m，laser_frame | 底图一致性核对 + 实时障碍 |
| /car/status | MCU→主机发布 | best effort，10 Hz。低 8 位原因，位 8 非零 PWM，位 9 四轮 | 状态闸门（READY/TIMEOUT/NEED_ZERO 才允许动作）|

实车导航前置条件：四轮 lab2 固件、PWM 已使能、Agent 唯一、起点人工摆位注册、
雷达外参 `--laser X Y Z A` 与建图一致、`/survey/map` 无发布者（不在建图）。

## 2　MCP ↔ 客户端（stdio JSON-RPC）——已对齐，工具 10 个

客户端配置见 host/mcp.example.json（`web_bridge.py --mcp` 或导航模式
`--navigate 地图目录 --footprint R M --mcp`）。同一时间只有一个客户端持有路线/提案。

| 工具 | 参数 | 返回 | 人工确认 |
|---|---|---|---|
| propose | text: 自然语言 | 单步提案 plan+token（--cloud 走云端模型，否则离线语法）| 执行前确认 |
| execute | token | 发送帧数；过期/重复拒绝 | — |
| stop / emergency_stop | — | 零速 / 锁存急停 | 急停需现场检查 |
| status | — | 保护原因、话题匹配、年龄、导航路线状态 | — |
| camera_snapshot | — | 1.5 秒内 JPEG（客户端可自行发给多模态模型）| — |
| places | — | 地点名、别名、坐标列表 | — |
| preview_route | 原文 text 或显式 x,y | 路线 path + 一次性 token（10 秒过期）| — |
| navigate | token | 阻塞至动作完成、故障或停车；MCP 侧心跳维持 | **必须** |
| detect_objects | — | {available, detections:[{label,score,box(归一化 0..1)}]} | — |

错误约定：工具异常 → isError + 中文原因（≤160 字）；导航未启用 → "未启用导航"。
令牌只绑定提案，不鉴别操作者，客户端需自行做人工确认。

## 3　坐标任务

导航模式禁用单步 propose 和 execute。自然语言原样交给 preview_route 的 text 参数，禁止模型推断缺失地址。使用 2 cm 新图或同坐标的 5 cm 旧图。详见[坐标任务](NAVIGATION.md)。

## 4　照片识别与可选标注

导航不读取地点和语义标注。保留 places 工具用于历史标注查询。拍照经独立的本机 MCP 服务 vision_mcp.py 提交 JPEG，工具 inspect_target 只判断黑色水杯、木纸箱和黄色障碍物。detect_objects 保留作本地模型诊断，不能据此放行动作。

## 5　看板 ↔ 桥 ——已对齐

- Socket.IO：rover_status / map / pose / scan / image / plan_event / chain / health；
  导航模式 nav_preview / nav_heartbeat / nav_confirm。
- 检测事件：plan_event `type:"vision"` + `yolo:[{label,score,box}]`，面板已有
  三件套对照表渲染路径（panel_bridge.js:457），无需改面板。

## 6　环境变量与配置 ——已对齐

| 组 | 变量 |
|---|---|
| 桥 | BRIDGE_PORT、CHAIN_PATH、POSE_TOPIC、ODOM_TOPIC、MAP_TOPIC、SCAN_TOPIC、IMAGE_TOPIC、JPEG_TOPIC、EVENTS_TOPIC、INSTRUCTION_TOPIC、ESTOP_TOPIC、CAM_ROTATE |
| 云端 AI | ROVER_API_BASE、ROVER_MODEL、ROVER_VISION_MODEL、ROVER_API_KEY（仅上位机，勿入仓库）|
| 本地检测 | ROVER_DETECT_MODEL、ROVER_DETECT_CONF、ROVER_DETECT_NMS、ROVER_DETECT_STUB、ROVER_SIM_CAMERA |
| ROS | ROS_DOMAIN_ID（主控/相机/Agent/上位机统一）|
