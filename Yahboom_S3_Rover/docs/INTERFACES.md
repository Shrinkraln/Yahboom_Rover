# 各模块对接接口清单（task10/11 部署）

坐标系与安全阈值沿用既有约定：2 m × 2 m 场地左下原点，+X 右 +Y 上，车心起点
(0.8, 0.8) m，初始车头 +X（导航）/ +Y（建图）。未经确认不得改动坐标系或降低保护阈值。

标注约定：**已对齐** = 代码与测试已落地；**待定** = 接口设计待确认，内部代码已预留。

## 1　MCU ↔ 主机（ROS 2 话题）——已对齐，MCP 导航无需改 MCU

MCP、导航、看板全部运行在上位机，复用现有固件接口。**不需要修改 MCU 订阅或发布的话题**，
也不需要重烧固件（导航分支固件为旧版 main.c，功能等价；实车可沿用含 M2 诊断的交接版）。

| 话题 | 方向 | 约定 | 导航使用 |
|---|---|---|---|
| /cmd_vel | 主机→MCU 订阅 | 可靠，深度 1。linear.x/y ≤ 0.2 m/s，angular.z ≤ 0.6 rad/s，其余分量为 0。网关 20 Hz 刷新，先发零速握手 | 导航段脉冲（≤0.08 m/s、100–500 ms）|
| /car/estop | 主机→MCU 订阅 | 可靠。true 锁存，false 不解锁，需整车断电重启 | 急停 |
| /odom | MCU→主机发布 | 可靠，目标 50 Hz，odom→base_footprint，速度来自编码器 | 增量里程计（固定起点注册，不做全局定位）|
| /imu | MCU→主机发布 | best effort，base_link，诊断四路编码器增量（linear_acceleration.x/y、angular_velocity.x/y），协方差首项 -1 | 车轮故障记录（只读）|
| /scan | MCU→主机发布 | 可靠，最多 10 Hz，361 格 −π～π，0.05～12 m，laser_frame | 底图一致性核对 + 实时障碍 |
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
| preview_route | place 或 x,y | 路线 path + 一次性 token（10 秒过期）| — |
| navigate | token | 阻塞至到达（4 cm 内）/故障/stop；MCP 侧心跳维持 | **必须** |
| detect_objects | — | {available, detections:[{label,score,box(归一化 0..1)}]} | — |

错误约定：工具异常 → isError + 中文原因（≤160 字）；导航未启用 → "未启用导航"。
令牌只绑定提案，不鉴别操作者，客户端需自行做人工确认。

## 3　自然语言输入 → 导航 ——路线 A 已实现

- **路线 A：客户端编排（已实现）**。参考客户端 `tools/nl_agent.py`：启动 MCP 服务端，
  加载 10 个工具 schema，云端模型（OpenAI 兼容 /chat/completions，需支持 function
  calling，环境变量沿用 ROVER_API_BASE/ROVER_MODEL/ROVER_API_KEY）把自然语言拆成工具
  序列，客户端循环执行并把结果回喂模型。**execute 与 navigate 在执行前强制人工确认**
  （非交互终端必须显式 --yes）；急停关键词走确定路径直接调 emergency_stop，不依赖
  模型。客户端与服务端错误约定一致：工具异常以中文原因回喂模型。云端凭据留在客户端。
  测试：tests/test_nl_agent.py（含端到端「去近点」→ places → preview → 确认 → navigate
  → 到达）。
- 路线 B（服务端翻译 propose_navigation）：未实现，如需服务端翻译可在此基础上加。

## 4　语义地图 ——部分待定

已对齐（现状即契约）：
- places.json（地图目录内）：`[{name, aliases, x, y, frame:"map"}]`，名称与别名
  全局唯一；Arena.target() 只接受 place 或 x,y，plan() 只做占用栅格 A*（含净空）。

待定（内部已预留，接口定稿前不接入控制链路）：
- **检测落图**：detect_objects 目前只输出归一化图像框，没有相机外参与深度假设，
  不能映射到地图坐标。落图需要相机相对车心/雷达的外参标定，或与 /scan 回波关联。
  定稿前检测结果不参与避障和限域检查。
- **语义目标解析**："去瓶子旁边" 需要 LLM 把语义对象解析为地点或坐标（复用路线 B
  的翻译环节），以及一层带时间戳与置信度的语义层。建议格式（预留）：
  semantic.json = `[{label, score, x, y, stamp_s}]`，与 places.json 同目录，
  由标定后的检测投影写入；route 的 target() 扩展语义名匹配即可复用现有 A*。

### 语义地图准备清单（在雷达代价图之上叠加语义层）

雷达扫描 → 静态栅格/代价图（map.npz）是语义层的位置骨架，语义目标应落在骨架的
障碍格或附近空地上。还需要准备：

| 项 | 现状 | 要准备的内容 |
|---|---|---|
| 检测模型 | detect.py 已就绪 | YOLOv8 导出 ONNX 放 models/yolov8n.onnx 或用 ROVER_DETECT_MODEL；自训模型则按 COCO80 或自定义类别表替换 classes |
| 相机内参 | 桥支持 calib:=camera_info.yaml | 棋盘格标定生成 camera_info.yaml（焦距、光心、畸变） |
| 相机外参 | **无** | 实测相机相对车心/雷达的 X、Y、Z 与 yaw、pitch（Z 与 pitch 决定地面投影） |
| 时间同步 | 相机与主控时钟不同源 | 检测帧与车位姿配准方案：建图/导航时记录"检测帧序号 + 当时位姿"，离线投影聚合，避开实时对时 |
| 类别白名单 | 无 | 导航只关心哪几类（人、瓶、纸箱…），投影只落白名单类别 |
| 2D 雷达限制 | X3 扫描面固定高度 | 低于/高于扫描面的小目标不会出现在代价图：语义点可能落在"空地"上，导航判据必须保留外廓净空检查，不能用语义点代替障碍检查 |
| 聚合策略 | 无 | 同一位置多次检测的合并（置信度加权/众数）与过期清除（stamp_s） |

软件就绪度：检测、投影（地面假设 + 代价图深度锚定）、聚合、semantic.json、采集记录器
（tools/semantic_pass.py）、route.target() 语义名、MCP preview_route(semantic=…)、
places() 语义列表**已实现并有测试**（tests/test_semantic.py，端到端含采集→投影→
聚合→语义导航预览）。**仍待定**：camera_info.yaml 导入（现用 --calib 数字参数）、
类别白名单策略、看板语义图标渲染。

两段式流水线（模拟即可验证）：
```bash
ROVER_DETECT_STUB="bottle 0.9 0.4 0.6 0.6 0.8" \
.venv/bin/python tools/semantic_pass.py --out 采集.jsonl --frames 20 \
    --server .venv/bin/python stage3/final/web_bridge.py \
    --navigate 地图目录 --footprint 200 50 --mcp
.venv/bin/python host/semantic.py 采集.jsonl 地图目录 \
    --camera 0.05 0 0.3 0 20 --calib 300 300 320 240 --size 640 480
```

## 5　看板 ↔ 桥 ——已对齐

- Socket.IO：rover_status / map / pose / scan / image / plan_event / chain / health；
  导航模式 nav_preview / nav_heartbeat / nav_confirm。
- 检测事件：plan_event `type:"vision"` + `yolo:[{label,score,box}]`，面板已有
  三件套对照表渲染路径（panel_bridge.js:457），无需改面板。

## 6　环境变量与配置 ——已对齐

| 组 | 变量 |
|---|---|
| 桥 | BRIDGE_PORT、CHAIN_PATH、POSE_TOPIC、ODOM_TOPIC、MAP_TOPIC、SCAN_TOPIC、IMAGE_TOPIC、JPEG_TOPIC、EVENTS_TOPIC、INSTRUCTION_TOPIC、ESTOP_TOPIC、CAM_ROTATE |
| 云端 AI | ROVER_API_BASE、ROVER_MODEL、ROVER_API_KEY（仅上位机，勿入仓库）|
| 本地检测 | ROVER_DETECT_MODEL、ROVER_DETECT_CONF、ROVER_DETECT_NMS、ROVER_DETECT_STUB、ROVER_SIM_CAMERA |
| ROS | ROS_DOMAIN_ID（主控/相机/Agent/上位机统一）|

## 7　分支维护建议

- **feature/map-navigation**：task10/11 开发分支（当前工作区未提交：detect.py、
  gateway.py、navigation.py、web_bridge.py、三个测试文件、README、NAVIGATION.md、
  INTERFACES.md）。按功能分次提交：本地检测 → MCP 工具 → 文档。
- **main**：建图修复 + 交接版（含 M2 诊断，本机暂存在 stash@{0}，恢复用
  `git stash pop`）。合并导航分支时对照两边坐标约定与看板逻辑（control.py、
  web_bridge.py、panel_bridge.js、地图点击坐标），main.c 两边不同需人工裁决。
- **handoff/rover-20261226**：实车核对版，不要批量拣选提交。
- 不要提交：sdkconfig（含 WiFi 凭据）、rover_*.log、maps_local、.venv。
- 两套控制端（网页与 MCP、建图与导航）不要同时运行。
