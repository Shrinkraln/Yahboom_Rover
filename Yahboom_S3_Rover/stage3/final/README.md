# 具身任务审计看板

本目录由原 ROS2/final.tar.gz 内的 dashboard.html、web_bridge.py、socket.io.min.js 适配而来。保留三列界面、事件卡片、地图和雷达、相机、VLM 三件套、心跳、拦截日志及证据链。未复制旧证据链、私有配置或虚拟环境。组号保留原页面 G14，若按仓库 G42 交付，可设置 export ROVER_GROUP=G42。

从工程根目录运行，保留上两级目录的 host 模块。

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r stage3/final/requirements.txt
.venv/bin/python stage3/final/web_bridge.py
```

访问 <http://127.0.0.1:5000/>。默认使用回环接口和同源 Socket.IO。笔记本看另一台 Linux 主机时用 SSH 转发，运行 ssh -N -L 5000:127.0.0.1:5000 用户名@主机地址，再打开本机地址。BRIDGE_PORT 可修改端口。不要双击 HTML 代替 HTTP 服务。

## 启动模式

| 在 web_bridge.py 后附加 | 指令去向 |
|---|---|
| 无 | 离线模拟。输入“左移 500 毫秒”，确认后验证卡片与证据链。无传感器时保留占位 |
| --cloud | 调用根目录 README 所述兼容 API，模拟执行，无 ROS 输出 |
| --live | ROS 实车，使用固定语法。先加载 ROS 环境和 Agent，默认域 20 |
| --live --cloud | 云端翻译，参数审计，人工确认，主控状态复核，发送 /cmd_vel |
| --live --agent | 使用原有课程 Agent，发布 /agent/instruction，订阅 /agent/plan_events，桥本身不发布速度 |
| --mcp | 同进程运行浏览器看板和 MCP stdio，可叠加 --live 或 --cloud，不能与 --agent 同用 |

单步模式复用 host/control.py，每条运动提案有效 10 秒，确认权限限于发起页面。第一击急停先取消并发零速，4 秒内第二击触发锁定请求。也可直接输入“急停”。外部 Agent 模式保留原双击确认，确认后发 /agent/estop 的 STOP 和 /car/estop 的 true。急停请求不代表硬件已停车。网关离线时须现场断电。单步模式下浏览器断开被桥检测到时会取消当前页面的控制，网络异常的最终保护由 MCU 执行。

外部 Agent 模式保留巡检、寻物、陷阱三个示例。此模式依赖原有 agent_serve.py、task7、task8、导航与视觉环境，按原平台单独启动。该包不启动这些服务。原导航执行器必须自行适配 MCU 的零速解锁、连续两秒上限等保护规则，未验证连续导航。单步模式下示例改为平移、旋转与超限。单步参数审计只核对动作、速度、时长和控制状态，不能替代原地图围栏和任务规划审计。

## 底盘点动

左上角选择单步时长（200、500 或 1000 ms），点前进、后退、左移、右移、左转或右转。核对下方显示的方向、速度和时长，10 秒内点确认只走一步。平移固定 0.08 m/s，转向固定 0.30 rad/s。按钮使用本地固定动作，在云端模式下也不调用模型。自然语言仍从原指令入口发送，在任务卡里确认。使用外部 Agent 时隐藏点动面板，以免产生第二路控制。

中间的停车键或 Esc 立即请求零速并取消提案。右上角急停仍支持两击锁定。实车未收到新鲜主控状态、速度话题匹配异常、近障或急停时，查看按键下方的提示。未确认链路稳定前保持静止，先在模拟模式试按。速度乘时长仅为指令目标，校准时用卷尺记录实际位移。

## 输入与输出

- 默认 JPEG_TOPIC 为 /espRos/esp32camera，使用 CompressedImage。CAM_ROTATE 可选 180 或 0。若走课程 Image 输入，加 --raw，默认 IMAGE_TOPIC 为 /image_raw，需系统安装 python3-opencv 与 python3-numpy。该开关影响网页显示，MCP 快照仍使用独立相机的 JPEG。
- 保留 POSE_TOPIC、ODOM_TOPIC、MAP_TOPIC、SCAN_TOPIC、EVENTS_TOPIC、INSTRUCTION_TOPIC、ESTOP_TOPIC。优先 /amcl_pose，超时后回退 /odom。只有地图和 AMCL 都可用时才作世界坐标叠加，缺失时可看极坐标雷达。叠加仍假定雷达与底盘原点和朝向一致，精确定位需验证实际外参。
- 保留 nl_instruction、ui_event、estop、pose、map、scan、image、plan_event、health、chain。新增 proposal、confirm_motion、cancel_motion、clear_proposal、notice 和 rover_status。急停与普通停车记录为 estop 和 stop。
- 传感器每收到新样本才允许向浏览器刷新。页面每 250 ms 检查一次。姿态和雷达阈值 1000 ms，相机 2000 ms，显示切换还要计入轮询和调度延迟。只收到过一次的静态地图允许向新页面回放。网页冻结不负责物理停机。
- /healthz 用于检查 HTTP 服务。/chain.jsonl 返回桥侧事件。CHAIN_PATH 指定文件，LOG_DIR 指定日志目录。模拟与实车可分别配置路径，避免混用。指令文本会入链，禁止在指令中粘贴 API Key。
- 使用 MCP 时按 host/mcp.example.json 配置，客户端启动桥后即可在浏览器旁观。密钥用进程环境传入。不要再启动另一个网关或同端口桥。原 host/gateway.py 仅留作独立诊断和测试。

## 验证

```bash
.venv/bin/python tests/dashboard_bridge.py
.venv/bin/python -m pip install -r host/requirements.txt
.venv/bin/python tests/dashboard_mcp.py
```

桥接测试覆盖六向点动、参数白名单、主控拦截、确认、掉线取消、多浏览器、急停、异常雷达值、外部 Agent 事件。MCP SDK 通过真实 stdio 调用并检查 HTTP 证据链。浏览器通过本机 Socket.IO 接收测试样本，验证超限拒绝、确认、暂停输入后灯变红、恢复输入后变绿、两击急停和时间戳单调性。测试使用模拟 ROS 消息和测试 JPEG。没有连接实车、付费模型或真实导航服务。
