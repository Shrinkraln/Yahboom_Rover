# Stage3 具身任务审计看板

仅更新上位机。可以单独解压运行，也可以在备份原有 host、stage3/final 和 tests 目录后合并到 Yahboom_S3_Rover。保留工程外层目录结构。压缩包不包含 MCU 工程、sdkconfig、口令、旧日志或旧证据链。

## 启动

关闭旧的网页服务。在解压目录或工程根目录执行以下命令。已有可导入 ROS 的 .venv 时可跳过创建虚拟环境。

```bash
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -r stage3/final/requirements.txt
.venv/bin/python stage3/final/web_bridge.py
```

浏览器打开 <http://127.0.0.1:5000/>，不要双击 HTML。若仍显示旧页面，确认终端的启动路径并强制刷新。默认只做离线模拟，输入“左移 500 毫秒”，确认按钮在最上面的审计卡内。再试“前进 3000 毫秒”，应看到拒绝卡和守门日志。模拟不生成虚假位姿、图像或雷达点。

## 实车与原课程 Agent

确保已运行 micro-ROS Agent，域和端口与固件一致。下列命令使用原来的域 20。先关模拟进程，架空车轮并检查实体断电手段。网页与 MCP 共用一套控制器，单车只运行一个实车控制入口。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
.venv/bin/python stage3/final/web_bridge.py --live
```

| 启动参数 | 指令入口 |
|---|---|
| 无 | 离线模拟，平移、旋转、超限测试 |
| --live | 单步实车。使用“前进 150 毫秒”等固定语法 |
| --cloud | 使用上位机的 ROVER_API_BASE、ROVER_API_KEY 和 ROVER_MODEL 做自然语言翻译，模拟执行 |
| --live --cloud | 云端翻译、参数审计、卡内确认、MCU 状态复核和单步发送 |
| --live --agent | 保留原版巡检、寻物、陷阱与 /agent/instruction。另行运行你原有的课程 Agent 和导航、视觉服务。此模式不创建速度发布者 |
| --mcp | 额外启动 stdio MCP，可组合 --live 和 --cloud。先安装 host/requirements.txt。与 --agent 互斥 |

单步确认只在发起页面有效，10 秒后过期。按“停车”或者 Esc 取消当前动作。单步模式第一次点击急停先发零速，4 秒内第二次请求锁定。外部 Agent 模式使用原双击急停，发送 /car/estop 和 /agent/estop。断网时不能依赖网页停机。发送完成不能证明小车已经到达。

旧的入口 `.venv/bin/python host/gateway.py --offline` 默认打开 <http://127.0.0.1:8090/> 的同一套看板。旧入口省略 --offline 时会走云端提案。保留 X-Rover 校验和 /state、/jpeg、/propose、/execute、/stop、/estop 接口。两个入口任选其一。默认只监听本机，跨机器使用 SSH 端口转发。

## 对应板块

| 原页面位置 | 桥接来源与行为 |
|---|---|
| 指令入口、任务卡片流 | 单步控制器或 /agent/plan_events。指令、计划、审计、执行、报告按桥时间入链 |
| 地图与雷达 | /map、/amcl_pose、/odom、/scan。优先 AMCL，超时回退里程计。仅有里程计时不把局部坐标当作地图坐标。没有地图或 AMCL 时叠加模式自动改用雷达极坐标 |
| 机载相机 | 默认 /espRos/esp32camera 的 CompressedImage，可设置 JPEG_TOPIC 和 CAM_ROTATE=0 或 180。--raw 读取 /image_raw，需要 python3-opencv、python3-numpy |
| VLM 三件套 | 读取 /agent/plan_events 中 exec 或 report 的 image_path、answer、yolo、consistent。没有视觉服务时保留占位。可将 ROVER_EVIDENCE_DIR 设为专门存放视觉证据的目录，只显示该目录内、最多 5 MB 的 PNG/JPEG 缩略图，未配置时显示原路径。不会将实时最新画面冒充任务照片 |
| 心跳和健康度 | 认知层显示事件率和拦截率。计算层显示位姿来源、坐标和航向。实时层显示频率、/car/status 原码、PWM 标志和最近 200 ms 收到的四轮 ΔH。顺序为左前、左后、右前、右后 |
| 守门拦截日志 | 审计拒绝、执行中止与 MCU 保护变化。518 表示空闲等待，517 表示近障，523 表示反馈锁定 |
| 证据链 | /chain.jsonl 提供本次与历史落盘记录。网页时间线显示连接后的新事件。可用 CHAIN_PATH、LOG_DIR 为模拟和实车指定不同路径 |

ΔH 来自本固件 /imu 的四个诊断字段，要求三个协方差首项均为 −1。只是接收窗口内的计数和，丢包会影响结果。地图投影按栅格原点与航向变换，仍假定雷达和底盘原点、朝向一致。位姿、雷达超过 1 秒无更新，相机超过 2 秒无更新时保留最后画面并标记断流。地图首次静态投递后不强制周期重发。

## 复测

```bash
.venv/bin/python tests/dashboard_bridge.py
.venv/bin/python tests/dashboard_panels.py
.venv/bin/python -m pip install -r host/requirements.txt
.venv/bin/python tests/dashboard_mcp.py
```

本包在本地两个端口分别完成 Chromium 模拟测试，使用测试消息验证地图、雷达、相机、视觉字段、断流冻结与恢复。未连接实车、真实 ROS 图、付费模型或导航服务。
