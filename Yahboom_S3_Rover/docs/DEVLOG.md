# 开发日志

按时间记录功能开发与验证，配合 [VERIFY.md](VERIFY.md) 与 [INTERFACES.md](INTERFACES.md) 阅读。

## 2026-12-26　feature/map-navigation（task10/11：导航 + MCP + 云端 AI + 本地 AI 检测）

基线 e3acbdd。本机不做烧录与实车检验，接口待定部分先完成内部代码。

- **本地 AI 检测**（host/detect.py）：cv2.dnn 加载 YOLOv8 导出格式 ONNX，无 PyTorch；
  StubDetector 供离线演示与测试；纯函数 letterbox / parse_yolo / 纯 NumPy NMS。
  环境变量 ROVER_DETECT_MODEL / CONF / NMS / STUB。默认模型缺失时检测不可用，不影响网关。
- **MCP 工具 6→10**（host/gateway.py）：新增 places、preview_route(place/semantic/x,y)、
  navigate、detect_objects；导航模式与 --mcp 可同时启用（web_bridge.py）；
  阻塞执行期间由 MCP 侧心跳线程维持（代替浏览器心跳）；检测与导航事件写入看板
  事件链（type=vision，面板已有渲染路径）。MCU 话题与固件**无需任何修改**。
- **自然语言导航 · 路线 A**（tools/nl_agent.py）：客户端编排参考实现。云端模型
  （OpenAI 兼容 function calling）规划工具序列，execute/navigate 执行前强制人工
  确认（非交互终端必须 --yes），急停关键词走确定路径。交互模式跨行保持同一会话。
- **语义地图两段式流水线**：先雷达建图、相机再贴标签。
  host/semantic.py：框底中心地面投影（地平线 v=cy−fy·tan(pitch) 以上自动跳过）、
  投影深度锚定到保存地图的占据/未知格（snap_depth）、按标签聚合、semantic.json
  （{label,score,x,y,count,stamp_s,source}）。tools/semantic_pass.py 只观察采集
  {位姿,检测} jsonl。route.Arena.target 支持 {"semantic":名}；Navigator.status()
  暴露位姿；MCP places() 返回语义列表。
- **测试**：新增 test_detect.py（10）、test_semantic.py（10）、test_nl_agent.py（5，
  含端到端「去近点」→ places → preview → 确认 → navigate → 到达）、
  dashboard_navigation_mcp.py（stdio MCP 端到端导航+语义+检测）。dashboard_mcp.py、
  mcp_smoke.py 更新为 10 工具断言。全量回归通过（8 个单元套件、3 个 MCP 测试、
  3 个看板测试、JS 语法检查）；test_mapping.py 因本机 numpy/scipy 版本不兼容无法运行
  （实车电脑通过，环境问题）。
- **待定接口**：camera_info.yaml 导入（现用 --calib 数字参数）、检测类别白名单、
  看板语义图标渲染；相机外参需实车实测（前/左/上、偏航、俯仰，俯仰正=低头）。
- **注意事项**：2D 雷达扫描面以下的小目标不会出现在代价图，语义点可能落在空地，
  导航判据仍靠外廓净空检查；本机 5000 端口被 --live --survey 看板占用，测试换用
  BRIDGE_PORT；M2 四轮锁存诊断增强保留在 main 分支的 git stash（"M2诊断增强：
  四轮锁存快照…"），恢复用 git stash pop，合并 nav→main 时 main.c 需人工裁决。
