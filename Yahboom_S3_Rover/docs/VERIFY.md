# 验证记录与代码出处

## 构建

ESP-IDF v5.4.4、Xtensa ESP GCC 14.2.0、ESP32-S3，Flash 4 MB，单应用分区 0x177000。普通构建用工程内配套库。以下大小为本次构建产物，路径、时间戳与配置变化都可能改变大小。

| 条件 | 应用大小 | 结果 |
|---|---:|---|
| 默认四轮、SSID 空、禁止车轮输出 | 247200 B | 新目录从 sdkconfig.defaults 构建成功，分片在 diagnostic |
| 四轮、测试 SSID、允许车轮输出 | 893184 B | 完整编译链接成功，应用分区余量约 42% |
| 两轮 V2 | — | 本次仅复测两轮运动学限制，未重新编译此备选配置 |

联网配置仅用于编译验证，未打包已使能的镜像。空 SSID 模式由编译器裁剪网络分支。实际运行时剩余堆、任务栈、控制抖动、话题频率与电机性能尚无板测数据。联网后串口日志会输出 heap 和累计计数。

## 测试

在工程根目录执行以下命令。第一项使用系统 C 编译器和 Python 标准库。第二项需要 MCP SDK。

```bash
bash tests/run.sh
python3 tests/mcp_smoke.py
python3 host/gateway.py --offline --demo '左移 500 毫秒'
```

- [本机测试输出](tests.txt) 包含 9261 组麦克纳姆正逆解、方向、反转、越界、超时、急停、失联、堵转判断、雷达解析和 10 项上位机测试。另使用 AddressSanitizer 和 UBSan 运行 C 测试，未见错误。受运行环境限制关闭了泄漏检测。
- 使用硬件仓库 evidence/raw_COM7_115200.bin 原始数据，识别 454 个有效包、0 个校验错误、16140 个采样项、24 个完整圈。原始文件没有逐字节采集时间，测试按约 9213 B/s 重建时间，只用于分圈逻辑。24 圈均有近点，且未满足全扇区覆盖。合成的完整圈可以通过覆盖检查，缺扇区时不能通过。
- Python 测试用模拟 HTTP 响应校验请求头、模型结果与拒绝路径。用真实 MCP Python SDK stdio 客户端枚举 6 个工具，调用提案、执行、停车、急停和状态。Chromium 在模拟模式完成提案、确认执行与急停。没有调用付费 API。
- 未连接实车、真实 ROS 2 Agent、WiFi 相机或云端模型，未做实车运动和安全认证。台架联调步骤见 BRINGUP.md。

## 来源

- [Embodied-AI-Audit](https://github.com/WaitBlossom/Embodied-AI-Audit/tree/06e64011716bf6e383af7134751f11443f9096ed) 的 lab2/firmware/main/main.c 提供四轮 GPIO、极性、PCNT 及旧诊断字段。s3_esp32_wifi/main/main.c 提供 WiFi、ROS 接口、两路备选配置与 X3 映射。原 lab2 的前后同速差速逻辑已扩展为独立四轮。
- [Embodied-AI-Audit-Hardware](https://github.com/WaitBlossom/Embodied-AI-Audit-Hardware/tree/bbf2bdecc1c2b7ff38b2085da65745a132c341f6) 的 scripts/cam_mjpeg_server.py、scripts/set_cam_flip.py、雷达测试报告、话题频率报告和采集文件。图传网页默认绑定改为回环地址，保留旧路径。未打包旧板 Flash 备份和原有 WiFi 配置。
- [micro_ros_espidf_component，Humble](https://github.com/micro-ROS/micro_ros_espidf_component/tree/4ddd8c26e721662319ed8af981cb7cdc9ae05382) 的构建脚本和网络接口按本项目调整。无线凭据使用 RAM 配置，去除密码日志和自动擦除 NVS。配套静态库由 Humble 依赖和 eProsima ros2 分支从源码交叉编译。组件内含 LICENSE、NOTICE 及第三方许可证。不要拆分使用不同版本头文件和静态库。

UDP MTU 为 1400，流历史 8，心跳间隔 10，发布者槽位 4、订阅者 2。可靠发布等待 3 ms。默认无需重建库。若确需改底层参数，另复制一份工程，修改组件 colcon.meta，在已加载 IDF、未加载 ROS 的终端中安装 catkin_pkg、colcon-common-extensions、lark、empy<4。移走该副本组件下的 libmicroros.a 和 include 后，在全新构建目录执行 idf.py -DROVER_REBUILD_UROS=ON build。该路径会联网拉取上游分支，受上游变化影响，未对全新在线拉取流程做端到端验证。保留原工程作为回退。

## Stage3 增量

本版仅调整上位机、测试与使用说明。main、components、diagnostic、CMakeLists.txt 及 sdkconfig.defaults 与上一版逐文件比对一致。上文编译结果来自同一份固件。Stage3 新入口和本次浏览器、MCP、Socket.IO 验证范围见 [看板说明](../stage3/final/README.md)。
