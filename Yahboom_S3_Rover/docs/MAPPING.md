# 麦克纳姆底盘校准与未知区域建图

从仓库的 `Yahboom_S3_Rover` 目录执行。使用 ROS 2 Humble、原 Agent、原 X3 和当前四轮固件，无需相机、云端 API 或重新烧录。第一轮只做第 1～3 节。脚本没有替实车测量任何参数。

## 1　检查轮子和尺寸

在平整、干燥、没有台阶的封闭场地测试，清空人员、宠物和易碎物，准备能直接切断驱动电源的开关。先架空四轮，断开电机驱动电源，只保留主控和编码器供电。

```bash
python3 host/calibrate.py wheels
```

观察串口 `rover: ... counts=...` 或 `stand: counts=...`。输入四个累计计数，保持主控不断电。依提示一次只手转一只轮子，按车体前进时的方向转 5 整圈，等计数刷新，输入新一行。预设 1040 计数/圈，5 圈约增加 5200。检查另外三路是否基本静止。这里使用累计 counts，不能输入 50 ms 的 dH。

| 检查 | 实测方法 | 当前预设 |
|---|---|---|
| 轮序 | M1 左前、M2 左后、M3 右前、M4 右后，滚子俯视 X 形 | 前进四个计数均增 |
| 轮周 | 轮缘做记号，沿直尺滚动多圈取均值，四轮分别记录 | 204.2 mm |
| 左右轮距 | 左右轮中心线间距，前后各量一次 | 310 mm |
| 前后轴距 | 前后轮轴心间距，左右各量一次 | **200 mm 是占位值** |
| 雷达位置 | 四轮中心连线交点为原点，前正 x、左正 y、地面向上正 z | 自行量取 |
| 外廓半径 | 从车体中心和雷达光心分别量到最远突出点的水平距离，取较大值，算上支架和线束 | 自行量取 |

编码器方向、轮序和滚子排列有问题先处理。若修改实物尺寸或每圈计数，在 menuconfig 的 Yahboom rover 菜单调整并重编译，重新建一个地面标签采样。原 rover_preset.py 会把尺寸恢复为预设，标定后不要再运行它。

**停车阈值 200 mm 从雷达中心起算。** 若雷达位于几何中心，按预设轮距和轴距算，轮心已经距中心约 185 mm，尚未计入轮宽和车壳。量好外廓后检查这一阈值。架空验证断联、近障和急停，首次落地在大块空旷区域短点动，用尺量出从停止指令到车体完全静止的距离，多次取最坏值并留余量。正式探索前，MCU 停车距离应覆盖雷达到最远外缘加上反应、制动滑行及测量余量。若不足先在 menuconfig 增大 ROVER_STOP_MM，重编译并验证。二维雷达不能保障台阶、悬空物和透明障碍的检测。

## 2　静态链路检查

保持现有 UDP 9999 Agent 运行。检查需要 NumPy，ROS 2 Humble 创建节点时就会加载它。请在未激活 ESP-IDF、Conda 或看板虚拟环境的新终端进入工程目录。先执行以下两行。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
```

```bash
/usr/bin/python3 -s -c 'import numpy, sys; print(sys.executable, numpy.__version__, numpy.__file__)' || sudo apt install python3-numpy
/usr/bin/python3 -s host/calibrate.py check
/usr/bin/python3 -s tools/check_scan.py
```

若默认 python3 报缺少 numpy，而上面的系统 Python 能导入，说明两个环境的包搜索路径不同。可用 `python3 -c 'import sys; print(sys.executable)'` 核对默认解释器。无需向 ESP-IDF 环境安装 NumPy，也不用 sudo pip。纯离线的 wheels 和 report 不依赖 ROS 或 NumPy。

check_scan.py 持续显示最近点和角度，用 Ctrl+C 结束。calibrate.py check 只订阅 /odom、/scan、/car/status，检查 10 秒内的有效到达率、最大间隔、时钟、雷达覆盖和底盘漂移。静止时 TIMEOUT 可以是没有下发新速度。若某路无数据、存在多源、时钟为开机时间、保护触发或观测中断，请先排查，不进入行驶。会话在线也可能收不到有效 /odom 或 /scan。此车 /imu 用于编码器诊断，不参与真实姿态融合。

用平板在远于停车阈值的位置先标记正前，再标记正左，记录角度。正前约 0°、正左约 +90° 时安装偏航为 0°。若从前到左读数减少约 90°，在建图命令中增加 --reverse-scan。以方向纠正后的正前方读数取负作为安装偏航角。用墙面与 RViz 再核实一次。

### 收到很多帧但仍提示发布者异常

`frames` 是本次采样窗口累计回调次数，`publishers` 是窗口结束时校准节点发现的发布端点数。两者取值时刻不同。旧提示把两个条件合在了一起。现在三个话题都打印统计、节点名、类型及端点 GID。校准仍要求每路恰好一个发布者，不能用帧率替代。

- 如果 `publishers=0` 且 `frames>0`，对照串口的 `exit=heartbeat`、`NO_LINK` 和 `online sid`，排查窗口末尾断线或发现信息变化。
- 如果 `publishers>1`，看不同 GID 对应的节点。排查多余底盘、仿真、录包回放或旧 Agent 会话。相同节点名不等于只有一个端点。串口的 `sid` 是本次开机后的会话序号，不是端点数。
- `pub_err` 表示 MCU 发布调用报错。可靠发布确认超时与上位机未收到消息是不同统计。单凭 `sequence size exceeds remaining buffer` 不能判断哪条消息异常。保留警告及各话题类型，先重现最小链路。

停车，确保没有其他设备依赖这个 Agent。先保留第一次 check 的输出。关闭本车看板和其他控制进程，给车断电，在原终端 Ctrl+C 停掉本车的 Agent。电脑与手机热点靠近小车。只启动一次 `bash tools/agent.sh 9999`，然后给车上电，等到 `/s3_esp32 online`。在另一个已加载 ROS Humble 且域为 20 的终端复测。

```bash
/usr/bin/python3 -s host/calibrate.py check
ros2 topic info /odom -v
ros2 topic info /scan -v
ros2 topic info /car/status -v
```

只更新上位机无需烧录。新版固件用本车 Wi-Fi MAC 的部分字节生成稳定的 XRCE 客户端标识，目的是减少重连换身份造成的会话残留。首次使用时重启一次本车 Agent 清理旧会话。烧录后串口上线行应包含 `key=sta`。此改动不调整热点、IP、端口、心跳期限、控制和停车保护，不能改善无线信号强度。若复测任一路中断、多源或频繁重连，继续保持静止。

## 3　卷尺校准

开启原实车看板，关闭其他速度发布者。先架空短点动确认方向、零速停止，再落地。标出车体中心在地面上的投影，沿初始朝向贴胶带，再画一条垂线。角度可用量角器，或测量前后两个标志点的连线朝向。每一轮都以这轮起点和初始朝向为准。

```bash
# 终端 A，已有看板时不用重复启动
.venv/bin/python stage3/final/web_bridge.py --live

# 终端 B
/usr/bin/python3 -s host/calibrate.py measure tile01
```

校准终端不会发布 /cmd_vel。按提示输入方向，等 1 秒，再在看板用同方向短步点动、逐条确认。停车后等 1 秒按回车。小车保持原位，量好再录入。回车结束的是记录，**不能用来停车**。若动作被拦截、中途撞物或人为推车，放弃该次，可在实测输入时直接回车。每次录入前先确认里程计符号。

| 输入 | 看板示例，按实际行程重复同向动作 | 建议总实测量 |
|---|---|---|
| x+ / x- | 前进 1000 毫秒 / 后退 1000 毫秒 | 400～600 mm |
| y+ / y- | 左移 1000 毫秒 / 右移 1000 毫秒 | 400～600 mm |
| w+ / w- | 左转 1000 毫秒 / 右转 1000 毫秒 | 45～90° |

每次填三个带符号的数，依次是**前移毫米、左移毫米、左转度数**。例如，左移 405 mm，同时向后偏 8 mm、向右偏转 2°，填 `-8 405 -2`。右移是负 y，右转是负角。平移用起点坐标轴上的投影，不能用斜线总长代替。转动也要记录车体中心漂移。

建议先做一次 x+，检查记录合理再继续。六个方向各 3 次，先正后反交替测，保持载荷、电量、轮子和速度基本一致。退出输入 q，重新用 tile01 会续记。换地面、调整参数或重做整轮请换标签。拿相同设置在另一种地面重复，可比较地面影响。

```bash
python3 host/calibrate.py report tile01
```

- `calibration_local/tile01/runs.jsonl` 保留已接受的实测和里程计数据。记录在本地，默认不进 Git。
- 方向系数取实测主轴位移除以里程计主轴位移，每个方向先取中位数，正反再平均。实测 400 mm、轮算 500 mm 得到 0.80，等效损失 20%。这包含轮周、接地、机械偏差等影响，无法单独证明是打滑。负损失表示轮算偏小。
- 本版筛选规则为平移至少 200 mm、串轴不超过 10%、偏航不超过 5°，旋转 20～120°、中心偏移不超过 40 mm。每方向极差超过中位数 10%、正反差异超过均值 10% 或中位数超出 0.6～1.4 时先复测。以上是初始筛选值，非厂家精度指标。
- 合格后生成 `scales.json`，只修正上位机建图 TF 的车体局部增量，保留 MCU 原 /odom 和速度控制。不能补偿随机滑移。另选一组未参与拟合的行程核对误差，按原路返回检查闭合误差。如果方向偏差很大，先检查各轮接地和负载，勿直接放大 PWM。

## 4　手动走一圈，先核对地图

```bash
sudo apt install ros-humble-slam-toolbox ros-humble-nav2-map-server ros-humble-tf2-ros python3-numpy python3-scipy
read -rp "雷达 x y z（毫米）及偏航（度），空格分开 " X Y Z A
bash tools/map.sh calibration_local/tile01/scales.json --laser "$X" "$Y" "$Z" "$A"
```

必要时在命令末尾加 --reverse-scan。不要同时启用重复 TF、AMCL 或另一套建图节点。TF 依次是 map、odom、base_footprint、base_link、laser_frame。slam_toolbox 负责 map 到 odom，map_tf.py 提供其余变换。base_link 在此平面模型中与 base_footprint 重合。检查 /mapping_scan 和 /mapping_pose，旧 /scan 不改变。里程计时间跳变或严重中断会停止建图进程。

关闭旧看板后，用以下命令在原页面看地图和定位。原有定位栏沿用 AMCL 的显示路径，数据来自 SLAM 的地图坐标位姿。雷达视图仍使用原网页的车体居中近似，雷达安装偏移和 TF 请用 RViz 核对。

```bash
POSE_TOPIC=/mapping_pose SCAN_TOPIC=/mapping_scan .venv/bin/python stage3/final/web_bridge.py --live
```

先手动慢行小回路，检查墙体方向、重影、回到起点的偏差及实测墙距。检查不通过就停车复核坐标系和打滑。建图进程保持运行，在另一终端保存当前地图。

```bash
bash tools/map.sh save
```

结果位于 `maps_local/时间标签/map.pgm` 和 `map.yaml`。这是栅格地图，不包含可恢复的 SLAM 位姿图。

## 5　探索预览与有人监护的有限步测试

只在完成前面验证后测试。选择封闭、平整、无落差、无行人的室内环境。此版本无相机、悬崖检测或独立避撞冗余，不适合无人值守。**首次仅预览**。输入实测外廓半径和额外余量，后者包含实测停车距离与测量误差等，最低 50 mm。

```bash
read -rp "外廓半径和额外余量（mm），空格分开 " R M
python3 host/explore.py --radius-mm "$R" --margin-mm "$M"
```

预览不创建控制发布者。算法对未知、占用栅格做外廓膨胀，在可达自由区搜索靠近未知区的观测点，选前后或横移一步。找不到观测点只说明当前策略找不到可达目标，不代表整屋完成。受全周净空限制，在狭窄空间可能提前停下。

明确要实车试探时关闭实车看板与其他控制网关，保留 Agent 和建图进程。确认 `ros2 topic info /cmd_vel -v` 显示零个发布者、一个底盘订阅者。随时准备硬件断电。先试一步，检查停车和地图变化。此命令会接管速度，必须手动输入 RUN 才启动。

```bash
python3 host/explore.py --radius-mm "$R" --margin-mm "$M" --drive-steps 1
```

每步 0.08 m/s、750 ms，名义 60 mm，真实位移受起步和滑行影响。更长测试可显式指定 2～20 步，每步停止并按地图重新规划。复用原控制器的零速握手、唯一发布者和 MCU 保护。监视雷达、地图、位姿时效和进度，异常时退出。Ctrl+C 请求停止，物理制动仍依赖底盘。探索停止后仍要手动执行保存命令。
