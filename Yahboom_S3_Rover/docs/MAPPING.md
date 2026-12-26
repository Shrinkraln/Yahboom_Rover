# 用原看板做出第一张 2 m × 2 m 地图

**能看出纸箱在哪、哪里是空地，停下后还能打开保存的图，就算完成。** 允许轮廓稍厚、位置有偏差。用已有固件和 `preview`，跳过六方向校准、采样和系数计算。

以图左下角为 (0, 0)，车心放在 **(0.8, 0.8) m**，车头朝图右方。前、左各留 1.2 m，后、右各留 0.8 m。靠边放两个高过雷达扫描面的纸箱，一个在车前偏左，一个在右侧，中间留出空地。关掉旧看板和其他控制程序。以下命令都在 `Yahboom_S3_Rover` 目录运行。

### 1. 连车，已有 Agent 就跳过

终端一保持运行。

```bash
bash tools/agent.sh 9999
```

### 2. 开始建图

终端二执行。每次启动都从空图开始，车先别动。

```bash
bash tools/map.sh
```

看到 **锁定起点** 后，保持这个终端运行。默认按雷达居中、朝前预览。已有实测安装参数时仍可用 `bash tools/map.sh preview --laser X Y Z A`，把 X、Y、Z 换成毫米数，A 换成偏航角度。

### 3. 打开控制看板，看看图

终端三执行。按提示输入外廓半径和停车余量，单位 mm，空格隔开。半径要覆盖从车心和雷达中心到最远车体边缘的距离，余量要包含滑行、延迟和定位误差。两数合计必须小于 800 mm。

**暂时不清楚这两个数**，在已加载 ROS 环境的终端用 `.venv/bin/python stage3/final/web_bridge.py --observe` 代替下面整段，只看图、原地保存。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
read -rp "外廓半径和停车余量（mm） " R M
.venv/bin/python stage3/final/web_bridge.py --live --survey "$R" "$M"
```

打开 [原看板](http://127.0.0.1:5000)，选 **叠加**。车头朝图右方时，左侧纸箱应在车标上方。移动时底图固定，白十字是起点，箭头是当前车位。停稳后自动补图。勾选 **锁定底图** 可一直保持当前画面里的底图，保存前取消勾选看最新结果。

如果两个纸箱已经能分辨，就可以保存。被遮住的地方看不清时，确认轮向和急停正常，在空地方向点动 **200 ms**，确认后等车停稳再看。无需绕场一圈。方向不对、触发保护或接近虚线就停。

**提示扫描覆盖不足时**，先看点动区的缺失角度，检查对应方向有没有线束遮挡。空旷处可在缺少回波的方向、行车区外放一块高过扫描面的哑光纸板。确认覆盖恢复后再点动。三个视图都只画 2 m 方框内的点，全周停车保护仍然有效。

### 4. 停车，按 Ctrl+C 保存

车停稳、画面更新后，在**终端二（建图）**按一次 **Ctrl+C**。等看到「本轮已保存」，打开打印的目录。

- `map.pgm` 和 `map.yaml` 是静态地图和参数。
- `map.npz` 包含底图和结束时的代价图，供回放和语义标注。

**清零重来**时将车放回起点，再执行 `bash tools/map.sh`。看板清除上一轮底图和锁定状态，已保存的文件保留。没有收到有效地图时会提示未保存。运行中不再定时写盘，别直接关机或强杀进程。

<details>
<summary>重新在看板上打开保存的代价图</summary>

先停掉建图进程和旧看板。终端二执行，粘贴刚才打印的本轮目录路径。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
read -rp "快照目录 " D
/usr/bin/python3 -s host/costmap.py replay "$D" --recorded
```

终端三加载 ROS 后执行，再刷新看板。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=20
.venv/bin/python stage3/final/web_bridge.py --replay-only
```

</details>

[安装依赖、排查重影、精细校准和标注地点](MAPPING_REFERENCE.md)

建图结束后，请看[定点导航与离线模拟](NAVIGATION.md)。实车导航启动前需回到原起点和初始方向。
