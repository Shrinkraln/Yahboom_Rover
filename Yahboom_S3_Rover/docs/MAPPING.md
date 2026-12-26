# 用原看板做出第一张 2 m × 2 m 地图

**能看出纸箱在哪、哪里是空地，停下后还能打开保存的图，就算完成。** 允许轮廓稍厚、位置有偏差。用已有固件和 `preview`，跳过六方向校准、采样和系数计算。

以图左下角为 (0, 0)，车心放在 **(0.8, 0.8) m**，车头朝图右方。前、左各留 1.2 m，后、右各留 0.8 m。靠边放两个高过雷达扫描面的纸箱，一个在车前偏左，一个在右侧，中间留出空地。关掉旧看板和其他控制程序。以下命令都在 `Yahboom_S3_Rover` 目录运行。

### 1. 连车，已有 Agent 就跳过

终端一保持运行。

```bash
bash tools/agent.sh 9999
```

### 2. 开始建图

终端二执行，车先别动。雷达大致居中、正前方读数为 0° 时，二维预览可暂用下面的近似值。有安装参数就换成实际值，顺序为前、左、上偏移（毫米）和偏航角（度）。

```bash
bash tools/map.sh preview --laser 0 0 0 0
```

看到 **锁定起点** 后，保持这个终端运行。默认已修正 X3 左右镜像。旧图需重新扫描，别沿用旧图上的地点坐标。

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

### 4. 保存成果

停车，等画面稳定，选 **只地图** 截图。另开终端四执行。

```bash
bash tools/map.sh save
```

- 看到 `success=True`，记下返回的 `saved-...` 目录。其中的 **map.npz** 同时保存底图和当时的代价图，后续语义标注用它。
- 看到「已保存」后，打开该行目录里的 **map.pgm** 查看静态地图，旁边的 **map.yaml** 一起保留。

<details>
<summary>重新在看板上打开保存的代价图</summary>

先停掉建图进程和旧看板。终端二执行，粘贴刚才的 `saved-...` 目录路径。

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
