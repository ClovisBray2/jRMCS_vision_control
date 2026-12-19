# 标签瞄准 + Foxglove 完整教程（dual-infantry）

> 适用场景：视觉目前只能识别 ArUco 标签，用标签验证「相机 → 标签识别 → 云台瞄准」整条链路。
> 比赛配置 `dual-infantry.yaml` 不受影响，本教程全部使用测试配置。

---

## 0. 前置检查

```bash
# 相机是否被识别（应出现 Hikrobot MV-CS016-10UC）
lsusb | grep -i hik

# 打印标签：foxglove/tag_id0_12cm_A4.png
#   字典 DICT_4X4_50，id 0，黑边 12 cm，A4 纸 100% 打印
```

需要的文件（都在仓库里）：

| 文件 | 用途 |
|---|---|
| `rmcs_ws/src/rmcs_bringup/config/tag-test.yaml` | 只开相机采集 + 预览（不转云台） |
| `rmcs_ws/src/rmcs_bringup/config/dual-infantry-tag-test.yaml` | 标签闭环瞄准（云台会动） |
| `rmcs_ws/src/rmcs_camera_preview/scripts/tag_detect.py` | ArUco 识别，发布 `/tag_detect/markers` |
| `foxglove/tag-3d.json` | Foxglove 3D 布局（已配好 Fixed frame 和标记话题） |
| `foxglove/tag_id0_12cm_A4.png` | 打印用标签 |

---

## 1. 只验证相机 + 标签识别（云台不动）

### 1.1 终端 A：启动相机

```bash
cd /workspaces/RMCS/rmcs_ws
source install/setup.bash
ros2 launch rmcs_bringup rmcs.launch.py robot:=tag-test
```

这个配置只加载 `auto_aim_capturer` + `camera_preview`，不加载云台/C 板。

### 1.2 终端 B：启动标签识别

```bash
cd /workspaces/RMCS/rmcs_ws
source install/setup.bash
python3 src/rmcs_camera_preview/scripts/tag_detect.py --ros-args -p marker_size:=0.12
```

`marker_size` 必须等于标签黑边实际边长（A4 打印为 0.12 m）。

### 1.3 终端 C：启动 Foxglove bridge

```bash
cd /workspaces/RMCS/rmcs_ws
source install/setup.bash
ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```

（如果容器里有 `foxglove` 快捷命令，等价。）

### 1.4 宿主机 Foxglove Studio

1. 打开 Foxglove Studio；
2. `Open connection` → **Foxglove WebSocket** → `ws://localhost:8765` → Open；
3. 左上角 **Layout** → **Import layout from file…** → 选择：
   `/home/rosmontis/Desktop/jRMCS/foxglove/tag-3d.json`
4. 再加一个 **Image** 面板，Topic 选 `/tag_detect/annotated/compressed`。

导入的 3D 面板已配置：

- Fixed frame：`camera`
- Follow：`camera`
- Topics：`/tag_detect/markers`、`/tf`

### 1.5 检查数据

```bash
ros2 topic hz /camera/image_raw          # 约 13~15 Hz
ros2 topic echo /tag_detect/markers      # 看到 ns: tag、id: 0 即正常
```

### 1.6 期望现象

- Image 面板：标签被绿框框出，显示 `id=0 12.0cm 0.xx m`；
- 3D 面板：绿色方块 + 文字，位于相机前方约 0.5 m（z 正向）；
- 标签离开视野超过 **0.8 秒**，方块自动消失（marker lifetime）。

> 相机实际采集是 **60 FPS**；`/camera/image_raw` 是 15 fps / 360×270 的预览图。
> 之前只有 ~4 Hz 是因为预览发布 1.1 MB 大图把采集线程拖慢，已改成 scale 4。

---

## 2. 闭环标签瞄准（云台会动）

### 前提

**相机必须物理安装在 pitch 上，跟着云台一起转。**
如果相机只是放桌上，闭环方向会错，只能做第 1 步的识别验证。

### 2.1 停掉第 1 步

终端 A 按 Ctrl-C（相机测试配置）。

### 2.2 启动闭环配置

终端 A：

```bash
cd /workspaces/RMCS/rmcs_ws
source install/setup.bash
ros2 launch rmcs_bringup rmcs.launch.py robot:=dual-infantry-tag-test
```

终端 B 的 `tag_detect.py` 保持运行；终端 C 的 Foxglove bridge 保持运行。

这个配置包含：

- 云台控制器 + pitch/yaw 安全限幅（pitch ±0.8、top yaw ±0.5、bottom 0.8 N·m）；
- 摩擦前馈（pitch 低速顺滑）；
- `TagAimComponent`，`tag_aim_requires_remote: false`（看到标签自动接管）；
- 相机采集 + 预览 + 标签瞄准。

### 2.3 Foxglove 里看闭环

- Image 面板：`/tag_detect/annotated/compressed`
- 3D 面板：Fixed frame 改成 **`odom_imu`**，Topic 加 **`/tag_aim/marker`**

### 2.4 操作

1. 上电后等 1.5 秒（IMU 启动保护）；
2. 把标签放到相机前 **0.5~1 米、偏一侧**（例如 1 米处横向偏 0.4 米，约 20°），云台应明显转向标签；
3. 标签稳定后应逐渐回到画面中心附近；
4. 拿走标签，约 0.3 秒后云台自动放手；
5. 异常时按键盘 `0`（需要键盘脚本）、Ctrl-C 或直接断电。

> 如果标签放在画面正中心，云台几乎不需要动，属正常现象；测试时请放偏一侧。

---

## 3. 常见问题

| 现象 | 处理 |
|---|---|
| `lsusb` 没有 Hikrobot | 检查 USB3 线、相机供电、udev 权限（`foxglove/95-hikrobot-camera.rules`） |
| Image 面板没有画面 | 终端 A 日志看相机是否打开；用 `/tag_detect/annotated/compressed`，不要订阅原图 |
| 有画面但无绿框 | `marker_size` 是否 0.12；是否 DICT_4X4_50 / id 0；光照是否过曝 |
| 3D 面板空白 | Fixed frame 选 `camera`；Topics 打开 `/tag_detect/markers` 和 `/tf`；标签需在视野内 |
| 3D 方块闪烁/消失 | 检测短暂丢帧；已加 0.8 s lifetime，标签离开超时才会消失 |
| 云台不动 | `/tag_detect/markers` 是否有数据；电机是否在线；标签距离在 0.2~8 m |
| 云台朝反方向 | 相机是否倒装/镜像；`PitchLink -> CameraLink` 外参 (0.084, 0, 0.048) 仍是假设值 |
| 远处假标签（id 17/37，14~20 m） | 忽略；闭环时 `max_distance: 8 m` 会过滤 |
| 帧率低 | 预览已改 15 fps / 360×270；相机本身 60 fps |

---

## 4. 停止一切

1. 各终端 Ctrl-C；
2. 或在容器里：

```bash
pgrep -x rmcs_executor | xargs -r kill -9
pgrep -x foxglove_bridge | xargs -r kill -9
pgrep -f tag_detect.py | xargs -r kill -9
```

停止后相机和 C 板释放，可安全断电。

---

## 5. 关键话题速查

| 话题 | 类型 | 用途 |
|---|---|---|
| `/camera/image_raw` | sensor_msgs/Image | 预览原图（15 fps，360×270） |
| `/tag_detect/annotated/compressed` | CompressedImage | 标签识别画面（Foxglove Image 面板） |
| `/tag_detect/markers` | MarkerArray | 标签 3D 位姿（camera 光学系） |
| `/tag_aim/marker` | MarkerArray | 标签在 odom_imu 下的位置（闭环时） |
| `/tf` | TFMessage | camera_link → camera、云台坐标 |
| `/tag_aim/control_direction` | 进程内信号 | 云台控制方向（ROS 话题列表看不到） |

---

## 6. 已知限制

- 当前只用 ArUco 标签做目标，换装甲板识别时需要替换 `tag_detect.py` 的输出（或另做方向桥接组件）；
- `tag_aim_requires_remote: false` 会自动接管云台，正式比赛建议改回 `true`；
- 相机外参 `PitchLink -> CameraLink` 的平移 (0.084, 0, 0.048) 是假设值，瞄准精度要求高时需要标定；
- 标签检测约 10 Hz（`tag_detect.py` 的 `max_rate`），闭环响应受此限制。
