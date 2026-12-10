# Foxglove 3D 显示 C 板 IMU 姿态

裸板（只接 C 型开发板、不接电机）时，在 Foxglove Studio 的 3D 面板里实时查看 C 板的
IMU 姿态：倾斜/旋转板子时，`raw_imu` 坐标轴会跟着转动。

## 1. 前置条件

- C 板已通过 USB 接入（`lsusb` 应出现 `0d00:d401 ... RMCS Agent`）
- 已按 `rmcs_bringup/config/mini-infantry.yaml` 填好 `board_serial_top_board`
- VSCode 已 `Reopen in Container` 进入 `jrmcs-develop` 容器
  - 容器必须是 `network_mode: host`（`.devcontainer/docker-compose.yml` 已是）
  - 板卡串号可这样确认：
    ```bash
    lsusb -v -d 0d00:d401 2>/dev/null | grep iSerial
    ```

## 2. 启动服务（容器内，两个终端）

终端 A —— 启动 RMCS（会打开 C 板并发布 `/tf`）：

```bash
launch-rmcs
# 等价于：ros2 launch rmcs_bringup rmcs.launch.py robot:=mini-infantry
```

终端 B —— 启动 Foxglove Bridge（对外提供 `ws://0.0.0.0:8765`）：

```bash
foxglove
# 等价于：ros2 launch foxglove_bridge foxglove_bridge_launch.xml port:=8765
```

确认数据正常（可选）：

```bash
ros2 topic list          # 应能看到 /tf、/gimbal/calibrate
ros2 topic echo /tf --once
```

> 没接电机时终端 A 会打印 `Dji motor /gimbal/... offline!`，这是正常的告警，不影响 IMU。

## 3. Foxglove Studio（宿主机）

1. 打开 Foxglove Studio（`foxglove-studio`，本机装的是 3.5.0）
2. `Open connection` → 选择 **Foxglove WebSocket** → 地址 `ws://localhost:8765` → Open
3. 左上角 `Layout` 菜单 → **Import layout from file…** → 选择本目录下的
   `foxglove/mini-infantry-3d.json`

导入后应出现「C board IMU pose」3D 面板，倾斜板子即可看到 `raw_imu` 坐标轴同步转动。

### 手动配置（不用导入 layout 时）

1. 添加 **3D** 面板
2. 面板设置里 `Fixed frame` 填 `base_link`，`Display frame` 也填 `base_link`
3. 打开 `/tf` 话题
4. 在 `Scene → Transforms` 里打开 `Show axes` / `Show labels`，`Axis size` 调到 0.1 m 左右

## 4. 3D 里各帧的含义

| 帧 | 含义 |
|---|---|
| `base_link` | C 板本体坐标系（固定帧，始终在原点） |
| `raw_imu` | **板子 IMU 姿态**，`base_link` 的子帧，倾斜板子时它转动 |
| `odom_imu` | `pitch_link` 下的 IMU 姿态（`snapshot.orientation` 的逆），供自瞄/解算使用 |
| `gimbal_center_link` → `yaw_link` → `pitch_link` | 云台链，未接电机时角度恒为 0 |
| `muzzle_link` / `camera_link` / `transmitter_link` | 枪口/相机/发射机构外参（见 `mini_infantry.cpp`） |

当前 `mini-infantry.yaml` 只加载了 `MiniInfantry` 硬件 + `auto_aim_component`，所以 ROS 侧
只有 `/tf` 和 `/gimbal/calibrate`。如果之后启用云台/底盘控制器和 `value_broadcaster`，
`/gimbal/*`、`/chassis/*` 等话题会自动出现，Foxglove 里直接打开即可。

## 5. 整车装配后想显示机器人模型

3D 面板设置里 `URDF` 填入：

```
file:///workspaces/RMCS/rmcs_ws/install/share/rmcs_description/urdf/medium_feed_omni_wheel.xacro
```

同时把 Foxglove 偏好设置里的 `ROS_PACKAGE_PATH` 指向 `.../install/share`（用于解析
`package://rmcs_description/meshes/...`），参考
[Foxglove 的 URDF 说明](https://foxglove.dev/blog/adding-urdfs-to-foxglove-studios-3d-panel)。

注意：该 URDF 是通用全向轮底盘模型，裸板测试时不必加载。

## 6. 常见问题

- **连不上 `ws://localhost:8765`**：检查容器里 `ss -ltn | grep 8765`；若端口被占用，
  可能是宿主机（或另一个终端）也起过 `foxglove_bridge`，先关掉旧进程再启动。
- **3D 里什么都没有**：确认终端 A 的 RMCS 没有反复重启（`respawn` 循环），且
  `ros2 topic echo /tf --once` 有输出。
- **`Failed to claim interface 0: -6 (ERROR_BUSY)`**：板卡在，但 USB 接口被别的进程占着
  （常见于残留的 `rmcs_executor` / `ros2 launch`）。**先杀父进程**再启动：
  ```bash
  pkill -f "[r]os2 launch rmcs_bringup"   # 方括号避免匹配到自己的 shell
  # 或 ps -eo pid,args | grep -E "ros2 launch|rmcs_executor" 找到 PID 后 kill <launch_pid>
  ```
  只杀 `rmcs_executor` 没用——launch 带 `respawn=True` 会把它重新拉起。
- **`No compatible device found` / `No relevant devices discovered`**：libusb 在 USB 总线上
  枚举不到板卡（设备根本没接上），不是串号问题。检查 USB 数据线是否接回开发机、换口换线；
  `lsusb -d 0d00:d401` 应能看到设备。`journalctl -k | grep -i usb` 可看枚举/断开记录。
- **`Access denied (-3 / ERROR_ACCESS)`**：板卡枚举到了但打不开，是 USB 权限问题——C 板
  （vendor `0d00`）没有对应的 udev 规则，节点权限默认 `crw-rw-r-- root:root`，容器用户
  （uid 1000）无写权限。**不要用 `chmod 777 /dev/bus/usb` 之类的临时手段**（重插即失效）。
  安装本目录的规则并重载：
  ```bash
  sudo cp foxglove/95-rmcs-cboard.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```
  然后拔插一次板卡，`ls -l /dev/bus/usb/<bus>/<dev>` 应为 `crw-rw-rw-`。
  在车上 MiniPC 上跑部署容器时，那台机器也要装同样的规则。
- **板卡 serial 不匹配**：核对 `mini-infantry.yaml` 里的 `board_serial_top_board` 与
  `lsusb -v -d 0d00:d401` 的 `iSerial` 是否一致。
- **ROS_DOMAIN_ID**：`~/env_setup.bash` 未设置，默认 0；容器与宿主机若都要跑节点，保持一致。

---

## RTP 视频流（ffplay 观看）

本目录的 `.sdp` 是给宿主机 `ffplay` 接收 RTP/JPEG 用的，每个端口一个文件：

| SDP 文件 | 端口 | 内容 | 容器内先运行 |
|---|---|---|---|
| `auto_aim.sdp` | 5000 | 装甲板自瞄识别画面（`auto_aim_component` 自带可视化流） | `launch-rmcs`（dual-sentry 等含 `auto_aim_component` 的配置） |
| `tag_detect.sdp` | 5001 | **视觉标签识别画面**（`/tag_detect/annotated`） | `tag-stream 5001` |
| `tag_impact.sdp` | 5002 | **复写纸印记统计画面**（`/tag_impact/annotated`） | `tag-stream 5002 /tag_impact/annotated` |

宿主机播放（注意 `.sdp` 路径换成你本机仓库路径）：

```bash
ffplay -x 1280 -y 720 -fflags nobuffer -flags low_delay -framedrop \
  -protocol_whitelist file,udp,rtp -i ~/jRMCS/foxglove/tag_detect.sdp
```

> `dual-sentry.yaml` 会加载 `auto_aim_component`，它的可视化流固定占用 5000，
> 所以标签识别/统计要分别用 5001/5002；若手头只有 `auto_aim.sdp`，复制一份把 `5000` 改成目标端口即可。

---

## Foxglove 里看相机 / 标签画面（不用 ffplay）

Foxglove 的 Image 面板如果直接订阅 `sensor_msgs/Image` 原图，每帧原始像素会经 websocket
传输：720x540 bgr8 一帧约 1.1 MB（30fps ≈ 35 MB/s），在 MiniPC/WiFi 上会表现为
**帧率极低、延迟极高**。请订阅 JPEG 压缩话题（`sensor_msgs/CompressedImage`，一帧几十 KB）。

| 想看的画面 | Image 面板选这个 topic | 启动条件 |
|---|---|---|
| 视觉标签识别画面 | `/tag_detect/annotated/compressed` | `tag-aim 0.12`（或 `tag-detect 0.12`） |
| 相机原图 | `/camera/image_raw/compressed` | `foxglove-image /camera/image_raw` |
| 装甲板自瞄画面 | `/autoaim/annotated_image/compressed` | `foxglove-image /autoaim/annotated_image` |
| 复写纸点迹统计画面 | `/tag_impact/annotated/compressed` | `tag-var-live`（或 tag-test 配置自动启动） |

- `tag_detect.py` / `tag_impact_stats.py` 会自动发布自己的 `/tag_detect/annotated/compressed`
  与 `/tag_impact/annotated/compressed`（默认 10fps、JPEG 75）。
- 其它原始图像话题用通用转码：`foxglove-image <topic> [fps] [scale] [quality]`（输出 `<topic>/compressed`）。
- 3D 面板固定帧 `odom_imu` 可看 `/tag_aim/marker`（标签位置）；Raw Messages 面板可看
  `/tag_impact/stats`（实时统计 JSON）。
- 起 bridge 时可收紧紧队列降低延迟：`foxglove max_qos_depth:=1 send_buffer_limit:=2000000`
  （参数取决于 foxglove_bridge 版本，报 unknown argument 就去掉）。
- 把 Foxglove 布局里原先订阅原图的 Image 面板改成压缩话题或删掉，否则原图流仍占带宽。
