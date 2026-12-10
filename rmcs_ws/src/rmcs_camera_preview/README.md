# rmcs_camera_preview

相机链路调试 + 视觉标签（ArUco）瞄准 + 复写纸弹着点统计。

包内三块内容互相独立，按需组合：

| 内容 | 形式 | 作用 |
|---|---|---|
| `rmcs::CameraPreviewComponent` | `rmcs_executor` 插件（`src/camera_preview.cpp`） | 把 `AutoAimCapturerComponent` 采到的相机帧转成 `sensor_msgs/Image`（默认 `/camera/image_raw`），供 Foxglove / `tag_detect.py` 订阅 |
| `rmcs::TagAimComponent` | `rmcs_executor` 插件（`src/tag_aim.cpp`） | 订阅 `tag_detect.py` 的 `/tag_detect/markers`，把标签方向换算到 `odom_imu`，发布 `/tag_aim/{should_control,control_direction}`，让 `SimpleGimbalController` 把枪口对准标签（**不参与火控/发弹**） |
| `scripts/tag_detect.py` | Python 节点 | ArUco 检测 + 位姿解算，发布 `/tag_detect/annotated`、`/tag_detect/markers`、`camera_link -> camera` TF |
| `scripts/tag_impact_stats.py` | Python 工具 | 从纸面照片/相机画面里找出复写纸点迹（不识别 ArUco），统计点迹均值、方差、协方差、1σ 椭圆 |

```
相机 ──> auto_aim_capturer ──> /gimbal/auto_aim/camera_frame（进程内事件）
                                   │
                    CameraPreviewComponent（scale=2, preview_fps=30）
                                   │
                          /camera/image_raw（ROS 话题）
                                   ├──> Foxglove Image 面板
                                   └──> tag_detect.py
                                             │
                              /tag_detect/markers（MarkerArray，camera 光学系）
                                             │
                                   TagAimComponent（进程内）
                                             │
                          /tag_aim/should_control + /tag_aim/control_direction
                                             │
                                 SimpleGimbalController（接管云台）
```

> 注意：`/tag_aim/should_control`、`/tag_aim/control_direction` 是 `rmcs_executor` 的**进程内接口**，
> `ros2 topic list` 里看不到。想在 ROS 侧观察，用 `TagAimComponent` 发布的 `/tag_aim/marker`
> （标签在 `odom_imu` 下的位置）或 `tag_detect.py` 的 `/tag_detect/*` 话题。

---

## 1. 相机装车后：识别并瞄准视觉标签

### 1.1 准备

1. 打印 A4 标签（`foxglove/tag_id0_12cm_A4.png`，DICT_4X4_50，id 0，黑边 **12 cm**），
   或者手机屏幕显示 4 cm 标签。
2. 相机装到云台 pitch 上，确认 USB 权限（`foxglove/95-hikrobot-camera.rules`）。
3. `dual-sentry.yaml` 已包含：`auto_aim_capturer`、`camera_preview`、`tag_aim`、
   `gimbal_controller` 等 26 个组件（云端点自动瞄准不需要额外配置）。

### 1.2 启动（两个终端）

```bash
# 终端 A：整机（含云台控制器与 TagAimComponent）
set-robot dual-sentry
launch-rmcs

# 终端 B：标签识别（标记黑边尺寸，A4 标签 = 0.12）
tag-aim 0.12
# 等价于 tag-detect 0.12；会提示 rmcs_executor 是否在运行
```

看到标签后：

- 云台自动把枪口 +x（`pitch_link`）转向标签；标签回到画面中心附近（受相机安装偏角影响可能有固定小偏差，见 §1.4）。
- Foxglove 里打开 `/tag_detect/annotated` 看识别画面；打开 `/tag_aim/marker`（3D 面板，
  固定帧 `odom_imu`）看标签在车体系下的位置。
- 停止 `tag-aim`（Ctrl+C）后 0.3 s 内云台回到手动控制。

### 1.2.1 怎么看画面（ffplay / Foxglove）

`dual-sentry.yaml` 同时加载了 `auto_aim_component`，而 rmcs_auto_aim_v2 自带的可视化流
**固定占用 RTP 5000**（`rmcs_auto_aim_v2/config/config.yaml` 的 `visualization.monitor_port: "5000"`），
所以你在宿主机用 `foxglove/auto_aim.sdp`（5000）看到的是**装甲板自瞄**的识别画面，不是标签识别。
标签识别画面（`/tag_detect/annotated`）要单独推流到另一个端口。

端口约定：

| RTP 端口 | 内容 | 来源 |
|---|---|---|
| 5000 | 装甲板自瞄识别画面 | `rmcs_auto_aim_v2` 的 `visualization`（`auto_aim_component` 自带） |
| 5001 | 视觉标签识别画面（绿框 + id + 距离） | `tag_detect.py` 的 `/tag_detect/annotated`，经 `tag-stream 5001` 推送 |
| 5002 | 复写纸点迹统计画面（编号、均值十字、1σ 椭圆） | `tag_impact_stats.py` 的 `/tag_impact/annotated`，经 `tag-stream 5002 /tag_impact/annotated` 推送 |

宿主机 ffplay 看**标签识别**（容器里先跑 `tag-stream 5001`）：

```bash
ffplay -x 1280 -y 720 -fflags nobuffer -flags low_delay -framedrop \
  -protocol_whitelist file,udp,rtp -i <仓库>/foxglove/tag_detect.sdp
```

（`foxglove/tag_detect.sdp` 里端口是 5001；若手头只有 `auto_aim.sdp`，复制一份把 `5000` 改成 `5001` 即可。）

看**复写纸统计**画面（容器里先 `tag-stream 5002 /tag_impact/annotated`）：

```bash
ffplay -x 1280 -y 720 -fflags nobuffer -flags low_delay -framedrop \
  -protocol_whitelist file,udp,rtp -i <仓库>/foxglove/tag_impact.sdp
```

不用 ffplay 也可以直接用 Foxglove（容器里先 `foxglove` 起 bridge，Foxglove 连 `ws://<主机>:8765`）。

### 1.2.2 Foxglove 里看画面（推荐用压缩话题，别订阅原图）

**关键点：Foxglove 的 Image 面板如果直接订阅 `sensor_msgs/Image`（`/camera/image_raw`、
`/autoaim/annotated_image`、`/tag_detect/annotated`），原始像素会原样经 websocket 传输：
720x540 bgr8 一帧约 1.1 MB，30fps 就是 ~35 MB/s。** 在 MiniPC 上（尤其再经 WiFi）一定会
表现为「帧率极低、延迟极高」。解决办法是订阅 JPEG 压缩后的 `sensor_msgs/CompressedImage` 话题
（一帧几十 KB，带宽降到 1/20 以下），Foxglove 的 Image 面板支持 `jpeg/png/webp` 等压缩图。

| 想看的画面 | Foxglove Image 面板选这个 topic | 前置条件 |
|---|---|---|
| **视觉标签识别画面**（绿框/id/距离，最常用） | `/tag_detect/annotated/compressed` | `tag-aim 0.12`（或 `tag-detect 0.12`）在跑 |
| 相机原图（无标注） | `/camera/image_raw/compressed` | 另开终端 `foxglove-image /camera/image_raw` |
| 装甲板自瞄画面（如果也想看） | `/autoaim/annotated_image/compressed` | 另开终端 `foxglove-image /autoaim/annotated_image` |
| 复写纸点迹统计画面 | `/tag_impact/annotated/compressed` | `tag-var-live`（或 tag-test 配置自动启动）在跑 |

- `tag_detect.py` 会自动发布 `/tag_detect/annotated/compressed`（默认 15fps、JPEG 75，可用 `tag-detect 0.12 25 30` 调高）；
  `tag_impact_stats.py` 会自动发布 `/tag_impact/annotated/compressed`。
- 其它任意原始图像话题用通用转码节点：`foxglove-image <topic> [fps] [scale] [quality]`
  （比如 `foxglove-image /autoaim/annotated_image 10 1 70`），输出 `<topic>/compressed`。
- Foxglove 里把原先那些订阅 `sensor_msgs/Image` 原图的 Image 面板改成压缩话题（或直接关掉），
  否则原图流仍在占用带宽。

延迟调优（可选）：
- 只保留需要的面板，别同时开多个大图面板；
- 起 bridge 时收紧队列：`foxglove max_qos_depth:=1 send_buffer_limit:=2000000`
  （参数取决于 foxglove_bridge 版本，报 unknown argument 就去掉）；
- 想进一步省带宽：`foxglove-image /camera/image_raw 10 2 70`（10fps、2 倍降采样、质量 70）。

其它面板：
- 3D 面板固定帧 `odom_imu`，打开 `/tag_aim/marker` 看标签在车体系下的位置（验证云台瞄准）；
- Raw Messages 面板选 `/tag_impact/stats` 看实时统计 JSON（均值/方差/椭圆）；
- 3D 面板也可以打开 `/tag_detect/markers`（标签位姿在 `camera` 光学系，需要 TF）。

> 小提示：同一 RTP 端口只能有一路推流；`tag-stream` 默认仍是 5000（给 `tag-test` 配置用），
> 在 `dual-sentry` 上请显式给 5001/5002，否则会和装甲板自瞄流混在一起。

### 1.2.3 帧率上不去（画面卡顿/延迟高）

如果 Foxglove 里画面只有几帧、延迟很大，先看是不是 **CPU 被装甲板自瞄占满**：

- 典型症状：容器里 `top` 看到 `rmcs_executor` 吃 1000%+ CPU、`load average` 接近核数；
  `ros2 topic hz /camera/image_raw` 只有 ~8Hz（配置是 30）。
- 原因：`dual-sentry.yaml` 会加载 `rmcs::AutoAimComponent`（装甲板自瞄），它在开发机上
  用 OpenVINO 跑 60fps 推理、还往 RTP 推可视化流，十几个核被吃满，相机采集/预览被拖慢。
- **标签测试请用专用配置**（不加载装甲板自瞄、采集 30fps）：

  ```bash
  set-robot dual-sentry-tag-test && launch-rmcs
  ```

  它和 `dual-sentry.yaml` 的差别只有：不加载 `rmcs::AutoAimComponent`、`auto_aim_capturer`
  帧率 60→30、`value_broadcaster.publish_divider: 10`；云台/相机/标签瞄准链路完全一致。
  需要装甲板自瞄时仍用 `set-robot dual-sentry`。

  > 新增的 `dual-sentry-tag-test.yaml` 需要先进 install 才能被 `launch-rmcs` 找到：
  > 重新 `build-rmcs`（symlink-install 会自动加软链）；或临时手动
  > `ln -s <repo>/rmcs_ws/src/rmcs_bringup/config/dual-sentry-tag-test.yaml <repo>/rmcs_ws/install/share/rmcs_bringup/config/`。

- 可调参数：
  - `tag-detect 0.12 [compressed_fps] [max_rate]`：压缩图帧率（默认 15，可 20~30）与识别帧率上限（默认 30）；
  - `dual-sentry-tag-test.yaml` 的 `camera_preview.preview_fps`（默认 30）与 `scale`（默认 2=720x540，
    改 4 变 360x270 更省带宽）；
  - `auto_aim_capturer.framerate`（默认 30）；
  - Foxglove 里**只订阅压缩话题**、少开大的图像面板（见 §1.2.2）。
- 验证：`ros2 topic hz /camera/image_raw` 应接近 30；`ros2 topic hz /tag_detect/annotated/compressed`
  应接近 `compressed_fps`。

### 1.3 参数

`dual-sentry.yaml`：

```yaml
tag_aim:                     # TagAimComponent
  ros__parameters:
    markers_topic: "/tag_detect/markers"
    target_id: -1            # 只瞄准指定 id；-1 = 视野内最近的标签
    min_distance: 0.2        # 有效距离（米）
    max_distance: 8.0
    smoothing: 0.35          # 方向 EMA 系数：越大越跟手，越小越稳
    deadband_deg: 0.3        # 死区：与上次方向夹角小于它就不动，抑制抖动
    release_timeout: 0.3     # 收不到标签多久后放手（秒）
    publish_marker: true
    marker_topic: "/tag_aim/marker"
    optical_frame: "camera"  # tag_detect 的位姿所在光学系

gimbal_controller:
  ros__parameters:
    tag_aim_requires_remote: false   # true = 需按住右键/右拨杆 UP 才接管
```

`tag_detect.py` 通过 `.script/tag-detect` 传参：`marker_size`（黑边实测边长，米）、
`max_rate`（默认 30 Hz）。标签瞄准的刷新率还受 `camera_preview.preview_fps`（当前 30）限制。

### 1.4 精度与相机外参

- 瞄准方向按「枪口（`muzzle_link`）指向标签中心」计算，已扣除相机相对枪口的安装平移
  （`dual_sentry.cpp` 里 `PitchLink -> CameraLink` 的 `(0.084, 0, 0.048)`）。
- 若相机相对 pitch 还有**安装旋转**，云台收敛后标签不会正好在画面中心，而会停在固定像素偏置处；
  这是外参问题，不是识别问题。实车确定后可在 `dual_sentry.cpp` 里把相机外参改成带旋转的
  `Eigen::Isometry3d`（`set_transform<PitchLink, CameraLink>(...)`），并同步 `auto_aim_component.camera_translation`。
- 标签在 `odom_imu` 下的方向依赖 IMU 姿态（`/tf` 里 `pitch_link -> odom_imu`），
  所以上电后请先静置等 IMU 收敛，再验证瞄准。

### 1.5 排障

| 现象 | 处理 |
|---|---|
| 云台不动 | `tag-aim` 是否在跑？`dual-sentry.yaml` 是否含 `rmcs::TagAimComponent -> tag_aim`？`depond_motors` 里电机是否在线（未接电机时云台会被禁用）？ |
| 云台朝反方向 / 一直转 | 检查 `CameraLink` 外参与相机是否正装（画面不能是倒置/镜像的）；`tag_detect` 解出的标签位姿在 `camera` 光学系，`TagAimComponent` 假定光学系 `z` 朝前 |
| 标签在画面里但检测不到 | `marker_size` 填对了吗？光照/过曝？字典是否 `DICT_4X4_50`、id 0？ |
| Foxglove 里只看到装甲板识别画面 | Foxglove 的 Image 面板订阅的是 `/autoaim/annotated_image`（自瞄自带可视化）。把面板 topic 改成 `/tag_detect/annotated/compressed`（或新建 Image 面板选它）；`tag-stream` 只服务 ffplay，不会出现在 Foxglove 里 |
| Foxglove 里找不到标签画面 topic | 容器内运行 `ros2 topic list`，用 grep 过滤 `tag_detect`，确认 `tag_detect.py` 在跑；节点启动后话题才会出现 |
| 画面帧率低、延迟高 | CPU 被装甲板自瞄（`AutoAimComponent`）占满：标签测试改用 `dual-sentry-tag-test` 配置；Foxglove 只订阅压缩话题（§1.2.2/1.2.3） |
| 相机被占用 | 先 `.script/camera-free`（会结束残留进程并做 USB 复位） |

---

## 2. 复写纸弹着点：均值 / 方差

### 2.1 测法

1. 把标签（A4 打印，12 cm 黑边）固定在靶位上，相机能看到它。
2. 确认云台已稳定瞄准标签（见 §1）。
3. 标签上盖一张复写纸（碳面朝标签），按实际射速射击若干发；子弹/弹丸的冲击把碳粉拓印到标签上，
   形成深色点迹。
4. 拍下纸面（手机/相机都行，尽量正对；整张纸完整入镜，或干脆整幅就是一张纸），或者直接用车上的相机画面。
5. 运行（**只认纸面点迹、不识别视觉标签/ArUco**）：

```bash
tag-var 照片.jpg --json impact.json --csv impact.csv
# 车上实时：tag-var-live（订阅 /camera/image_raw）
```

怎么看数据（三种方式，任选）：

1. **实时看（推荐先这样确认）**：另开一个终端
   ```bash
   tag-var-live                    # 每 30 帧打印一行：hits / mean / std / var / 1σ 椭圆
   tag-var-live --once             # 取到一帧有点迹的画面后打印完整报告并退出
   tag-var-live --once --output /tmp/shot.jpg --json /tmp/shot.json --csv /tmp/shot.csv
   ```
   完整报告包含：命中数、`mu_x/mu_y`、`s_x/s_y`、`var_x/var_y`、`cov_xy`、相关系数、
   径向 RMS、1σ 椭圆长短半轴与倾角、逐发坐标。
2. **ROS 话题看**：统计工具运行时发布
   - `/tag_impact/annotated`（`sensor_msgs/Image`）：纸面俯视图，绿圈=点迹、红叉=均值、蓝椭圆=1σ；
   - `/tag_impact/stats`（`std_msgs/String`，JSON）：`mean_mm`/`std_mm`/`var_mm2`/`cov_mm2`/`corr`/`rms_radius_mm`/`ellipse`/`hits`。
   ```bash
   ros2 topic echo /tag_impact/stats
   ```
   Foxglove 里用 Image 面板看 `/tag_impact/annotated/compressed`，或用 Raw Messages 看 `/tag_impact/stats`。
3. **拍照离线看（最完整、可复现）**：拍好纸面照片后
   ```bash
   tag-var 照片.jpg --json impact.json --csv impact.csv
   ```

输出两张标注图和一份统计：

- `<照片>_impact.jpg`：纸面坐标系俯视图，绿圈=每个点迹，红色十字=均值，蓝椭圆=1σ 椭圆；
- `<照片>_impact_orig.jpg`：原图视角标出点迹；
- 终端/JSON：`count`、`mean_mm`、`std_mm`、`var_mm2`、`cov_mm2`、`corr`、`rms_radius_mm`、
  `ellipse`（1σ 椭圆长短半轴与倾角）、逐发坐标。

坐标约定：**纸面坐标系**，原点=纸面中心，x 向右、y 向上（从相机/射手一侧看），单位 mm。
因此 `mean_mm` 就是瞄准系统相对纸面中心（标签居中打印时即标签中心）的固定偏置，
`std_mm`/`var_mm2` 是散布。

> 方差用的是无偏估计（除以 n-1）。`mean_mm` 与 `cov_mm2` 可直接用于评估「瞄准中心偏多少 + 散布多大」，
> 例如均值 = (+3.2, -1.8) mm 说明系统性地偏右下，标准差 8 mm 说明完全可以选择更密的靶形/提高射击距离。

### 2.1.1 tag-test 配置下自动输出均值/方差

用标签测试配置启动时（`tag-test`、`dual-sentry-tag-test`、`dual-infantry-tag-test`），
`rmcs_bringup/launch/rmcs.launch.py` 会**自动附带启动** `tag_impact_stats.py`
（等价于 `tag-var-live`：只认纸面点迹、不识别标签），终端直接滚动打印实时统计：

```
hits=3 mean=(+3.5,+9.9)mm std=(19.3,18.0)mm var=(371,325)mm^2 ellipse=(23.1,12.8)mm@+139deg
```

同时发布 `/tag_impact/annotated`、`/tag_impact/annotated/compressed`、`/tag_impact/stats`
（Foxglove 里 Image 面板选压缩话题、Raw Messages 面板选 stats 即可）。

> 注意：**检测到点迹时**压缩话题发的是纸面俯视图（点迹/均值/椭圆）；**没有可用统计时**
> 保持输出**原相机画面**（降采样、正常比例），终端每 2 秒提示一次（`no paper found`、
> `no dots detected`），这样 Image 面板不会一直显示“正在等待图像消息”，方便先把纸面对准相机。
> 全程不识别视觉标签（ArUco），画面中不会出现标签框。

可用环境变量调整：

| 环境变量 | 默认 | 说明 |
|---|---|---|
| `TAG_IMPACT_MARKER` | `0.12` | 标签黑边实测边长（米；点迹模式只影响报告头部显示） |
| `TAG_IMPACT_TOPIC` | `/camera/image_raw` | 统计用图像话题 |
| `TAG_IMPACT_PRINT_EVERY` | `30` | 每 N 帧打印一行 |
| `TAG_TEST_DISABLE_IMPACT` | 未设 | 设为 `1` 可关闭自动统计节点 |

### 2.1.2 纸面定位方式（点迹模式）

`tag-var` / `tag-var-live` 都强制走点迹模式：程序用**纸面四角**建立物理坐标系
（默认 A4 210×297mm，原点=纸面中心；标签居中打印时即标签中心），再检测深色点迹并统计均值/方差。

- **整张纸占满画面**（纸边不可见、比例≈A4）：文件模式自动把整幅画面当作整张纸处理（终端打印 `[整幅]`）；
  实时模式则要求纸边可见（找不到纸面时显示原相机画面），避免把随便一帧画面误当成纸；
- 整张纸入镜但自动找角失败时，用 `--paper-corners "x1 y1 x2 y2 x3 y3 x4 y4"` 手动给四角；
- 要求背景与纸面有对比（深色桌面最稳）；
- 纸面横/竖放由 `--paper-orientation auto`（默认）按照片自动判断，不会把画面拉成细长；
  纸不是 A4 时用 `--paper-width-mm/--paper-height-mm` 改成实际尺寸；
- 没检测到点迹时，Image 面板保持输出原相机画面（正常比例、降采样），方便对准/补拍。

### 2.2 参数要点

| 参数 | 说明 |
|---|---|
| `--paper-width-mm/--paper-height-mm` | 纸面实际尺寸（默认 A4 210×297；横放写 297×210） |
| `--paper-orientation auto/portrait/landscape` | 纸面横/竖放判断（默认 auto） |
| `--paper-corners "x1 y1 x2 y2 x3 y3 x4 y4"` | 自动找角失败时手动给纸面四角 |
| `--reference 干净纸面.jpg` | 参考模式：与射击前的干净纸面做差找印记，适合光照不均/印记浅 |
| `--dark-threshold 100` | 点迹比纸面暗多少算一个点 |
| `--min-area-mm2/--max-area-mm2` | 点迹面积过滤（默认 4~400 mm²） |
| `--print-every/--max-frames` | 实时模式打印频率 / 处理多少帧后退出 |
| `--json/--csv/--output/--output-orig` | 结构化输出与标注图路径 |
| `--marker-size 0.12` | 标签黑边实测边长（米），点迹模式只影响报告头部显示 |

### 2.3 已知限制

- **落在标签黑色格上的印记统计不到**：黑格与黑色印记无法区分（默认模式会把印刷黑格整块掩膜掉）。
  复写纸把黑格打穿、出现明显亮/暗差异时，用 `--reference` 参考模式可以检出。
  实际测散布时建议统计「可检出子集」并说明命中数；想统计全部命中，可以把碳纸/靶纸的白色区域
  设计成覆盖瞄准点（例如贴在标签中心的白色方片），或在标签旁边另贴一张纯白纸做落点记录。
- 点迹坐标依赖纸面尺寸设定与打印精度；A4 打印时请确认「实际出纸尺寸 = 12 cm」而不是「适合页面」。
- 光照不均/纸面反光时阈值法可能漏检或误检，优先用 `--reference` 干净纸面做差。

## 3. 文件清单

```
rmcs_camera_preview/
├── src/camera_preview.cpp        # 相机帧 -> sensor_msgs/Image
├── src/tag_aim.cpp               # TagAimComponent：标签方向 -> 云台接口
├── scripts/tag_detect.py         # ArUco 识别（原有 + 压缩图输出 + 新旧 OpenCV 兼容）
├── scripts/tag_impact_stats.py   # 复写纸点迹均值/方差统计（tag-var / tag-var-live）
├── scripts/image_compress.py     # 通用 JPEG 转码（给 Foxglove 低带宽看画面）
├── plugins.xml                   # 注册 CameraPreviewComponent / TagAimComponent
└── CMakeLists.txt / package.xml  # 依赖 rmcs_description、fast_tf、visualization_msgs
```

配套脚本（仓库根目录 `.script/`）：`tag-detect`（识别）、`tag-aim`（识别 + 启动提示）、
`tag-var`（点迹统计）、`tag-var-live`（车上实时点迹统计）、`tag-stream`（RTP 推流）、
`foxglove-image`（任意图像话题转 JPEG 压缩图）、`foxglove`（Foxglove bridge）、
`tag-debug`（相机调试 tmux）、`camera-free`（释放相机）。
