# tag_aim_test —— 标签瞄准闭环测试

不需要真车、相机、C 板，用**合成相机**把 ArUco 标签按精确位姿画出来，喂给真实的
识别与瞄准链路，逐帧校验「看到的标签位置」和「算出的瞄准方向」准不准。

```
mock_camera.py（合成 ArUco 画面，带精确真值）
        │  /tag_aim_test/image
        ▼
tag_detect.py（真实识别 + PnP）
        │  /tag_aim_test/markers
        ▼
rmcs::TagAimComponent（真实 C++ 组件，rmcs_executor 里跑，静态 TF）
        │  /tag_aim/control_direction（内部接口）
        ▼
AimBridgeComponent（转 ROS 话题 /tag_aim_test/control_direction）
        │
        ▼
closed_loop.py（比对位置 / 距离 / 瞄准方向，输出 PASS / FAIL）
```

## 快速开始

```bash
# 1. 构建一次（新包）
build-rmcs

# 2. 一键跑闭环测试（默认 15 秒）
tag-aim-test

# 常用变体
tag-aim-test 20                     # 跑 20 秒
tag-aim-test 20 --max-angle-deg 1.0 # 放宽方向阈值
tag-aim-test 15 --no-direction      # 只测识别（不起 executor）
```

输出类似（静态画面，2m）：

```
闭环测试样本: 76 个（ground truth 120 帧, 识别 76 帧, 方向 1449 帧）
标签位置误差: mean=  8.13 mm  max=  8.13 mm  (阈值 25.0 mm)
距离绝对误差: mean=  8.07 mm  max=  8.07 mm
距离相对误差: mean=  0.40 %   max=  0.40 %  (阈值 5%)
瞄准方向角误差: mean= 0.030° max= 0.030°  (阈值 1.5°)
  （诊断）只用识别位置算方向: mean=0.0000° max=0.0000°  —— 反映 TagAim 坐标变换误差
  [PASS] ...
PASS: 闭环测试通过
```

判定标准（都可通过参数放宽）：

| 参数 | 默认 | 含义 |
|---|---|---|
| `--max-pos-mm` | `25` | 标签中心位置误差上限（mm）。静态 ~8mm 主要是合成渲染的亚像素偏差 |
| `--max-dist-rel` | `5%` | 距离相对误差上限 |
| `--max-angle-deg` | `1.5` | 瞄准方向角误差上限（度） |
| `--min-samples` | `10` | 最少有效样本数 |
| `--no-direction` | 关 | 只校验识别（不起 executor 时不校验瞄准方向） |

> 「（诊断）只用识别位置算方向」为 0 说明 TagAimComponent 的坐标系换算/枪口偏置完全正确；
> 上面的方向角误差残差只有识别误差/时间对齐的量级。动态扫动时位置误差会随偏离画面中心增大
> （边缘处检测略差），这时可适当放宽 `--max-pos-mm`。

> 合成相机默认 720x540（与 camera_preview 实际输出一致），并以 RELIABLE 发布——
> 本机 DDS 下 BEST_EFFORT 大图会掉到 ~4Hz；tag_detect 用 `image_reliability:=reliable` 全速率接收
> （真实相机链路仍默认 best_effort，不改变现网行为）。

> 与真实系统（`launch-rmcs`）同时运行时，本测试会在终端提示并等 10 秒；
> 自动化场合可设 `TAG_AIM_TEST_SKIP_GUARD=1` 跳过等待。

## 相机时间戳闭环测试（`tag-cam-loop`，只测时间轴）

如果只想确认「相机画面能不能稳定发出来、时间轴对不对」，用 `tag-cam-loop`——
它不做任何识别，只看时间戳：

```bash
tag-cam-loop                          # 自闭环：本进程发布+订阅合成帧，不需要相机
tag-cam-loop --camera /camera/image_raw   # 相机闭环：订阅真实相机话题
tag-cam-loop --fps 30 --duration 10   # 自闭环参数
```

- **自闭环**（默认）：合成一帧（header.stamp=发布时刻）再从 DDS 收回来，检查
  实际帧率、帧间隔抖动、最大间隔（断流/丢帧）、时间戳单调性、端到端延迟
  （接收时刻 − header.stamp，含序列化+传输+调度）。
- **相机闭环**（`--camera`）：只订阅真实相机话题；**相机没连接/没出图时，
  5 秒内收不到首帧就直接报错退出**（退出码 1）：
  `错误: 5 秒内没有收到 /camera/image_raw 的画面（相机未连接 / 相机未出图 / 话题名不对）`。
  收到画面后同样检查帧率、间隔、最大间隔、时间戳单调性与 header 延迟。

输出示例（自闭环 20Hz）：

```
收到 100 帧 / 发布 100 帧，时间跨度 4.95s，实际帧率 20.0 Hz
端到端延迟 = 接收时刻 - header.stamp: mean= 0.33 ms max= 0.93 ms （阈值 100 ms）
时间戳乱序帧数: 0 （应为 0）
PASS: 相机时间戳闭环正常
```

阈值都可调：`--min-fps`、`--max-gap-ms`、`--max-latency-ms`。

## 单独使用

```bash
# 只跑合成相机（比如配合 Foxglove 调试）
python3 rmcs_ws/src/tag_aim_test/scripts/mock_camera.py --pattern lissajous

# 只起测试用 rmcs_executor（静态 TF + TagAimComponent + 桥接）
ros2 run rmcs_executor rmcs_executor --ros-args \
    --params-file rmcs_ws/src/tag_aim_test/config/tag_aim_loop_test.yaml

# 手动跑识别（注意话题要指向测试用话题）
python3 -X faulthandler rmcs_ws/src/rmcs_camera_preview/scripts/tag_detect.py --ros-args \
    -p image_topic:=/tag_aim_test/image \
    -p markers_topic:=/tag_aim_test/markers \
    -p annotated_topic:=/tag_aim_test/annotated
```

## mock_camera.py 参数（合成真值）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--distance` | `2.0` | 标签中心沿相机光轴距离（米） |
| `--x` / `--y` | `0` / `0` | 标签横向（右正）/ 纵向（下正）偏移（米） |
| `--pattern` | `static` | `static` / `lissajous`（x/y/z 扫动）/ `circle`（画圈） |
| `--amplitude-x/y/z` | `0.3/0.2/0.2` | 运动幅度（米） |
| `--frequency` | `0.3` | 运动频率（Hz） |
| `--yaw-deg` / `--pitch-deg` / `--roll-deg` | `0` | 标签基础姿态角（度） |
| `--motion-yaw` / `--motion-pitch` | `0` | 运动时附加的旋转幅度（度） |
| `--marker-size` / `--tag-id` / `--dictionary` | `0.12 / 0 / DICT_4X4_50` | 标签参数（与 tag_detect 一致） |
| `--camera-translation` | `0.084 0 0.048` | 相机在 pitch 系的安装位置（米，写进真值） |
| `--muzzle-translation` | `0 0 0` | 枪口在 pitch 系的安装位置（米，写进真值） |

## 闭环测试的几何约定

- 渲染和 tag_detect 用同一套内参/畸变（`tag_detect.py` 的默认 1440x1080 标定值），
  所以位置误差只剩识别本身（亚毫米~几毫米）。
- 标签位姿约定：相机光学系 `x 右、y 下、z 前`，标签面朝相机（tag 的 +z 指向相机）。
- 期望瞄准方向与 `rmcs_ws/src/rmcs_camera_preview/src/tag_aim.cpp` 的算法完全一致：

```
p_camera_link = M(光学→相机系) · p_optical      # [[0,0,1],[-1,0,0],[0,-1,0]]
p_target_odom = p_camera_link + camera_translation（静态 TF，odom == pitch）
p_muzzle_odom = muzzle_translation
expected_dir  = normalize(p_target_odom − p_muzzle_odom)
```

## 组件

| 组件 | 位置 | 作用 |
|---|---|---|
| `rmcs_test::MockTfComponent` | `src/mock_tf.cpp` | 无硬件静态 `/tf`：PitchLink → CameraLink / MuzzleLink / OdomImu |
| `rmcs_test::AimBridgeComponent` | `src/mock_tf.cpp` | 把 `/tag_aim/*` 内部接口转 ROS 话题，供校验脚本观测 |
| `mock_camera.py` | `scripts/` | 合成相机：按给定位姿渲染标签，发图像 + 真值 |
| `closed_loop.py` | `scripts/` | 校验：位置 / 距离 / 方向误差，PASS/FAIL |

配置：`config/tag_aim_loop_test.yaml`（改相机/枪口安装位置、平滑/死区等参数都在这里）。
