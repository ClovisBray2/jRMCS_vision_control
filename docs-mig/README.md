# docs-mig —— jRMCS(v3) ← reATRM(v2) 迁移档案

本目录记录 **jRMCS（v3，新架构）** 与 **reATRM（v2，旧架构）** 的全量差异，
以及**以 v3 为骨架、把 v2 可用功能移植进 v3** 的迁移计划。

- **目标仓库（可写）**：`/workspaces/RMCS`（jRMCS）
- **参照仓库（只读）**：`/workspaces/reATRM`（reATRM）
- **当前阶段**：阶段三「执行」——**P1 其余机型全链路（已完成）**：07 硬件校正（dual-sentry / mini-infantry）、14 UI（新建 `ui::DualSentry`/`ui::MiniInfantry`、`mec-hero` 挂 `ui::Hero`）、18 config（三份重建为 24 组件）、`pid-tune-tool` 弃用并补 identification 替代 config；arm64 交叉编译全绿。
  阶段二（dual-infantry，P0）已完成主题 06/08/09/10/14/17/18 的代码改动；两阶段详见「执行记录」。

---

## 目录结构

```
docs-mig/
├── README.md                       # 本文件：索引 + 进度
├── prompts/
│   └── 00-prompt-v1.md             # 迭代后的任务提示词（决策依据）
├── plans/
│   ├── 00-master-plan.md           # 总迁移计划：基线/批次/依赖/验收/风险
│   └── 01-diff-matrix.md           # 差异总览矩阵与依赖图
└── topics/                         # 每主题一个差异档案（统一模板）
    ├── 01-仓库布局与包结构.md
    ├── 02-工程链路-构建与容器与CI.md
    ├── 03-组件运行时-rmcs_executor.md
    ├── 04-消息与接口-rmcs_msgs与interface.md
    ├── 05-硬件栈-librmcs与设备驱动.md
    ├── 06-硬件模型-dual_infantry.md          # P0
    ├── 07-硬件模型-其余机型.md
    ├── 08-控制器-底盘.md
    ├── 09-控制器-云台.md
    ├── 10-控制器-发射.md
    ├── 11-控制器-PID与滤波与数学工具.md
    ├── 12-诊断-diagnosis.md
    ├── 13-裁判系统-Status与Command.md
    ├── 14-裁判系统-UI.md
    ├── 15-TF与描述.md
    ├── 16-通用工具-rmcs_utility.md
    ├── 17-视觉子系统-rmcs_auto_aim_v2.md
    └── 18-bringup-配置与launch.md
```

---

## 决策速览（来自 `prompts/00-prompt-v1.md`）

| 项 | 决策 |
|---|---|
| 比对范围 | 运行时全链路 + 工程链路 + 视觉子系统（**不含**导航/SLAM/autopilot） |
| 迁移方向 | **v3 架构为骨架**，把 v2 可用功能/调参/控制器移植进 v3 |
| C++ 标准 | **维持现状分层**（核心包 23 / 其余 20），仅移植处适配 |
| operate_mode/autopilot | **完全放弃操作辅助**，不回迁 |
| hikcamera/serial | 目标环境/sysroot 已提供，**无需处理** |
| 功率控制 | 用 **`JChassisPowerController`**（v2 等价） |
| 实机事实 | **先按 v2 值迁移**，加 TODO，实机再标定 |
| 自瞄 | 必须接入；用 v3 的 **`AUTOAIM_CONFIG`** 机制 |
| 范围 | **只做 dual-infantry(P0)**；其余机型 / pid-tune-tool 仅出文档 |
| 验收标准 | arm64 交叉编译全绿 + 静态/结构校验 + `clang-format` |
| 粒度 | 按主题分批，每批一次 arm64 交叉编译，不中途 review |

### 阶段三决策（2026-10-19）

| 项 | 决策 |
|---|---|
| 主方向 | **P1 其余机型全链路**（dual-sentry / mini-infantry / mec-hero） |
| 顺序/范围 | **三机型一次做完**，允许改代码 |
| 单测 | **不新建 gtest 基建**；验收 = 交叉编译 + `clang-tidy`/静态核验 |
| `pid-tune-tool` | **方案 B：弃用**，改用 `identification::*` + `debug::ValueCollector` 并补可运行 config |
| 提交 | **分主题提交到本地仓库** |

---

## 主题清单与状态

状态取值：`待办` / `进行中` / `已完成`。

| 主题 | 优先级 | 影响机型 | 批次 | 状态 |
|---|---|---|---|---|
| 01 仓库布局与包结构 | P2 | 全局 | 6 | 待办（不在本次代码范围） |
| 02 工程链路-构建与容器与CI | P1 | 全局 | 6 | 待办（不在本次代码范围） |
| 03 组件运行时-rmcs_executor | P0 | 全局 | 1 | 已完成（v3 为超集，无需改动） |
| 04 消息与接口-rmcs_msgs与interface | P0 | 全局 | 1 | 已完成（operate_mode/autopilot 按决策放弃） |
| 05 硬件栈-librmcs与设备驱动 | P0 | 全机型 | 2 | 已完成（驱动已下沉，dual-infantry 无缺件） |
| 06 硬件模型-dual_infantry | **P0** | dual-infantry | 2 | **已完成**（referee serial/supercap/gy614/imu_bias/CAN2/电流环） |
| 07 硬件模型-其余机型 | P1 | sentry/hero/mini | 2 | **已完成**（sentry/mini 的 yaw 回 `kGM6020` 电流环；IMU 映射经核实 v3 已正确，无需改） |
| 08 控制器-底盘 | **P0** | 全机型 | 3 | 已完成（J* 控制器就位；OperateLogic 按决策放弃） |
| 09 控制器-云台 | P0 | 全机型 | 3 | **已完成**（simple_gimbal_controller 补 v2 特性） |
| 10 控制器-发射 | P0 | 全机型 | 3 | **已完成**（heat 输出 + 接 HeatController） |
| 11 控制器-PID与滤波与数学工具 | P1 | 多机型 | 3 | 已完成（配置层处理；`enable` 不复刻） |
| 12 诊断-diagnosis | P1 | 全机型 | 3 | **已完成**（接入 Diagnosis，蜂鸣器无法移植） |
| 13 裁判系统-Status与Command | P1 | 全机型 | 4 | 已完成（v3 已含，接入 config） |
| 14 裁判系统-UI | **P0** | 全机型 | 4 | **已完成**（新建 ui::DualInfantry/DualSentry/MiniInfantry；`mec-hero` 挂 ui::Hero；plugins.xml 去 TfBroadcaster） |
| 15 TF与描述 | P2 | sentry | 4 | 已完成（无需改动） |
| 16 通用工具-rmcs_utility | P1 | 全局 | 1 | 已完成（v3 为超集，无需改动） |
| 17 视觉子系统-rmcs_auto_aim_v2 | P0 | 需自瞄机型 | 5 | **已完成**（接入 capturer + 硬同步输出） |
| 18 bringup-配置与launch | **P0** | dual-infantry | 5 | **已完成**（四份 config：dual-infantry 重建 + dual-sentry/mini-infantry/mec-hero 修复为 24 组件；新增 pid-tune-tool identification config） |

---

## 进度表（执行阶段更新）

| 批次 | 主题 | 编译 | 单测/静态 | 格式 | 实机 | 状态 |
|---|---|---|---|---|---|---|
| Batch0 | 基线/决策 | ✅ | — | — | ☐ | 完成（基线 7 包全绿，决策已记录） |
| Batch1 | 03/04/16 | ✅ | ✅ | ✅ | — | 完成（v3 超集，无需改动） |
| Batch2 | 05/06/07 | ✅ | ✅ | ✅ | ☐ | 完成（06 已改；05/07 无需改） |
| Batch3 | 08/09/10/11/12 | ✅ | ✅ | ✅ | ☐ | 完成（09 控制器 + 10/12 接入） |
| Batch4 | 13/14/15 | ✅ | ✅ | ✅ | — | 完成（14 新建 UI） |
| Batch5 | 17/18 | ✅ | ✅ | ✅ | ☐ | 完成（17 接入 + 18 重建 config） |
| Batch6 | 01/02 结论收口 | ✅ | ✅ | — | — | 完成（topic 01 §8 / topic 02 §8-§9 结论已落定） |
| Batch7 | 07 硬件（sentry/mini） | ✅ | ✅ | ✅ | ☐ | 完成（yaw 回 `kGM6020` 电流环；IMU 映射核实后无需改） |
| Batch8 | 14 UI（DualSentry/MiniInfantry/Hero） | ✅ | ✅ | ✅ | — | 完成（`nm` 校验插件导出） |
| Batch9 | 18 config（三份机型） | ✅ | ✅ | — | ☐ | 完成（各 24 组件，结构校验通过） |
| Batch10 | pid-tune-tool 替代 | ✅ | ✅ | — | ☐ | 完成（identification + ValueCollector config） |
| Batch11 | 工程链路收口（A1–A10） | ✅ | ✅ | ✅ | — | 完成（C++ 标准分层、CI smoke 覆盖 `rmcs_core`、clang-tidy 评估、CC1–CC12 文档、hikcamera 依赖清理、取消默认 skip） |
| Batch12 | C2 auto_aim v2 提交合并 | — | ✅ | — | — | 暂停（逐条裁定已落盘 `topics/17`；本地无相机/NPU，无法验证行为） |

> 说明：`单测/静态` 以 `clang-format --dry-run -Werror`（改动文件）+ `nm` 插件符号核查 + `yaml.safe_load` 结构校验代替；
> `实机` 一列留空（☐）表示需上真机标定，相关 TODO 已写入代码与 config。
> Batch11 另跑了一次 `clang-tidy`（改动文件，EXIT=0 / 18 条存量告警 / 0 error），结论见 `topics/02` §9.1。

---

## 执行记录（阶段二，只做 dual-infantry）

> 基线：`dev/jgrobo-ize`，改动前 `build-rmcs-cross --target-arch=arm64 --packages-skip rmcs_auto_aim_v2` 已 7 包全绿。

### 改动文件清单

| 文件 | 主题 | 性质 |
|---|---|---|
| `rmcs_ws/src/rmcs_core/src/hardware/dual_infantry.cpp` | 06/17 | 改 |
| `rmcs_ws/src/rmcs_core/src/referee/app/ui/dual_infantry.cpp` | 14 | **新增** |
| `rmcs_ws/src/rmcs_core/src/controller/gimbal/simple_gimbal_controller.cpp` | 09 | 改 |
| `rmcs_ws/src/rmcs_core/src/controller/shooting/heat_controller.cpp` | 10 | 改 |
| `rmcs_ws/src/rmcs_core/plugins.xml` | 14 | 改（注册 UI、去掉重复项） |
| `rmcs_ws/src/rmcs_bringup/config/dual-infantry.yaml` | 18 | 重建 |

### 要点

- **06 硬件模型**：接回 `/referee/serial`（BottomBoard UART1）、`Jsupercap`(28.5)、`Gy614` 摩擦轮温度（TopBoard UART2）、`imu_bias_x/y/z`；
  pitch 回到 **CAN2**（收 0x213/发 0x3）；yaw 恢复 `kGM6020` 电流环；TopBoard IMU 恢复恒等映射。均带 TODO 待实机标定。蜂鸣器因 v3 SDK 无 API 未移植。
- **14 UI**：按 v2 `dual_infantry` UI 适配 v3 重写（受伤方向/操作辅助/中心区/电池弧等 v3 已无接口的部分已去掉）。
- **09/10/12**：`simple_gimbal_controller` 补 `depond_motors`/`shift_control_clamp`/`joystick_left_bias`，`joystick_sensitivity` 回 v2 的 0.004；
  `HeatController` 新增 `/gimbal/shooter/heat` 输出；config 接入 `HeatController` 与 `Diagnosis`。
- **17 自瞄**：`dual_infantry.cpp` 新增 `/gimbal/auto_aim/imu_snapshot`（必开）与可选的 `/gimbal/auto_aim/exposure_signal`（`camera_sync_gpio_channel` 控制）；
  config 接入 `AutoAimCapturerComponent`（`use_hardware_sync: false`，因曝光信号未接线）。
- **18 config**：`dual-infantry.yaml` 组件由 13 → **24**，补齐 referee 链/UI/heat/chassis_power/diagnosis/auto_aim；修正 v3 键名
  （`*_max`、`wheel_radius`、`mass`/`moment_of_inertia`）、补全 `SmcDualYawController` 必读积分限、去掉死键 `enable:`。
- **决策落实**：放弃 `OperateLogic`/`operate_mode`/`autopilot`；功率控制用 `JChassisPowerController`；实机量先按 v2 值迁移。

### 验证

- `./.script/build-rmcs-cross --target-arch=arm64 --packages-skip rmcs_auto_aim_v2 --executor sequential` → **EXIT=0，7 包全绿，无 error/warning**。
- `nm -C build-cross-arm64/rmcs_core/librmcs_core.so | grep ui::DualInfantry` → 含 `registerPlugin<referee::app::ui::DualInfantry>`。
- `clang-format --dry-run -Werror`：新增/改动文件通过（`dual_infantry.cpp` 的存量违规与 HEAD 一致，非本次引入）。
- `yaml.safe_load`：`dual-infantry.yaml` 结构有效，24 组件。

---

## 执行记录（阶段三，P1 其余机型全链路）

### 改动文件清单

| 文件 | 主题 | 性质 |
|---|---|---|
| `rmcs_ws/src/rmcs_core/src/hardware/dual_sentry.cpp` | 07 | 改（yaw → `kGM6020`） |
| `rmcs_ws/src/rmcs_core/src/hardware/mini_infantry.cpp` | 07 | 改（pitch/yaw → `kGM6020`） |
| `rmcs_ws/src/rmcs_core/src/referee/app/ui/dual_sentry.cpp` | 14 | **新增** |
| `rmcs_ws/src/rmcs_core/src/referee/app/ui/mini_infantry.cpp` | 14 | **新增** |
| `rmcs_ws/src/rmcs_core/plugins.xml` | 14 | 改（注册两个 UI；删除不存在的 `TfBroadcaster`） |
| `rmcs_ws/src/rmcs_bringup/config/dual-sentry.yaml` | 18 | 改 |
| `rmcs_ws/src/rmcs_bringup/config/mini-infantry.yaml` | 18 | 改 |
| `rmcs_ws/src/rmcs_bringup/config/mec-hero.yaml` | 18 | 改 |
| `rmcs_ws/src/rmcs_bringup/config/pid-tune-tool.yaml` | 方案 B | **新增**（替代 `PidTuneTool`） |

### 要点

- **07 硬件**：`dual_sentry`（top/bottom yaw）与 `mini_infantry`（pitch/yaw）的 `kGM6020Voltage` 改回 v2 的 `kGM6020` 电流环（`raw_current_max` 16384），均带 TODO。
  **IMU 映射经核实无需改**：v2 `set_coordinate_mapping` 实为恒等（sentry/mini），v3 的 `Bmi088Ekf::Config{}` 默认即恒等；hero 的 `body_to_sensor` 矩阵与 v2 推导完全一致。hero 无 GM6020，未改。
- **14 UI**：新增 `ui::DualSentry`、`ui::MiniInfantry`（与 `ui::DualInfantry` 同构，v3 已无受伤方向/操作辅助/中心区等接口）；
  `mec-hero.yaml` 挂上 v3 已有的 `referee::app::ui::Hero`；`plugins.xml` 删除 v3 不存在的 `broadcaster::TfBroadcaster`。
- **18 config**：三份 config 组件均补齐到 **24 条**（补机型 UI + `AutoAimCapturerComponent`），并统一修正 v3 键名
  （`*_limit`→`*_max`、`wheel_radius_`→`wheel_radius`、`spinning_bais_coefficient`→`spinning_bias_coefficient`、去 `friction_coefficient`、补 `moment_of_inertia`/`spinning_bias_adjust`）、
  补 `yaw_upper_limit`/`yaw_lower_limit`（`SimpleGimbalController` 必读，否则启动抛异常）、删除死键 `enable:`、修正弹链 PID measurement（`velocity_filtered`→`velocity`）、
  清理 `value_broadcaster` 中 v3 已不存在的 `/debug/solver/*`、`/debug/feeder/*`、`/referee/chassis/current_hp` 等悬空项。`board_serial_*` 保留 placeholder + TODO。
- **pid-tune-tool（方案 B）**：v3 已无 `PidTuneTool`。新增 `config/pid-tune-tool.yaml`，在 dual-infantry 板卡栈（唯一发布 `/remote/*` 的机型）上运行
  `identification::SweptFrequencyController`（pitch 扫频）与 `identification::StaticTorqueTestController`（top yaw 静态扭矩），并用 `debug::ValueCollector` 落 CSV。

### 验证

- `./.script/build-rmcs-cross --target-arch=arm64 --packages-skip rmcs_auto_aim_v2 --executor sequential` → **EXIT=0，7 包全绿，无 error/warning**。
- `nm -C build-cross-arm64/rmcs_core/librmcs_core.so | grep registerPlugin` → 含 `ui::{DualSentry,MiniInfantry,Hero,DualInfantry}` 等全部导出。
- `yaml.safe_load`：三份机型 config 各 **24 组件** + `pid-tune-tool.yaml` 5 组件，结构均有效；坏模式 grep 全部干净。
- 所有改动均**分主题本地提交**（`dev/jgrobo-ize`，未 push）：`7c38f8a`(07 硬件) / `b61a1d8`(14 UI) / `6efb71f`(18 三份 config) / `4402b23`(pid-tune-tool)。

---

## 执行记录（阶段四：相机装车后的视觉标签识别 / 瞄准 / 复写纸统计）

用户需求：相机装车后能正确识别并瞄准视觉标签（暂不做火控跟踪）；
进阶：用复写纸在标签上留下的印记统计命中点均值 / 方差。

### 改动文件清单

| 文件 | 性质 | 说明 |
|---|---|---|
| `rmcs_ws/src/rmcs_camera_preview/src/tag_aim.cpp` | **新增** | `rmcs::TagAimComponent`：订阅 `/tag_detect/markers`，用内部 `/tf` 把标签中心换算到 `odom_imu`，发布 `/tag_aim/{should_control,control_direction}`，并发布 `/tag_aim/marker`（Foxglove 3D） |
| `rmcs_ws/src/rmcs_camera_preview/plugins.xml` | 改 | 注册 `TagAimComponent` |
| `rmcs_ws/src/rmcs_camera_preview/CMakeLists.txt` / `package.xml` | 改 | 新增 `rmcs_description` / `fast_tf` / `visualization_msgs` 依赖，编译 `src/tag_aim.cpp` |
| `rmcs_ws/src/rmcs_camera_preview/scripts/tag_impact_stats.py` | **新增** | 复写纸印记统计：ArUco 定位（含解码失败时的外框回退）→ 单应拉平 → 印记检测 → 均值/方差/协方差/1σ 椭圆；**新增 `--dots-only` 纸面点迹模式（画面里没有 ArUco 图案时用纸面四角建系）**；文件模式 + ROS 实时模式（实时模式无标签时自动尝试点迹模式）；另发 `/tag_impact/annotated/compressed` |
| `rmcs_ws/src/rmcs_camera_preview/scripts/tag_detect.py` | 改 | 增加 JPEG 压缩图输出（`/tag_detect/annotated/compressed`，Foxglove 低带宽查看）；图像订阅改 BEST_EFFORT；新增新旧 OpenCV ArUco API 兼容层（宿主/容器版本都能跑） |
| `rmcs_ws/src/rmcs_camera_preview/scripts/image_compress.py` | **新增** | 通用原始图像 -> JPEG 压缩图转码节点（`foxglove-image` 封装），给 Foxglove Image 面板低延迟查看 `/camera/image_raw`、`/autoaim/annotated_image` 等 |
| `rmcs_ws/src/rmcs_bringup/launch/rmcs.launch.py` | 改 | `robot == tag-test` 时自动附带启动 `tag_impact_stats.py`（终端实时打印均值/方差；可用 `TAG_IMPACT_MARKER` 等环境变量控制，`TAG_TEST_DISABLE_IMPACT=1` 关闭） |
| `rmcs_ws/src/rmcs_camera_preview/CMakeLists.txt` | 改 | 把 `scripts/` 安装到 share，使 launch 在部署机（同步 install）也能找到统计脚本 |
| `rmcs_ws/src/rmcs_bringup/config/tag-test.yaml` | 改 | 补注释说明自动统计节点、环境变量、发布的话题 |
| `rmcs_ws/src/rmcs_bringup/config/dual-infantry-tag-test.yaml` | **新增** | 双步兵车标签测试配置（`DualInfantry` 硬件 + camera_preview + TagAimComponent、无装甲板自瞄、采集 30fps） |
| `rmcs_ws/src/rmcs_camera_preview/README.md` | **新增** | 相机装车后的标签瞄准、复写纸统计使用说明 |
| `docs/zh-cn/新手入门-阅读与操作手册.md` | **新增** | 面向零基础队友的完整阅读/操作手册（概念、目录地图、阅读顺序、构建运行、脚本速查、排障） |
| `docs/zh-cn/复写纸统计-终端输出均值方差.md` | **新增** | 复写纸印记统计工具的终端输出使用说明（文件/实时/ROS 话题三种方式、字段解释、排障） |
| `rmcs_ws/src/rmcs_core/src/controller/gimbal/simple_gimbal_controller.cpp` | 改 | 新增可选输入 `/tag_aim/should_control`、`/tag_aim/control_direction`，标签瞄准优先于装甲板自瞄；新增参数 `tag_aim_requires_remote`（默认 false） |
| `rmcs_ws/src/rmcs_bringup/config/dual-sentry.yaml` | 改 | 新增 `rmcs::TagAimComponent -> tag_aim` 与 `tag_aim:` 参数块；`camera_preview.preview_fps` 15→30（标签瞄准刷新率）；`gimbal_controller.tag_aim_requires_remote: false` |
| `.script/tag-aim` | **新增** | 车上启动标签识别（提示 rmcs_executor 是否在跑） |
| `rmcs_ws/src/tag_aim_test/` | **新增** | 标签瞄准闭环测试包：mock_camera 合成画面 + 静态 TF/桥接 C++ 组件 + 校验脚本（无真车/相机/板卡） |
| `.script/tag-aim-test` | **新增** | 一键闭环测试入口（合成相机 → tag_detect → TagAimComponent → PASS/FAIL） |
| `.script/tag-cam-loop` | **新增** | 相机时间戳闭环测试（只测发布→接收时间轴；`--camera` 无相机时报错退出） |
| `.script/tag-var` | **新增** | 复写纸点迹方差统计入口（文件模式，强制点迹、不识别标签） |
| `.script/tag-var-live` | **新增** | 车上实时点迹方差统计入口（固定 `--topic /camera/image_raw`，支持 `--once`，不识别标签） |
| `.script/tag-detect` / `.script/tag-aim` | 改 | 支持 `[marker_size] [compressed_fps] [max_rate]` 参数（压缩图帧率/识别帧率可调）；`-X faulthandler` 便于定位底层崩溃 |
| `.script/foxglove-image` | **新增** | 通用 JPEG 转码入口 |
| `rmcs_ws/src/rmcs_bringup/config/dual-sentry-tag-test.yaml` | **新增** | 标签测试专用配置：不加载 `AutoAimComponent`（省 CPU）、采集 30fps、`publish_divider: 10`，其余与 dual-sentry 一致（提高相机/标签画面帧率） |
| `.script/foxglove` | 改 | 透传 foxglove_bridge launch 参数（`max_qos_depth`/`send_buffer_limit` 等延迟调优） |
| `.script/tag-stream` | 改 | 支持 `tag-stream [port] [image_topic]`；说明 5000=装甲板自瞄流、5001=标签识别、5002=印记统计 |
| `foxglove/tag_detect.sdp` / `foxglove/tag_impact.sdp` | **新增** | 端口 5001 / 5002 的 RTP/JPEG SDP（宿主机 ffplay 看标签识别 / 印记统计画面） |

### 要点

- **不删除既有代码**：`SimpleGimbalController` 的 `/auto_aim/*` 装甲板自瞄原样保留，标签瞄准只是新增一条更高优先级的可选分支；
  `tag_detect.py` 仅做加法（压缩图输出、QoS、OpenCV 兼容层），`tag-test.yaml`、`tag-debug` 等原有调试链路未改。
- **标签瞄准链路**：`tag_detect.py`（ArUco）→ `/tag_detect/markers` → `TagAimComponent`（内部 `/tf` 换算到 `odom_imu`）→ `/tag_aim/*`
  → `SimpleGimbalController` 把 `pitch_link` 的 +x（枪口）对准标签中心；方向按「枪口原点 → 标签位置」计算，扣除相机安装平移。
  代码内**不做火控**（不预测、不算弹道、不发弹）。
- **刷新率**：相机帧 60fps → `camera_preview` 30fps 预览 → `tag_detect` 30Hz → 云台 1kHz 闭环；标签瞄准的延迟主要来自预览帧率。
- **印记统计**：标签四角单应 → 标签坐标系俯视图（x 右、y 上、原点=标签中心，mm）；默认按亮度找暗斑并用理想图案掩膜排除印刷黑格；
  `--reference` 干净标签照片做差可检出黑格上的印记（孔洞变亮/变暗）。ArUco 解码被印记破坏时回退「标签外框 + 理想图案打分」定位。
  输出命中数、`mean_mm`、`std_mm`、`var_mm2`（无偏）、`cov_mm2`、`corr`、径向 RMS、1σ 椭圆，并可 `--json`/`--csv`。

### 验证

- 宿主机 `colcon build --packages-up-to rmcs_camera_preview`（ROS 2 + g++15，`-Wall -Wextra -Wpedantic`）→ **rmcs_camera_preview 编译通过、无 warning**；
  `nm -C librmcs_camera_preview_component.so` 含 `registerPlugin<rmcs::TagAimComponent, ...>`，`plugins.xml` 与安装产物一致。
- `simple_gimbal_controller.cpp` 用 rmcs_core 的 `compile_commands.json` 原样命令编译 → **EXIT=0、无 warning**。
  （宿主机缺 `mavlink` 头导致 rmcs_core 里 `px4_vision_bridge.cpp` 编译失败，与本改动无关；rmcs_core 其余文件未受影响。）
- `tag_impact_stats.py`：用合成标签照片（含透视/模糊/噪声/旋转/多标签/17mm 大印记破坏编码）验证：
  定位（含回退）通过、印记坐标误差 ≈0.1mm（未被黑格遮挡的印记），均值/方差/协方差/椭圆输出与 JSON/CSV 格式正确。
- `dual-sentry.yaml`：`yaml.safe_load` 通过，**26 个组件**，`tag_aim` 参数块齐全。
- `python3 -m py_compile`、`bash -n` 通过。

> 待实机验证：标签瞄准闭环（云台朝向、收敛时间、相机安装旋转偏差）、复写纸实测印记的检测率与统计口径。

---

## 使用方式

1. 先读 `prompts/00-prompt-v1.md` 与 `plans/00-master-plan.md`（`§9.1` 为已确认决策）。
2. 按 `plans/01-diff-matrix.md` 的批次与依赖执行。
3. 每个 `topics/*.md` 是一个可独立执行的迁移单元：按其 §4 方案与 §5 checklist 落地，按 §6 验收。
4. 每完成一个主题：更新该文件顶部状态 + 本 README 的进度表。

---

## 约束

- **reATRM 只读**：不得修改 `/workspaces/reATRM` 下任何文件。
- 阶段一（建档）不修改代码；阶段二（dual-infantry，P0）与阶段三（sentry/mini/hero，P1）均获用户确认，改动仅限该范围。
- 交叉编译验证日志写入可写目录（`/tmp/opencode/` 或 `rmcs_ws/log-cross-arm64/`）。
- 注意 v2(`c++20`) 与 v3(`CMAKE_CXX_STANDARD 23`) 的标准差异，以及 librmcs 集成方式差异（子模块 vs FetchContent SDK）。

---

## 已核实的重要更正（相对初始假设）

- 「v3 的 `integral/clear_integral` 是新增」**不成立**：两侧 `pid_calculator.hpp` 均有（见主题 11）。
- 「TF 描述了 `RawImu` 是 v3 新增」**不成立**：`tf_description.hpp` 两版字节一致，`RawImu` 早已存在；v3 真实新增是 `sentry_description.hpp`（见主题 15）。
- 「底盘扭矩分配/自旋平移未迁移」**不成立**：已完整搬入 `JOmniWheelController`（见主题 08）。
