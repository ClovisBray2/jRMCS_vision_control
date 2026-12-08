# closed_loop_test —— 闭环时间检测

两条命令，都用**时间戳**测闭环，不做识别：

| 命令 | 检测内容 | 硬件前提 |
|---|---|---|
| `camera-loop-test` | 相机时间戳闭环：帧率 / 帧间隔 / 最大间隔 / 时间戳单调性 / 端到端延迟 | 相机 |
| `full-loop-test` | 整体闭环时间检测：C 板在位 + rmcs_executor 运行 + 相机画面 + 相机图像时间轴 +（可选）识别链路 hop | 相机 + C 板 + executor |

**检测不到硬件时直接报错并退出（退出码 1）**：相机没画面、C 板序列号不在 USB 设备里、
executor 没启动——都会立即停止并打印原因。

## 快速开始

```bash
# 1. 相机时间戳闭环（只需相机在出图）
set-robot dual-sentry-tag-test && launch-rmcs   # 另一终端
camera-loop-test
camera-loop-test --duration 10

# 2. 整体闭环（相机 + C 板 + executor 都在线）
full-loop-test                       # robot 取 $RMCS_ROBOT_TYPE（set-robot 选的）
full-loop-test --robot dual-sentry
```

## 输出示例

camera-loop-test：

```
====================================================================
相机时间戳闭环检测（/camera/image_raw）
收到 100 帧，时间跨度 4.95s，实际帧率 20.0 Hz
帧间隔（header 时间戳）: mean=  50.00 ms  max=  50.18 ms  jitter(std)=  0.08 ms
最大帧间隔: 50.2 ms  （> 500 ms 视为断流/丢帧）
端到端延迟 = 接收时刻 - header.stamp: mean=   0.33 ms  max=   0.93 ms  （阈值 100 ms）
时间戳乱序帧数: 0  （应为 0）
  [PASS] 帧率 / 最大帧间隔 / 端到端延迟 / 时间戳单调
PASS: 相机时间戳闭环正常
```

full-loop-test 在上面基础上额外打印 C 板、executor 检查结果；若 `tag_detect` 在跑，
还会给出 `相机帧到达 → 识别标注帧到达` 的 hop 延迟（仅供参考，不参与判定）。

## 判定标准（可调）

| 参数 | 默认 | 说明 |
|---|---|---|
| `--topic` | `/camera/image_raw` | 被测图像话题 |
| `--duration` | `8` | 收到首帧后测多少秒 |
| `--timeout` | `5` | 等待首帧超时（秒），超时直接报错退出 |
| `--min-fps` | `10` | 实测帧率下限；USB2 相机帧率低时放宽（如 `--min-fps 5`） |
| `--max-gap-ms` | `500` | 最大帧间隔上限（毫秒），超过视为断流/丢帧 |
| `--max-latency-ms` | `100` | 端到端延迟上限（毫秒；接收时刻 − header.stamp） |
| `--robot` | `$RMCS_ROBOT_TYPE` | full-loop-test 读取该配置里的 `board_serial_*` |
| `--annotated-topic` | `/tag_detect/annotated` | full-loop-test 的识别链路 hop 检查话题 |

## 硬件检测细节

- **相机**：订阅图像话题，`--timeout` 内收不到画面 → 报错退出。
- **C 板**：从 robot 配置里取 `board_serial_top_board` / `board_serial_bottom_board`，
  检查 `/sys/bus/usb/devices/*/serial` 里是否存在对应序列号；缺失时打印期望序列号与
  当前检测到的 USB 序列号，方便排查线缆/供电或配置写错。
- **executor**：rclpy 节点图里必须有 `rmcs_executor`（说明 launch-rmcs 起来了）。

## 与旧测试的区别

之前的 `tag-aim-test` / `tag-cam-loop`（合成相机、mock TF、自闭环等）已删除——
本目录只保留上面两条真实硬件闭环时间检测命令。
