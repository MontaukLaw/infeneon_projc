# 通道状态机设计说明

> 当前状态：尚未完成全部真机测试。本文档严格描述当前代码行为，不代表所有阈值已经完成标定。
>
> 同步规则：以后凡是修改 `channel_state_machine.c/.h`、状态枚举、状态通信字段、`SLOW_BACK` 输出处理或与状态相关的 Baseline 行为，必须在同一次修改中同步更新本文档。

## 1. 文档范围

本文档描述每个传感器通道独立运行的状态机，主要代码位置如下：

- `channel_state_machine.c/.h`：Raw 快慢窗口、斜率、状态分类、消抖和唯一状态提交入口。
- `sensor_algorithm.h`：状态编号定义。
- `process_channel_sample.c`：单通道每帧处理顺序。
- `sensor_algorithm.c`：将状态机接入 Signal、Baseline、通信快照。
- `baseline_tracker.c/.h`：各状态下的 Baseline 冻结与恢复行为。
- `PY_SRIPT/algo_monitor/main_window.py`：上位机状态名称、颜色和波形背景区间。

本文档不描述整体三维力状态、力矢量恢复状态或电机控制状态。这里的“状态”均指单个传感器通道的状态。

## 2. 当前状态定义

| 数值 | 固件枚举 | 上位机名称 | 含义 |
|---:|---|---|---|
| 0 | `SENSOR_ALGO_STATE_IDLE` | `IDLE` | 通道未检测到有效按压。 |
| 1 | `SENSOR_ALGO_STATE_ACTIVE_RISING` | `RISING` | 压力正在明显上升。 |
| 2 | `SENSOR_ALGO_STATE_ACTIVE_HOLD` | `ACTIVE` | 压力仍然有效，但快慢变化均较稳定。 |
| 3 | `SENSOR_ALGO_STATE_ACTIVE_FALLING` | `FALLING` | 压力正在下降，但尚未满足松手条件。 |
| 4 | `SENSOR_ALGO_STATE_SLOW_BACK` | `SLOW BACK` | 已确认松手，屏蔽传感器材料的自然慢回弹。Signal 强制为 0，Baseline 保持冻结，最多等待约 30 秒。 |
| 5 | `SENSOR_ALGO_STATE_ZERO_REBASE` | `ZERO REBASE` | `SLOW_BACK` 超时后仍存在残余偏移，保持 Signal 为 0，并让 Baseline 受控快速跟随 Raw 以重建零点。 |
| 6 | `SENSOR_ALGO_STATE_ACTIVE_FLOATING` | `FLOATING` | 固定压力已经稳定，锁定 Signal 并用活动期补偿吸收材料缓慢蠕变。 |

注意：状态值 `4` 原来叫 `FAST_RELEASE`，目前只修改了语义和名称，数值仍为 `4`。`ZERO_REBASE=5` 和 `ACTIVE_FLOATING=6` 仍使用原有状态字段传输。当前算法通信协议已经因全通道易失性 Nsub 控制和 Debug 字段精简升级为 `8`。

## 3. 总体状态流

```mermaid
stateDiagram-v2
    [*] --> IDLE

    IDLE --> RISING: Pressure > PressureOn\n且 FastRawSlope >= 20 count/s\n连续 3 帧

    RISING --> RISING: FastK >= +20 %/s
    RISING --> FALLING: FastK <= -30 %/s\n或 SlowK <= -8 %/s
    RISING --> HOLD: Fast/Slow K 均稳定
    RISING --> FLOATING: 活动至少 160 帧\n且 Fast/Slow K 均稳定

    HOLD --> RISING: FastK >= +20 %/s
    HOLD --> FALLING: FastK <= -30 %/s\n或 SlowK <= -8 %/s
    HOLD --> FLOATING: 活动至少 160 帧\n且 Fast/Slow K 均稳定

    FLOATING --> RISING: FastK >= +80 %/s\n连续 8 帧
    FLOATING --> FALLING: FastK <= -100 %/s\n连续 8 帧

    FALLING --> RISING: FastK >= +20 %/s
    FALLING --> HOLD: Fast/Slow K 均稳定
    FALLING --> FLOATING: 活动至少 160 帧\n且 Fast/Slow K 均稳定

    RISING --> SLOW_BACK: 松手条件，立即切换
    HOLD --> SLOW_BACK: 松手条件，立即切换
    FALLING --> SLOW_BACK: 松手条件，立即切换
    FLOATING --> SLOW_BACK: 松手条件，立即切换

    RISING --> IDLE: 空闲条件连续 16 帧
    HOLD --> IDLE: 空闲条件连续 16 帧
    FALLING --> IDLE: 空闲条件连续 16 帧
    FLOATING --> IDLE: 空闲条件连续 16 帧

    SLOW_BACK --> RISING: 再次按压条件\n连续 3 帧
    SLOW_BACK --> IDLE: 回到 Baseline 附近且稳定\n连续 64 帧
    SLOW_BACK --> ZERO_REBASE: 持续 4800 帧\n约 30 秒

    ZERO_REBASE --> RISING: 再次按压条件\n连续 3 帧
    ZERO_REBASE --> IDLE: Baseline 追到 Raw 附近且稳定\n连续 64 帧
```

补充说明：

- `RISING`、`HOLD`、`FLOATING`、`FALLING` 之间允许按条件切换，普通切换需要候选状态连续出现 3 帧；`FLOATING` 退出到 `RISING/FALLING` 使用专用迟滞并连续确认 8 帧（约 50 ms）。
- 从任意活动状态进入 `SLOW_BACK`，以及 `SLOW_BACK` 超时进入 `ZERO_REBASE`，都是立即切换。
- 返回 `IDLE` 的候选条件本身需要连续确认；一旦分类函数给出 `IDLE`，统一提交入口会立即写入 `IDLE`。
- 未校准或本帧被要求抑制活动时，无条件进入 `IDLE`。

## 4. 输入量与内部量

### 4.1 每帧输入

状态机每个通道每帧接收：

| 输入 | 类型 | 含义 |
|---|---|---|
| `raw` | `uint16_t` | 当前原始传感器采样值。 |
| `baseline` | `uint16_t` | 当前通道 Baseline 的整数值。 |
| `noise` | `uint16_t` | 当前通道噪声估计值。 |
| `calibrated` | `bool` | 全局校准是否完成。 |
| `suppress_activity` | `bool` | 单通道重新校准等流程是否要求抑制活动判断。 |

### 4.2 压力定义

状态机使用非负压力：

```text
Pressure = max(Raw - ActivationBaseline, 0)
```

其中：

- 通道处于 `IDLE` 时，`ActivationBaseline` 每帧同步为输入 Baseline。
- 通道离开 `IDLE` 后，`ActivationBaseline` 保持为本次活动开始前的 Baseline。
- 因此活动期间的 Pressure 始终相对冻结的活动起始 Baseline 计算。

### 4.3 压力峰值

```text
PeakPressure = 本次活动期间观察到的最大 Pressure
```

- 每帧分类前先更新峰值。
- 当前状态最终仍为 `IDLE` 时，峰值会被清零。
- `SLOW_BACK` 重新触发并正式进入 `RISING` 后，峰值会用重新触发时的当前 Pressure 重建，避免继续沿用上一轮按压峰值。

### 4.4 动态压力阈值

```text
PressureOn  = max(Noise × 4, 20 counts)
PressureOff = max(Noise × 2, 10 counts)
```

- `PressureOn` 用于 `IDLE` 首次激活和 `SLOW_BACK` 再次按压判断。
- `PressureOff` 用于活动状态返回空闲、以及 `SLOW_BACK` 最终退出判断。
- `PressureOn > PressureOff` 构成压力迟滞，减少阈值附近来回切换。

## 5. Raw 快慢窗口和 K 值

### 5.1 窗口参数

| 参数 | 当前值 | 按 160 Hz 换算 |
|---|---:|---:|
| 状态机采样率 | `160 Hz` | 每帧约 `6.25 ms` |
| Fast Raw 窗口 | `16` 点 | 约 `100 ms` |
| Slow Raw 窗口 | `160` 点 | 约 `1 s` |
| K 遥测更新周期 | 每 `8` 帧 | 约 `50 ms`，即约 `20 Hz` |

无论当前处于哪个状态，Fast 和 Slow Raw 窗口都会继续更新。

### 5.2 线性回归斜率

窗口内横坐标使用 `x = 0, 1, ..., N-1`，Raw 为 `y`。斜率为：

```text
SlopePerSample = (N × Σxy - Σx × Σy) / (N × Σx² - (Σx)²)
RawSlopePerSecond = SlopePerSample × 160
```

当前固定回归分母：

| 窗口 | N | `Σx` | 回归分母 `N×Σx²-(Σx)²` |
|---|---:|---:|---:|
| Fast | 16 | 120 | 5,440 |
| Slow | 160 | 12,720 | 54,611,200 |

实现使用滚动和及滚动加权和，避免每帧完整遍历窗口。

### 5.3 归一化参考压力

```text
NormalizationFloor = max(Noise × 10, 20 counts)
NormalizationReference = max(PeakPressure, NormalizationFloor)
```

归一化下限防止按压力度较小或噪声较低时分母过小，导致 K 被异常放大。

### 5.4 Fast K / Slow K 单位

```text
NormalizedK(%/s) = RawSlopePerSecond / NormalizationReference × 100
K_x100 = NormalizedK(%/s) × 100
```

固件内部和通信中使用 `K_x100`：

- `2000` 表示 `+20.00 %/s`。
- `-3000` 表示 `-30.00 %/s`。
- `-25000` 表示 `-250.00 %/s`。

分类条件每帧直接使用当前回归结果。上位机显示用 Fast K/Slow K 为降低计算和通信波动，每 8 帧更新一次。

### 5.5 IDLE 下的 K

- `IDLE` 继续维护 Fast/Slow Raw 窗口。
- `IDLE` 对外 Fast K 和 Slow K 固定输出 `0`。
- `IDLE → RISING` 不使用归一化 K，而使用未归一化 Fast Raw 绝对斜率。
- Fast 窗口未填满时其回归斜率分子为 `0`，因此复位后的最初 16 个采样点内不能依靠 Fast Raw 斜率进入 `RISING`。
- 进入非 `IDLE` 状态后才计算并对外输出归一化 K。

## 6. 全部状态参数

| 参数宏 | 当前值 | 实际含义 |
|---|---:|---|
| `CHANNEL_STATE_SAMPLE_RATE_HZ` | `160` | 状态机假定采样率。 |
| `CHANNEL_STATE_DEBOUNCE_FRAMES` | `3` 帧 | 普通状态候选确认，约 `18.75 ms`。 |
| `CHANNEL_STATE_IDLE_CONFIRM_FRAMES` | `16` 帧 | 普通活动状态返回 IDLE 前的连续确认，约 `100 ms`。 |
| `CHANNEL_STATE_PRESSURE_ON_NOISE_MULTIPLIER` | `4` | PressureOn 的噪声倍数。 |
| `CHANNEL_STATE_PRESSURE_ON_MIN` | `20 counts` | PressureOn 固定下限。 |
| `CHANNEL_STATE_PRESSURE_OFF_NOISE_MULTIPLIER` | `2` | PressureOff 的噪声倍数。 |
| `CHANNEL_STATE_PRESSURE_OFF_MIN` | `10 counts` | PressureOff 固定下限。 |
| `CHANNEL_STATE_NORMALIZATION_NOISE_MULTIPLIER` | `10` | K 归一化分母的噪声倍数。 |
| `CHANNEL_STATE_NORMALIZATION_MIN` | `20 counts` | K 归一化分母固定下限。 |
| `CHANNEL_STATE_RISING_RAW_COUNTS_PER_SECOND_MIN` | `20 count/s` | `IDLE → RISING` 的 Fast Raw 绝对斜率下限。 |
| `CHANNEL_STATE_FLOATING_EXIT_RISING_FAST_PERCENT_PER_SECOND_X100` | `+8000` | `FLOATING → RISING`：Fast K ≥ `+80.00 %/s`。 |
| `CHANNEL_STATE_FLOATING_EXIT_FALLING_FAST_PERCENT_PER_SECOND_X100` | `-10000` | `FLOATING → FALLING`：Fast K ≤ `-100.00 %/s`。 |
| `CHANNEL_STATE_FLOATING_EXIT_CONFIRM_FRAMES` | `8` 帧 | FLOATING 退出到 RISING/FALLING 前连续确认约 50 ms。 |
| `CHANNEL_STATE_RISING_FAST_PERCENT_PER_SECOND_X100` | `+2000` | 活动态进入 `RISING`：Fast K ≥ `+20.00 %/s`。 |
| `CHANNEL_STATE_FALLING_FAST_PERCENT_PER_SECOND_X100` | `-3000` | 活动态进入 `FALLING`：Fast K ≤ `-30.00 %/s`。 |
| `CHANNEL_STATE_FALLING_SLOW_PERCENT_PER_SECOND_X100` | `-800` | 活动态进入 `FALLING`：Slow K ≤ `-8.00 %/s`。 |
| `CHANNEL_STATE_RELEASE_TRIGGER_PERCENT_PER_SECOND_X100` | `-25000` | 松手触发：Fast K ≤ `-250.00 %/s`。 |
| `CHANNEL_STATE_RELEASE_TRIGGER_MIN_DROP_PERCENT` | `15%` | 松手触发时 Pressure 相对 PeakPressure 的最小跌幅。 |
| `CHANNEL_STATE_FAST_STABLE_PERCENT_PER_SECOND_X100` | `1500` | Fast 稳定：`abs(Fast K) ≤ 15.00 %/s`。 |
| `CHANNEL_STATE_SLOW_STABLE_PERCENT_PER_SECOND_X100` | `500` | Slow 稳定：`abs(Slow K) ≤ 5.00 %/s`。 |
| `CHANNEL_STATE_FLOATING_SLOW_STABLE_PERCENT_PER_SECOND_X100` | `1000` | FLOATING专用Slow稳定：`abs(Slow K) ≤ 10.00 %/s`。 |
| `CHANNEL_STATE_SETTLED_PEAK_PERCENT` | `12%` | Pressure 不高于 PeakPressure 的 12% 时认为接近释放后的低位。 |
| `CHANNEL_STATE_SLOW_BACK_RETRIGGER_RAW_COUNTS_PER_SECOND_MIN` | `80 count/s` | `SLOW_BACK → RISING` 的 Fast Raw 斜率下限。 |
| `CHANNEL_STATE_SLOW_BACK_STABLE_RAW_COUNTS_PER_SECOND_MAX` | `20 count/s` | `SLOW_BACK` 退出前允许的 Fast Raw 斜率绝对值。 |
| `CHANNEL_STATE_SLOW_BACK_STABLE_FRAMES` | `64` 帧 | `SLOW_BACK` 退出稳定确认，约 `400 ms`。 |
| `CHANNEL_STATE_SLOW_BACK_TIMEOUT_FRAMES` | `4800` 帧 | `SLOW_BACK` 自然回弹等待上限，按 160 Hz 约 `30 s`。 |
| `CHANNEL_STATE_TELEMETRY_UPDATE_DIVIDER` | `8` 帧 | Fast K/Slow K 对外数值的更新周期。 |

以上阈值目前均属于需要通过实测 CSV 和回放继续标定的参数，其中 `20 count/s`、`80 count/s`、`-250 %/s` 和 `15%` 尤其需要重点观察不同通道、不同压力和不同回弹速度下的适用性。

## 7. 每帧处理顺序

单个通道每帧的关键顺序如下：

1. 获取 Raw，并计算相对上一帧的 `RawDelta`。
2. 处理启动校准或单通道重新校准。
3. 计算 Raw 相对当前 Baseline 的正向差值，并进行输入门限处理。
4. 更新内部滤波 Signal。
5. 调用 `ChannelState_Update()`：
   - Raw 加入 Fast/Slow 窗口；
   - 计算压力、峰值和斜率；
   - 按当前状态和优先级得到候选状态；
   - 只通过 `commit_state()` 修改 `current_state`；
   - 更新或清零对外 Fast K/Slow K。
6. 如果提交后的状态是 `SLOW_BACK` 或 `ZERO_REBASE`：
   - `signal_q16[index] = 0`；
   - 本帧对外 `signal = 0`。
7. 将最新通道状态交给 Baseline Tracker：
   - `RISING/HOLD/FALLING/SLOW_BACK` 冻结 Baseline；
   - `ZERO_REBASE` 允许 Baseline 在 Raw 没有明显正向变化时快速跟随；
   - 返回 `IDLE` 后再进入 Baseline 稳定等待和恢复流程。
8. 输出本帧 Raw、Baseline、Signal、Noise、Fast K、Slow K 和状态。

这个顺序意味着：`SLOW_BACK` 在松手触发当帧就能将已经计算出的 Signal 覆盖为 0，Baseline Tracker 同一帧看到的也是 `SLOW_BACK`，因此不会追随 Raw；`ZERO_REBASE` 则在超时切换当帧继续保持 Signal 为 0，同时开始受控重建 Baseline。

## 8. 唯一状态写入口与消抖

`channel_state_machine.c` 中只有 `commit_state()` 可以写 `machine->current_state`。

### 8.1 立即状态

以下候选状态不经过普通 3 帧消抖：

- `SLOW_BACK`：松手后需要立即屏蔽 Signal。
- `ZERO_REBASE`：慢回弹超时后需要立即开始零点重建。
- `IDLE`：但在分类阶段通常已经经过 16 帧或 64 帧的专用确认。

### 8.2 普通状态

以下状态需要同一候选连续出现 3 帧才提交：

- `ACTIVE_RISING`
- `ACTIVE_HOLD`
- `ACTIVE_FALLING`

规则如下：

1. 新候选与上一候选不同：`pending_count = 1`。
2. 下一帧仍为相同候选：计数加一。
3. 连续达到 3 帧：写入 `current_state`。
4. 若分类结果重新等于当前状态，则清除未完成的候选计数。

## 9. 各状态详细切换条件

### 9.1 强制进入 IDLE

无论当前是什么状态，只要满足任一条件，就清除峰值和 K，并通过统一入口进入 `IDLE`：

```text
calibrated == false
或
suppress_activity == true
```

### 9.2 IDLE → ACTIVE_RISING

必须同时满足：

```text
Pressure > PressureOn
且
FastRawSlope >= 20 count/s
且
候选条件连续出现 3 帧
```

其中：

```text
PressureOn = max(Noise × 4, 20)
```

未满足任一条件时继续保持 `IDLE`。即使 Pressure 已超过阈值，只要 Fast Raw 斜率不足，也不会直接进入 `ACTIVE_HOLD`。

### 9.3 活动态 → SLOW_BACK

适用于当前状态为 `RISING`、`HOLD` 或 `FALLING`。必须同时满足：

```text
PeakPressure > 0
且
FastK <= -250.00 %/s
且
(PeakPressure - Pressure) / PeakPressure >= 15%
```

该判断在普通活动状态分类中优先级最高，一旦满足就立即提交 `SLOW_BACK`，不等待 3 帧消抖。

双条件设计意图：

- Fast K 阈值确认当前发生了快速下降。
- 峰值跌幅确认下降幅度确实明显，避免短促噪声尖峰直接触发松手。

### 9.4 普通活动状态 → IDLE

首先判断空闲候选条件：

```text
Pressure <= PressureOff
或
(
    Pressure <= PeakPressure × 12%
    且 abs(FastK) <= 15.00 %/s
    且 abs(SlowK) <= 5.00 %/s
)
```

其中：

```text
PressureOff = max(Noise × 2, 10)
```

空闲候选条件必须连续满足 16 帧，约 100 ms，之后分类函数返回 `IDLE`，提交入口立即切换。

如果中途任一帧不满足空闲候选条件，`idle_confirm_count` 清零。

注意：当 Slow 窗口尚未填满时，Slow 稳定条件暂时按“已稳定”处理。

### 9.5 活动态 → ACTIVE_RISING

在没有先触发 `SLOW_BACK` 或完成 IDLE 确认时：

```text
FastK >= +20.00 %/s
且
候选条件连续出现 3 帧
```

### 9.6 活动态 → ACTIVE_FALLING

在没有先触发 `SLOW_BACK`、完成 IDLE 确认或满足 `RISING` 时，满足任一条件即可形成 `FALLING` 候选：

```text
FastK <= -30.00 %/s
或
Slow 窗口已经填满且 SlowK <= -8.00 %/s
```

候选条件仍需连续出现 3 帧才提交。

Fast K 用于识别约 100 ms 尺度的快速下降，Slow K 用于识别约 1 s 尺度的持续缓慢下降。

### 9.7 活动态 → ACTIVE_HOLD

在前述更高优先级条件均未满足时：

```text
abs(FastK) <= 15.00 %/s
且
abs(SlowK) <= 5.00 %/s
且
候选条件连续出现 3 帧
```

Slow 窗口尚未填满时，Slow 稳定暂按成立处理。

### 9.8 活动态 → ACTIVE_FLOATING

本轮活动持续时间从正式离开 `IDLE` 后累计，不因 `RISING/HOLD/FALLING/FLOATING` 之间的普通切换而清零。进入 `ACTIVE_FLOATING` 必须同时满足：

```text
ActiveElapsedFrames >= 160（按160 Hz约1秒）
且 abs(FastK) <= 15.00 %/s
且 abs(SlowK) <= 10.00 %/s（FLOATING专用阈值）
且候选条件连续出现3帧
```

`ACTIVE_HOLD`和普通稳定判断仍使用`abs(SlowK) <= 5.00 %/s`，只有`ACTIVE_FLOATING`使用独立的`10.00 %/s`门槛，以缩短固定压力下等待锁定的时间。进入时保存当前已经经过IIR滤波的Q16 Signal作为锁定值。`ACTIVE_FLOATING`期间：

```text
FloatingCompensation = PositiveDiff - LockedSignal
SignalQ16 = LockedSignalQ16
对外Signal = LockedSignal
Baseline保持冻结
```

补偿在每个持续稳定帧更新，用于吸收固定压力下材料蠕变产生的缓慢Raw上升。`FLOATING` 不再沿用普通活动状态的 `+20/-30 %/s` 门槛：Fast K 连续 8 帧达到 `+80 %/s` 才退出到 `RISING`，连续 8 帧达到 `-100 %/s` 才退出到 `FALLING`。该迟滞用于避免 CH5 这类有效压力较小的通道因为 Raw 的 ±1 count 量化波动而来回切换。退出普通活动状态时保留最后一次补偿，使真实压力变化从锁定值连续开始，不把此前吸收的材料蠕变量重新叠加到输出。

快速松手判断仍位于普通活动分类的最高优先级，因此可以从`ACTIVE_FLOATING`直接进入`SLOW_BACK`并同帧清零Signal。进入`SLOW_BACK/ZERO_REBASE`或返回`IDLE`时清除锁定值和蠕变补偿。

当前设计明确将足够缓慢的真实压力变化同样视为材料蠕变，不尝试区分二者。

### 9.9 没有新条件成立

如果松手、IDLE、RISING、FALLING、FLOATING和HOLD条件均未形成新的候选状态，则延续当前状态。

## 10. SLOW_BACK 详细逻辑

### 10.1 进入时保存的数据

进入 `SLOW_BACK` 时：

```text
SlowBackReferenceRaw = 当前 Raw
SlowBackStableCount = 0
IdleConfirmCount = 0
```

### 10.2 持续更新局部 Raw 低点

`SLOW_BACK` 中，如果 Raw 继续下降：

```text
SlowBackReferenceRaw = min(SlowBackReferenceRaw, Raw)
```

该局部低点用于区分“传感器仍在慢慢回弹”与“用户重新按压造成的新上升”。

### 10.3 SLOW_BACK → ACTIVE_RISING

首先计算：

```text
RetriggerDelta = max(Raw - SlowBackReferenceRaw, 0)
```

重新触发必须同时满足：

```text
RetriggerDelta > PressureOn
且
FastRawSlope >= 80 count/s
且
候选条件连续出现 3 帧
```

重新进入 `RISING` 后：

- Signal 不再被强制清零，从状态正式切换的当前帧开始恢复对外输出。
- `PeakPressure` 使用重新触发时的当前 Pressure 重建。
- Fast K/Slow K 继续使用已有 Raw 历史窗口，无需等待窗口重新填满。

### 10.4 SLOW_BACK → IDLE

必须同时满足：

```text
Pressure <= PressureOff
且
abs(FastRawSlope) <= 20 count/s
且
连续满足 64 帧
```

按 160 Hz 计算，64 帧约为 400 ms。

只要 Raw 没有回到冻结 ActivationBaseline 附近，或者 Raw 仍在明显变化，64 帧计数就会清零。因此：

- 传感器缓慢回弹持续几秒时，`SLOW_BACK` 可以持续几秒。
- `SLOW_BACK` 持续期间 Signal 始终为 0。
- `SLOW_BACK` 持续期间 Baseline 始终冻结。
- 如果 Raw 因材料残余形变长期高于冻结 Baseline，状态最多等待 4800 帧，然后进入 `ZERO_REBASE`，不再无限停留在 `SLOW_BACK`。

### 10.5 SLOW_BACK → ZERO_REBASE

只要 `SLOW_BACK` 没有先通过自然回弹进入 `IDLE`，也没有检测到再次按压，持续时间达到：

```text
StateElapsedFrames >= 4800
```

就立即进入 `ZERO_REBASE`。按代码基准采样率 160 Hz 计算约为 30 秒；如果实际接收帧率约为 153 Hz，实际墙钟时间约为 31.4 秒。

进入时 Signal 仍保持为 0，通信接触 Active 位仍保持为 0，但 Baseline 不再冻结。

## 10A. ZERO_REBASE 详细逻辑

### 10A.1 Baseline 受控快速跟随

`ZERO_REBASE` 使用：

```text
Baseline = Baseline + (Raw - Baseline) × 1311 / 65536
```

每帧系数约为 `2.0004%`。按 160 Hz 计算，在 Raw 稳定不变时，约 0.93 秒可以消除约 95% 的固定偏移。

为防止吸收新的按压，只要：

```text
RawDelta > max(Noise, 2 counts/frame)
```

本帧就暂停 Baseline 跟随。重新按压状态判断发生在 Baseline 更新之前。

### 10A.2 ZERO_REBASE → ACTIVE_RISING

重新按压条件与 `SLOW_BACK` 相同：

```text
Raw - LocalMinimumRaw > PressureOn
且
FastRawSlope >= 80 count/s
且
候选条件连续出现 3 帧
```

正式进入 `RISING` 时，使用已经重建到当前位置的当前 Baseline 作为新一轮 `ActivationBaseline`，并重新建立 PeakPressure。

### 10A.3 ZERO_REBASE → IDLE

必须满足：

```text
abs(Raw - 当前Baseline) <= PressureOff
且
abs(FastRawSlope) <= 20 count/s
且
连续满足 64 帧
```

完成后立即进入 `IDLE`。因为 Baseline 已经在 `ZERO_REBASE` 中完成重建，所以不会再执行一次活动后的 80 帧等待恢复。

## 11. 状态判断优先级

优先级非常重要。同一帧可能同时满足多个阈值，代码按以下顺序选择候选状态。

### 11.1 当前为 IDLE

1. 未校准/抑制活动：`IDLE`。
2. Pressure 和未归一化 Fast Raw 斜率都满足：`RISING` 候选。
3. 其他情况：`IDLE`。

### 11.2 当前为 SLOW_BACK

1. 再次按压：`RISING` 候选。
2. 回到 Baseline 附近并稳定 64 帧：`IDLE`。
3. 持续达到 4800 帧：立即进入 `ZERO_REBASE`。
4. 其他情况：继续 `SLOW_BACK`。

`SLOW_BACK` 不再经过普通活动状态的松手、FALLING 或 HOLD 判断。

### 11.3 当前为 ZERO_REBASE

1. 再次按压：`RISING` 候选。
2. 当前 Baseline 已追到 Raw 附近并稳定 64 帧：`IDLE`。
3. 其他情况：继续 `ZERO_REBASE`。

### 11.4 当前为 RISING/HOLD/FALLING

1. 松手事件：立即 `SLOW_BACK`。
2. 空闲条件：累计 16 帧，完成后 `IDLE`。
3. Fast K 上升条件：`RISING` 候选。
4. Fast K 或 Slow K 下降条件：`FALLING` 候选。
5. 快慢窗口稳定：`HOLD` 候选。
6. 都不满足：保持当前状态。

因为 `RISING` 判断位于 `FALLING` 之前，同一帧不可能同时满足正负阈值，但代码语义仍明确以上升判断优先。

## 12. Baseline 与状态机的配合

Baseline Tracker 内部有五个阶段：

| 阶段 | 行为 |
|---|---|
| `BASELINE_TRACK_IDLE` | 使用小系数持续跟踪 Raw。 |
| `BASELINE_TRACK_FROZEN` | 冻结 Baseline。 |
| `BASELINE_TRACK_WAIT_STABLE` | 返回通道 IDLE 后等待 Raw 连续稳定。 |
| `BASELINE_TRACK_RECOVER` | Raw 稳定后，以恢复系数向 Raw 靠近。 |
| `BASELINE_TRACK_ZERO_REBASE` | SLOW_BACK 超时后受控快速跟随 Raw，重建永久偏移后的零点。 |

### 12.1 冻结条件

满足任一条件就冻结 Baseline：

```text
ChannelState != IDLE
或
Raw - Baseline > max(Noise × 4, 20)
```

第二个条件使 Baseline 能在 `IDLE → RISING` 的 3 帧状态消抖尚未完成时提前冻结，避免真实按压被 Baseline 吸收。

因此 `RISING`、`HOLD`、`FALLING`、`SLOW_BACK` 全部冻结 Baseline；`ZERO_REBASE` 是唯一允许在非 IDLE 通道状态下主动更新 Baseline 的专用状态。

### 12.2 返回 IDLE 后的稳定等待

从活动冻结阶段返回 `IDLE` 后，先进入 `WAIT_STABLE`。Raw 必须连续 80 帧满足：

```text
abs(RawDelta) <= max(Noise, 2 counts/frame)
```

按 160 Hz 计算，80 帧约为 500 ms。任一帧超限都会清零稳定计数。

### 12.3 Baseline 恢复

稳定等待完成后：

```text
Baseline = Baseline + (Raw - Baseline) × 1311 / 65536
```

每帧恢复系数约为 `2.0004%`。当：

```text
abs(Raw - Baseline) <= max(Noise, 1 count)
```

恢复完成并重新进入普通 Baseline 跟踪。

普通 IDLE 跟踪系数为：

```text
327 / 65536 ≈ 0.499%/frame
```

## 13. Signal 与状态机的配合

- 内部 Signal 滤波先执行，状态判断随后执行。
- 状态机本身主要使用 Raw、Baseline、Noise 和 Raw 斜率，不使用 Signal 斜率进行状态分类。
- 如果本帧状态为 `IDLE`、`SLOW_BACK` 或 `ZERO_REBASE`，状态处理函数会覆盖此前计算结果：

```text
signal_q16[index] = 0
output signal = 0
```

- `IDLE` 和两个恢复状态每一帧都会重复执行清零，因此内部 Signal 不会在空闲、回弹或零点重建期间积累和泄漏历史残值。
- `SLOW_BACK → IDLE` 时，即使 Raw 与 Baseline 仍存在数个 count 的允许残差，输出也继续保持为 0；该残差只由 IDLE Baseline 跟踪逐步吸收，不再形成释放后的伪小信号。
- 恢复状态正式切换到 `RISING` 的当前帧不再清零 Signal，使重新按压可以立即恢复输出。
- `SLOW_BACK/ZERO_REBASE → RISING` 时，以恢复阶段再次上升前记录的 `slow_back_reference_raw` 局部低点建立本轮临时零点：

```text
CycleZeroOffset = max(SlowBackReferenceRaw - Baseline, 0)
EffectivePositiveDiff = max(Raw - Baseline - CycleZeroOffset, 0)
```

- 临时零点只作用于 Signal，不修改永久 Baseline，也不参与状态机的重新触发判断；用于避免材料尚未完全恢复时，上一轮残余偏移被叠加到快速连续按压的下一轮 Signal。
- 进入 `FLOATING` 后的蠕变补偿以 `EffectivePositiveDiff` 为输入继续工作，防止临时零点被重复计入蠕变补偿。
- 正式回到 `IDLE` 时清除 `CycleZeroOffset`；从 IDLE 发起的新按压仍以正常 Baseline 为参考。

## 14. 通信与上位机显示

- 当前算法通信协议版本：`8`。
- 每个通道状态以数值上传，`SLOW_BACK` 仍使用数值 `4`。
- `ZERO_REBASE` 使用数值 `5`，不增加通信字段，也不改变协议版本。
- `ACTIVE_FLOATING` 使用数值 `6`，不增加状态字段；它最初随协议 V7 引入，当前统一由 V8 传输。
- Fast K/Slow K 使用有符号 32 位整数上传，单位为 `0.01 %/s`。
- 上位机表格把状态 `2` 显示为 `ACTIVE`，状态 `4` 显示为 `SLOW BACK`。
- 上位机把状态 `5` 显示为 `ZERO REBASE`，并使用独立的橙色背景区间和顶部标签。
- 上位机把状态 `6` 显示为 `FLOATING`，并使用独立的绿色背景区间和顶部标签。
- I²C 和 SensorBus 的接触 Active 位在 `RISING/HOLD/FALLING/FLOATING` 时为 1；`IDLE/SLOW_BACK/ZERO_REBASE` 均为 0。
- Raw/Baseline 波形窗口根据下拉菜单选择一个通道，使用背景色块显示该通道的状态历史。
- 每个状态色块顶部显示状态名称，标签使用波形横坐标定位，会和状态区间一起向左移动。

## 15. 当前已知限制和待验证项

1. `ACTIVE_HOLD` 作为达到蠕变锁定条件前的短期稳定状态继续保留；`ACTIVE_FLOATING` 是确认稳定并锁定输出后的长期保持状态。
2. 所有状态阈值目前是统一通道参数，没有针对 CH0～CH7 单独标定。
3. 代码固定按 `160 Hz` 换算斜率和时间。如果实际采样率长期偏离 160 Hz，`count/s`、`%/s` 以及按帧换算的时间都会产生系统误差。
4. `SLOW_BACK` 当前使用固定 30 秒超时。不同材料、温度和按压力度下是否需要改为通道自适应超时，仍需更多长时间 CSV 验证。
5. `SLOW_BACK/ZERO_REBASE` 再触发仍使用 `80 count/s`，非常缓慢的再次按压可能无法及时进入 `RISING`。
6. `ZERO_REBASE` 无法仅凭传感器数据绝对区分“塑性零点偏移”和“外部物体一直保持静态轻压”；如果系统能得到电机已抬起或外部确认无载信号，应把该信号加入零点重建许可条件。
7. 普通活动状态仍保留“Pressure 已降到峰值 12% 且快慢窗口稳定，连续 16 帧后直接 IDLE”的备用路径。它可能绕过 `SLOW_BACK`，需要结合慢速松手数据确认是否保留。
8. Slow 窗口填满需要约 1 秒；填满之前 Slow K 不参与 FALLING 判断，Slow 稳定条件暂按成立处理。
9. 当前只完成编译和离线 UI 检查，尚未完成所有压力、松手速度、回弹时间、`ZERO_REBASE` 和快速再触发场景的真机回归。
10. `ACTIVE_FLOATING` 当前按需求把足够缓慢的真实增压也视为材料蠕变，后续如需识别慢速人为增压，必须增加新的外部信息或策略。

## 16. 建议的数据验证场景

后续每次修改状态阈值，至少记录并检查以下场景：

1. 空载噪声 10 秒：确认始终保持 `IDLE`，Fast K/Slow K 对外为 0。
2. 缓慢按压：确认能够从未归一化 Fast Raw 斜率进入 `RISING`，且不会被 Baseline 吸收。
3. 快速按压：确认 3 帧内稳定进入 `RISING`。
4. 保持恒定压力：确认最终进入 `HOLD/ACTIVE`，不会频繁在 RISING/FALLING 间抖动。
5. 按压中缓慢增大压力：观察 Fast K/Slow K 和 `RISING` 稳定性。
6. 按压中缓慢减小压力但不松手：观察 `FALLING`，确认不会误触发 `SLOW_BACK`。
7. 快速松手：确认进入 `SLOW_BACK` 的时刻与 Fast K、峰值跌幅一致，Signal 同帧归零。
8. 长时间材料回弹：确认 `SLOW_BACK` 全程 Signal 为 0、Baseline 不动。
9. `SLOW_BACK` 中快速再次按压：确认 3 帧后进入 `RISING`，Signal 能立即恢复。
10. `SLOW_BACK` 中缓慢再次按压：确认是否能满足 `80 count/s`，用于判断该阈值是否过高。
11. 完全回弹：确认 Raw 回到 Baseline 附近并稳定 64 帧后进入 `IDLE`。
12. 各通道分别重复以上测试，比较统一阈值是否适合全部通道。
13. 人为制造超过 30 秒的固定残余偏移：确认进入 `ZERO_REBASE`、Active 位保持 0、Signal 保持 0、Baseline 能追到 Raw 并返回 IDLE。
14. `ZERO_REBASE` 过程中重新按压：确认 Baseline 立即暂停跟随，3 帧确认后进入 `RISING`。

## 17. 修改状态机时的同步检查表

以后修改状态逻辑时，至少完成以下检查：

- [ ] 修改状态枚举或数值后，同步检查固件通信、Python 映射和 CSV 状态含义。
- [ ] 修改采样率或窗口长度后，同步修改回归常数、时间换算和本文档。
- [ ] 修改任何阈值宏后，同步修改本文档参数表和对应状态条件。
- [ ] 修改状态判断顺序后，同步修改状态优先级章节和状态图。
- [ ] 修改消抖帧数后，同步修改毫秒换算。
- [ ] 修改 `SLOW_BACK` 后，同步检查 Signal 清零、Baseline 冻结、重新触发和退出路径。
- [ ] 修改 `ZERO_REBASE` 后，同步检查 30 秒超时、Baseline 跟随保护、Active 位、重新触发和退出路径。
- [ ] 修改 Baseline Tracker 后，同步更新 Baseline 阶段、等待时间和恢复系数。
- [ ] 修改上位机状态名称或颜色后，同步检查状态值映射。
- [ ] 运行固件编译和 Python 语法/UI 冒烟检查。
- [ ] 在 `CHANGE.md` 中记录修改内容和测试状态。

## 18. 文档版本记录

### 2026-08-28

- 创建本文档。
- 记录当前状态实现、状态切换优先级、所有阈值、Fast/Slow K 算法、`SLOW_BACK`、Signal 清零、Baseline 冻结/恢复和上位机显示逻辑。
- 当前结论仍标记为尚未完成真机测试。
- 新增 `ZERO_REBASE=5`、30 秒 `SLOW_BACK` 超时、零点重建 Baseline 跟随、恢复状态 Active 位修正及对应上位机显示说明。
- 明确 `IDLE` 每帧同时清零内部与对外 Signal，修复 `SLOW_BACK → IDLE` 后残余 Raw-Baseline 差值短暂重新显示为小信号的问题。
- 上述 IDLE 残余信号屏蔽已经通过真实传感器复测，释放后伪小信号不再出现，问题确认解决。
- 新增快速连续按压的本轮临时零点补偿：恢复状态重新触发时扣除尚未恢复的材料残余，不移动永久 Baseline；结合上位机自动预压后已经完成重复精度实机验证，8192 counts 正式10次测试相对极差为0.600%。
