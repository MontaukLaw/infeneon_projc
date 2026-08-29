# 多指传感器统一 UART 协议 v8

## 1. 协议概述

设备使用同一套固件，通过 UART 命令选择输出模式：

| 输出模式 | 用途 | 每次采样发送的帧 |
| --- | --- | --- |
| 运行模式（Run） | 客户使用 | 通道信号帧 + 三维力帧 |
| 调试模式（Debug） | 内部开发 | 通道调试帧 + 各受力区详细力向量帧 |
| 力标定模式（Force Calibration） | 法向力、切向力数值标定 | 各受力区标定采样帧 |

设备上电后默认进入运行模式。主机发送“设置输出模式”命令后，可在三种模式之间切换。

三种模式互斥：同一次采样只发送其中一组数据。输出模式仅在当前上电周期内有效，设备重新上电后恢复运行模式。

## 2. 基本约定

### 2.1 通信参数

| 项目 | 约定 |
| --- | --- |
| 波特率 | `1000000` bps |
| 串口格式 | 8 数据位、1 停止位、无校验、无流控 |
| 字节序 | 小端（little-endian） |
| 浮点数 | 小端 IEEE-754 `float32` |
| 同步字 | ASCII `DATA`（`44 41 54 41`） |
| 协议版本 | `8` |

### 2.2 设备类型

| `device` | 设备版本 | 通道数 | 受力区数量 |
| ---: | --- | ---: | ---: |
| `0` | 广播命令 | `0` | 不适用 |
| `1` | 中三指版本 | `8` | `2` |
| `2` | 拇指/尾指版本 | `5` | `1` |

上行帧中的 `device` 必须填写设备自身类型。下行命令中的 `device` 可以填写目标设备类型，也可以填写 `0` 表示广播。

`device` 用于区分硬件版本，不是设备唯一地址。

## 3. 统一帧格式

数据帧、命令帧和确认帧使用相同的 10 字节帧头：

```text
DATA[4] | version[1] | type[1] | device[1] | channel_count[1] | payload_len[2] | payload
```

| 偏移 | 字段 | 类型 | 说明 |
| ---: | --- | --- | --- |
| 0–3 | `magic` | ASCII[4] | 固定为 `DATA` |
| 4 | `version` | `uint8` | 固定为 `8` |
| 5 | `type` | `uint8` | 帧类型或命令类型 |
| 6 | `device` | `uint8` | 设备类型 |
| 7 | `channel_count` | `uint8` | 数据帧为实际通道数；命令帧和确认帧为 `0` |
| 8–9 | `payload_len` | `uint16` | payload 字节数，小端 |
| 10– | `payload` | 字节数组 | 按 `type` 解析 |

接收端首先在字节流中搜索 `DATA`，随后读取剩余帧头，并根据 `payload_len` 读取完整 payload。协议不包含序号和校验和。

### 3.1 帧类型分配

| `type` | 方向 | 名称 |
| ---: | --- | --- |
| `0x01` | 设备 → 主机 | 运行通道信号帧 |
| `0x02` | 设备 → 主机 | 运行三维力帧 |
| `0x10` | 设备 → 主机 | 调试通道数据帧 |
| `0x11` | 设备 → 主机 | 主受力区详细力向量帧 |
| `0x12` | 设备 → 主机 | 第二受力区详细力向量帧 |
| `0x20` | 设备 → 主机 | 力标定采样帧 |
| `0x21` | 设备 → 主机 | 力标定参数帧 |
| `0x22` | 设备 → 主机 | MatrixButtons0 Nsub 状态帧 |
| `0x23` | 设备 → 主机 | MatrixButtons0 CapSense 配置状态帧 |
| `0x24` | 设备 → 主机 | MatrixButtons0 Cref 状态帧 |
| `0x26` | 设备 → 主机 | CH0～CH7 易失性 Nsub 档位状态帧 |
| `0x80` | 主机 → 设备 | 重新校准命令 |
| `0x81` | 设备 → 主机 | 命令确认帧 |
| `0x82` | 主机 → 设备 | 设置输出模式命令 |
| `0x83` | 主机 → 设备 | 读取力标定参数命令 |
| `0x84` | 主机 → 设备 | 临时设置力标定参数命令 |
| `0x85` | 主机 → 设备 | 保存力标定参数命令 |
| `0x86` | 主机 → 设备 | 放弃临时力标定参数命令 |
| `0x87` | 主机 → 设备 | 设置 MatrixButtons0 Nsub 命令 |
| `0x88` | 主机 → 设备 | 读取 MatrixButtons0 Nsub 命令 |
| `0x89` | 主机 → 设备 | 读取 MatrixButtons0 CapSense 配置命令 |
| `0x8A` | 主机 → 设备 | 设置 MatrixButtons0 Cref 命令 |
| `0x8B` | 主机 → 设备 | 读取 MatrixButtons0 Cref 命令 |
| `0x8C` | 主机 → 设备 | 易失性设置 CH0～CH7 Nsub 档位 |
| `0x8D` | 主机 → 设备 | 读取 CH0～CH7 Nsub 档位状态 |

V8 不再发送旧的 `0x25` Equivalent Cs 帧。旧 `0x87/0x88` 只控制 MatrixButtons0，并且属于历史兼容接口；新的上位机只使用 `0x8C/0x8D`，以免进入旧的 Flash 持久化路径。

### 3.2 V8 易失性全通道 Nsub 控制

CH0～CH3 分别对应 Button8、Button7、Button6、Button5，CH4～CH7 共用 MatrixButtons0。`0x8C` 会在扫描空闲点同时修改这五个 Widget，因此八个逻辑通道使用同一 Nsub。

设置命令 `0x8C` 的 payload 为一个小端 `uint16`，只接受 `100`、`200`、`400`、`800`。该设置只保存在 RAM 和运行时扫描寄存器中，不写 Flash，设备重新上电后恢复工程配置或原有持久化配置。

查询命令 `0x8D` 的 payload 长度为 `0`。设备返回 `0x26`：

| 偏移 | 字段 | 类型 | 说明 |
| ---: | --- | --- | --- |
| 0–1 | `requested_nsub` | `uint16` | 最近一次请求值；本次上电尚未设置时为 `0` |
| 2–17 | `actual_nsub[8]` | `uint16[8]` | CH0～CH7 实际回读值 |
| 18 | `pending` | `uint8` | `1` 表示正在等待应用或首帧初始化 |
| 19 | `result` | `uint8` | `0` 成功，`1` 非法档位，`2` 写入失败，`3` 回读失败 |

`0x26` 的 `channel_count=8`，`payload_len=20`。设置完成后固件会基于新 Nsub 重置 CapSense 滤波器和基线，并触发算法在线重校准。

## 4. 运行模式

运行模式只输出客户需要的最终结果。

每次完成传感器采样后，设备按以下顺序发送：

```text
Type 0x01 通道信号帧
Type 0x02 三维力帧
```

### 4.1 Type `0x01`：通道信号帧

帧头：

| 字段 | 值 |
| --- | --- |
| `type` | `0x01` |
| `device` | `1` 或 `2` |
| `channel_count` | `8` 或 `5` |
| `payload_len` | `channel_count × 2` |

payload 是连续的小端 `uint16` 数组：

```text
signal[0], signal[1], ..., signal[channel_count - 1]
```

`signal[i]` 表示第 `i` 个通道经过算法处理后的最终信号值。

### 4.2 Type `0x02`：三维力帧

三维力帧固定保留两个受力区槽位，每个槽位包含法向力、切向力大小和切向力方向。

帧头：

| 字段 | 值 |
| --- | --- |
| `type` | `0x02` |
| `device` | `1` 或 `2` |
| `channel_count` | `8` 或 `5` |
| `payload_len` | `28` |

payload：

| 偏移 | 字段 | 类型 | 说明 |
| ---: | --- | --- | --- |
| 0 | `vector_count` | `uint8` | 有效受力区数量 |
| 1 | `calibration_mask` | `uint8` | bit0：第一受力区已标定；bit1：第二受力区已标定 |
| 2–3 | `reserved` | 2 字节 | 固定为 `0` |
| 4–7 | `force1_normal` | `float32` | 第一受力区法向力 |
| 8–11 | `force1_tangential` | `float32` | 第一受力区切向力大小 |
| 12–15 | `force1_direction` | `float32` | 第一受力区切向力方向，单位为弧度 |
| 16–19 | `force2_normal` | `float32` | 第二受力区法向力 |
| 20–23 | `force2_tangential` | `float32` | 第二受力区切向力大小 |
| 24–27 | `force2_direction` | `float32` | 第二受力区切向力方向，单位为弧度 |

不同设备的槽位含义：

| 设备版本 | `vector_count` | 第一受力区 | 第二受力区 |
| --- | ---: | --- | --- |
| 中三指版本 | `2` | 主受力区/指尖 | 第二受力区/指腹 |
| 拇指/尾指版本 | `1` | 主受力区 | 三个字段固定填 `0.0` |

已标定受力区的法向力和切向力单位为牛顿（N）。主机在使用某一受力区的力值前，应确认 `calibration_mask` 中对应位为 `1`。

运行方向范围为 `[0, 2π)`，`+Fx逻辑=0`，从 `+Fx逻辑` 朝 `+Fy逻辑` 为正。

## 5. 调试模式

调试模式输出当前内部开发所需的完整算法数据。

中三指版本每次采样发送：

```text
Type 0x10  8 通道调试数据
Type 0x11  主受力区详细力向量
Type 0x12  第二受力区详细力向量
```

拇指/尾指版本每次采样发送：

```text
Type 0x10  5 通道调试数据
Type 0x11  主受力区详细力向量
```

拇指/尾指版本没有第二受力区，因此不发送 Type `0x12`。

### 5.1 Type `0x10`：通道调试帧

帧头：

| 字段 | 值 |
| --- | --- |
| `type` | `0x10` |
| `device` | `1` 或 `2` |
| `channel_count` | `8` 或 `5` |
| `payload_len` | `channel_count × 18`；8 通道时为 `144` |

设 `N = channel_count`，payload 按以下数组顺序组成：

```text
raw[0..N-1]
baseline[0..N-1]
signal[0..N-1]
fast_k_percent_x100[0..N-1]
slow_k_percent_x100[0..N-1]
noise[0..N-1]
state[0..N-1]
```

| 数组 | 说明 |
| --- | --- |
| `raw[]` | 原始传感器计数值 |
| `baseline[]` | 当前基线值 |
| `signal[]` | 处理后的信号值 |
| `fast_k_percent_x100[]` | 小端 `int32`，快速归一化斜率 `%/s × 100` |
| `slow_k_percent_x100[]` | 小端 `int32`，慢速归一化斜率 `%/s × 100` |
| `noise[]` | 噪声估计值 |
| `state[]` | 通道状态 |

`state` 的取值：

| 值 | 状态 | 含义 |
| ---: | --- | --- |
| `0` | `IDLE` | 空闲 |
| `1` | `ACTIVE_RISING` | 压力正在上升 |
| `2` | `ACTIVE_HOLD` | 有效按压保持 |
| `3` | `ACTIVE_FALLING` | 压力正在下降但尚未确认松手 |
| `4` | `SLOW_BACK` | 已确认松手，Signal 强制为零并等待材料回弹 |
| `5` | `ZERO_REBASE` | SLOW_BACK 超时后受控重建零点 |
| `6` | `ACTIVE_FLOATING` | 稳定按压期间锁定 Signal，抑制材料蠕变 |

V8 已从 Debug 帧删除 `raw_k_q16` 和 `signal_k_q16`；上位机也不再计算或显示 `Norm K`。这三个数据和 Equivalent Cs 当前均不参与本轮 Nsub 量程实验。

### 5.2 Type `0x11` 和 `0x12`：详细力向量帧

Type `0x11` 和 Type `0x12` 的 payload 格式相同：

| 字段 | 值 |
| --- | --- |
| `channel_count` | `8` 或 `5` |
| `payload_len` | `56` |
| payload | 14 个小端 `float32` |

payload 字段顺序：

| 顺序 | 字段 | 说明 |
| ---: | --- | --- |
| 1 | `theta` | 切向力方向角，单位为弧度 |
| 2 | `tangential_force` | 标定前的切向力算法量 |
| 3 | `confidence` | 方向和力向量可信度 |
| 4 | `normal_force` | 标定前的法向力算法量 |
| 5–6 | `cop_x`、`cop_y` | 归一化压心坐标 |
| 7–8 | `diff_x`、`diff_y` | 左右、上下压力差 |
| 9–10 | `force_x`、`force_y` | 按切向分段表等比例缩放后的切向分量，单位与切向标定表一致 |
| 11–14 | `p00`、`p01`、`p10`、`p11` | 2 × 2 区域输入值 |

对应的受力区和输入通道：

| 设备版本 | `type` | 受力区 | `p00` | `p01` | `p10` | `p11` |
| --- | ---: | --- | --- | --- | --- | --- |
| 中三指版本 | `0x11` | 主受力区/指尖 | CH6 | CH7 | CH4 | CH5 |
| 中三指版本 | `0x12` | 第二受力区/指腹 | CH1 | CH0 | CH3 | CH2 |
| 拇指/尾指版本 | `0x11` | 主受力区 | CH0 | CH3 | CH1 | CH4 |

## 6. 力数值标定

### 6.1 标定原则

方向标定采用上位机统一逻辑 XY 坐标：`+Fx逻辑=0°`，从 `+Fx逻辑` 朝 `+Fy逻辑` 为正。KWR75 原始 `Fx/Fy` 必须先转换到该逻辑坐标，再通过 `atan2(Fy逻辑,Fx逻辑)` 得到方向真值。手指固件的方向表直接映射到逻辑方向，不得重复应用 KWR75 的 XY 变换矩阵。

法向力、切向力和方向各自保存一张独立的分段线性标定表：

```text
normal_N     = piecewise_linear(normal_raw, normal_raw_points[], normal_force_points[])
tangential_N = piecewise_linear(tangential_raw, tangential_raw_points[], tangential_force_points[])
direction_deg = wrap360(piecewise_linear(direction_raw_deg, direction_raw_points[], direction_points[]))
```

其中：

- `normal_raw` 和 `tangential_raw` 是力算法输出的标定前数值。
- `normal_N` 和 `tangential_N` 是标定后的牛顿值。
- 三张表分别下发，更新其中一张不会覆盖另外两张。
- 设备运行帧输出的方向已经处于统一逻辑坐标，上位机不得再次叠加方向 sign/offset。
- 上位机负责采集标准载荷并生成节点表；设备负责插值、应用和保存参数。

### 6.2 受力区与力类型编号

| `region` | 物理受力区 |
| ---: | --- |
| `0` | 主受力区/指尖 |
| `1` | 第二受力区/指腹 |

| `force_type` | 标定表 |
| ---: | --- |
| `0` | 法向力分段标定表 |
| `1` | 切向力分段标定表 |
| `2` | 切向力方向标定表 |

`region` 在所有帧中始终表示物理受力区；`force_type` 只在参数读写帧中选择法向表或切向表。

### 6.3 Type `0x20`：力标定采样帧

设备处于力标定模式时，每次采样为每个有效受力区发送一帧 Type `0x20`。

发送顺序：

```text
中三指 IMR：region 0 → region 1
```

帧头：

| 字段 | 值 |
| --- | --- |
| `type` | `0x20` |
| `device` | `1` 或 `2` |
| `channel_count` | `8` 或 `5` |
| `payload_len` | `24` |

payload：

| 偏移 | 字段 | 类型 | 说明 |
| ---: | --- | --- | --- |
| 0 | `region` | `uint8` | 受力区编号 |
| 1 | `flags` | `uint8` | bit0：参数有效；bit1：参数尚未保存 |
| 2–3 | `reserved` | 2 字节 | 固定为 `0` |
| 4–7 | `normal_raw` | `float32` | 标定前法向力算法量 |
| 8–11 | `tangential_raw` | `float32` | 标定前切向力算法量 |
| 12–15 | `direction` | `float32` | 标定前切向力方向，单位为弧度；上位机换算为度后生成方向表 |
| 16–19 | `normal_calibrated` | `float32` | 按当前参数换算后的法向力，单位为 N |
| 20–23 | `tangential_calibrated` | `float32` | 按当前参数换算后的切向力，单位为 N |

该帧同时提供标定前和标定后的数值，因此临时写入参数后，可以在保存前直接检查换算效果。

### 6.4 力标定参数结构

Type `0x83` 每次读取一张表，Type `0x84` 每次只写入一张表。设当前表节点数为 `K`，payload 长度为 `8 + K × 8` 字节：

| 偏移 | 字段 | 类型 | 说明 |
| ---: | --- | --- | --- |
| 0 | `region` | `uint8` | 物理受力区：`0` 指尖，`1` 指腹 |
| 1 | `force_type` | `uint8` | `0` 法向表，`1` 切向表，`2` 方向表 |
| 2 | `model` | `uint8` | 固定为 `2`，表示分段线性标定 |
| 3 | `point_count` | `uint8` | 当前表节点数 `K`，范围 `2～13` |
| 4 | `flags/reserved` | `uint8` | Type `0x21` 为 flags；Type `0x84` 固定为 `0` |
| 5–7 | `reserved` | 3 字节 | 固定为 `0` |
| `8 + 8i`～`11 + 8i` | `raw_points[i]` | `float32` | 当前表第 `i` 个原始量节点 |
| `12 + 8i`～`15 + 8i` | `calibrated_points[i]` | `float32` | 法向/切向为标准力节点（N）；方向为展开后的校正角节点（deg） |

参数帧中的 `flags`：

| 位 | 名称 | 含义 |
| ---: | --- | --- |
| bit0 | `valid` | 当前 `(region, force_type)` 标定表有效 |
| bit1 | `dirty` | 当前 `(region, force_type)` 标定表尚未保存到非易失存储 |

设备没有有效保存参数时，法向和切向表使用 `(0,0)`、`(1,1)` 单位映射，方向表使用 `(0°,0°)`、`(360°,360°)` 单位映射，同时保持 `valid = 0`。

IMR 非易失标定记录已升级为 `FCV6`：region 0 使用 `0x0001FB00`，region 1 使用 `0x0001FC00`，各占一个 256 字节 Flash row；`0x0001FD00` 保留给 DFU 启动元数据。旧版 `FCV3～FCV5` 参数不会自动迁移；两个 region 均应分别写入 force_type 0、1、2 后执行 Type `0x85` 保存。

法向/切向表的 raw 节点必须非负且严格递增，输出节点必须非负且单调不减。方向表固定使用两个 raw 节点 `0°、360°`；输出节点为 `offset`、`offset + sign × 360°`，其中 `sign` 只能为 `+1` 或 `-1`。设备插值后环绕到 `[0°,360°)`，再转换为运行帧要求的弧度。

Type `0x21` 的 flags 按当前 `(region, force_type)` 独立返回；运行帧中的总体标定有效位只有在法向、切向和方向三张表都有效时才为 `1`。

### 6.5 推荐标定流程

```text
1. 传感器完全卸载，发送 Type 0x80 重新校准
2. 发送 Type 0x82，mode = 2，进入力标定模式
3. 对目标受力区施加多组已知法向载荷，记录 normal_raw
4. 在稳定法向预载下施加多组已知切向载荷，记录 tangential_raw
5. 上位机根据联合切向标定数据拟合切向幅值表和方向 sign/offset，生成三张节点表
6. 对 region 0 和 region 1 的 force_type 0、1、2 分别执行 Type 0x84 写入，并立即用 Type 0x83/0x21 读回核对
7. 观察 Type 0x20 中的 calibrated 数值，验证误差
8. 验证通过后发送 Type 0x85，保存全部当前参数
9. 发送 Type 0x83 读回参数，确认 valid = 1、dirty = 0
10. 发送 Type 0x82，mode = 0，恢复运行模式
```

法向力和切向力应分别使用多个标定点。切向力标定时保持法向预载稳定，`direction` 只用于确认加载方向，不参与本协议定义的数值拟合。

## 7. 控制命令

控制命令同样使用 10 字节公共帧头。命令帧的 `channel_count` 固定为 `0`。

主机一次只发送一条命令。写入或动作命令以 Type `0x81` 作为完成确认；读取命令以对应的数据响应帧作为完成确认。

如果命令中的 `device` 不是 `0`，也不是设备自身类型，设备忽略该命令。

### 7.1 Type `0x82`：设置输出模式

帧头和 payload：

| 字段 | 值 |
| --- | --- |
| `type` | `0x82` |
| `channel_count` | `0` |
| `payload_len` | `1` |
| `payload[0]` | `0`：运行模式；`1`：调试模式；`2`：力标定模式 |

模式切换过程：

```text
设备完成当前采样帧组
        ↓
设备发送 Type 0x81 成功确认
        ↓
下一次采样开始使用新模式
```

这样可以保证主机不会收到由两种模式拼成的不完整帧组。

如果目标模式与当前模式相同，设备返回成功，输出模式保持不变。

### 7.2 Type `0x80`：重新校准

| 字段 | 值 |
| --- | --- |
| `type` | `0x80` |
| `channel_count` | `0` |
| `payload_len` | `0` |

设备收到命令后重新校准全部通道，并返回 Type `0x81` 确认帧。重新校准不改变当前输出模式。

### 7.3 Type `0x83`：读取力标定参数

| 字段 | 值 |
| --- | --- |
| `type` | `0x83` |
| `channel_count` | `0` |
| `payload_len` | `2` |
| `payload[0]` | 要读取的物理 `region`：`0` 指尖，`1` 指腹 |
| `payload[1]` | `force_type`：`0` 法向，`1` 切向，`2` 方向 |

设备成功处理后返回所请求 `(region, force_type)` 的 Type `0x21` 参数帧，payload 为第 6.4 节定义的 `8 + K × 8` 字节结构。

参数区无效时，设备改为返回非零结果的 Type `0x81` 确认帧。

### 7.4 Type `0x84`：临时设置力标定参数

| 字段 | 值 |
| --- | --- |
| `type` | `0x84` |
| `channel_count` | `0` |
| `payload_len` | `8 + point_count × 8` |
| payload | 第 6.4 节定义的参数结构 |

设备将参数写入 RAM，校验通过后立即用于力值换算，并返回 Type `0x81` 确认帧。此时参数的 `dirty` 状态为 `1`。

该命令不写非易失存储。设备重新上电后，未保存的参数会丢失。

### 7.5 Type `0x85`：保存力标定参数

| 字段 | 值 |
| --- | --- |
| `type` | `0x85` |
| `channel_count` | `0` |
| `payload_len` | `0` |

设备将所有当前有效的力标定参数作为一个整体写入非易失存储。保存成功后返回 Type `0x81` 成功确认，并将所有参数的 `dirty` 状态清零。

保存后的参数在后续上电时自动加载，并用于运行模式的 Type `0x02` 三维力输出。

### 7.6 Type `0x86`：放弃临时力标定参数

| 字段 | 值 |
| --- | --- |
| `type` | `0x86` |
| `channel_count` | `0` |
| `payload_len` | `0` |

设备放弃全部尚未保存的修改，重新加载非易失存储中的力标定参数，并返回 Type `0x81` 确认帧。

### 7.7 Type `0x21`：力标定参数帧

| 字段 | 值 |
| --- | --- |
| `type` | `0x21` |
| `device` | 设备自身类型 |
| `channel_count` | `0` |
| `payload_len` | `8 + point_count × 8` |
| payload | 第 6.4 节定义的参数结构 |

### 7.8 Type `0x81`：命令确认帧

| 字段 | 值 |
| --- | --- |
| `type` | `0x81` |
| `device` | 设备自身类型 |
| `channel_count` | `0` |
| `payload_len` | `1` |

`payload[0]` 为执行结果：

| `result` | 含义 |
| ---: | --- |
| `0` | 成功 |
| `1` | payload 格式或取值错误 |
| `2` | 不支持的命令 |
| `3` | 不支持的受力区或标定模型 |
| `4` | 非易失存储读写失败 |

确认帧对应主机最近发送并被设备接受的命令。

### 7.9 Type `0x87`：设置 MatrixButtons0 Nsub

| 字段 | 值 |
| --- | --- |
| `type` | `0x87` |
| `channel_count` | `0` |
| `payload_len` | `2` |
| `payload[0..1]` | `uint16` 小端 Nsub，合法范围 `1..16383` |

设备只将合法值保存为待处理参数，并返回 Type `0x81`。当前 CapSense 扫描结束后，主循环在下一轮扫描开始前调用 `Cy_CapSense_SetParam()`，随后调用 `Cy_CapSense_GetParam()` 回读，并同步 MatrixButtons0 四个扫描 slot 的 Nsub 字段。非法值返回结果 `1`，不修改当前参数。

### 7.10 Type `0x88` / `0x22`：读取 MatrixButtons0 Nsub

读取命令 Type `0x88` 的 payload 长度为 `0`。设备返回 Type `0x22`，payload 长度为 `12`：

| 偏移 | 类型 | 含义 |
| ---: | --- | --- |
| 0 | `uint16` | `requested_nsub`，最近一次请求值 |
| 2 | `uint16` | `actual_nsub`，`Cy_CapSense_GetParam()` 最近回读值 |
| 4 | `uint32` | `set_status`，`Cy_CapSense_SetParam()` 状态 |
| 8 | `uint32` | `get_status`，`Cy_CapSense_GetParam()` 状态 |

全部多字节字段均为小端。`set_status = 0` 且 `get_status = 0` 表示设置和回读成功。

### 7.11 Type `0x89` / `0x23`：读取 MatrixButtons0 CapSense 配置

Type `0x89` 的 payload 长度为 `0`。设备返回 Type `0x23`，payload 长度为 `54`：

| 偏移 | 类型 | 含义 |
| ---: | --- | --- |
| 0 | `uint16` | Measurement Nsub，`GetParam()` RAM 回读 |
| 2 | `uint16` | 当前 sensor-frame 中将装载到 MSCLP 的 Nsub |
| 4 | `uint16` | Init Nsub，`ptrInternalContext->numFineInitCycles` |
| 6 | `uint8` | Cref，`GetParam()` RAM 回读 |
| 7 | `uint8` | 当前 sensor-frame 中将装载到 MSCLP 的 Cref |
| 8 | `uint8[4]` | 四个 sensor 的 Ccomp RAM 回读 |
| 12 | `uint8[4]` | 四个 sensor-frame 中将装载到 MSCLP 的 Ccomp |
| 16 | `uint16` | Sense/Tx clock divider RAM 回读 |
| 18 | `uint16` | 当前 sensor-frame 中将装载到 MSCLP 的 divider |
| 20 | `uint16` | MaxCount |
| 22 | `uint16` | MatrixButtons0 sensor 0 对应全局 CH4 RAW |
| 24 | `uint16` | CH4 baseline |
| 26 | `uint16` | CH4 signal |
| 28 | `uint8` | SmartSense enabled |
| 29 | `uint8` | CSX auto calibration enabled |
| 30 | `uint8` | CapSense busy 状态 |
| 31 | `uint8` | 保留，固定 `0` |
| 32 | `uint32` | 最近一轮完整 CapSense scan time，单位 us |
| 36 | `uint32` | 根据 scan time 计算的 FPS × 1000 |
| 40 | `uint32` | 所有 `GetParam()` 状态的按位或结果 |
| 44 | `uint32` | 最近一次 CapSense 配置 Flash 写入状态，`0` 为成功 |
| 48 | `uint8` | 当前参数是否已从/已写入有效持久化记录 |
| 49 | `uint32` | 最近一次按上电流程执行全部 filter/baseline 初始化的状态 |
| 53 | `uint8` | 是否等待新参数首轮扫描完成后更新 baseline |

RAM/frame 两组数值用于确认 SetParam 回读值是否已经同步到下一轮扫描使用的 sensor frame。参数更新后固件会清除 repeat-scan 和 WD-scan 状态，强制下一轮 `ScanAllSlots()` 重新装载 sensor frame。

### 7.12 Type `0x8A`：设置 MatrixButtons0 Cref

| 字段 | 值 |
| --- | --- |
| `type` | `0x8A` |
| `channel_count` | `0` |
| `payload_len` | `1` |
| `payload[0]` | Cref，合法范围 `1..255` |

命令仅保存 pending 值。设备在 CapSense `NOT_BUSY` 且下一轮扫描启动前执行 `Cy_CapSense_SetParam()`、`Cy_CapSense_GetParam()`，并只同步 MatrixButtons0 四个 slot 的 `SEL_RE` 字段，不调用 `Cy_CapSense_Enable()`。

### 7.13 Type `0x8B` / `0x24`：读取 MatrixButtons0 Cref

Type `0x8B` 的 payload 长度为 `0`。Type `0x24` 的 payload 长度为 `10`：

| 偏移 | 类型 | 含义 |
| ---: | --- | --- |
| 0 | `uint8` | `requested_cref` |
| 1 | `uint8` | `actual_cref` |
| 2 | `uint32` | `set_status` |
| 6 | `uint32` | `get_status` |

### 7.14 Type `0x25`：已停用

Equivalent Cs 绝对电容帧从 V8 起停止发送。帧号 `0x25` 保留，不得复用；如后续重新启用，应再次升级协议版本。

## 8. 命令示例

以下示例均以中三指版本 `device = 1` 为目标。

### 8.1 切换到运行模式

```text
44 41 54 41  08 82 01 00  01 00  00
 D  A  T  A  ver type dev  N   len   mode
```

### 8.2 切换到调试模式

```text
44 41 54 41  08 82 01 00  01 00  01
 D  A  T  A  ver type dev  N   len   mode
```

### 8.3 进入力标定模式

```text
44 41 54 41  08 82 01 00  01 00  02
 D  A  T  A  ver type dev  N   len   mode
```

### 8.4 读取第一受力区方向标定参数

```text
44 41 54 41  08 83 01 00  02 00  00 02
 D  A  T  A  ver type dev  N   len   region force_type
```

### 8.5 重新校准

```text
44 41 54 41  08 80 01 00  00 00
 D  A  T  A  ver type dev  N   len
```

### 8.6 成功确认

```text
44 41 54 41  08 81 01 00  01 00  00
 D  A  T  A  ver type dev  N   len   result
```

## 9. 完整工作流程

```text
设备上电
  ↓
默认进入运行模式
  ↓
每次采样发送 Type 0x01 + Type 0x02
  ↓
主机是否要求调试？
  ├─ 普通运行：继续发送 Type 0x01 + Type 0x02
  ├─ 内部调试：发送 Type 0x82，mode = 1
  │              ↓
  │            后续采样发送 Type 0x10 + Type 0x11 [+ Type 0x12]
  └─ 力值标定：发送 Type 0x82，mode = 2
                 ↓
               后续采样发送 Type 0x20
                 ↓
               临时写入、验证并保存标定参数
                 ↓
               发送 Type 0x82，mode = 0，恢复运行模式
```

## 附录 A：帧长度

所有帧的总长度均为 `10 + payload_len`。

| 帧 | 中三指版本 | 拇指/尾指版本 |
| --- | ---: | ---: |
| Type `0x01` | `26` 字节 | `20` 字节 |
| Type `0x02` | `38` 字节 | `38` 字节 |
| Type `0x10` | `154` 字节 | `100` 字节 |
| Type `0x11` | `66` 字节 | `66` 字节 |
| Type `0x12` | `66` 字节 | 不发送 |
| Type `0x20` | `34` 字节/受力区 | `34` 字节/受力区 |
| Type `0x21` | `30` 字节 | `30` 字节 |
| 一组运行模式数据 | `64` 字节 | `58` 字节 |
| 一组调试模式数据 | `286` 字节 | `166` 字节 |
| 一组力标定模式数据 | `68` 字节 | `34` 字节 |

| 命令 | 总长度 |
| --- | ---: |
| Type `0x80` 重新校准 | `10` 字节 |
| Type `0x82` 设置模式 | `11` 字节 |
| Type `0x83` 读取标定参数 | `11` 字节 |
| Type `0x84` 临时设置标定参数 | `30` 字节 |
| Type `0x85` 保存标定参数 | `10` 字节 |
| Type `0x86` 放弃临时参数 | `10` 字节 |
| Type `0x87` 设置 MatrixButtons0 Nsub | `12` 字节 |
| Type `0x88` 读取 MatrixButtons0 Nsub | `10` 字节 |
| Type `0x22` MatrixButtons0 Nsub 状态 | `22` 字节 |
| Type `0x89` 读取 MatrixButtons0 配置 | `10` 字节 |
| Type `0x23` MatrixButtons0 配置状态 | `64` 字节 |
| Type `0x8A` 设置 MatrixButtons0 Cref | `11` 字节 |
| Type `0x8B` 读取 MatrixButtons0 Cref | `10` 字节 |
| Type `0x24` MatrixButtons0 Cref 状态 | `20` 字节 |
| Type `0x8C` 易失性设置全通道 Nsub | `12` 字节 |
| Type `0x8D` 读取全通道 Nsub | `10` 字节 |
| Type `0x26` 全通道 Nsub 状态 | `30` 字节 |
| Type `0x81` 确认帧 | `11` 字节 |

## 附录 B：与现有 v2 实现的对应关系

| 现有 v2 | 统一 v3 | 说明 |
| --- | --- | --- |
| 帧头偏移 6 为 `channel_count` | 帧头偏移 6 为 `device` | 新增设备类型 |
| 帧头偏移 7 为 `reserved` | 帧头偏移 7 为 `channel_count` | 使用原保留字节 |
| Type `1` Signal | Type `0x01` | payload 不变 |
| Type `2` Debug | Type `0x10` | payload 不变 |
| Type `3` 主受力区力向量 | Type `0x11` | payload 不变 |
| Type `4` 第二受力区力向量 | Type `0x12` | payload 不变 |
| 无精简三维力帧 | Type `0x02` | 从现有力向量结果组合生成 |
| 编译期开关选择输出 | Type `0x82` 运行时切换 | 一套固件支持两种模式 |
| ASCII `RECAL`，无确认 | Type `0x80` + Type `0x81` | v3 使用统一命令帧 |

v2 和 v3 中的 Type `0x02` 含义不同。接收端必须先检查 `version`，再解释帧头和 `type`。
