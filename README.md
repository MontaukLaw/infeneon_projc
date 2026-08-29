# INDEX_MIDDLE_RING Sensor Algorithm Monitor

本工程是在 Infineon ModusToolbox 工程基础上整理的多通道触摸/压力传感算法调试项目，包含嵌入式端算法、UART 调试协议、上位机 GUI 和 Python 打包脚本。

## 当前能力

- 多通道传感数据处理：raw、baseline、signal、noise、state。
- 支持 debug/release 两种 UART 输出模式。
- 支持自描述二进制帧协议，接收端可按通道数量自动解析。
- 上位机支持动态通道数、历史曲线、状态颜色显示、Y 轴范围控制、重新校准按钮。
- 可选切向力计算与传输，并在 GUI 左侧显示方向箭头。
- 保留 DFU 重启命令，同时新增 `RECAL` 重新校准命令。
- 提供 PyInstaller 打包脚本，可生成上位机 exe。

## 目录结构

```text
.
|-- sensor_algorithm.c/.h       # 多通道算法、协议打包、重新校准入口
|-- force_vector_cal.c/.h       # 可选切向力计算
|-- main.c                      # 系统初始化、UART 命令接收、主循环
|-- tuner.c                     # 现有调试/DFU 相关 UART 命令路径
|-- PY_SRIPT/algo_monitor/      # 当前上位机 GUI
|-- ALGO_PROTOCOL_README.md     # 协议说明，英文
|-- ALGO_PROTOCOL_README_CN.md  # 协议说明，中文
```

旧版散落在 `PY_SRIPT/` 根目录下的 Python 文件已经不再作为当前 GUI 入口使用，当前入口统一放在 `PY_SRIPT/algo_monitor/`。

## UART 数据协议

当前算法输出不再使用 `ALGO` 字样，统一使用可区分用途的 magic：

```text
magic[4] version[1] type[1] channel_count[1] reserved[1] payload_len[2] payload
```

- 字节序：little-endian。
- `magic`：算法数据帧使用 `DATA`。
- `version`：当前为 `1`。
- `channel_count`：当前帧包含的通道数量，上位机据此自动解析 5 点、8 点或其他数量。
- `payload_len`：payload 字节数。

### 帧类型

| type | 名称 | payload |
| --- | --- | --- |
| `1` | release signal frame | `signal[channel_count]`，每项 `uint16` |
| `2` | debug channel frame | `raw[] + baseline[] + signal[] + noise[] + state[]`，每项 `uint16` |
| `3` | force vector frame | `theta + tangential_force + confidence + normal_force + cop_x + cop_y + diff_x + diff_y + force_x + force_y + p00 + p01 + p10 + p11`，每项 `float32` |
| `4` | finger-pad force vector frame | 与 type `3` 相同；指腹映射为 `p00=ch1`、`p01=ch0`、`p10=ch3`、`p11=ch2` |

release 模式只发送 signal，不发送状态；debug 模式发送更多通道内部数据，便于调参和观察 baseline 行为。

更完整的协议细节见：

- `ALGO_PROTOCOL_README.md`
- `ALGO_PROTOCOL_README_CN.md`

## UART 命令

### 重新校准

上位机点击重新校准按钮后发送 ASCII：

```text
RECAL
```

嵌入式端收到后会调用算法重新校准入口，对全部通道重新建立 baseline/noise。

### DFU

原 DFU 重启命令 `0xABCD` 保留在独立接收路径中。`RECAL` 是 ASCII 命令，不复用 `0xABCD` 的二进制判断逻辑，避免影响后续 DFU。

## 关键宏定义

常用算法开关集中在 `sensor_algorithm.h`：

| 宏 | 作用 |
| --- | --- |
| `SENSOR_ALGO_CHANNEL_COUNT` | 当前算法通道数量 |
| `SENSOR_ALGO_DEBUG_OUTPUT` | `1` 输出 debug 帧，`0` 输出 release signal 帧 |
| `SENSOR_ALGO_FORCE_VECTOR_OUTPUT` | 是否启用切向力计算与 type 3 输出 |
| `SENSOR_ALGO_FRAME_RATE_HZ` | 算法按帧估算时间用的帧率常量 |
| `SENSOR_ALGO_FAST_RELEASE_SNAP_BASELINE` | 是否启用旧的快速释放时 baseline 瞬间贴合逻辑，当前建议关闭 |
| `SENSOR_ALGO_RELEASE_SLOPE_FRAMES` | raw 连续下降多少帧后判定进入松手恢复 |
| `SENSOR_ALGO_POST_ACTIVE_FAST_BASELINE_FRAMES` | 松手后的快速 baseline 跟踪窗口 |
| `SENSOR_ALGO_POST_ACTIVE_BASELINE_DELAY_FRAMES` | 释放后进入快速跟踪前等待的帧数 |
| `SENSOR_ALGO_POST_ACTIVE_BASELINE_ALPHA_Q16` | 快速 baseline 跟踪的一阶滤波强度 |

当前 baseline 策略不是 CPU 延时，而是按帧计数实现：raw 连续下降达到配置帧数，且未滤波的 `raw - baseline` 已进入弱信号门限后，立即执行完整的快速双向跟随窗口；原有的阈值释放延迟路径继续保留。使用未滤波差值可在回弹开始前识别松手，完整恢复窗口则允许 baseline 跟随随后出现的正向回弹。

## 状态与弱触发

算法内部存在多种通道状态，上位机会在状态列中用文字和颜色显示。弱触发相关行为主要发生在信号超过普通 noise 阈值、但未达到更高激活/自动校准条件的区域。长时间卡在弱触发区域时，算法会按超时策略尝试恢复，避免无法回到 idle。

## 切向力输出

切向力计算由 `SENSOR_ALGO_FORCE_VECTOR_OUTPUT` 控制。开启后，算法会根据指定通道 signal 计算：

- `theta`：方向角。
- `tangential_force`：切向力大小。
- `confidence`：可信度。

GUI 左侧可勾选显示切向力箭头：

- force 为 0 时不显示箭头。
- 箭头方向表示 `theta`。
- 箭头长度表示 `tangential_force`。
- 箭头颜色表示 `confidence`，低可信偏黄色，中等偏蓝色，高可信偏绿色。

## 上位机

当前 GUI 位于：

```text
PY_SRIPT/algo_monitor/
```

开发运行入口：

```powershell
python PY_SRIPT/algo_monitor/main.py
```

主要功能：

- 自动扫描串口，并优先匹配 `MiniProg4 USB-UART`。
- 自动识别协议中的 `channel_count`。
- 支持 raw/baseline 与 signal 历史曲线。
- 支持右侧控制区开关曲线、显示切向力、发送重新校准。
- 支持 raw 图 Y 轴最小值/最大值输入，点击确定后校验并生效。
- type 3 切向力帧不计入普通通道帧数统计。

## 打包 exe

在 Windows 下进入当前仓库后运行：

```powershell
PY_SRIPT\algo_monitor\build_exe.bat
```

脚本会调用 `build_exe.ps1`：

- 创建本地打包虚拟环境。
- 安装 PyInstaller、pyserial、pyqtgraph、PyQt5。
- 生成单文件窗口程序。

输出路径：

```text
PY_SRIPT/algo_monitor/dist/algo_monitor.exe
```

打包过程产生的虚拟环境、build 目录、dist 目录和 spec 文件不纳入 git。

## 固件构建

常用构建方式是在 ModusToolbox shell 中执行：

```bash
make build
```

也可以在 PowerShell 中调用本机 ModusToolbox bash：

```powershell
& "C:\Infineon\Tools\ModusToolbox\tools_3.7\modus-shell\bin\bash.exe" -lc "cd /cygdrive/d/work/INFENEON_MAIN_LINE/INDEX_MIDDLE_RING && make build"
```

如需通过命令行覆盖算法宏，可使用 `DEFINES`，例如：

```powershell
& "C:\Infineon\Tools\ModusToolbox\tools_3.7\modus-shell\bin\bash.exe" -lc "cd /cygdrive/d/work/INFENEON_MAIN_LINE/INDEX_MIDDLE_RING && make build DEFINES='CY_APP_ID=1 SENSOR_ALGO_DEBUG_OUTPUT=0'"
```

## 注意事项

- `.cyignore` 已忽略 `PY_SRIPT`，避免 ModusToolbox 扫描 Python 虚拟环境或打包目录中的源码。
- 上位机显示的 FPS 是接收端统计值，嵌入式端当前没有独立输出真实运行 FPS。
- 如果协议字段有变化，需要同步更新 `ALGO_PROTOCOL_README.md`、`ALGO_PROTOCOL_README_CN.md` 和 `PY_SRIPT/algo_monitor/frame_parser.py`。
