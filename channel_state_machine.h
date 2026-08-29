/* 防止通道状态机头文件被重复包含。 */
#ifndef CHANNEL_STATE_MACHINE_H
/* 定义通道状态机头文件包含保护宏。 */
#define CHANNEL_STATE_MACHINE_H

/* 引入标准布尔类型定义。 */
#include <stdbool.h>
/* 引入固定宽度整数类型定义。 */
#include <stdint.h>

/* 引入传感器算法状态枚举定义。 */
#include "sensor_algorithm.h"

/* 定义约 100 ms 快速 Raw 回归窗口的采样点数。 */
#define CHANNEL_STATE_FAST_WINDOW_SAMPLES (16u)
/* 定义约 1 s 慢速 Raw 回归窗口的采样点数。 */
#define CHANNEL_STATE_SLOW_WINDOW_SAMPLES (160u)

/* 保存单个通道状态机的全部运行数据。 */
typedef struct {
	/* 保存快速窗口中的 Raw 历史采样值。 */
	uint16_t fast_raw_history[CHANNEL_STATE_FAST_WINDOW_SAMPLES];
	/* 保存慢速窗口中的 Raw 历史采样值。 */
	uint16_t slow_raw_history[CHANNEL_STATE_SLOW_WINDOW_SAMPLES];
	/* 保存快速窗口当前有效采样点数量。 */
	uint16_t fast_sample_count;
	/* 保存慢速窗口当前有效采样点数量。 */
	uint16_t slow_sample_count;
	/* 保存快速循环缓冲区的下一写入位置。 */
	uint16_t fast_write_index;
	/* 保存慢速循环缓冲区的下一写入位置。 */
	uint16_t slow_write_index;
	/* 保存本次活动开始前冻结的 Baseline。 */
	uint16_t activation_baseline;
	/* 保存本次活动期间观察到的最大压力差值。 */
	uint16_t peak_pressure;
	/* 保存 SLOW_BACK 期间用于检测重新按压的局部 Raw 低点。 */
	uint16_t slow_back_reference_raw;
	/* 保存 SLOW_BACK 接近 Baseline 且 Raw 稳定的连续帧数。 */
	uint16_t slow_back_stable_count;
	/* 保存当前状态已经持续的采样帧数，供状态超时判断使用。 */
	uint32_t state_elapsed_frames;
	/* 保存本轮有效按压已经持续的总帧数，不随普通活动状态切换清零。 */
	uint32_t active_elapsed_frames;
	/* 保存普通状态候选值连续出现的帧数。 */
	uint8_t pending_count;
	/* 保存普通活动状态返回 IDLE 所使用的确认帧数。 */
	uint8_t idle_confirm_count;
	/* 保存 Fast K 和 Slow K 遥测降频计数。 */
	uint8_t telemetry_update_count;
	/* 标记 Fast K 是否已经得到有效计算结果。 */
	bool fast_normalized_k_valid;
	/* 标记 Slow K 是否已经得到有效计算结果。 */
	bool slow_normalized_k_valid;
	/* 保存当前已经提交的通道状态。 */
	sensor_algorithm_state_t current_state;
	/* 保存等待消抖确认的候选状态。 */
	sensor_algorithm_state_t pending_state;
	/* 保存快速窗口内 Raw 值的累加和。 */
	uint64_t fast_sum;
	/* 保存慢速窗口内 Raw 值的累加和。 */
	uint64_t slow_sum;
	/* 保存快速窗口内横坐标乘 Raw 值的加权和。 */
	uint64_t fast_weighted_sum;
	/* 保存慢速窗口内横坐标乘 Raw 值的加权和。 */
	uint64_t slow_weighted_sum;
	/* 保存快速窗口线性回归斜率的分子。 */
	int64_t fast_slope_numerator;
	/* 保存慢速窗口线性回归斜率的分子。 */
	int64_t slow_slope_numerator;
	/* 保存单位为 0.01 %/s 的快速归一化 K。 */
	int32_t fast_normalized_k_x100;
	/* 保存单位为 0.01 %/s 的慢速归一化 K。 */
	int32_t slow_normalized_k_x100;
/* 结束通道状态机运行数据定义。 */
} channel_state_machine_t;

/* 定义状态机处理单帧采样所需的输入数据。 */
typedef struct {
	/* 保存当前通道的 Raw 采样值。 */
	uint16_t raw;
	/* 保存当前通道的 Baseline。 */
	uint16_t baseline;
	/* 保存当前通道的噪声估计值。 */
	uint16_t noise;
	/* 标记全局校准是否已经完成。 */
	bool calibrated;
	/* 标记本帧是否需要抑制活动判断。 */
	bool suppress_activity;
/* 结束状态机单帧输入数据定义。 */
} channel_state_input_t;

/* 初始化指定通道的状态机上下文。 */
void ChannelState_Init(channel_state_machine_t *machine, uint16_t raw, uint16_t baseline);
/* 复位指定通道的状态机上下文。 */
void ChannelState_Reset(channel_state_machine_t *machine, uint16_t raw, uint16_t baseline);
/* 输入一帧通道数据并返回已经提交的通道状态。 */
sensor_algorithm_state_t ChannelState_Update(channel_state_machine_t *machine, const channel_state_input_t *input);
/* 获取指定通道状态机的当前状态。 */
sensor_algorithm_state_t ChannelState_Get(const channel_state_machine_t *machine);
/* 获取单位为 0.01 %/s 的 Fast K。 */
int32_t ChannelState_GetFastNormalizedKX100(const channel_state_machine_t *machine);
/* 获取单位为 0.01 %/s 的 Slow K。 */
int32_t ChannelState_GetSlowNormalizedKX100(const channel_state_machine_t *machine);

/* 结束通道状态机头文件包含保护。 */
#endif
