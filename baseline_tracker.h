/* 防止 Baseline Tracker 头文件被重复包含。 */
#ifndef BASELINE_TRACKER_H
/* 定义 Baseline Tracker 头文件包含保护宏。 */
#define BASELINE_TRACKER_H

/* 引入标准布尔类型定义。 */
#include <stdbool.h>
/* 引入固定宽度整数类型定义。 */
#include <stdint.h>

/* 引入通道状态枚举定义。 */
#include "sensor_algorithm.h"

/* 定义 Baseline Tracker 内部处理阶段。 */
typedef enum {
	/* 普通空闲阶段，Baseline 使用小系数持续跟随 Raw。 */
	BASELINE_TRACK_IDLE = 0u,
	/* 通道活动或慢回弹期间冻结 Baseline。 */
	BASELINE_TRACK_FROZEN = 1u,
	/* 返回 IDLE 后等待 Raw 连续稳定。 */
	BASELINE_TRACK_WAIT_STABLE = 2u,
	/* Raw 稳定后使用恢复系数将 Baseline 拉回 Raw。 */
	BASELINE_TRACK_RECOVER = 3u,
	/* SLOW_BACK 超时后使用受控快速跟随重建零点。 */
	BASELINE_TRACK_ZERO_REBASE = 4u,
/* 结束 Baseline Tracker 阶段定义。 */
} baseline_track_phase_t;

/* 保存单个通道 Baseline Tracker 的运行上下文。 */
typedef struct {
	/* 保存当前 Baseline 处理阶段。 */
	baseline_track_phase_t phase;
	/* 保存等待稳定阶段的连续确认帧数。 */
	uint16_t stable_count;
	/* 标记该通道是否曾经进入过活动状态。 */
	bool active_seen;
/* 结束 Baseline Tracker 运行上下文定义。 */
} baseline_tracker_t;

/* 定义 Baseline Tracker 处理单帧数据所需的输入。 */
typedef struct {
	/* 保存当前 Raw 采样值。 */
	uint16_t raw;
	/* 保存当前通道噪声估计值。 */
	uint16_t noise;
	/* 保存当前 Raw 相对上一帧的变化量。 */
	int32_t raw_delta;
	/* 保存当前通道状态。 */
	sensor_algorithm_state_t channel_state;
	/* 标记全局校准是否完成。 */
	bool calibrated;
	/* 标记本帧是否需要抑制活动处理。 */
	bool suppress_activity;
/* 结束 Baseline Tracker 单帧输入定义。 */
} baseline_tracker_input_t;

/* 复位指定通道的 Baseline Tracker。 */
void BaselineTracker_Reset(baseline_tracker_t *tracker);
/* 输入一帧通道数据并更新对应 Baseline。 */
void BaselineTracker_Update(baseline_tracker_t *tracker, const baseline_tracker_input_t *input, uint32_t *baseline_q16);

/* 结束 Baseline Tracker 头文件包含保护。 */
#endif
