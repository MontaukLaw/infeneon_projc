/* 引入 Baseline Tracker 的数据类型和公共接口。 */
#include "baseline_tracker.h"

/* 定义 Q16 固定点格式中的 1.0。 */
#define BASELINE_Q16_ONE (65536u)
/* 定义普通 IDLE 阶段的 Baseline 跟随系数。 */
#define BASELINE_IDLE_ALPHA_Q16 (327u)
/* 定义返回 IDLE 后的 Baseline 恢复系数。 */
#define BASELINE_RECOVERY_ALPHA_Q16 (1311u)
/* 定义 ZERO_REBASE 零点重建使用的快速跟随系数。 */
#define BASELINE_ZERO_REBASE_ALPHA_Q16 (1311u)
/* 定义普通恢复开始前需要连续稳定的帧数。 */
#define BASELINE_STABLE_FRAMES (80u)
/* 定义 Baseline 提前冻结使用的最小压力阈值。 */
#define BASELINE_PRESSURE_ON_MIN (20u)

/* 将 Q16 无符号数四舍五入并转换为 16 位整数。 */
static uint16_t q16_to_u16(uint32_t value_q16) {
	/* 先加入半个 Q16 单位再右移，实现四舍五入。 */
	uint32_t value = (value_q16 + (BASELINE_Q16_ONE / 2u)) >> 16u;
	/* 对超过 16 位范围的结果执行饱和处理。 */
	return (value > 0xFFFFu) ? 0xFFFFu : (uint16_t)value;
/* 结束 Q16 到 16 位整数转换函数。 */
}

/* 使用指定 Q16 系数执行一次 IIR 跟随。 */
static uint32_t apply_iir_q16(uint32_t current_q16, uint32_t target_q16, uint32_t alpha_q16) {
	/* 计算目标值相对当前值的有符号差值。 */
	int64_t delta = (int64_t)target_q16 - current_q16;
	/* 按 Q16 系数计算下一帧结果。 */
	int64_t next = (int64_t)current_q16 + ((delta * alpha_q16) / BASELINE_Q16_ONE);

	/* 结果低于无符号范围时钳制为零。 */
	if (next < 0) {
		/* 返回无符号最小值。 */
		return 0u;
	/* 结束下限饱和判断。 */
	}
	/* 结果超过 Q16 存储范围时钳制为最大值。 */
	if (next > UINT32_MAX) {
		/* 返回无符号 32 位最大值。 */
		return UINT32_MAX;
	/* 结束上限饱和判断。 */
	}
	/* 返回有效范围内的 Q16 结果。 */
	return (uint32_t)next;
/* 结束 Q16 IIR 跟随函数。 */
}

/* 计算有符号 32 位整数的无符号绝对值。 */
static uint32_t absolute_i32(int32_t value) {
	/* 根据符号选择原值或相反数。 */
	return (uint32_t)((value >= 0) ? value : -value);
/* 结束整数绝对值计算函数。 */
}

/* 复位单个通道的 Baseline Tracker。 */
void BaselineTracker_Reset(baseline_tracker_t *tracker) {
	/* 将处理阶段恢复为普通空闲跟随。 */
	tracker->phase = BASELINE_TRACK_IDLE;
	/* 清零等待稳定使用的连续计数。 */
	tracker->stable_count = 0u;
	/* 清除曾经发生过活动的标记。 */
	tracker->active_seen = false;
/* 结束 Baseline Tracker 复位函数。 */
}

/* 根据当前通道状态、Raw 和噪声更新 Baseline。 */
void BaselineTracker_Update(baseline_tracker_t *tracker, const baseline_tracker_input_t *input, uint32_t *baseline_q16) {
	/* 将当前 Raw 转换为 Q16 目标值。 */
	uint32_t raw_q16 = (uint32_t)input->raw << 16u;
	/* 读取当前 Baseline 的整数值。 */
	uint16_t baseline = q16_to_u16(*baseline_q16);
	/* 计算 Raw 高于 Baseline 的非负压力差值。 */
	uint16_t pressure = (input->raw > baseline) ? (uint16_t)(input->raw - baseline) : 0u;
	/* 使用噪声四倍计算 Baseline 提前冻结阈值。 */
	uint16_t pressure_on = (uint16_t)(input->noise * 4u);
	/* 使用噪声和固定下限中的较大值定义单帧稳定范围。 */
	uint16_t stable_slope = (input->noise > 2u) ? input->noise : 2u;
	/* 使用噪声和固定下限中的较大值定义恢复完成误差。 */
	uint16_t recovered_error = (input->noise > 1u) ? input->noise : 1u;

	/* 噪声计算结果过小时使用固定最小压力阈值。 */
	if (pressure_on < BASELINE_PRESSURE_ON_MIN) {
		/* 将提前冻结阈值提高到固定下限。 */
		pressure_on = BASELINE_PRESSURE_ON_MIN;
	/* 结束提前冻结阈值下限处理。 */
	}

	/* 未校准或正在抑制活动时只复位内部阶段，不修改 Baseline。 */
	if (!input->calibrated || input->suppress_activity) {
		/* 复位当前通道的 Baseline Tracker。 */
		BaselineTracker_Reset(tracker);
		/* 提前结束本帧 Baseline 处理。 */
		return;
	/* 结束未校准和活动抑制处理分支。 */
	}

	/* ZERO_REBASE 期间允许 Baseline 向已经稳定的 Raw 快速靠近。 */
	if (input->channel_state == SENSOR_ALGO_STATE_ZERO_REBASE) {
		/* 将 Baseline Tracker 阶段切换为零点重建。 */
		tracker->phase = BASELINE_TRACK_ZERO_REBASE;
		/* 清除普通恢复流程不再使用的稳定计数。 */
		tracker->stable_count = 0u;
		/* 保留曾经发生过活动的标记。 */
		tracker->active_seen = true;
		/* Raw 出现明显正向变化时暂停 Baseline 跟随，避免吸收新的按压。 */
		if (input->raw_delta > (int32_t)stable_slope) {
			/* 本帧保持当前 Baseline 不变。 */
			return;
		/* 结束 ZERO_REBASE 正向变化保护分支。 */
		}
		/* 使用受控快速系数将 Baseline 向当前 Raw 靠近。 */
		*baseline_q16 = apply_iir_q16(*baseline_q16, raw_q16, BASELINE_ZERO_REBASE_ALPHA_Q16);
		/* ZERO_REBASE 使用专用逻辑，不再执行普通冻结和恢复流程。 */
		return;
	/* 结束 ZERO_REBASE Baseline 处理分支。 */
	}

	/* ZERO_REBASE 完成并返回 IDLE 后恢复普通空闲跟踪阶段。 */
	if (tracker->phase == BASELINE_TRACK_ZERO_REBASE) {
		/* 将 Baseline Tracker 阶段恢复为 IDLE。 */
		tracker->phase = BASELINE_TRACK_IDLE;
		/* 清除零点重建遗留的稳定计数。 */
		tracker->stable_count = 0u;
		/* 零点重建已经完成，不再保留活动标记。 */
		tracker->active_seen = false;
	/* 结束 ZERO_REBASE 返回 IDLE 后的阶段复位。 */
	}

	/* 状态防抖尚未切入激活时，只要 Raw 明显离开 Baseline 也立即冻结。 */
	if ((input->channel_state != SENSOR_ALGO_STATE_IDLE) || (pressure > pressure_on)) {
		/* 将 Baseline Tracker 切换为冻结阶段。 */
		tracker->phase = BASELINE_TRACK_FROZEN;
		/* 清零后续稳定等待计数。 */
		tracker->stable_count = 0u;
		/* 标记当前通道已经发生过活动。 */
		tracker->active_seen = true;
		/* 活动期间保持 Baseline 不变。 */
		return;
	/* 结束活动和提前冻结判断。 */
	}

	/* 已发生过活动且刚回到 IDLE 时进入 Raw 稳定等待阶段。 */
	if (tracker->active_seen && (tracker->phase == BASELINE_TRACK_FROZEN)) {
		/* 将处理阶段切换为等待稳定。 */
		tracker->phase = BASELINE_TRACK_WAIT_STABLE;
		/* 从零开始累计连续稳定帧数。 */
		tracker->stable_count = 0u;
	/* 结束活动后等待稳定阶段切换。 */
	}

	/* 等待稳定阶段只检查 RawDelta，不更新 Baseline。 */
	if (tracker->phase == BASELINE_TRACK_WAIT_STABLE) {
		/* Raw 单帧变化量位于噪声允许范围时累计稳定帧数。 */
		if (absolute_i32(input->raw_delta) <= stable_slope) {
			/* 稳定帧数尚未达到目标时继续累加。 */
			if (tracker->stable_count < BASELINE_STABLE_FRAMES) {
				/* 将连续稳定帧数增加一帧。 */
				tracker->stable_count++;
			/* 结束等待稳定计数递增分支。 */
			}
		/* Raw 变化超出范围时重新开始稳定等待。 */
		} else {
			/* 清零此前累计的连续稳定帧数。 */
			tracker->stable_count = 0u;
		/* 结束 Raw 稳定性判断。 */
		}
		/* 连续稳定帧数达到要求时进入 Baseline 恢复阶段。 */
		if (tracker->stable_count >= BASELINE_STABLE_FRAMES) {
			/* 将处理阶段切换为普通恢复。 */
			tracker->phase = BASELINE_TRACK_RECOVER;
			/* 清除等待阶段使用完毕的稳定计数。 */
			tracker->stable_count = 0u;
		/* 结束普通恢复阶段切换判断。 */
		}
		/* 等待阶段不继续执行后续 Baseline 跟随。 */
		return;
	/* 结束等待 Raw 稳定处理分支。 */
	}

	/* 普通恢复阶段使用较大系数将 Baseline 拉向 Raw。 */
	if (tracker->phase == BASELINE_TRACK_RECOVER) {
		/* 计算当前 Raw 与 Baseline 的绝对误差。 */
		uint16_t error = (input->raw > baseline) ? (uint16_t)(input->raw - baseline) : (uint16_t)(baseline - input->raw);
		/* 使用恢复系数更新本帧 Baseline。 */
		*baseline_q16 = apply_iir_q16(*baseline_q16, raw_q16, BASELINE_RECOVERY_ALPHA_Q16);
		/* 误差已经进入噪声范围时结束恢复。 */
		if (error <= recovered_error) {
			/* 将处理阶段恢复为普通 IDLE 跟随。 */
			tracker->phase = BASELINE_TRACK_IDLE;
			/* 清除活动历史标记。 */
			tracker->active_seen = false;
		/* 结束普通 Baseline 恢复完成判断。 */
		}
		/* 普通恢复阶段处理完毕后提前返回。 */
		return;
	/* 结束普通 Baseline 恢复处理分支。 */
	}

	/* 普通 IDLE 阶段使用较小系数持续跟随 Raw 漂移。 */
	*baseline_q16 = apply_iir_q16(*baseline_q16, raw_q16, BASELINE_IDLE_ALPHA_Q16);
/* 结束单帧 Baseline Tracker 更新函数。 */
}
