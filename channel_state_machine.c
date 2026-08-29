/* 引入通道状态机的数据类型、窗口长度和公共接口。 */
#include "channel_state_machine.h"

/* 引入 memset() 所需的标准字符串处理声明。 */
#include <string.h>

/* 定义算法使用的实际采样率，单位为 Hz。 */
#define CHANNEL_STATE_SAMPLE_RATE_HZ (160u)
/* 定义普通状态候选值需要连续出现的确认帧数。 */
#define CHANNEL_STATE_DEBOUNCE_FRAMES (3u)
/* 定义返回 IDLE 前需要连续满足空闲条件的帧数。 */
#define CHANNEL_STATE_IDLE_CONFIRM_FRAMES (16u)
/* 定义进入激活状态所需的最小压力差值。 */
#define CHANNEL_STATE_PRESSURE_ON_MIN (20u)
/* 定义返回空闲状态所使用的最小压力差值。 */
#define CHANNEL_STATE_PRESSURE_OFF_MIN (10u)
/* 定义归一化压力分母允许使用的最小值。 */
#define CHANNEL_STATE_NORMALIZATION_MIN (20u)
/* 定义激活压力阈值相对于噪声估计值的倍数。 */
#define CHANNEL_STATE_PRESSURE_ON_NOISE_MULTIPLIER (4u)
/* 定义空闲压力阈值相对于噪声估计值的倍数。 */
#define CHANNEL_STATE_PRESSURE_OFF_NOISE_MULTIPLIER (2u)
/* 定义归一化压力下限相对于噪声估计值的倍数。 */
#define CHANNEL_STATE_NORMALIZATION_NOISE_MULTIPLIER (10u)
/* 定义 IDLE 进入 RISING 所需的未归一化 Fast Raw 斜率经验初值，单位为 count/s。 */
#define CHANNEL_STATE_RISING_RAW_COUNTS_PER_SECOND_MIN (20)
/* 定义 SLOW_BACK 重新触发按压所需的未归一化 Fast Raw 斜率经验初值，单位为 count/s。 */
#define CHANNEL_STATE_SLOW_BACK_RETRIGGER_RAW_COUNTS_PER_SECOND_MIN (80)
/* 定义 SLOW_BACK 退出前允许的最大 Fast Raw 斜率绝对值，单位为 count/s。 */
#define CHANNEL_STATE_SLOW_BACK_STABLE_RAW_COUNTS_PER_SECOND_MAX (20)
/* 定义 SLOW_BACK 返回 IDLE 前需要连续稳定的帧数，约为 400 ms。 */
#define CHANNEL_STATE_SLOW_BACK_STABLE_FRAMES (64u)
/* 定义 SLOW_BACK 自然回弹等待上限为 30 秒。 */
#define CHANNEL_STATE_SLOW_BACK_TIMEOUT_FRAMES (4800u)
/* 定义进入 ACTIVE_FLOATING 前至少需要持续激活约一秒。 */
#define CHANNEL_STATE_FLOATING_MIN_ACTIVE_FRAMES (160u)
/* 定义 FLOATING 退出到 RISING 的专用 Fast K 阈值为 +80.00 %/s。 */
#define CHANNEL_STATE_FLOATING_EXIT_RISING_FAST_PERCENT_PER_SECOND_X100 (8000)
/* 定义 FLOATING 退出到 FALLING 的专用 Fast K 阈值为 -100.00 %/s。 */
#define CHANNEL_STATE_FLOATING_EXIT_FALLING_FAST_PERCENT_PER_SECOND_X100 (-10000)
/* 定义 FLOATING 退出到普通活动状态前需要连续确认约 50 ms。 */
#define CHANNEL_STATE_FLOATING_EXIT_CONFIRM_FRAMES (8u)
/* 定义进入上升状态的 Fast K 阈值为 +20.00 %/s。 */
#define CHANNEL_STATE_RISING_FAST_PERCENT_PER_SECOND_X100 (2000)
/* 定义快速窗口进入下降状态的阈值为 -30.00 %/s。 */
#define CHANNEL_STATE_FALLING_FAST_PERCENT_PER_SECOND_X100 (-3000)
/* 定义慢速窗口进入下降状态的阈值为 -8.00 %/s。 */
#define CHANNEL_STATE_FALLING_SLOW_PERCENT_PER_SECOND_X100 (-800)
/* 定义触发松手事件并进入 SLOW_BACK 的 Fast K 阈值为 -250.00 %/s。 */
#define CHANNEL_STATE_RELEASE_TRIGGER_PERCENT_PER_SECOND_X100 (-25000)
/* 定义快速窗口被认为稳定时允许的最大绝对斜率。 */
#define CHANNEL_STATE_FAST_STABLE_PERCENT_PER_SECOND_X100 (1500)
/* 定义慢速窗口被认为稳定时允许的最大绝对斜率。 */
#define CHANNEL_STATE_SLOW_STABLE_PERCENT_PER_SECOND_X100 (500)
/* 定义进入 ACTIVE_FLOATING 时允许的专用 Slow K 最大绝对斜率为 10.00 %/s。 */
#define CHANNEL_STATE_FLOATING_SLOW_STABLE_PERCENT_PER_SECOND_X100 (1000)
/* 定义松手事件相对本次压力峰值至少需要下降的百分比。 */
#define CHANNEL_STATE_RELEASE_TRIGGER_MIN_DROP_PERCENT (15u)
/* 定义压力回落后被认为接近零点的峰值百分比。 */
#define CHANNEL_STATE_SETTLED_PEAK_PERCENT (12u)
/* 保存快速窗口横坐标 0 到 15 的累加值。 */
#define CHANNEL_STATE_FAST_SUM_X (120LL)
/* 保存慢速窗口横坐标 0 到 159 的累加值。 */
#define CHANNEL_STATE_SLOW_SUM_X (12720LL)
/* 保存 16 点线性回归公式中的固定分母。 */
#define CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR (5440LL)
/* 保存 160 点线性回归公式中的固定分母。 */
#define CHANNEL_STATE_SLOW_REGRESSION_DENOMINATOR (54611200LL)
/* 将归一化结果放大 10000 倍，以整数表示 0.01 %/s。 */
#define CHANNEL_STATE_NORMALIZED_SCALE (10000LL)
/* 定义 Fast K 和 Slow K 遥测数据每 8 帧更新一次。 */
#define CHANNEL_STATE_TELEMETRY_UPDATE_DIVIDER (8u)

/* 根据 Raw 和 Baseline 计算非负的压力差值。 */
static uint16_t pressure_from_baseline(uint16_t raw, uint16_t baseline) {
	/* Raw 高于 Baseline 时返回差值，否则将压力钳制为零。 */
	return (raw > baseline) ? (uint16_t)(raw - baseline) : 0u;
/* 结束压力差值计算函数。 */
}

/* 返回两个无符号 16 位整数中的较大值。 */
static uint16_t maximum_u16(uint16_t left, uint16_t right) {
	/* 使用条件表达式选择较大的输入值。 */
	return (left > right) ? left : right;
/* 结束无符号整数最大值函数。 */
}

/* 向指定长度的滑动窗口追加一个 Raw 采样点。 */
static void append_window_sample(
	/* 指向保存历史采样值的循环缓冲区。 */
	uint16_t *history,
	/* 指定滑动窗口能够容纳的采样点数。 */
	uint16_t capacity,
	/* 传入本帧需要加入窗口的 Raw 值。 */
	uint16_t raw,
	/* 指向窗口当前有效采样点数量。 */
	uint16_t *sample_count,
	/* 指向循环缓冲区下一次写入的位置。 */
	uint16_t *write_index,
	/* 指向窗口内所有 Raw 值的累加和。 */
	uint64_t *sum,
	/* 指向窗口内横坐标乘 Raw 值的加权和。 */
	uint64_t *weighted_sum) {
	/* 窗口尚未填满时按照初始顺序加入新采样点。 */
	if (*sample_count < capacity) {
		/* 当前有效点数就是新采样点的横坐标位置。 */
		uint16_t position = *sample_count;
		/* 将新 Raw 值写入当前循环缓冲区位置。 */
		history[*write_index] = raw;
		/* 将新 Raw 值加入窗口普通和。 */
		*sum += raw;
		/* 将横坐标乘 Raw 的结果加入窗口加权和。 */
		*weighted_sum += (uint64_t)position * raw;
		/* 将窗口有效采样点数量增加一。 */
		(*sample_count)++;
	/* 窗口已经填满时移除最旧点并加入最新点。 */
	} else {
		/* 读取本帧即将被覆盖的最旧 Raw 值。 */
		uint16_t oldest = history[*write_index];
		/* 平移原有横坐标权重，并把新 Raw 加入窗口末端。 */
		*weighted_sum = *weighted_sum - (*sum - oldest) + ((uint64_t)(capacity - 1u) * raw);
		/* 从普通和中移除最旧值并加入新 Raw 值。 */
		*sum = *sum - oldest + raw;
		/* 使用新 Raw 值覆盖循环缓冲区中的最旧值。 */
		history[*write_index] = raw;
	/* 结束窗口填充状态分支。 */
	}

	/* 将循环缓冲区写入位置移动到下一项。 */
	(*write_index)++;
	/* 写入位置到达容量上限时执行循环回绕。 */
	if (*write_index >= capacity) {
		/* 将下一次写入位置重置为缓冲区起点。 */
		*write_index = 0u;
	/* 结束循环缓冲区回绕判断。 */
	}
/* 结束滑动窗口采样追加函数。 */
}

/* 将本帧 Raw 同时加入快速和慢速窗口，并更新回归分子。 */
static void append_raw(channel_state_machine_t *machine, uint16_t raw) {
	/* 更新 16 点快速 Raw 滑动窗口。 */
	append_window_sample(
		/* 传入快速窗口历史缓冲区。 */
		machine->fast_raw_history,
		/* 传入快速窗口容量。 */
		CHANNEL_STATE_FAST_WINDOW_SAMPLES,
		/* 传入本帧 Raw 值。 */
		raw,
		/* 传入快速窗口有效点数。 */
		&machine->fast_sample_count,
		/* 传入快速窗口循环写入位置。 */
		&machine->fast_write_index,
		/* 传入快速窗口普通和。 */
		&machine->fast_sum,
		/* 传入快速窗口加权和。 */
		&machine->fast_weighted_sum);

	/* 更新 160 点慢速 Raw 滑动窗口。 */
	append_window_sample(
		/* 传入慢速窗口历史缓冲区。 */
		machine->slow_raw_history,
		/* 传入慢速窗口容量。 */
		CHANNEL_STATE_SLOW_WINDOW_SAMPLES,
		/* 传入本帧 Raw 值。 */
		raw,
		/* 传入慢速窗口有效点数。 */
		&machine->slow_sample_count,
		/* 传入慢速窗口循环写入位置。 */
		&machine->slow_write_index,
		/* 传入慢速窗口普通和。 */
		&machine->slow_sum,
		/* 传入慢速窗口加权和。 */
		&machine->slow_weighted_sum);

	/* 快速窗口填满后计算线性回归斜率分子，否则使用零。 */
	machine->fast_slope_numerator = (machine->fast_sample_count >= CHANNEL_STATE_FAST_WINDOW_SAMPLES)
		/* 使用 N×Σxy 作为回归分子的第一项。 */
		? ((int64_t)CHANNEL_STATE_FAST_WINDOW_SAMPLES * (int64_t)machine->fast_weighted_sum) -
			/* 减去 Σx×Σy，得到完整的快速窗口回归分子。 */
			(CHANNEL_STATE_FAST_SUM_X * (int64_t)machine->fast_sum)
		/* 快速窗口尚未填满时斜率分子保持为零。 */
		: 0;

	/* 慢速窗口填满后计算线性回归斜率分子，否则使用零。 */
	machine->slow_slope_numerator = (machine->slow_sample_count >= CHANNEL_STATE_SLOW_WINDOW_SAMPLES)
		/* 使用 N×Σxy 作为回归分子的第一项。 */
		? ((int64_t)CHANNEL_STATE_SLOW_WINDOW_SAMPLES * (int64_t)machine->slow_weighted_sum) -
			/* 减去 Σx×Σy，得到完整的慢速窗口回归分子。 */
			(CHANNEL_STATE_SLOW_SUM_X * (int64_t)machine->slow_sum)
		/* 慢速窗口尚未填满时斜率分子保持为零。 */
		: 0;
/* 结束 Raw 窗口与回归分子更新函数。 */
}

/* 将回归分子换算为按秒计并放大 10000 倍的中间量。 */
static int64_t normalized_slope_scaled(int64_t slope_numerator) {
	/* 乘采样率完成每采样点到每秒的换算，再乘整数缩放倍数。 */
	return slope_numerator * CHANNEL_STATE_SAMPLE_RATE_HZ * CHANNEL_STATE_NORMALIZED_SCALE;
/* 结束归一化斜率中间量计算函数。 */
}

/* 判断未归一化 Raw 斜率是否达到指定的 count/s 下限。 */
static bool raw_slope_at_least(
	/* 传入线性回归斜率分子。 */
	int64_t slope_numerator,
	/* 传入对应窗口的固定回归分母。 */
	int64_t regression_denominator,
	/* 传入单位为 count/s 的斜率下限。 */
	int32_t threshold_counts_per_second) {
	/* 将回归斜率分子乘以采样率，换算为按秒计的比较量。 */
	int64_t slope_per_second_scaled = slope_numerator * CHANNEL_STATE_SAMPLE_RATE_HZ;
	/* 将 count/s 阈值乘以回归分母，构造无除法的等价比较量。 */
	int64_t threshold_scaled = (int64_t)threshold_counts_per_second * regression_denominator;
	/* 返回未归一化 Raw 斜率是否达到指定下限。 */
	return slope_per_second_scaled >= threshold_scaled;
/* 结束未归一化 Raw 斜率下限判断函数。 */
}

/* 判断未归一化 Raw 斜率的绝对值是否位于稳定范围。 */
static bool raw_slope_is_stable(
	/* 传入线性回归斜率分子。 */
	int64_t slope_numerator,
	/* 传入对应窗口的固定回归分母。 */
	int64_t regression_denominator,
	/* 传入单位为 count/s 的斜率绝对值上限。 */
	int32_t limit_counts_per_second) {
	/* 将回归斜率分子乘以采样率，换算为按秒计的比较量。 */
	int64_t slope_per_second_scaled = slope_numerator * CHANNEL_STATE_SAMPLE_RATE_HZ;
	/* 将稳定阈值乘以回归分母，构造无除法的等价比较量。 */
	int64_t limit_scaled = (int64_t)limit_counts_per_second * regression_denominator;
	/* 负斜率需要先转换成绝对值。 */
	if (slope_per_second_scaled < 0) {
		/* 对负斜率取反得到绝对值。 */
		slope_per_second_scaled = -slope_per_second_scaled;
	/* 结束负斜率绝对值处理分支。 */
	}
	/* Raw 斜率绝对值不超过限制时认为快速窗口稳定。 */
	return slope_per_second_scaled <= limit_scaled;
/* 结束未归一化 Raw 斜率稳定性判断函数。 */
}

/* 判断归一化斜率是否大于或等于指定阈值。 */
static bool normalized_slope_at_least(
	/* 传入线性回归斜率分子。 */
	int64_t slope_numerator,
	/* 传入对应窗口的固定回归分母。 */
	int64_t regression_denominator,
	/* 传入压力归一化参考值。 */
	uint16_t reference_pressure,
	/* 传入单位为 0.01 %/s 的判断阈值。 */
	int32_t threshold_x100) {
	/* 将阈值乘回两个分母，避免整数除法造成精度损失。 */
	int64_t threshold_scaled = (int64_t)threshold_x100 * regression_denominator * reference_pressure;
	/* 返回归一化斜率是否达到下限阈值。 */
	return normalized_slope_scaled(slope_numerator) >= threshold_scaled;
/* 结束归一化斜率下限判断函数。 */
}

/* 判断归一化斜率是否小于或等于指定阈值。 */
static bool normalized_slope_at_most(
	/* 传入线性回归斜率分子。 */
	int64_t slope_numerator,
	/* 传入对应窗口的固定回归分母。 */
	int64_t regression_denominator,
	/* 传入压力归一化参考值。 */
	uint16_t reference_pressure,
	/* 传入单位为 0.01 %/s 的判断阈值。 */
	int32_t threshold_x100) {
	/* 将阈值乘回两个分母，得到等价整数比较值。 */
	int64_t threshold_scaled = (int64_t)threshold_x100 * regression_denominator * reference_pressure;
	/* 返回归一化斜率是否达到上限阈值。 */
	return normalized_slope_scaled(slope_numerator) <= threshold_scaled;
/* 结束归一化斜率上限判断函数。 */
}

/* 判断归一化斜率的绝对值是否位于稳定范围。 */
static bool normalized_slope_is_stable(
	/* 传入线性回归斜率分子。 */
	int64_t slope_numerator,
	/* 传入对应窗口的固定回归分母。 */
	int64_t regression_denominator,
	/* 传入压力归一化参考值。 */
	uint16_t reference_pressure,
	/* 传入单位为 0.01 %/s 的稳定范围上限。 */
	int32_t limit_x100) {
	/* 计算按秒换算并完成整数放大的斜率中间量。 */
	int64_t slope_scaled = normalized_slope_scaled(slope_numerator);
	/* 将稳定阈值乘回两个分母，得到等价整数比较值。 */
	int64_t limit_scaled = (int64_t)limit_x100 * regression_denominator * reference_pressure;
	/* 负斜率需要先转换成绝对值。 */
	if (slope_scaled < 0) {
		/* 对负斜率取反得到绝对值。 */
		slope_scaled = -slope_scaled;
	/* 结束负斜率处理分支。 */
	}
	/* 斜率绝对值不超过限制时认为窗口稳定。 */
	return slope_scaled <= limit_scaled;
/* 结束归一化斜率稳定性判断函数。 */
}

/* 计算单位为 0.01 %/s 的归一化斜率。 */
static int32_t normalized_slope_x100(
	/* 传入线性回归斜率分子。 */
	int64_t slope_numerator,
	/* 传入对应窗口的固定回归分母。 */
	int64_t regression_denominator,
	/* 传入压力归一化参考值。 */
	uint16_t reference_pressure) {
	/* 合并线性回归分母和压力归一化分母。 */
	int64_t denominator = regression_denominator * reference_pressure;
	/* 分母有效时完成计算，否则返回零以避免除零。 */
	return (denominator > 0) ? (int32_t)(normalized_slope_scaled(slope_numerator) / denominator) : 0;
/* 结束归一化斜率数值计算函数。 */
}

/* 按设定周期更新用于通信和显示的 Fast K 与 Slow K。 */
static void update_normalized_k_telemetry(channel_state_machine_t *machine, uint16_t reference_pressure) {
	/* 计数器为零表示本帧需要进行周期更新。 */
	bool periodic_update = machine->telemetry_update_count == 0u;

	/* 快速窗口有效且满足周期更新或首次更新条件时计算 Fast K。 */
	if ((machine->fast_sample_count >= CHANNEL_STATE_FAST_WINDOW_SAMPLES) &&
		/* 首次有效时不等待下一次周期。 */
		(periodic_update || !machine->fast_normalized_k_valid)) {
		/* 使用快速窗口回归数据计算归一化 Fast K。 */
		machine->fast_normalized_k_x100 = normalized_slope_x100(
			/* 传入快速窗口斜率分子。 */
			machine->fast_slope_numerator,
			/* 传入快速窗口固定回归分母。 */
			CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
			/* 传入本帧压力归一化参考值。 */
			reference_pressure);
		/* 标记 Fast K 已经具有有效结果。 */
		machine->fast_normalized_k_valid = true;
	/* 结束 Fast K 遥测更新分支。 */
	}

	/* 慢速窗口有效且满足周期更新或首次更新条件时计算 Slow K。 */
	if ((machine->slow_sample_count >= CHANNEL_STATE_SLOW_WINDOW_SAMPLES) &&
		/* 首次有效时不等待下一次周期。 */
		(periodic_update || !machine->slow_normalized_k_valid)) {
		/* 使用慢速窗口回归数据计算归一化 Slow K。 */
		machine->slow_normalized_k_x100 = normalized_slope_x100(
			/* 传入慢速窗口斜率分子。 */
			machine->slow_slope_numerator,
			/* 传入慢速窗口固定回归分母。 */
			CHANNEL_STATE_SLOW_REGRESSION_DENOMINATOR,
			/* 传入本帧压力归一化参考值。 */
			reference_pressure);
		/* 标记 Slow K 已经具有有效结果。 */
		machine->slow_normalized_k_valid = true;
	/* 结束 Slow K 遥测更新分支。 */
	}

	/* 每处理一帧就推进一次遥测更新计数器。 */
	machine->telemetry_update_count++;
	/* 计数器达到更新周期时准备开始下一轮计数。 */
	if (machine->telemetry_update_count >= CHANNEL_STATE_TELEMETRY_UPDATE_DIVIDER) {
		/* 清零计数器，使下一帧重新计算遥测 K。 */
		machine->telemetry_update_count = 0u;
	/* 结束遥测更新计数器回绕判断。 */
	}
/* 结束归一化 K 遥测更新函数。 */
}

/* 清除对外输出的归一化 Fast K 和 Slow K。 */
static void clear_normalized_k_telemetry(channel_state_machine_t *machine) {
	/* 将 Fast K 标记为无效，使下次激活后立即重新计算。 */
	machine->fast_normalized_k_valid = false;
	/* 将 Slow K 标记为无效，使下次激活后立即重新计算。 */
	machine->slow_normalized_k_valid = false;
	/* IDLE 状态下对外输出的 Fast K 固定为零。 */
	machine->fast_normalized_k_x100 = 0;
	/* IDLE 状态下对外输出的 Slow K 固定为零。 */
	machine->slow_normalized_k_x100 = 0;
	/* 清零降频计数器，使进入激活状态的第一帧立即更新 K。 */
	machine->telemetry_update_count = 0u;
/* 结束归一化 K 清零函数。 */
}

/* 这是本模块中唯一允许写入 current_state 的函数。 */
static void commit_state(channel_state_machine_t *machine, sensor_algorithm_state_t state) {
	/* 保存当前状态切换需要满足的连续确认帧数。 */
	uint16_t required_frames = CHANNEL_STATE_DEBOUNCE_FRAMES;

	/* 候选状态与当前状态相同时不需要切换。 */
	if (state == machine->current_state) {
		/* 将待确认状态同步为当前状态。 */
		machine->pending_state = state;
		/* 清除不再需要的候选状态累计帧数。 */
		machine->pending_count = 0u;
		/* 提前结束本次状态提交。 */
		return;
	/* 结束候选状态未改变分支。 */
	}

	/* SLOW_BACK、ZERO_REBASE 和 IDLE 属于需要立即响应的状态。 */
	if ((state == SENSOR_ALGO_STATE_SLOW_BACK) ||
		/* 零点重建也需要在超时当帧立即生效。 */
		(state == SENSOR_ALGO_STATE_ZERO_REBASE) ||
		/* 返回空闲前已经由各状态完成专用确认。 */
		(state == SENSOR_ALGO_STATE_IDLE)) {
		/* 立即将候选状态写入当前状态。 */
		machine->current_state = state;
		/* 新状态从零开始累计持续时间。 */
		machine->state_elapsed_frames = 0u;
		/* 将待确认状态同步为已经提交的新状态。 */
		machine->pending_state = state;
		/* 清除普通状态切换使用的消抖计数器。 */
		machine->pending_count = 0u;
		/* 提前结束本次状态提交。 */
		return;
	/* 结束立即切换状态分支。 */
	}

	/* FLOATING 退出到 RISING 或 FALLING 时使用更长的专用确认时间。 */
	if ((machine->current_state == SENSOR_ALGO_STATE_ACTIVE_FLOATING) &&
		/* 只延长 FLOATING 到两个普通变化状态的确认时间。 */
		((state == SENSOR_ALGO_STATE_ACTIVE_RISING) ||
			/* 将下降候选状态也纳入 FLOATING 专用退出消抖。 */
			(state == SENSOR_ALGO_STATE_ACTIVE_FALLING))) {
		/* 使用约 50 ms 的连续确认抑制低压力通道的量化抖动。 */
		required_frames = CHANNEL_STATE_FLOATING_EXIT_CONFIRM_FRAMES;
	/* 结束 FLOATING 专用退出确认帧数选择。 */
	}

	/* 新候选状态与上一帧候选状态不同时重新开始计数。 */
	if (state != machine->pending_state) {
		/* 记录本帧检测到的新候选状态。 */
		machine->pending_state = state;
		/* 将本帧记为候选状态连续出现的第一帧。 */
		machine->pending_count = 1u;
		/* 等待后续帧继续确认，本帧不切换状态。 */
		return;
	/* 结束新候选状态初始化分支。 */
	}

	/* 候选状态持续存在且尚未达到确认帧数时继续累加。 */
	if (machine->pending_count < required_frames) {
		/* 将候选状态连续出现帧数增加一。 */
		machine->pending_count++;
	/* 结束候选状态计数递增分支。 */
	}
	/* 候选状态连续达到设定帧数后正式切换。 */
	if (machine->pending_count >= required_frames) {
		/* 将已经确认的候选状态写入当前状态。 */
		machine->current_state = state;
		/* 普通状态正式切换后重新开始累计状态持续时间。 */
		machine->state_elapsed_frames = 0u;
		/* 状态切换完成后清零候选状态计数器。 */
		machine->pending_count = 0u;
	/* 结束普通状态切换确认分支。 */
	}
/* 结束统一状态提交函数。 */
}

/* 判断当前通道是否发生足以进入 SLOW_BACK 的松手事件。 */
static bool release_trigger_detected(
	/* 传入只读的通道状态机上下文。 */
	const channel_state_machine_t *machine,
	/* 传入当前压力差值。 */
	uint16_t pressure,
	/* 传入当前压力归一化参考值。 */
	uint16_t normalization_reference) {
	/* 峰值无效或快速斜率未达到快速下降阈值时不能判定松手。 */
	if ((machine->peak_pressure == 0u) ||
		/* 使用快速窗口斜率检查是否低于 -250.00 %/s。 */
		!normalized_slope_at_most(
			/* 传入快速窗口斜率分子。 */
			machine->fast_slope_numerator,
			/* 传入快速窗口固定回归分母。 */
			CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
			/* 传入压力归一化参考值。 */
			normalization_reference,
			/* 传入松手事件斜率阈值。 */
			CHANNEL_STATE_RELEASE_TRIGGER_PERCENT_PER_SECOND_X100)) {
		/* 条件不完整时返回未检测到松手事件。 */
		return false;
	/* 结束快速释放斜率预判分支。 */
	}

	/* 当前压力相对本次峰值至少下降 15% 时才确认松手事件。 */
	return ((uint32_t)(machine->peak_pressure - pressure) * 100u) >=
		/* 将峰值乘最小下降百分比，避免使用浮点运算。 */
		((uint32_t)machine->peak_pressure * CHANNEL_STATE_RELEASE_TRIGGER_MIN_DROP_PERCENT);
/* 结束松手事件检测函数。 */
}

/* 根据当前压力、快慢斜率和当前状态计算候选状态。 */
static sensor_algorithm_state_t classify_state(
	/* 传入允许更新空闲确认计数器的状态机上下文。 */
	channel_state_machine_t *machine,
	/* 传入当前 Raw 采样值。 */
	uint16_t raw,
	/* 传入本帧状态判断之前的当前 Baseline。 */
	uint16_t baseline,
	/* 传入当前压力差值。 */
	uint16_t pressure,
	/* 传入激活压力阈值。 */
	uint16_t pressure_on,
	/* 传入空闲压力阈值。 */
	uint16_t pressure_off,
	/* 传入斜率归一化压力参考值。 */
	uint16_t normalization_reference) {

	/* 判断快速窗口斜率绝对值是否位于稳定范围。 */
	bool fast_stable = normalized_slope_is_stable(
		/* 传入快速窗口斜率分子。 */
		machine->fast_slope_numerator,
		/* 传入快速窗口固定回归分母。 */
		CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
		/* 传入压力归一化参考值。 */
		normalization_reference,
		/* 传入快速窗口稳定阈值。 */
		CHANNEL_STATE_FAST_STABLE_PERCENT_PER_SECOND_X100);

	/* 慢速窗口未填满时暂按稳定处理，否则检查慢速斜率。 */
	bool slow_stable = (machine->slow_sample_count < CHANNEL_STATE_SLOW_WINDOW_SAMPLES) ||
		/* 使用慢速窗口斜率判断长期变化是否稳定。 */
		normalized_slope_is_stable(
			/* 传入慢速窗口斜率分子。 */
			machine->slow_slope_numerator,
			/* 传入慢速窗口固定回归分母。 */
			CHANNEL_STATE_SLOW_REGRESSION_DENOMINATOR,
			/* 传入压力归一化参考值。 */
			normalization_reference,
			/* 传入慢速窗口稳定阈值。 */
			CHANNEL_STATE_SLOW_STABLE_PERCENT_PER_SECOND_X100);

	/* ACTIVE_FLOATING 使用较宽松的专用 Slow K 稳定范围，以缩短蠕变锁定等待时间。 */
	bool floating_slow_stable = (machine->slow_sample_count < CHANNEL_STATE_SLOW_WINDOW_SAMPLES) ||
		/* 使用慢速窗口斜率检查是否进入 FLOATING 专用稳定范围。 */
		normalized_slope_is_stable(
			/* 传入慢速窗口斜率分子。 */
			machine->slow_slope_numerator,
			/* 传入慢速窗口固定回归分母。 */
			CHANNEL_STATE_SLOW_REGRESSION_DENOMINATOR,
			/* 传入压力归一化参考值。 */
			normalization_reference,
			/* 传入 FLOATING 专用 Slow K 稳定阈值。 */
			CHANNEL_STATE_FLOATING_SLOW_STABLE_PERCENT_PER_SECOND_X100);

	/* 判断当前压力是否已经回落到本次峰值的 12% 以下。 */
	bool settled_after_release = (machine->peak_pressure > 0u) &&
		/* 使用整数交叉相乘完成百分比比较。 */
		(((uint32_t)pressure * 100u) <= ((uint32_t)machine->peak_pressure * CHANNEL_STATE_SETTLED_PEAK_PERCENT));

	/* 当前处于 IDLE 时只执行首次激活判断。 */
	if (machine->current_state == SENSOR_ALGO_STATE_IDLE) {
		/* 压力没有超过激活阈值时继续保持 IDLE。 */
		if (pressure <= pressure_on) {
			/* 返回空闲候选状态。 */
			return SENSOR_ALGO_STATE_IDLE;
		/* 结束激活压力阈值判断。 */
		}
		/* 压力越过阈值后，使用未归一化 Fast Raw 斜率判断是否开始上升。 */
		return raw_slope_at_least(
			/* 传入快速窗口斜率分子。 */
			machine->fast_slope_numerator,
			/* 传入快速窗口固定回归分母。 */
			CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
			/* 传入 IDLE 激活所需的未归一化 Raw 正向斜率阈值。 */
			CHANNEL_STATE_RISING_RAW_COUNTS_PER_SECOND_MIN)
			/* Raw 斜率达到阈值时进入上升状态。 */
			? SENSOR_ALGO_STATE_ACTIVE_RISING
			/* Raw 斜率不足时继续保持 IDLE，不允许直接切入 HOLD。 */
			: SENSOR_ALGO_STATE_IDLE;
	/* 结束 IDLE 状态下的候选状态判断。 */
	}

	/* 当前处于 SLOW_BACK 时执行慢回弹屏蔽、重新按压和退出判断。 */
	if (machine->current_state == SENSOR_ALGO_STATE_SLOW_BACK) {
		/* Raw 继续下降时同步刷新慢回弹阶段的局部低点。 */
		if (raw < machine->slow_back_reference_raw) {
			/* 将更低的 Raw 保存为重新按压判断参考值。 */
			machine->slow_back_reference_raw = raw;
		/* 结束 SLOW_BACK 局部 Raw 低点更新分支。 */
		}
		/* 计算当前 Raw 相对慢回弹局部低点的正向增量。 */
		uint16_t retrigger_delta = (raw > machine->slow_back_reference_raw) ? (uint16_t)(raw - machine->slow_back_reference_raw) : 0u;
		/* 局部增量越过激活阈值且 Fast Raw 正向斜率足够大时判定重新按压。 */
		if ((retrigger_delta > pressure_on) &&
			/* 使用更高的 SLOW_BACK 专用斜率阈值过滤材料回弹和少量噪声。 */
			raw_slope_at_least(
				/* 传入快速窗口斜率分子。 */
				machine->fast_slope_numerator,
				/* 传入快速窗口固定回归分母。 */
				CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
				/* 传入 SLOW_BACK 重新按压斜率阈值。 */
				CHANNEL_STATE_SLOW_BACK_RETRIGGER_RAW_COUNTS_PER_SECOND_MIN)) {
			/* 重新按压后取消慢回弹稳定累计。 */
			machine->slow_back_stable_count = 0u;
			/* 返回上升候选状态，仍由统一入口执行三帧消抖。 */
			return SENSOR_ALGO_STATE_ACTIVE_RISING;
		/* 结束 SLOW_BACK 重新按压判断。 */
		}
		/* Raw 已接近冻结 Baseline 且快速窗口稳定时累计退出确认帧数。 */
		if ((pressure <= pressure_off) &&
			/* 使用未归一化 Fast Raw 斜率检查短期稳定性。 */
			raw_slope_is_stable(
				/* 传入快速窗口斜率分子。 */
				machine->fast_slope_numerator,
				/* 传入快速窗口固定回归分母。 */
				CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
				/* 传入 SLOW_BACK 退出稳定斜率上限。 */
				CHANNEL_STATE_SLOW_BACK_STABLE_RAW_COUNTS_PER_SECOND_MAX)) {
			/* 稳定累计尚未达到目标帧数时继续累加。 */
			if (machine->slow_back_stable_count < CHANNEL_STATE_SLOW_BACK_STABLE_FRAMES) {
				/* 将连续稳定帧数增加一帧。 */
				machine->slow_back_stable_count++;
			/* 结束 SLOW_BACK 稳定帧数递增分支。 */
			}
		/* Raw 尚未接近 Baseline 或仍在变化时重新开始稳定计数。 */
		} else {
			/* 清零 SLOW_BACK 稳定累计帧数。 */
			machine->slow_back_stable_count = 0u;
		/* 结束 SLOW_BACK 退出稳定条件判断。 */
		}
		/* 连续稳定约 400 ms 后才允许从 SLOW_BACK 返回 IDLE。 */
		if (machine->slow_back_stable_count >= CHANNEL_STATE_SLOW_BACK_STABLE_FRAMES) {
			/* 返回空闲候选状态。 */
			return SENSOR_ALGO_STATE_IDLE;
		/* 结束 SLOW_BACK 返回 IDLE 判断。 */
		}
		/* 自然回弹等待达到 30 秒上限时转入受控零点重建。 */
		if (machine->state_elapsed_frames >= CHANNEL_STATE_SLOW_BACK_TIMEOUT_FRAMES) {
			/* 清零恢复稳定计数，供 ZERO_REBASE 使用自己的退出确认。 */
			machine->slow_back_stable_count = 0u;
			/* 返回零点重建候选状态，统一入口将在本帧立即提交。 */
			return SENSOR_ALGO_STATE_ZERO_REBASE;
		/* 结束 SLOW_BACK 超时判断。 */
		}
		/* 未发生重新按压且尚未完全恢复时持续保持 SLOW_BACK。 */
		return SENSOR_ALGO_STATE_SLOW_BACK;
	/* 结束 SLOW_BACK 专用状态判断。 */
	}

	/* 当前处于 ZERO_REBASE 时优先检测重新按压和零点重建完成条件。 */
	if (machine->current_state == SENSOR_ALGO_STATE_ZERO_REBASE) {
		/* Raw 继续下降时同步刷新重新按压使用的局部低点。 */
		if (raw < machine->slow_back_reference_raw) {
			/* 保存更低的 Raw 作为重新按压参考值。 */
			machine->slow_back_reference_raw = raw;
		/* 结束 ZERO_REBASE 局部低点更新分支。 */
		}
		/* 计算当前 Raw 相对零点重建阶段局部低点的正向增量。 */
		uint16_t retrigger_delta = (raw > machine->slow_back_reference_raw) ? (uint16_t)(raw - machine->slow_back_reference_raw) : 0u;
		/* 局部增量和 Fast Raw 斜率同时满足时判定重新按压。 */
		if ((retrigger_delta > pressure_on) &&
			/* 使用 SLOW_BACK 相同的高斜率门限过滤零点重建过程中的小波动。 */
			raw_slope_at_least(
				/* 传入快速窗口斜率分子。 */
				machine->fast_slope_numerator,
				/* 传入快速窗口固定回归分母。 */
				CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
				/* 传入恢复阶段重新按压斜率阈值。 */
				CHANNEL_STATE_SLOW_BACK_RETRIGGER_RAW_COUNTS_PER_SECOND_MIN)) {
			/* 重新按压后取消零点重建退出确认。 */
			machine->slow_back_stable_count = 0u;
			/* 返回 RISING 候选状态并执行普通三帧消抖。 */
			return SENSOR_ALGO_STATE_ACTIVE_RISING;
		/* 结束 ZERO_REBASE 重新按压判断。 */
		}
		/* 计算当前 Raw 与已经开始追随的 Baseline 之间的绝对误差。 */
		uint16_t baseline_error = (raw > baseline) ? (uint16_t)(raw - baseline) : (uint16_t)(baseline - raw);
		/* Baseline 已追到 Raw 附近且快速窗口稳定时累计退出确认。 */
		if ((baseline_error <= pressure_off) &&
			/* 使用 Fast Raw 斜率限制避免在重新受压时错误退出。 */
			raw_slope_is_stable(
				/* 传入快速窗口斜率分子。 */
				machine->fast_slope_numerator,
				/* 传入快速窗口固定回归分母。 */
				CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
				/* 传入恢复阶段退出稳定斜率上限。 */
				CHANNEL_STATE_SLOW_BACK_STABLE_RAW_COUNTS_PER_SECOND_MAX)) {
			/* 稳定累计尚未达到目标帧数时继续累加。 */
			if (machine->slow_back_stable_count < CHANNEL_STATE_SLOW_BACK_STABLE_FRAMES) {
				/* 将连续稳定帧数增加一帧。 */
				machine->slow_back_stable_count++;
			/* 结束 ZERO_REBASE 稳定帧数递增分支。 */
			}
		/* Baseline 尚未追到 Raw 或 Raw 仍在变化时重新开始确认。 */
		} else {
			/* 清零 ZERO_REBASE 退出稳定计数。 */
			machine->slow_back_stable_count = 0u;
		/* 结束 ZERO_REBASE 退出稳定条件判断。 */
		}
		/* Baseline 与 Raw 连续稳定约 400 ms 后返回 IDLE。 */
		if (machine->slow_back_stable_count >= CHANNEL_STATE_SLOW_BACK_STABLE_FRAMES) {
			/* 返回 IDLE 候选状态，统一入口将在本帧立即提交。 */
			return SENSOR_ALGO_STATE_IDLE;
		/* 结束 ZERO_REBASE 返回 IDLE 判断。 */
		}
		/* 零点尚未重建完成时持续保持 ZERO_REBASE。 */
		return SENSOR_ALGO_STATE_ZERO_REBASE;
	/* 结束 ZERO_REBASE 专用状态判断。 */
	}

	/* 激活状态下优先使用 Fast K 与峰值下降比例检测松手事件。 */
	if (release_trigger_detected(machine, pressure, normalization_reference)) {
		/* 将进入 SLOW_BACK 时的 Raw 保存为局部参考起点。 */
		machine->slow_back_reference_raw = raw;
		/* 清零 SLOW_BACK 退出稳定累计帧数。 */
		machine->slow_back_stable_count = 0u;
		/* 清零普通活动状态的空闲确认计数器。 */
		machine->idle_confirm_count = 0u;
		/* 检测成功后立即进入慢回弹屏蔽状态。 */
		return SENSOR_ALGO_STATE_SLOW_BACK;
	/* 结束松手事件优先判断。 */
	}

	/* 压力足够低，或释放后接近零点且快慢窗口稳定时累计空闲确认。 */
	if ((pressure <= pressure_off) || (settled_after_release && fast_stable && slow_stable)) {
		/* 空闲确认计数尚未达到上限时继续累加。 */
		if (machine->idle_confirm_count < CHANNEL_STATE_IDLE_CONFIRM_FRAMES) {
			/* 将连续满足空闲条件的帧数增加一。 */
			machine->idle_confirm_count++;
		/* 结束空闲确认计数递增分支。 */
		}
		/* 连续空闲确认帧数达到设定值时允许返回 IDLE。 */
		if (machine->idle_confirm_count >= CHANNEL_STATE_IDLE_CONFIRM_FRAMES) {
			/* 返回空闲候选状态。 */
			return SENSOR_ALGO_STATE_IDLE;
		/* 结束空闲确认完成分支。 */
		}
	/* 当前不满足空闲条件时取消此前累计的连续确认。 */
	} else {
		/* 将空闲确认帧数清零。 */
		machine->idle_confirm_count = 0u;
	/* 结束空闲条件判断。 */
	}

	/* FLOATING 使用独立且带迟滞的退出门槛，避免弱压力下的归一化 K 放大量化噪声。 */
	if (machine->current_state == SENSOR_ALGO_STATE_ACTIVE_FLOATING) {
		/* Fast K 连续达到专用正向阈值时准备退出到 RISING。 */
		if (normalized_slope_at_least(
			/* 传入快速窗口斜率分子。 */
			machine->fast_slope_numerator,
			/* 传入快速窗口固定回归分母。 */
			CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
			/* 传入压力归一化参考值。 */
			normalization_reference,
			/* 传入 FLOATING 专用正向退出阈值。 */
			CHANNEL_STATE_FLOATING_EXIT_RISING_FAST_PERCENT_PER_SECOND_X100)) {
			/* 返回 RISING 候选状态并由统一入口连续确认八帧。 */
			return SENSOR_ALGO_STATE_ACTIVE_RISING;
		/* 结束 FLOATING 正向退出判断。 */
		}

		/* Fast K 连续达到专用负向阈值时准备退出到 FALLING。 */
		if (normalized_slope_at_most(
			/* 传入快速窗口斜率分子。 */
			machine->fast_slope_numerator,
			/* 传入快速窗口固定回归分母。 */
			CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
			/* 传入压力归一化参考值。 */
			normalization_reference,
			/* 传入 FLOATING 专用负向退出阈值。 */
			CHANNEL_STATE_FLOATING_EXIT_FALLING_FAST_PERCENT_PER_SECOND_X100)) {
			/* 返回 FALLING 候选状态并由统一入口连续确认八帧。 */
			return SENSOR_ALGO_STATE_ACTIVE_FALLING;
		/* 结束 FLOATING 负向退出判断。 */
		}

		/* 未达到专用退出门槛时继续保持 FLOATING。 */
		return SENSOR_ALGO_STATE_ACTIVE_FLOATING;
	/* 结束 FLOATING 专用迟滞分类分支。 */
	}

	/* Fast K 达到上升阈值时判定为 ACTIVE_RISING。 */
	if (normalized_slope_at_least(
		/* 传入快速窗口斜率分子。 */
		machine->fast_slope_numerator,
		/* 传入快速窗口固定回归分母。 */
		CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
		/* 传入压力归一化参考值。 */
		normalization_reference,
		/* 传入上升状态斜率阈值。 */
		CHANNEL_STATE_RISING_FAST_PERCENT_PER_SECOND_X100)) {
		/* 返回上升候选状态。 */
		return SENSOR_ALGO_STATE_ACTIVE_RISING;
	/* 结束上升状态判断。 */
	}

	/* Fast K 达到快速下降阈值，或 Slow K 达到慢速下降阈值时判定下降。 */
	if (normalized_slope_at_most(
		/* 传入快速窗口斜率分子。 */
		machine->fast_slope_numerator,
		/* 传入快速窗口固定回归分母。 */
		CHANNEL_STATE_FAST_REGRESSION_DENOMINATOR,
		/* 传入压力归一化参考值。 */
		normalization_reference,
		/* 传入快速下降阈值。 */
		CHANNEL_STATE_FALLING_FAST_PERCENT_PER_SECOND_X100) ||
		/* 只有慢速窗口填满后才允许 Slow K 参与下降判断。 */
		((machine->slow_sample_count >= CHANNEL_STATE_SLOW_WINDOW_SAMPLES) &&
			/* 检查慢速窗口斜率是否低于慢速下降阈值。 */
			normalized_slope_at_most(
				/* 传入慢速窗口斜率分子。 */
				machine->slow_slope_numerator,
				/* 传入慢速窗口固定回归分母。 */
				CHANNEL_STATE_SLOW_REGRESSION_DENOMINATOR,
				/* 传入压力归一化参考值。 */
				normalization_reference,
				/* 传入慢速下降阈值。 */
				CHANNEL_STATE_FALLING_SLOW_PERCENT_PER_SECOND_X100))) {
		/* 返回下降候选状态。 */
		return SENSOR_ALGO_STATE_ACTIVE_FALLING;
	/* 结束下降状态判断。 */
	}

	/* 激活时间足够且快慢窗口同时稳定时进入蠕变锁定状态。 */
	if ((machine->active_elapsed_frames >= CHANNEL_STATE_FLOATING_MIN_ACTIVE_FRAMES) && fast_stable && floating_slow_stable) {
		/* 返回 ACTIVE_FLOATING 候选状态，并沿用普通三帧消抖。 */
		return SENSOR_ALGO_STATE_ACTIVE_FLOATING;
	/* 结束蠕变锁定状态判断。 */
	}

	/* 尚未达到蠕变锁定时间时，快慢窗口同时稳定则判定为 ACTIVE_HOLD。 */
	if (fast_stable && slow_stable) {
		/* 返回保持候选状态。 */
		return SENSOR_ALGO_STATE_ACTIVE_HOLD;
	/* 结束保持状态判断。 */
	}

	/* 没有任何新状态条件成立时延续当前状态。 */
	return machine->current_state;
/* 结束候选状态分类函数。 */
}

/* 初始化一个通道状态机实例。 */
void ChannelState_Init(channel_state_machine_t *machine, uint16_t raw, uint16_t baseline) {
	/* 复用完整复位函数完成初始化。 */
	ChannelState_Reset(machine, raw, baseline);
/* 结束通道状态机初始化函数。 */
}

/* 清空状态机全部历史数据并恢复为 IDLE。 */
void ChannelState_Reset(channel_state_machine_t *machine, uint16_t raw, uint16_t baseline) {
	/* 当前实现不使用初始 Raw，显式标记以避免编译警告。 */
	(void)raw;
	/* 清零整个上下文，包括窗口、计数器和 K 值。 */
	memset(machine, 0, sizeof(*machine));
	/* 将传入 Baseline 保存为初始激活参考基线。 */
	machine->activation_baseline = baseline;
	/* 将当前通道状态初始化为 IDLE。 */
	machine->current_state = SENSOR_ALGO_STATE_IDLE;
	/* 将待确认状态同步初始化为 IDLE。 */
	machine->pending_state = SENSOR_ALGO_STATE_IDLE;
/* 结束通道状态机复位函数。 */
}

/* 输入一帧通道数据，更新斜率、压力峰值和状态。 */
sensor_algorithm_state_t ChannelState_Update(channel_state_machine_t *machine, const channel_state_input_t *input) {

	/* 保存本帧 Raw 相对激活 Baseline 的非负压力。 */
	uint16_t pressure;
	/* 激活阈值取噪声倍数结果和固定最小值中的较大值。 */
	uint16_t pressure_on = maximum_u16((uint16_t)(input->noise * CHANNEL_STATE_PRESSURE_ON_NOISE_MULTIPLIER), CHANNEL_STATE_PRESSURE_ON_MIN);
	/* 空闲阈值取噪声倍数结果和固定最小值中的较大值。 */
	uint16_t pressure_off = maximum_u16((uint16_t)(input->noise * CHANNEL_STATE_PRESSURE_OFF_NOISE_MULTIPLIER), CHANNEL_STATE_PRESSURE_OFF_MIN);

	/* 归一化下限取噪声倍数结果和固定最小值中的较大值。 */
	uint16_t normalization_floor = maximum_u16((uint16_t)(input->noise * CHANNEL_STATE_NORMALIZATION_NOISE_MULTIPLIER), CHANNEL_STATE_NORMALIZATION_MIN);
	/* 保存最终选定的压力归一化参考值。 */
	uint16_t normalization_reference;
	/* 保存本帧状态分类给出的候选状态。 */
	sensor_algorithm_state_t candidate;
	/* 保存提交候选状态之前的通道状态，用于识别 SLOW_BACK 重新触发。 */
	sensor_algorithm_state_t previous_state;

	/* 无论当前状态如何，都先把本帧 Raw 加入快慢窗口。 */
	append_raw(machine, input->raw);
	/* IDLE 不累计活动持续时间。 */
	if (machine->current_state == SENSOR_ALGO_STATE_IDLE) {
		/* 清零活动累计帧数，等待下一轮有效按压重新开始。 */
		machine->active_elapsed_frames = 0u;
	/* 所有非 IDLE 状态都属于同一轮活动或释放过程。 */
	} else if (machine->active_elapsed_frames < UINT32_MAX) {
		/* 使用饱和计数累计本轮活动总时长。 */
		machine->active_elapsed_frames++;
	/* 结束活动持续时间累计分支。 */
	}
	/* 当前状态持续帧数尚未饱和时增加一帧。 */
	if (machine->state_elapsed_frames < UINT32_MAX) {
		/* 使用饱和计数避免设备长期运行后发生回绕。 */
		machine->state_elapsed_frames++;
	/* 结束状态持续帧数递增分支。 */
	}

	/* 尚未校准或上层要求抑制活动时强制保持 IDLE。 */
	if (!input->calibrated || input->suppress_activity) {
		/* 使用当前 Baseline 更新激活参考基线。 */
		machine->activation_baseline = input->baseline;
		/* 清除本次活动记录的压力峰值。 */
		machine->peak_pressure = 0u;
		/* 清除返回空闲的连续确认帧数。 */
		machine->idle_confirm_count = 0u;
		/* 清除被抑制阶段不应保留的活动持续时间。 */
		machine->active_elapsed_frames = 0u;
		/* 清除未校准阶段不应对外输出的归一化 K。 */
		clear_normalized_k_telemetry(machine);
		/* 通过统一入口提交 IDLE 状态。 */
		commit_state(machine, SENSOR_ALGO_STATE_IDLE);
		/* 返回强制空闲后的当前状态。 */
		return machine->current_state;
	/* 结束未校准或活动抑制处理分支。 */
	}

	/* 通道仍处于 IDLE 时允许 Baseline 持续更新激活参考值。 */
	if (machine->current_state == SENSOR_ALGO_STATE_IDLE) {
		/* 将本帧 Baseline 保存为活动开始前的参考基线。 */
		machine->activation_baseline = input->baseline;
	/* 结束 IDLE 状态下的激活基线更新分支。 */
	}

	/* 使用 Raw 和锁定的激活基线计算当前非负压力。 */
	pressure = pressure_from_baseline(input->raw, machine->activation_baseline);
	/* 当前压力超过历史峰值时更新本次活动峰值。 */
	if (pressure > machine->peak_pressure) {
		/* 将本帧压力记录为新的峰值。 */
		machine->peak_pressure = pressure;
	/* 结束本次活动压力峰值更新分支。 */
	}

	/* 在本次峰值和噪声归一化下限之间选择较大值。 */
	normalization_reference = maximum_u16(machine->peak_pressure, normalization_floor);

	/* 保存状态提交前的当前状态。 */
	previous_state = machine->current_state;
	/* 根据 Raw、压力和快慢斜率计算本帧候选状态。 */
	candidate = classify_state(machine, input->raw, input->baseline, pressure, pressure_on, pressure_off, normalization_reference);

	/* 通过唯一状态写入口执行立即切换或三帧消抖切换。 */
	commit_state(machine, candidate);
	/* 恢复状态重新触发并完成消抖后，从当前 Baseline 重新建立活动参考。 */
	if (((previous_state == SENSOR_ALGO_STATE_SLOW_BACK) || (previous_state == SENSOR_ALGO_STATE_ZERO_REBASE)) &&
		/* 只有正式切换到 RISING 时才执行活动参考重建。 */
		(machine->current_state == SENSOR_ALGO_STATE_ACTIVE_RISING)) {
		/* 使用当前 Baseline 覆盖上一轮按压冻结的激活基线。 */
		machine->activation_baseline = input->baseline;
		/* 恢复状态重新触发后从零开始计算新一轮活动持续时间。 */
		machine->active_elapsed_frames = 0u;
		/* 相对新激活基线重新计算当前压力。 */
		pressure = pressure_from_baseline(input->raw, machine->activation_baseline);
		/* 使用重新计算的当前压力覆盖上一轮按压峰值。 */
		machine->peak_pressure = pressure;
		/* 使用新峰值重新计算归一化压力参考值。 */
		normalization_reference = maximum_u16(machine->peak_pressure, normalization_floor);
	/* 结束恢复状态重新触发活动参考重建分支。 */
	}

	/* 状态提交后仍为 IDLE 时不保留上一帧峰值。 */
	if (machine->current_state == SENSOR_ALGO_STATE_IDLE) {
		/* 清零峰值，使下一帧重新建立活动峰值。 */
		machine->peak_pressure = 0u;
		/* 返回 IDLE 后结束本轮活动持续时间累计。 */
		machine->active_elapsed_frames = 0u;
		/* IDLE 只维护 Raw 窗口，对外 Fast K 和 Slow K 固定输出零。 */
		clear_normalized_k_telemetry(machine);
	/* 通道正式进入激活状态后才允许计算和输出归一化 K。 */
	} else {
		/* 使用当前归一化参考值更新显示用 Fast K 和 Slow K。 */
		update_normalized_k_telemetry(machine, normalization_reference);
	/* 结束 IDLE 清零与激活态 K 更新分支。 */
	}

	/* 返回已经提交并完成消抖的当前状态。 */
	return machine->current_state;
/* 结束单帧状态机更新函数。 */
}

/* 获取状态机当前已经提交的通道状态。 */
sensor_algorithm_state_t ChannelState_Get(const channel_state_machine_t *machine) {
	/* 返回 current_state，不修改状态机数据。 */
	return machine->current_state;
/* 结束当前状态读取函数。 */
}

/* 获取快速窗口归一化 K，单位为 0.01 %/s。 */
int32_t ChannelState_GetFastNormalizedKX100(const channel_state_machine_t *machine) {
	/* Fast K 有效时返回结果，否则返回零。 */
	return machine->fast_normalized_k_valid ? machine->fast_normalized_k_x100 : 0;
/* 结束 Fast K 读取函数。 */
}

/* 获取慢速窗口归一化 K，单位为 0.01 %/s。 */
int32_t ChannelState_GetSlowNormalizedKX100(const channel_state_machine_t *machine) {
	/* Slow K 有效时返回结果，否则返回零。 */
	return machine->slow_normalized_k_valid ? machine->slow_normalized_k_x100 : 0;
/* 结束 Slow K 读取函数。 */
}
