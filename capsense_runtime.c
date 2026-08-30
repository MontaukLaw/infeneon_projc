#include "capsense_runtime.h"

#include "cy_pdl.h"
#include "cycfg_capsense.h"
#include <string.h>

#define CAPSENSE_RUNTIME_STORAGE_ADDRESS (0x0001FE00u)
#define CAPSENSE_RUNTIME_STORAGE_VERSION (1u)
#define CAPSENSE_RUNTIME_STORAGE_DATA_SIZE (8u)
#define CAPSENSE_RUNTIME_STORAGE_CHECKSUM_OFFSET (8u)

static volatile uint16_t pending_nsub;
static volatile bool capsense_nsub_update_pending;
static volatile uint8_t pending_cref;
static volatile bool capsense_cref_update_pending;
static capsense_runtime_nsub_status_t nsub_status;
static capsense_runtime_cref_status_t cref_status;
static uint32_t scan_start_cycles;
static uint32_t scan_time_us;
static uint32_t scan_fps_milli;
static bool scan_timing_active;
static bool baseline_update_pending;
static cy_capsense_status_t baseline_status;
static uint32_t persistence_status;
static bool persistent_config_loaded;

static const uint32_t comp_cdac_param_ids[CAPSENSE_RUNTIME_MATRIX_SENSOR_COUNT] = {
	CY_CAPSENSE_MATRIXBUTTONS0_RX0_TX0_CDAC_COMP0_PARAM_ID,
	CY_CAPSENSE_MATRIXBUTTONS0_RX0_TX1_CDAC_COMP0_PARAM_ID,
	CY_CAPSENSE_MATRIXBUTTONS0_RX1_TX0_CDAC_COMP0_PARAM_ID,
	CY_CAPSENSE_MATRIXBUTTONS0_RX1_TX1_CDAC_COMP0_PARAM_ID,
};

static uint32_t *matrix_slot_register(uint32_t sensor_index, uint32_t register_index) {
	uint32_t slot = CY_CAPSENSE_MATRIXBUTTONS0_FIRST_SLOT_ID_VALUE + sensor_index;
	return &cy_capsense_context.ptrSensorFrameContext[
		(slot * CY_CAPSENSE_SENSOR_FRAME_SIZE) + register_index];
}

static void invalidate_repeat_scan(void) {
	cy_capsense_context.ptrInternalContext->repeatScanEn = CY_CAPSENSE_DISABLE;
	cy_capsense_context.ptrCommonContext->status &= (uint32_t)~CY_CAPSENSE_MW_STATE_WD_SCAN_MASK;
}

static uint32_t storage_checksum(const uint8_t *data, uint32_t size) {
	uint32_t checksum = 2166136261u;
	uint32_t index;

	for (index = 0u; index < size; index++) {
		checksum ^= data[index];
		checksum *= 16777619u;
	}
	return checksum;
}

#if 0 /* Temporarily disable loading Nsub/Cref from Flash at startup. */
static bool load_persistent_config(uint16_t *nsub, uint8_t *cref) {
	const volatile uint8_t *storage = (const volatile uint8_t *)CAPSENSE_RUNTIME_STORAGE_ADDRESS;
	uint8_t data[CAPSENSE_RUNTIME_STORAGE_DATA_SIZE];
	uint32_t checksum;
	uint32_t stored_checksum;
	uint32_t index;

	for (index = 0u; index < sizeof(data); index++) {
		data[index] = storage[index];
	}
	if ((data[0u] != 'C') || (data[1u] != 'S') || (data[2u] != 'R') || (data[3u] != 'T') ||
	    (data[4u] != CAPSENSE_RUNTIME_STORAGE_VERSION)) {
		return false;
	}
	*nsub = (uint16_t)((uint16_t)data[5u] | ((uint16_t)data[6u] << 8u));
	*cref = data[7u];
	if ((*nsub < CAPSENSE_RUNTIME_NSUB_MIN) || (*nsub > CAPSENSE_RUNTIME_NSUB_MAX) ||
	    (*cref < CAPSENSE_RUNTIME_CREF_MIN) || (*cref > CAPSENSE_RUNTIME_CREF_MAX)) {
		return false;
	}
	stored_checksum = (uint32_t)storage[CAPSENSE_RUNTIME_STORAGE_CHECKSUM_OFFSET] |
		((uint32_t)storage[CAPSENSE_RUNTIME_STORAGE_CHECKSUM_OFFSET + 1u] << 8u) |
		((uint32_t)storage[CAPSENSE_RUNTIME_STORAGE_CHECKSUM_OFFSET + 2u] << 16u) |
		((uint32_t)storage[CAPSENSE_RUNTIME_STORAGE_CHECKSUM_OFFSET + 3u] << 24u);
	checksum = storage_checksum(data, sizeof(data));
	return checksum == stored_checksum;
}
#endif

static uint32_t save_persistent_config(uint16_t nsub, uint8_t cref) {
	uint32_t row_data[CY_FLASH_SIZEOF_ROW / sizeof(uint32_t)];
	uint8_t *data = (uint8_t *)row_data;
	uint32_t checksum;
	uint32_t index;

	memset(data, 0xFF, CY_FLASH_SIZEOF_ROW);
	data[0u] = 'C';
	data[1u] = 'S';
	data[2u] = 'R';
	data[3u] = 'T';
	data[4u] = CAPSENSE_RUNTIME_STORAGE_VERSION;
	data[5u] = (uint8_t)nsub;
	data[6u] = (uint8_t)(nsub >> 8u);
	data[7u] = cref;
	checksum = storage_checksum(data, CAPSENSE_RUNTIME_STORAGE_DATA_SIZE);
	for (index = 0u; index < sizeof(checksum); index++) {
		data[CAPSENSE_RUNTIME_STORAGE_CHECKSUM_OFFSET + index] = (uint8_t)(checksum >> (index * 8u));
	}
	return (uint32_t)Cy_Flash_WriteRow(CAPSENSE_RUNTIME_STORAGE_ADDRESS, row_data);
}

static void sync_matrix_buttons_nsub_frames(uint16_t nsub) {
	uint32_t slot;
	uint32_t encoded_nsub = ((uint32_t)nsub - 1u) << MSCLP_SNS_SNS_SCAN_CTL_NUM_SUB_CONVS_Pos;
	uint32_t *scan_ctl;

	for (slot = CY_CAPSENSE_MATRIXBUTTONS0_FIRST_SLOT_ID_VALUE;
	     slot < (CY_CAPSENSE_MATRIXBUTTONS0_FIRST_SLOT_ID_VALUE + CY_CAPSENSE_MATRIXBUTTONS0_NUM_SLOTS_VALUE);
	     slot++) {
		scan_ctl = &cy_capsense_context.ptrSensorFrameContext[
			(slot * CY_CAPSENSE_SENSOR_FRAME_SIZE) + CY_CAPSENSE_SNS_SCAN_CTL_INDEX];
		*scan_ctl &= ~MSCLP_SNS_SNS_SCAN_CTL_NUM_SUB_CONVS_Msk;
		*scan_ctl |= encoded_nsub & MSCLP_SNS_SNS_SCAN_CTL_NUM_SUB_CONVS_Msk;
	}
}

static void sync_matrix_buttons_cref_frames(uint8_t cref) {
	uint32_t sensor_index;
	uint32_t *cdac_ctl;

	for (sensor_index = 0u; sensor_index < CAPSENSE_RUNTIME_MATRIX_SENSOR_COUNT; sensor_index++) {
		cdac_ctl = matrix_slot_register(sensor_index, CY_CAPSENSE_SNS_CDAC_CTL_INDEX);
		*cdac_ctl &= ~MSCLP_SNS_SNS_CDAC_CTL_SEL_RE_Msk;
		*cdac_ctl |= (uint32_t)cref << MSCLP_SNS_SNS_CDAC_CTL_SEL_RE_Pos;
	}
}

void CapSenseRuntime_Init(void) {
	uint32_t actual_nsub = 0u;
#if 0 /* Temporarily disable loading Nsub/Cref from Flash at startup. */
	uint16_t stored_nsub;
	uint8_t stored_cref;
#endif

	nsub_status.get_status = Cy_CapSense_GetParam(
		CY_CAPSENSE_MATRIXBUTTONS0_NUM_SUBCONVERSIONS_PARAM_ID,
		&actual_nsub,
		&cy_capsense_tuner,
		&cy_capsense_context);
	nsub_status.actual_nsub = (uint16_t)actual_nsub;
	nsub_status.requested_nsub = nsub_status.actual_nsub;
	nsub_status.set_status = CY_CAPSENSE_STATUS_SUCCESS;
	pending_nsub = nsub_status.actual_nsub;
	capsense_nsub_update_pending = false;

	actual_nsub = 0u;
	cref_status.get_status = Cy_CapSense_GetParam(
		CY_CAPSENSE_MATRIXBUTTONS0_CDAC_REF0_PARAM_ID,
		&actual_nsub,
		&cy_capsense_tuner,
		&cy_capsense_context);
	cref_status.actual_cref = (uint8_t)actual_nsub;
	cref_status.requested_cref = cref_status.actual_cref;
	cref_status.set_status = CY_CAPSENSE_STATUS_SUCCESS;
	pending_cref = cref_status.actual_cref;
	capsense_cref_update_pending = false;
	persistence_status = (uint32_t)CY_FLASH_DRV_SUCCESS;
	persistent_config_loaded = false;
#if 0 /* Use the generated CapSense configuration instead of persisted values. */
	persistent_config_loaded = load_persistent_config(&stored_nsub, &stored_cref);
#endif
	baseline_status = CY_CAPSENSE_STATUS_SUCCESS;
	baseline_update_pending = false;
#if 0 /* Temporarily disable applying persisted Nsub/Cref values. */
	if (persistent_config_loaded) {
		nsub_status.requested_nsub = stored_nsub;
		nsub_status.set_status = Cy_CapSense_SetParam(CY_CAPSENSE_MATRIXBUTTONS0_NUM_SUBCONVERSIONS_PARAM_ID, stored_nsub, &cy_capsense_tuner, &cy_capsense_context);
		nsub_status.get_status = Cy_CapSense_GetParam(CY_CAPSENSE_MATRIXBUTTONS0_NUM_SUBCONVERSIONS_PARAM_ID, &actual_nsub, &cy_capsense_tuner, &cy_capsense_context);
		nsub_status.actual_nsub = (uint16_t)actual_nsub;
		cref_status.requested_cref = stored_cref;
		cref_status.set_status = Cy_CapSense_SetParam(CY_CAPSENSE_MATRIXBUTTONS0_CDAC_REF0_PARAM_ID, stored_cref, &cy_capsense_tuner, &cy_capsense_context);
		cref_status.get_status = Cy_CapSense_GetParam(CY_CAPSENSE_MATRIXBUTTONS0_CDAC_REF0_PARAM_ID, &actual_nsub, &cy_capsense_tuner, &cy_capsense_context);
		cref_status.actual_cref = (uint8_t)actual_nsub;
		if ((nsub_status.set_status == CY_CAPSENSE_STATUS_SUCCESS) && (nsub_status.get_status == CY_CAPSENSE_STATUS_SUCCESS) &&
		    (cref_status.set_status == CY_CAPSENSE_STATUS_SUCCESS) && (cref_status.get_status == CY_CAPSENSE_STATUS_SUCCESS)) {
			sync_matrix_buttons_nsub_frames(nsub_status.actual_nsub);
			sync_matrix_buttons_cref_frames(cref_status.actual_cref);
			invalidate_repeat_scan();
			(void)Cy_CapSense_InitializeMaxRaw(CY_CAPSENSE_MATRIXBUTTONS0_WDGT_ID, &cy_capsense_context);
			baseline_update_pending = true;
		}
	}
#endif

	Cy_SysTick_Init(CY_SYSTICK_CLOCK_SOURCE_CLK_CPU, 0x00FFFFFFu);
	Cy_SysTick_DisableInterrupt();
	scan_timing_active = false;
}

bool CapSenseRuntime_RequestNsub(uint16_t nsub) {
	nsub_status.requested_nsub = nsub;
	if ((nsub < CAPSENSE_RUNTIME_NSUB_MIN) || (nsub > CAPSENSE_RUNTIME_NSUB_MAX)) {
		nsub_status.set_status = CY_CAPSENSE_STATUS_BAD_PARAM;
		return false;
	}

	pending_nsub = nsub;
	capsense_nsub_update_pending = true;
	return true;
}

bool CapSenseRuntime_RequestCref(uint8_t cref) {
	cref_status.requested_cref = cref;
	if ((cref < CAPSENSE_RUNTIME_CREF_MIN) || (cref > CAPSENSE_RUNTIME_CREF_MAX)) {
		cref_status.set_status = CY_CAPSENSE_STATUS_BAD_PARAM;
		return false;
	}

	pending_cref = cref;
	capsense_cref_update_pending = true;
	return true;
}

void CapSenseRuntime_ApplyPending(void) {
	uint16_t requested_nsub;
	uint32_t actual_nsub = nsub_status.actual_nsub;
	uint8_t requested_cref;
	uint32_t actual_cref = cref_status.actual_cref;
	bool config_changed = false;
	bool measurement_timing_changed = false;

	if (CY_CAPSENSE_NOT_BUSY != Cy_CapSense_IsBusy(&cy_capsense_context)) {
		return;
	}

	if (capsense_nsub_update_pending) {
		requested_nsub = pending_nsub;
		capsense_nsub_update_pending = false;
		nsub_status.set_status = Cy_CapSense_SetParam(
			CY_CAPSENSE_MATRIXBUTTONS0_NUM_SUBCONVERSIONS_PARAM_ID,
			requested_nsub,
			&cy_capsense_tuner,
			&cy_capsense_context);
		nsub_status.get_status = Cy_CapSense_GetParam(
			CY_CAPSENSE_MATRIXBUTTONS0_NUM_SUBCONVERSIONS_PARAM_ID,
			&actual_nsub,
			&cy_capsense_tuner,
			&cy_capsense_context);
		nsub_status.actual_nsub = (uint16_t)actual_nsub;

		if ((CY_CAPSENSE_STATUS_SUCCESS == nsub_status.set_status) &&
		    (CY_CAPSENSE_STATUS_SUCCESS == nsub_status.get_status)) {
			sync_matrix_buttons_nsub_frames(nsub_status.actual_nsub);
			invalidate_repeat_scan();
			config_changed = true;
			measurement_timing_changed = true;
		}
	}

	if (capsense_cref_update_pending) {
		requested_cref = pending_cref;
		capsense_cref_update_pending = false;
		cref_status.set_status = Cy_CapSense_SetParam(
			CY_CAPSENSE_MATRIXBUTTONS0_CDAC_REF0_PARAM_ID,
			requested_cref,
			&cy_capsense_tuner,
			&cy_capsense_context);
		cref_status.get_status = Cy_CapSense_GetParam(
			CY_CAPSENSE_MATRIXBUTTONS0_CDAC_REF0_PARAM_ID,
			&actual_cref,
			&cy_capsense_tuner,
			&cy_capsense_context);
		cref_status.actual_cref = (uint8_t)actual_cref;

		if ((CY_CAPSENSE_STATUS_SUCCESS == cref_status.set_status) &&
		    (CY_CAPSENSE_STATUS_SUCCESS == cref_status.get_status)) {
			sync_matrix_buttons_cref_frames(cref_status.actual_cref);
			invalidate_repeat_scan();
			config_changed = true;
		}
	}

	if (config_changed) {
		if (measurement_timing_changed) {
			(void)Cy_CapSense_InitializeMaxRaw(CY_CAPSENSE_MATRIXBUTTONS0_WDGT_ID, &cy_capsense_context);
		}
		persistence_status = save_persistent_config(nsub_status.actual_nsub, cref_status.actual_cref);
		persistent_config_loaded = persistence_status == (uint32_t)CY_FLASH_DRV_SUCCESS;
		baseline_update_pending = true;
	}
}

void CapSenseRuntime_GetNsubStatus(capsense_runtime_nsub_status_t *status) {
	*status = nsub_status;
}

void CapSenseRuntime_GetCrefStatus(capsense_runtime_cref_status_t *status) {
	*status = cref_status;
}

void CapSenseRuntime_GetConfig(capsense_runtime_config_t *config) {
	uint32_t value;
	uint32_t sensor_index;
	uint32_t frame_value;
	cy_capsense_status_t status = CY_CAPSENSE_STATUS_SUCCESS;

	status |= Cy_CapSense_GetParam(CY_CAPSENSE_MATRIXBUTTONS0_NUM_SUBCONVERSIONS_PARAM_ID, &value, &cy_capsense_tuner, &cy_capsense_context);
	config->measurement_nsub = (uint16_t)value;
	frame_value = *matrix_slot_register(0u, CY_CAPSENSE_SNS_SCAN_CTL_INDEX);
	config->hardware_nsub = (uint16_t)(((frame_value & MSCLP_SNS_SNS_SCAN_CTL_NUM_SUB_CONVS_Msk) >> MSCLP_SNS_SNS_SCAN_CTL_NUM_SUB_CONVS_Pos) + 1u);
	config->init_nsub = cy_capsense_context.ptrInternalContext->numFineInitCycles;

	status |= Cy_CapSense_GetParam(CY_CAPSENSE_MATRIXBUTTONS0_CDAC_REF0_PARAM_ID, &value, &cy_capsense_tuner, &cy_capsense_context);
	config->ref_cdac = (uint8_t)value;
	frame_value = *matrix_slot_register(0u, CY_CAPSENSE_SNS_CDAC_CTL_INDEX);
	config->hardware_ref_cdac = (uint8_t)((frame_value & MSCLP_SNS_SNS_CDAC_CTL_SEL_RE_Msk) >> MSCLP_SNS_SNS_CDAC_CTL_SEL_RE_Pos);

	for (sensor_index = 0u; sensor_index < CAPSENSE_RUNTIME_MATRIX_SENSOR_COUNT; sensor_index++) {
		status |= Cy_CapSense_GetParam(comp_cdac_param_ids[sensor_index], &value, &cy_capsense_tuner, &cy_capsense_context);
		config->comp_cdac[sensor_index] = (uint8_t)value;
		frame_value = *matrix_slot_register(sensor_index, CY_CAPSENSE_SNS_CDAC_CTL_INDEX);
		config->hardware_comp_cdac[sensor_index] = (uint8_t)((frame_value & MSCLP_SNS_SNS_CDAC_CTL_SEL_CO_Msk) >> MSCLP_SNS_SNS_CDAC_CTL_SEL_CO_Pos);
	}

	status |= Cy_CapSense_GetParam(CY_CAPSENSE_MATRIXBUTTONS0_TX_CLK_PARAM_ID, &value, &cy_capsense_tuner, &cy_capsense_context);
	config->sense_clk_div = (uint16_t)value;
	frame_value = *matrix_slot_register(0u, CY_CAPSENSE_SNS_CTL_INDEX);
	config->hardware_sense_clk_div = (uint16_t)(((frame_value & MSCLP_SNS_SNS_CTL_SENSE_DIV_Msk) >> MSCLP_SNS_SNS_CTL_SENSE_DIV_Pos) + 1u);
	status |= Cy_CapSense_GetParam(CY_CAPSENSE_MATRIXBUTTONS0_MAX_RAW_COUNT_PARAM_ID, &value, &cy_capsense_tuner, &cy_capsense_context);
	config->max_count = (uint16_t)value;

	config->smartsense_enabled = (uint8_t)CY_CAPSENSE_SMARTSENSE_EN;
	config->auto_calibration_enabled = (uint8_t)CY_CAPSENSE_CSX_CALIBRATION_EN;
	config->capsense_busy = (uint8_t)Cy_CapSense_IsBusy(&cy_capsense_context);
	config->scan_time_us = scan_time_us;
	config->fps_milli = scan_fps_milli;
	config->get_status = status;
	config->persistence_status = persistence_status;
	config->persistent_config_loaded = persistent_config_loaded ? 1u : 0u;
	config->baseline_status = baseline_status;
	config->baseline_update_pending = baseline_update_pending ? 1u : 0u;
}

void CapSenseRuntime_MarkScanStarted(void) {
	scan_start_cycles = Cy_SysTick_GetValue();
	scan_timing_active = true;
}

void CapSenseRuntime_MarkScanComplete(void) {
	uint32_t end_cycles;
	uint32_t elapsed_cycles;

	if (!scan_timing_active) {
		return;
	}

	end_cycles = Cy_SysTick_GetValue();
	if (scan_start_cycles >= end_cycles) {
		elapsed_cycles = scan_start_cycles - end_cycles;
	} else {
		elapsed_cycles = scan_start_cycles + 0x01000000u - end_cycles;
	}
	scan_time_us = elapsed_cycles / (CY_CAPSENSE_CPU_CLK / 1000000u);
	scan_fps_milli = (scan_time_us == 0u) ? 0u : (1000000000u / scan_time_us);
	scan_timing_active = false;
}

bool CapSenseRuntime_UpdateBaselineIfPending(void) {
	uint32_t widget_id;

	if (!baseline_update_pending) {
		return false;
	}
	baseline_update_pending = false;
	for (widget_id = 0u; widget_id < CY_CAPSENSE_TOTAL_WIDGET_COUNT; widget_id++) {
		Cy_CapSense_PreProcessWidget(widget_id, &cy_capsense_context);
	}
#if (CY_CAPSENSE_DISABLE != CY_CAPSENSE_RAWCOUNT_FILTER_EN)
	Cy_CapSense_InitializeAllFilters(&cy_capsense_context);
#endif
	baseline_status = Cy_CapSense_InitializeAllBaselines(&cy_capsense_context);
	return baseline_status == CY_CAPSENSE_STATUS_SUCCESS;
}
