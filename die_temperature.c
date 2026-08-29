#include "die_temperature.h"

#include "cy_pdl.h"

#define DIE_TEMPERATURE_PERI_DIVIDER_NUM (4u)
#define DIE_TEMPERATURE_CLOCK_DIVIDER (29u)
#define DIE_TEMPERATURE_VREF_MV (1200u)
#define DIE_TEMPERATURE_SAMPLE_TIME (18u)

static const cy_stc_sar_channel_config_t die_temperature_channel_config = {
	.addr = CY_SAR_ADDR_SARMUX_DIE_TEMP,
	.differential = false,
	.resolution = CY_SAR_MAX_RES,
	.avgEn = true,
	.sampleTimeSel = CY_SAR_SAMPLE_TIME_0,
	.rangeIntrEn = false,
	.satIntrEn = false,
};

static const cy_stc_sar_routing_config_t die_temperature_routing_config = {
	.muxSwitch = CY_SAR_MUX_FW_TEMP_VPLUS | CY_SAR_MUX_FW_VSSA_VMINUS,
	.muxSwitchHwCtrl = CY_SAR_MUX_HW_CTRL_TEMP | CY_SAR_MUX_HW_CTRL_VSSA,
};

static int16_t die_temperature_tenth_celsius;

static const cy_stc_sar_config_t die_temperature_sar_config = {
	.vrefSel = CY_SAR_VREF_SEL_BGR,
	.vrefBypCapEn = false,
	.negSel = CY_SAR_NEG_SEL_VSSA_KELVIN,
	.negVref = CY_SAR_NEGVREF_HW,
	.boostPump = false,
	.power = CY_SAR_NORMAL_PWR,
	.sarMuxDsEn = false,
	.switchDisable = false,
	.subResolution = CY_SAR_SUB_RESOLUTION_8B,
	.leftAlign = false,
	.singleEndedSigned = true,
	.differentialSigned = true,
	.avgCnt = CY_SAR_AVG_CNT_256,
	.avgShift = true,
	.trigMode = CY_SAR_TRIGGER_MODE_FW_ONLY,
	.eosEn = false,
	.sampleTime0 = DIE_TEMPERATURE_SAMPLE_TIME,
	.sampleTime1 = DIE_TEMPERATURE_SAMPLE_TIME,
	.sampleTime2 = DIE_TEMPERATURE_SAMPLE_TIME,
	.sampleTime3 = DIE_TEMPERATURE_SAMPLE_TIME,
	.rangeThresLow = 0u,
	.rangeThresHigh = 0u,
	.rangeCond = CY_SAR_RANGE_COND_BELOW,
	.chanEn = 0u,
	.channelConfig = {
		[CY_SAR_INJ_CHANNEL] = &die_temperature_channel_config,
	},
	.routingConfig = &die_temperature_routing_config,
	.vrefMvValue = DIE_TEMPERATURE_VREF_MV,
};

void DieTemperature_Init(void) {
	Cy_SysClk_PeriphDisableDivider(CY_SYSCLK_DIV_16_BIT, DIE_TEMPERATURE_PERI_DIVIDER_NUM);
	Cy_SysClk_PeriphSetDivider(CY_SYSCLK_DIV_16_BIT, DIE_TEMPERATURE_PERI_DIVIDER_NUM, DIE_TEMPERATURE_CLOCK_DIVIDER);
	Cy_SysClk_PeriphAssignDivider(PCLK_PASS0_CLOCK_SAR, CY_SYSCLK_DIV_16_BIT, DIE_TEMPERATURE_PERI_DIVIDER_NUM);
	Cy_SysClk_PeriphEnableDivider(CY_SYSCLK_DIV_16_BIT, DIE_TEMPERATURE_PERI_DIVIDER_NUM);

	(void)Cy_SAR_Init(SAR0, &die_temperature_sar_config);
	Cy_SAR_Enable(SAR0);
}

int16_t DieTemperature_ReadTenthDegreeC(void) {
	int16_t adc_counts;

	Cy_SAR_EnableInjection(SAR0, false);
	(void)Cy_SAR_IsEndConversion(SAR0, CY_SAR_WAIT_FOR_RESULT_INJ);
	adc_counts = Cy_SAR_GetResult16(SAR0, CY_SAR_INJ_CHANNEL);

	die_temperature_tenth_celsius = Cy_SAR_CountsTo_tenthDegreeC(SAR0, CY_SAR_INJ_CHANNEL, adc_counts);
	return die_temperature_tenth_celsius;
}

int16_t DieTemperature_GetLatestTenthDegreeC(void) {
	return die_temperature_tenth_celsius;
}
