#include "measurements.h"
#include "board_rev.h"
#include "dcdc_hs_policy.h"

#define MEAS_ADC_TIMEOUT_MS              5U
#define MEAS_ADC_VREF_V                  BOARD_VREF_V
#define MEAS_ADC_FULL_SCALE              4095.0f
#define MEAS_IIR_ALPHA                   0.20f
#define MEAS_DMA_DEPTH                   64U
#define MEAS_ADC1_CHANNELS               2U
#define MEAS_ADC2_CHANNELS               2U
#define MEAS_ADC1_DMA_LENGTH             (MEAS_DMA_DEPTH * MEAS_ADC1_CHANNELS)
#define MEAS_ADC2_DMA_LENGTH             (MEAS_DMA_DEPTH * MEAS_ADC2_CHANNELS)
#define MEAS_DMA_SENTINEL                0xFFFFU

#define MEAS_VIN_DIVIDER_RATIO           BOARD_DIVIDER_RATIO
#define MEAS_VOUT_DIVIDER_RATIO          BOARD_DIVIDER_RATIO

typedef struct {
    ADC_HandleTypeDef *hadc1;
    ADC_HandleTypeDef *hadc2;
    float vin_filt;
    float vout_filt;
    float iout_filt;
    float vbat_filt;
    float i_hs_buck_filt;
    float i_hs_boost_filt;
    HAL_StatusTypeDef last_hal_status;
    uint32_t dma_update_count;
    uint32_t last_adc1_slot;
    uint8_t last_error;
    bool filter_ready;
    bool dma_running;
    bool dma_seen_once;
    bool initialized;
} Measurements_Context_t;

static Measurements_Context_t g_meas_ctx;
static uint16_t adc1_dma_buffer[MEAS_ADC1_DMA_LENGTH];
static uint16_t adc2_dma_buffer[MEAS_ADC2_DMA_LENGTH];

enum {
    MEAS_ERR_NONE = 0U,
    MEAS_ERR_INIT_ADC1,
    MEAS_ERR_INIT_ADC2,
    MEAS_ERR_CAL_ADC1,
    MEAS_ERR_CAL_ADC2,
    MEAS_ERR_START_ADC1,
    MEAS_ERR_POLL_ADC1_R1,
    MEAS_ERR_POLL_ADC1_R2,
    MEAS_ERR_START_ADC2,
    MEAS_ERR_POLL_ADC2_R1,
    MEAS_ERR_DMA_START_ADC1,
    MEAS_ERR_DMA_START_ADC2,
    MEAS_ERR_DMA_NO_DATA
};

static float Meas_CountsToVoltage(float counts)
{
    return (counts * MEAS_ADC_VREF_V) / MEAS_ADC_FULL_SCALE;
}

static float Meas_Iir(float prev, float input)
{
    return prev + MEAS_IIR_ALPHA * (input - prev);
}

static uint32_t Meas_VoutVoltsToCounts(float volts)
{
    float counts = (volts / MEAS_VOUT_DIVIDER_RATIO) * (MEAS_ADC_FULL_SCALE / MEAS_ADC_VREF_V);

    if (counts <= 0.0f) {
        return 0U;
    }
    if (counts >= MEAS_ADC_FULL_SCALE) {
        return (uint32_t)MEAS_ADC_FULL_SCALE;
    }
    return (uint32_t)(counts + 0.5f);
}

/* AWD1 channel/filter bits need ADSTART = 0, so this runs before DMA start.
 * Thresholds start at full scale (never trips) and the IRQ stays off. */
static void Meas_ConfigVpreAwd(ADC_HandleTypeDef *hadc)
{
    ADC_TypeDef *adc = hadc->Instance;

    LL_ADC_DisableIT_AWD1(adc);
    LL_ADC_ConfigAnalogWDThresholds(adc, LL_ADC_AWD1, (uint32_t)MEAS_ADC_FULL_SCALE, 0U);
    /* No AWD filtering: measured on this board, with AWDFILT = 4 samples the
     * AWD1 flag never set (HT1 = 100 counts, data about 2000 counts), with
     * AWDFILT = 0 it set at once. A single noisy sample can only cause a
     * short, bumpless brake, never a fault. */
    LL_ADC_SetAWDFilteringConfiguration(adc, LL_ADC_AWD1, LL_ADC_AWD_FILTERING_NONE);
    LL_ADC_SetAnalogWDMonitChannels(adc, LL_ADC_AWD1, LL_ADC_AWD_CHANNEL_12_REG);
    LL_ADC_ClearFlag_AWD1(adc);
}

static void Meas_FillDmaBuffers(void)
{
    uint32_t i;

    for (i = 0U; i < MEAS_ADC1_DMA_LENGTH; ++i) {
        adc1_dma_buffer[i] = MEAS_DMA_SENTINEL;
    }

    for (i = 0U; i < MEAS_ADC2_DMA_LENGTH; ++i) {
        adc2_dma_buffer[i] = MEAS_DMA_SENTINEL;
    }
}

static bool Meas_EnsureCircularDma(ADC_HandleTypeDef *hadc)
{
    if ((hadc == NULL) || (hadc->DMA_Handle == NULL)) {
        return false;
    }

    if (hadc->DMA_Handle->Init.Mode != DMA_CIRCULAR) {
        hadc->DMA_Handle->Init.Mode = DMA_CIRCULAR;
        if (HAL_DMA_Init(hadc->DMA_Handle) != HAL_OK) {
            return false;
        }
    }

    return true;
}

/*
 * HAL_ADC_Start_DMA() arms DMA HT/TC and ADC OVR IRQs. At 500 kHz with
 * postscaler 0 that is ~31 kHz of priority-1 ISRs and can starve USART2
 * (G0 link, priority 5) into ORE. Measurements already poll DMA NDTR.
 */
static void Meas_QuietAdcIrqs(ADC_HandleTypeDef *hadc)
{
    if (hadc == NULL) {
        return;
    }

    __HAL_ADC_DISABLE_IT(hadc, ADC_IT_OVR | ADC_IT_EOC | ADC_IT_EOS);

    if (hadc->DMA_Handle != NULL) {
        __HAL_DMA_DISABLE_IT(hadc->DMA_Handle, DMA_IT_HT | DMA_IT_TC);
    }
}

static bool Meas_LatestSlot(ADC_HandleTypeDef *hadc,
                            uint32_t dma_length,
                            uint32_t channels,
                            uint32_t *slot)
{
    uint32_t remaining;
    uint32_t written;

    if ((slot == NULL) || (hadc == NULL) || (hadc->DMA_Handle == NULL) ||
        (channels == 0U)) {
        return false;
    }

    remaining = __HAL_DMA_GET_COUNTER(hadc->DMA_Handle);
    if (remaining > dma_length) {
        return false;
    }

    written = dma_length - remaining;
    if (written >= channels) {
        *slot = (written / channels) - 1U;
    } else {
        *slot = MEAS_DMA_DEPTH - 1U;
    }

    if (*slot >= MEAS_DMA_DEPTH) {
        *slot = MEAS_DMA_DEPTH - 1U;
    }

    return true;
}

static bool Meas_LatestAdc1Slot(uint32_t *slot)
{
    return Meas_LatestSlot(g_meas_ctx.hadc1,
                           MEAS_ADC1_DMA_LENGTH,
                           MEAS_ADC1_CHANNELS,
                           slot);
}

static bool Meas_LatestAdc2Slot(uint32_t *slot)
{
    return Meas_LatestSlot(g_meas_ctx.hadc2,
                           MEAS_ADC2_DMA_LENGTH,
                           MEAS_ADC2_CHANNELS,
                           slot);
}

static bool Meas_MeanChannel(const uint16_t *buf,
                             uint32_t channels,
                             uint32_t channel,
                             float *mean_counts)
{
    uint32_t i;
    uint32_t n = 0U;
    uint32_t sum = 0U;

    if ((buf == NULL) || (mean_counts == NULL) || (channel >= channels)) {
        return false;
    }

    for (i = 0U; i < MEAS_DMA_DEPTH; i++) {
        uint16_t raw = buf[(i * channels) + channel];

        if ((raw != MEAS_DMA_SENTINEL) && (raw <= (uint16_t)MEAS_ADC_FULL_SCALE)) {
            sum += raw;
            n++;
        }
    }

    if (n == 0U) {
        return false;
    }

    *mean_counts = (float)sum / (float)n;
    return true;
}

static float Meas_Ina296AmpereFromCounts(float counts)
{
    uint16_t raw;

    if (counts < 0.0f) {
        counts = 0.0f;
    } else if (counts > MEAS_ADC_FULL_SCALE) {
        counts = MEAS_ADC_FULL_SCALE;
    }

    raw = (uint16_t)(counts + 0.5f);
    return Dcdc_Ina296CountsToAmpere(raw,
                                     MEAS_ADC_VREF_V,
                                     BOARD_INA296_GAIN,
                                     BOARD_INA296_SHUNT_OHM);
}

void Measurements_Init(ADC_HandleTypeDef *hadc1, ADC_HandleTypeDef *hadc2)
{
    g_meas_ctx.hadc1 = hadc1;
    g_meas_ctx.hadc2 = hadc2;
    g_meas_ctx.vin_filt = 0.0f;
    g_meas_ctx.vout_filt = 0.0f;
    g_meas_ctx.iout_filt = 0.0f;
    g_meas_ctx.vbat_filt = 0.0f;
    g_meas_ctx.i_hs_buck_filt = 0.0f;
    g_meas_ctx.i_hs_boost_filt = 0.0f;
    g_meas_ctx.last_hal_status = HAL_OK;
    g_meas_ctx.dma_update_count = 0U;
    g_meas_ctx.last_adc1_slot = MEAS_DMA_DEPTH;
    g_meas_ctx.last_error = MEAS_ERR_NONE;
    g_meas_ctx.filter_ready = false;
    g_meas_ctx.dma_running = false;
    g_meas_ctx.dma_seen_once = false;
    g_meas_ctx.initialized = false;

    if ((hadc1 == NULL) || (hadc2 == NULL)) {
        return;
    }

    if ((hadc1->Init.NbrOfConversion != MEAS_ADC1_CHANNELS) ||
        (hadc2->Init.NbrOfConversion != MEAS_ADC2_CHANNELS)) {
        g_meas_ctx.last_error = MEAS_ERR_INIT_ADC1;
        return;
    }

    Meas_FillDmaBuffers();

    hadc1->Init.ExternalTrigConv = ADC_EXTERNALTRIG_HRTIM_TRG1;
    hadc1->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1->Init.DMAContinuousRequests = ENABLE;
    hadc1->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc2->Init.ExternalTrigConv = ADC_EXTERNALTRIG_HRTIM_TRG1;
    hadc2->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc2->Init.DMAContinuousRequests = ENABLE;
    hadc2->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;

    if (!Meas_EnsureCircularDma(hadc1)) {
        g_meas_ctx.last_error = MEAS_ERR_INIT_ADC1;
        return;
    }

    if (!Meas_EnsureCircularDma(hadc2)) {
        g_meas_ctx.last_error = MEAS_ERR_INIT_ADC2;
        return;
    }

    g_meas_ctx.last_hal_status = HAL_ADCEx_Calibration_Start(hadc1, ADC_SINGLE_ENDED);
    if (g_meas_ctx.last_hal_status != HAL_OK) {
        g_meas_ctx.last_error = MEAS_ERR_CAL_ADC1;
        return;
    }

    g_meas_ctx.last_hal_status = HAL_ADCEx_Calibration_Start(hadc2, ADC_SINGLE_ENDED);
    if (g_meas_ctx.last_hal_status != HAL_OK) {
        g_meas_ctx.last_error = MEAS_ERR_CAL_ADC2;
        return;
    }

    Meas_ConfigVpreAwd(hadc2);

    g_meas_ctx.last_hal_status = HAL_ADC_Start_DMA(hadc1,
                                                   (uint32_t *)adc1_dma_buffer,
                                                   MEAS_ADC1_DMA_LENGTH);
    if (g_meas_ctx.last_hal_status != HAL_OK) {
        g_meas_ctx.last_error = MEAS_ERR_DMA_START_ADC1;
        return;
    }

    g_meas_ctx.last_hal_status = HAL_ADC_Start_DMA(hadc2,
                                                   (uint32_t *)adc2_dma_buffer,
                                                   MEAS_ADC2_DMA_LENGTH);
    if (g_meas_ctx.last_hal_status != HAL_OK) {
        g_meas_ctx.last_error = MEAS_ERR_DMA_START_ADC2;
        return;
    }

    Meas_QuietAdcIrqs(hadc1);
    Meas_QuietAdcIrqs(hadc2);

    g_meas_ctx.dma_running = true;
    g_meas_ctx.initialized = true;
    g_meas_ctx.last_error = MEAS_ERR_NONE;
}

bool Measurements_Update(Measurements_t *meas)
{
    uint16_t raw_vout;
    uint16_t raw_vin;
    uint16_t raw_i_boost;
    uint16_t raw_i_buck;
    uint32_t adc1_slot;
    uint32_t adc2_slot;
    float vin;
    float vout;
    float i_hs_boost;
    float i_hs_buck;
    float vbat;
    float mean_i_boost;
    float mean_i_buck;
    float mean_vin;
    float mean_vout;

    if ((meas == NULL) || (!g_meas_ctx.initialized)) {
        g_meas_ctx.last_error = MEAS_ERR_INIT_ADC1;
        return false;
    }

    if ((!g_meas_ctx.dma_running) ||
        (!Meas_LatestAdc1Slot(&adc1_slot)) ||
        (!Meas_LatestAdc2Slot(&adc2_slot))) {
        g_meas_ctx.last_error = MEAS_ERR_DMA_NO_DATA;
        return false;
    }

    /* ADC1 rank1 DMA[0]: ADC_CHANNEL_4 PA3 I_OUT_BOOST (INA296A3), 6.5 cyc.
     * ADC1 rank2 DMA[1]: ADC_CHANNEL_1 PA0 ADC_VBAT VIN (51k/4.7k), 24.5 cyc.
     * ADC2 rank1 DMA[0]: ADC_CHANNEL_2 PA1 I_IN_BUCK (INA296A3), 6.5 cyc.
     * ADC2 rank2 DMA[1]: ADC_CHANNEL_12 PB2 ADC_VOUT, 24.5 cyc.
     * Currents convert first at CMP3 (mid HS-ON). I_L_MEAS / ACS37100 unused. */
    raw_i_boost = adc1_dma_buffer[(adc1_slot * MEAS_ADC1_CHANNELS) + 0U];
    raw_vin = adc1_dma_buffer[(adc1_slot * MEAS_ADC1_CHANNELS) + 1U];
    raw_i_buck = adc2_dma_buffer[(adc2_slot * MEAS_ADC2_CHANNELS) + 0U];
    raw_vout = adc2_dma_buffer[(adc2_slot * MEAS_ADC2_CHANNELS) + 1U];

    if ((raw_vout == MEAS_DMA_SENTINEL) ||
        (raw_vin == MEAS_DMA_SENTINEL) ||
        (raw_i_boost == MEAS_DMA_SENTINEL) ||
        (raw_i_buck == MEAS_DMA_SENTINEL) ||
        (raw_vout > (uint16_t)MEAS_ADC_FULL_SCALE) ||
        (raw_vin > (uint16_t)MEAS_ADC_FULL_SCALE) ||
        (raw_i_boost > (uint16_t)MEAS_ADC_FULL_SCALE) ||
        (raw_i_buck > (uint16_t)MEAS_ADC_FULL_SCALE)) {
        g_meas_ctx.last_error = MEAS_ERR_DMA_NO_DATA;
        return false;
    }

    if ((!Meas_MeanChannel(adc1_dma_buffer, MEAS_ADC1_CHANNELS, 0U, &mean_i_boost)) ||
        (!Meas_MeanChannel(adc1_dma_buffer, MEAS_ADC1_CHANNELS, 1U, &mean_vin)) ||
        (!Meas_MeanChannel(adc2_dma_buffer, MEAS_ADC2_CHANNELS, 0U, &mean_i_buck)) ||
        (!Meas_MeanChannel(adc2_dma_buffer, MEAS_ADC2_CHANNELS, 1U, &mean_vout))) {
        g_meas_ctx.last_error = MEAS_ERR_DMA_NO_DATA;
        return false;
    }

    if ((!g_meas_ctx.dma_seen_once) || (adc1_slot != g_meas_ctx.last_adc1_slot)) {
        g_meas_ctx.dma_update_count++;
        g_meas_ctx.last_adc1_slot = adc1_slot;
        g_meas_ctx.dma_seen_once = true;
    }

    vout = Meas_CountsToVoltage(mean_vout) * MEAS_VOUT_DIVIDER_RATIO;
    vin = Meas_CountsToVoltage(mean_vin) * MEAS_VIN_DIVIDER_RATIO;
    vbat = vin;
    i_hs_boost = Meas_Ina296AmpereFromCounts(mean_i_boost);
    i_hs_buck = Meas_Ina296AmpereFromCounts(mean_i_buck);

    if (!g_meas_ctx.filter_ready) {
        g_meas_ctx.vin_filt = vin;
        g_meas_ctx.vout_filt = vout;
        g_meas_ctx.i_hs_boost_filt = i_hs_boost;
        g_meas_ctx.i_hs_buck_filt = i_hs_buck;
        g_meas_ctx.iout_filt = i_hs_boost;
        g_meas_ctx.vbat_filt = vbat;
        g_meas_ctx.filter_ready = true;
    } else {
        g_meas_ctx.vin_filt = Meas_Iir(g_meas_ctx.vin_filt, vin);
        g_meas_ctx.vout_filt = Meas_Iir(g_meas_ctx.vout_filt, vout);
        g_meas_ctx.i_hs_boost_filt = Meas_Iir(g_meas_ctx.i_hs_boost_filt, i_hs_boost);
        g_meas_ctx.i_hs_buck_filt = Meas_Iir(g_meas_ctx.i_hs_buck_filt, i_hs_buck);
        g_meas_ctx.iout_filt = g_meas_ctx.i_hs_boost_filt;
        g_meas_ctx.vbat_filt = Meas_Iir(g_meas_ctx.vbat_filt, vbat);
    }

    meas->vin = g_meas_ctx.vin_filt;
    meas->vout = g_meas_ctx.vout_filt;
    meas->vout_fast = vout;
    meas->iout = g_meas_ctx.iout_filt;
    meas->vbat = g_meas_ctx.vbat_filt;
    meas->i_hs_buck = g_meas_ctx.i_hs_buck_filt;
    meas->i_hs_boost = g_meas_ctx.i_hs_boost_filt;
    meas->raw_vin = raw_vin;
    meas->raw_vout = raw_vout;
    meas->raw_iout = raw_i_boost;
    meas->raw_i_hs_buck = raw_i_buck;
    meas->raw_i_hs_boost = raw_i_boost;
    meas->valid = true;
    g_meas_ctx.last_error = MEAS_ERR_NONE;
    g_meas_ctx.last_hal_status = HAL_OK;

    return true;
}

uint8_t Measurements_GetLastError(void)
{
    return g_meas_ctx.last_error;
}

HAL_StatusTypeDef Measurements_GetLastHalStatus(void)
{
    return g_meas_ctx.last_hal_status;
}

uint32_t Measurements_GetDmaUpdateCount(void)
{
    return g_meas_ctx.dma_update_count;
}

bool Measurements_IsDmaRunning(void)
{
    return g_meas_ctx.dma_running;
}

void Measurements_VpreAwdArm(float high_v)
{
    ADC_TypeDef *adc;

    if ((!g_meas_ctx.initialized) || (g_meas_ctx.hadc2 == NULL)) {
        return;
    }

    adc = g_meas_ctx.hadc2->Instance;
    LL_ADC_ConfigAnalogWDThresholds(adc, LL_ADC_AWD1, Meas_VoutVoltsToCounts(high_v), 0U);
    LL_ADC_ClearFlag_AWD1(adc);
    LL_ADC_EnableIT_AWD1(adc);
}

void Measurements_VpreAwdSetHigh(float high_v)
{
    if ((!g_meas_ctx.initialized) || (g_meas_ctx.hadc2 == NULL)) {
        return;
    }

    LL_ADC_ConfigAnalogWDThresholds(g_meas_ctx.hadc2->Instance,
                                    LL_ADC_AWD1,
                                    Meas_VoutVoltsToCounts(high_v),
                                    0U);
}

void Measurements_VpreAwdDisarm(void)
{
    ADC_TypeDef *adc;

    if ((!g_meas_ctx.initialized) || (g_meas_ctx.hadc2 == NULL)) {
        return;
    }

    adc = g_meas_ctx.hadc2->Instance;
    LL_ADC_DisableIT_AWD1(adc);
    LL_ADC_ConfigAnalogWDThresholds(adc, LL_ADC_AWD1, (uint32_t)MEAS_ADC_FULL_SCALE, 0U);
    LL_ADC_ClearFlag_AWD1(adc);
}

bool Measurements_VpreAwdTakeIrq(void)
{
    ADC_TypeDef *adc;

    if ((!g_meas_ctx.initialized) || (g_meas_ctx.hadc2 == NULL)) {
        return false;
    }

    adc = g_meas_ctx.hadc2->Instance;
    if ((LL_ADC_IsEnabledIT_AWD1(adc) == 0U) || (LL_ADC_IsActiveFlag_AWD1(adc) == 0U)) {
        return false;
    }

    LL_ADC_DisableIT_AWD1(adc);
    LL_ADC_ClearFlag_AWD1(adc);
    return true;
}

/*
 * Mean of the newest MEAS_AWD_CONFIRM_SAMPLES VPRE samples in the ADC2 DMA
 * ring (about 8 us), for the AWD ISR to reject single-sample spikes.
 */
#define MEAS_AWD_CONFIRM_SAMPLES 4U

bool Measurements_VpreRecentMean(float *volts)
{
    uint32_t slot;
    uint32_t i;
    uint32_t n = 0U;
    uint32_t sum = 0U;

    if ((volts == NULL) || (!g_meas_ctx.initialized) || (!Meas_LatestAdc2Slot(&slot))) {
        return false;
    }

    for (i = 0U; i < MEAS_AWD_CONFIRM_SAMPLES; i++) {
        uint32_t idx = (slot + MEAS_DMA_DEPTH - i) % MEAS_DMA_DEPTH;
        uint16_t raw = adc2_dma_buffer[(idx * MEAS_ADC2_CHANNELS) + 1U];

        if ((raw != MEAS_DMA_SENTINEL) && (raw <= (uint16_t)MEAS_ADC_FULL_SCALE)) {
            sum += raw;
            n++;
        }
    }

    if (n == 0U) {
        return false;
    }

    *volts = Meas_CountsToVoltage((float)sum / (float)n) * MEAS_VOUT_DIVIDER_RATIO;
    return true;
}
