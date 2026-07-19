#include "gray_sensor/gray_sensor.h"
#include "ti_msp_dl_config.h"
#include <stddef.h>
#include <string.h>

#define GRAY_AD0_PIN GPIO_GRAY_ADDRESS_PIN_AD0_PIN
#define GRAY_AD1_PIN GPIO_GRAY_ADDRESS_PIN_AD1_PIN
#define GRAY_AD2_PIN GPIO_GRAY_ADDRESS_PIN_AD2_PIN
#define GRAY_ADDRESS_PINS (GRAY_AD0_PIN | GRAY_AD1_PIN | GRAY_AD2_PIN)

static const uint16_t g_default_white[GRAY_SENSOR_CHANNEL_COUNT] =
    GRAY_SENSOR_WHITE_VALUES;
static const uint16_t g_default_black[GRAY_SENSOR_CHANNEL_COUNT] =
    GRAY_SENSOR_BLACK_VALUES;
static uint8_t g_digital_mask = 0xFFU;

static void gray_sensor_select_channel(uint8_t channel)
{
    uint32_t set_mask = 0U;

    if ((channel & 0x01U) != 0U) {
        set_mask |= GRAY_AD0_PIN;
    }
    if ((channel & 0x02U) != 0U) {
        set_mask |= GRAY_AD1_PIN;
    }
    if ((channel & 0x04U) != 0U) {
        set_mask |= GRAY_AD2_PIN;
    }

    DL_GPIO_clearPins(GPIO_GRAY_ADDRESS_PORT, GRAY_ADDRESS_PINS);
    if (set_mask != 0U) {
        DL_GPIO_setPins(GPIO_GRAY_ADDRESS_PORT, set_mask);
    }

    delay_cycles((CPUCLK_FREQ / 1000000U) *
                 GRAY_SENSOR_ADDRESS_SETTLE_US);
}

static uint32_t gray_sensor_elapsed_cycles(uint32_t start, uint32_t now)
{
    uint32_t period = SysTick->LOAD + 1U;
    return (start >= now) ? (start - now) : (start + period - now);
}

static bool gray_sensor_adc_read_once(uint16_t *value)
{
    if (value == NULL) {
        return false;
    }

    DL_ADC12_clearInterruptStatus(
        ADC_GRAY_INST, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    DL_ADC12_enableConversions(ADC_GRAY_INST);
    DL_ADC12_startConversion(ADC_GRAY_INST);

    uint32_t start = SysTick->VAL;
    uint32_t timeout_cycles = (CPUCLK_FREQ / 1000000U) *
                              GRAY_SENSOR_ADC_TIMEOUT_US;
    while (DL_ADC12_getRawInterruptStatus(
               ADC_GRAY_INST,
               DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED) == 0U) {
        if (gray_sensor_elapsed_cycles(start, SysTick->VAL) >=
            timeout_cycles) {
            DL_ADC12_disableConversions(ADC_GRAY_INST);
            return false;
        }
    }

    *value = DL_ADC12_getMemResult(ADC_GRAY_INST, DL_ADC12_MEM_IDX_0);
    DL_ADC12_clearInterruptStatus(
        ADC_GRAY_INST, DL_ADC12_INTERRUPT_MEM0_RESULT_LOADED);
    return true;
}

void gray_sensor_init(void)
{
    DL_GPIO_clearPins(GPIO_GRAY_ADDRESS_PORT, GRAY_ADDRESS_PINS);
    g_digital_mask = 0xFFU;
}

bool gray_sensor_scan_raw(uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT])
{
    uint8_t channel;

    if (raw == NULL) {
        return false;
    }

    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        uint32_t sum = 0U;
        uint8_t sample;

        gray_sensor_select_channel(channel);
        for (sample = 0U;
             sample < GRAY_SENSOR_ADC_SAMPLES_PER_CHANNEL;
             sample++) {
            uint16_t adc_value = 0U;
            if (!gray_sensor_adc_read_once(&adc_value)) {
                memset(raw, 0, sizeof(uint16_t) * GRAY_SENSOR_CHANNEL_COUNT);
                return false;
            }
            sum += adc_value;
        }

#if GRAY_SENSOR_REVERSE_ORDER
        raw[GRAY_SENSOR_CHANNEL_COUNT - 1U - channel] =
            (uint16_t)(sum / GRAY_SENSOR_ADC_SAMPLES_PER_CHANNEL);
#else
        raw[channel] =
            (uint16_t)(sum / GRAY_SENSOR_ADC_SAMPLES_PER_CHANNEL);
#endif
    }

    return true;
}

bool gray_sensor_process(const uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT],
                         const uint16_t white[GRAY_SENSOR_CHANNEL_COUNT],
                         const uint16_t black[GRAY_SENSOR_CHANNEL_COUNT],
                         uint8_t previous_digital_mask,
                         gray_sensor_data_t *out)
{
    uint8_t channel;
    uint8_t digital = previous_digital_mask;
    uint8_t valid = 0U;

    if (raw == NULL || white == NULL || black == NULL || out == NULL) {
        return false;
    }

    memset(out, 0, sizeof(*out));
    memcpy(out->raw, raw, sizeof(out->raw));

    for (channel = 0U; channel < GRAY_SENSOR_CHANNEL_COUNT; channel++) {
        uint16_t white_value = white[channel];
        uint16_t black_value = black[channel];
        uint8_t bit = (uint8_t)(1U << channel);

        if (white_value <= black_value ||
            (uint16_t)(white_value - black_value) <
                GRAY_SENSOR_MIN_CALIBRATION_SPAN) {
            out->normalized[channel] = 0U;
            continue;
        }

        uint32_t span = (uint32_t)white_value - black_value;
        uint32_t normalized;
        if (raw[channel] <= black_value) {
            normalized = 0U;
        } else if (raw[channel] >= white_value) {
            normalized = GRAY_SENSOR_ADC_FULL_SCALE;
        } else {
            normalized = ((uint32_t)(raw[channel] - black_value) *
                          GRAY_SENSOR_ADC_FULL_SCALE) / span;
        }
        out->normalized[channel] = (uint16_t)normalized;
        valid |= bit;

        uint16_t gray_white = (uint16_t)(((uint32_t)black_value +
                                          2U * white_value) / 3U);
        uint16_t gray_black = (uint16_t)((2U * (uint32_t)black_value +
                                          white_value) / 3U);
        if (raw[channel] >= gray_white) {
            digital |= bit;
        } else if (raw[channel] <= gray_black) {
            digital &= (uint8_t)~bit;
        }
    }

    out->digital_mask = digital;
    out->valid_mask = valid;
    out->adc_ok = true;
    return (valid == 0xFFU);
}

bool gray_sensor_read(gray_sensor_data_t *out)
{
    uint16_t raw[GRAY_SENSOR_CHANNEL_COUNT];

    if (out == NULL) {
        return false;
    }
    if (!gray_sensor_scan_raw(raw)) {
        memset(out, 0, sizeof(*out));
        out->adc_ok = false;
        return false;
    }

    bool valid = gray_sensor_process(raw, g_default_white, g_default_black,
                                     g_digital_mask, out);
    g_digital_mask = out->digital_mask;
    return valid;
}

const uint16_t *gray_sensor_default_white(void)
{
    return g_default_white;
}

const uint16_t *gray_sensor_default_black(void)
{
    return g_default_black;
}
