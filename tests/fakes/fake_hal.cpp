// The recording fake HAL: see fake_stm32f4.h.
#include <cstdio>
#include <cstdlib>

#include "fake_stm32f4.h"

namespace {

/** The fake's registers and record, one of each for the whole program. */
struct FakeState {
    GPIO_TypeDef gpio_e{};
    GPIO_TypeDef gpio_f{};
    GPIO_TypeDef gpio_g{};
    fake_hal_t hal{};
};

FakeState &state() {
    static FakeState fake;
    return fake;
}

uint32_t channel_bit(uint32_t channel) { return 1U << (channel / 4U); }

} // namespace

extern "C" {

GPIO_TypeDef *fake_gpio_e(void) { return &state().gpio_e; }
GPIO_TypeDef *fake_gpio_f(void) { return &state().gpio_f; }
GPIO_TypeDef *fake_gpio_g(void) { return &state().gpio_g; }
fake_hal_t *fake_hal_state(void) { return &state().hal; }

void fake_hal_reset(void) { state() = FakeState{}; }

HAL_StatusTypeDef HAL_TIM_PWM_DeInit(TIM_HandleTypeDef *) {
    state().hal.pwm_deinits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(const TIM_HandleTypeDef *htim) {
    state().hal.pwm_inits++;
    state().hal.last_timer = *htim;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *) {
    state().hal.base_inits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *, const TIM_OC_InitTypeDef *config, uint32_t channel) {
    state().hal.channel_config[channel / 4U] = *config;
    state().hal.channel_configs++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t channel) {
    state().hal.started_channels |= channel_bit(channel);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *, uint32_t *, uint32_t length) {
    state().hal.adc_dma_starts++;
    state().hal.adc_dma_length = length;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start_IT(ADC_HandleTypeDef *) {
    state().hal.adc_it_starts++;
    return HAL_OK;
}

void HAL_GPIO_WritePin(const GPIO_TypeDef *port, uint16_t pin, GPIO_PinState pin_state) {
    uint32_t *bits = port == &state().gpio_f ? &state().hal.gpio_f_state : &state().hal.gpio_g_state;
    if (pin_state == GPIO_PIN_SET) {
        *bits |= pin;
    } else {
        *bits &= ~static_cast<uint32_t>(pin);
    }
    state().hal.gpio_writes++;
}

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *) {
    state().hal.spi_inits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, uint8_t *, uint16_t size, uint32_t) {
    state().hal.spi_transmits++;
    state().hal.spi_bytes += size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *) {
    state().hal.watchdog_refreshes++;
    if (state().hal.refresh_limit > 0 && state().hal.watchdog_refreshes >= state().hal.refresh_limit) {
        if (state().hal.at_refresh_limit != nullptr) {
            state().hal.at_refresh_limit();
        }
        std::fputs("refresh limit reached but the program was not ended\n", stderr);
        std::exit(EXIT_FAILURE);
    }
    return HAL_OK;
}

} // extern "C"
