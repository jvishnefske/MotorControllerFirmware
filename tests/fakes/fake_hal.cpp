// The recording fake HAL: see fake_stm32f4.h.
#include <cstdio>
#include <cstdlib>

#include "fake_stm32f4.h"

GPIO_TypeDef fake_gpio_e;
GPIO_TypeDef fake_gpio_f;
GPIO_TypeDef fake_gpio_g;
fake_hal_t fake_hal;

namespace {
uint32_t channel_bit(uint32_t channel) { return 1U << (channel / 4U); }
} // namespace

extern "C" {

void fake_hal_reset(void) {
    fake_hal = fake_hal_t{};
    fake_gpio_e = GPIO_TypeDef{};
    fake_gpio_f = GPIO_TypeDef{};
    fake_gpio_g = GPIO_TypeDef{};
}

HAL_StatusTypeDef HAL_TIM_PWM_DeInit(TIM_HandleTypeDef *) {
    fake_hal.pwm_deinits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *htim) {
    fake_hal.pwm_inits++;
    fake_hal.last_timer = *htim;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *) {
    fake_hal.base_inits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *, TIM_OC_InitTypeDef *config, uint32_t channel) {
    fake_hal.channel_config[channel / 4U] = *config;
    fake_hal.channel_configs++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *, uint32_t channel) {
    fake_hal.started_channels |= channel_bit(channel);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *, uint32_t *, uint32_t length) {
    fake_hal.adc_dma_starts++;
    fake_hal.adc_dma_length = length;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start_IT(ADC_HandleTypeDef *) {
    fake_hal.adc_it_starts++;
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state) {
    uint32_t *bits = port == &fake_gpio_f ? &fake_hal.gpio_f_state : &fake_hal.gpio_g_state;
    if (state == GPIO_PIN_SET) {
        *bits |= pin;
    } else {
        *bits &= ~static_cast<uint32_t>(pin);
    }
    fake_hal.gpio_writes++;
}

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *) {
    fake_hal.spi_inits++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *, uint8_t *, uint16_t size, uint32_t) {
    fake_hal.spi_transmits++;
    fake_hal.spi_bytes += size;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *) {
    fake_hal.watchdog_refreshes++;
    if (fake_hal.refresh_limit > 0 && fake_hal.watchdog_refreshes >= fake_hal.refresh_limit) {
        if (fake_hal.at_refresh_limit != nullptr) {
            fake_hal.at_refresh_limit();
        }
        std::fputs("refresh limit reached but the program was not ended\n", stderr);
        std::exit(EXIT_FAILURE);
    }
    return HAL_OK;
}

} // extern "C"
