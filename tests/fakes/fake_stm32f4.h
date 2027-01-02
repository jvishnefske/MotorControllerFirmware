/*
 * Host stand-in for the parts of the STM32F4 HAL and CMSIS device header
 * that signalProcessing/src/cppmain.cpp uses. Registers are plain structs
 * and HAL calls are recorded in fake_hal_state() (fake_hal.cpp). Only what
 * cppmain.cpp needs; the firmware build uses the real HAL in Drivers/.
 */
#ifndef FAKE_STM32F4_H
#define FAKE_STM32F4_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;

typedef struct {
    volatile uint32_t BSRR;
} GPIO_TypeDef;
typedef struct {
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
} TIM_TypeDef;

/* The fake GPIO ports' registers (fake_hal.cpp). */
GPIO_TypeDef *fake_gpio_e(void);
GPIO_TypeDef *fake_gpio_f(void);
GPIO_TypeDef *fake_gpio_g(void);
#define GPIOE (fake_gpio_e())
#define GPIOF (fake_gpio_f())
#define GPIOG (fake_gpio_g())

#define GPIO_PIN_1 0x0002U
#define GPIO_PIN_13 0x2000U
#define GPIO_PIN_14 0x4000U
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;

#define TIM_CHANNEL_1 0x00000000U
#define TIM_CHANNEL_2 0x00000004U
#define TIM_CHANNEL_3 0x00000008U
#define TIM_CHANNEL_4 0x0000000CU
#define TIM_COUNTERMODE_CENTERALIGNED1 0x00000020U
#define TIM_OCMODE_PWM1 0x00000060U
#define TIM_OCPOLARITY_HIGH 0x00000000U
#define TIM_OCNPOLARITY_HIGH 0x00000000U
#define TIM_OCFAST_DISABLE 0x00000000U
#define TIM_OCIDLESTATE_RESET 0x00000000U
#define TIM_OCNIDLESTATE_RESET 0x00000000U

typedef struct {
    uint32_t Prescaler;
    uint32_t CounterMode;
    uint32_t Period;
    uint32_t ClockDivision;
    uint32_t RepetitionCounter;
    uint32_t AutoReloadPreload;
} TIM_Base_InitTypeDef;
typedef struct {
    TIM_TypeDef *Instance;
    TIM_Base_InitTypeDef Init;
} TIM_HandleTypeDef;
typedef struct {
    uint32_t OCMode;
    uint32_t Pulse;
    uint32_t OCPolarity;
    uint32_t OCNPolarity;
    uint32_t OCFastMode;
    uint32_t OCIdleState;
    uint32_t OCNIdleState;
} TIM_OC_InitTypeDef;
typedef struct {
    uint32_t unused;
} ADC_HandleTypeDef;
typedef struct {
    uint32_t unused;
} CAN_HandleTypeDef;
typedef struct {
    uint32_t unused;
} I2C_HandleTypeDef;
typedef struct {
    uint32_t unused;
} IWDG_HandleTypeDef;
typedef struct {
    uint32_t unused;
} SPI_HandleTypeDef;
typedef struct {
    uint32_t unused;
} UART_HandleTypeDef;

/* As in stm32f4xx_hal_tim.h. */
#define __HAL_TIM_SET_COMPARE(handle, channel, compare)                                                              \
    (((channel) == TIM_CHANNEL_1)   ? ((handle)->Instance->CCR1 = (compare))                                         \
     : ((channel) == TIM_CHANNEL_2) ? ((handle)->Instance->CCR2 = (compare))                                         \
     : ((channel) == TIM_CHANNEL_3) ? ((handle)->Instance->CCR3 = (compare))                                         \
                                    : ((handle)->Instance->CCR4 = (compare)))

HAL_StatusTypeDef HAL_TIM_PWM_DeInit(TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_PWM_Init(const TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *htim, const TIM_OC_InitTypeDef *config,
                                            uint32_t channel);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel);
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *hadc, uint32_t *data, uint32_t length);
HAL_StatusTypeDef HAL_ADC_Start_IT(ADC_HandleTypeDef *hadc);
void HAL_GPIO_WritePin(const GPIO_TypeDef *port, uint16_t pin, GPIO_PinState pin_state);
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *hspi, uint8_t *data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *hiwdg);

/* What the fake records. */
typedef struct {
    int pwm_inits;
    int pwm_deinits;
    int base_inits;
    TIM_OC_InitTypeDef channel_config[4];
    int channel_configs;
    uint32_t started_channels; /* bit n: TIM_CHANNEL_(n+1) started */
    TIM_HandleTypeDef last_timer;
    int adc_dma_starts;
    uint32_t adc_dma_length;
    int adc_it_starts;
    uint32_t gpio_f_state;
    uint32_t gpio_g_state;
    int gpio_writes;
    int spi_inits;
    int spi_bytes;
    int spi_transmits;
    int watchdog_refreshes;
    /* After this many watchdog refreshes, at_refresh_limit runs; it must
       end the program, since cppmain() never returns. 0: no limit. */
    int refresh_limit;
    void (*at_refresh_limit)(void);
} fake_hal_t;

/* What the fake has recorded since fake_hal_reset(). */
fake_hal_t *fake_hal_state(void);
void fake_hal_reset(void);

#ifdef __cplusplus
}
#endif

#endif
