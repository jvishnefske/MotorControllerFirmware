// signalProcessing/src/cppmain.cpp, included whole so that the classes in
// its namespace motor can be tested, against the fake HAL in fakes/
// (built for the host with the in-tree CMSIS-DSP in its plain-C mode).
// The last test runs cppmain() itself, which never returns: the fake
// watchdog ends the program after one pass over the test signal.
#include <bitset>
#include <cmath>
#include <cstdlib>

#include "check.h"
// The classes under test live in cppmain.cpp, so the file itself is
// compiled into this test.
#include "cppmain.cpp"
#include "ChainableObserver.h"

namespace {

using motor::ADCDriver;
using motor::AdcDriver;
using motor::LedPatern;
using motor::NokiaLcd;
using motor::ThreePhasePwm;

Checker &expect() {
    static Checker checker;
    return checker;
}

constexpr uint32_t period = 1050; // 42 MHz / 40 kHz, as ThreePhasePwm::m_period

void test_math() {
    bool ok = true;
    for (int i = -100; i <= 100; i++) {
        const float x = static_cast<float>(i) / 10.0F;
        ok = ok && std::fabs(math::sin(x) - std::sin(x)) < 1e-4F && std::fabs(math::cos(x) - std::cos(x)) < 1e-4F;
    }
    expect()(ok, "the continued-fraction sin and cos match the library's from -10 to 10 rad");
}

void test_angle_tracker() {
    AngleTracker tracker;
    expect()(tracker.get() == 0.0F, "starts at 0");
    expect()(std::fabs(tracker.set(1.0F) - 1.0F) < 1e-5F, "follows a small step");
    expect()(std::fabs(tracker.set(3.0F) - 3.0F) < 1e-5F, "and another");
    // -3 rad is 0.28 rad on from 3 rad going forward round the circle.
    expect()(std::fabs(tracker.set(-3.0F) - (2.0F * constants::pi - 3.0F)) < 1e-4F, "unwraps across +pi");
    expect()(std::fabs(tracker.set(3.0F) - 3.0F) < 1e-4F, "and back");
    AngleTracker backwards(-3.0F);
    expect()(std::fabs(backwards.set(3.0F) - (3.0F - 2.0F * constants::pi)) < 1e-4F, "unwraps across -pi");
}

void test_led_pattern() {
    fake_hal_reset();
    LedPatern pattern{};
    bool ok = true;
    for (int i = 0; i < 300; i++) {
        pattern();
        const uint32_t bsrr = GPIOE->BSRR;
        const uint32_t set = bsrr & 0xffU;
        const uint32_t reset = (bsrr >> 16) & 0xffU;
        // One Gray-code bit changes per step: one LED of eight is off.
        ok = ok && (set ^ reset) == 0xffU && std::bitset<8>(set).count() == 7;
    }
    expect()(ok, "each step lights all LEDs but the one for the Gray-code bit that changed");
}

struct Pwm {
    TIM_TypeDef registers{};
    TIM_HandleTypeDef handle{&registers, {}};
};

void test_pwm_setup() {
    fake_hal_reset();
    Pwm timer;
    ThreePhasePwm pwm(timer.handle);
    expect()(fake_hal_state()->pwm_deinits == 1 && fake_hal_state()->pwm_inits == 1 && fake_hal_state()->base_inits == 1, "the timer is set up");
    expect()(fake_hal_state()->last_timer.Init.Period == period &&
                 fake_hal_state()->last_timer.Init.CounterMode == TIM_COUNTERMODE_CENTERALIGNED1 &&
                 fake_hal_state()->last_timer.Init.Prescaler == 0,
             "centre-aligned at 40 kHz");
    bool channels = fake_hal_state()->channel_configs == 4 && fake_hal_state()->started_channels == 0xfU;
    for (int ch = 0; ch < 3; ch++) {
        channels = channels && fake_hal_state()->channel_config[ch].OCMode == TIM_OCMODE_PWM1 &&
                   fake_hal_state()->channel_config[ch].Pulse == period / 2;
    }
    expect()(channels && fake_hal_state()->channel_config[3].Pulse == 0, "three phases at 50%, channel 4 (enable) off");
    (void)pwm;
}

void test_pwm_outputs() {
    fake_hal_reset();
    Pwm timer;
    ThreePhasePwm pwm(timer.handle);
    pwm.setabc(0.0F, 0.0F, 0.0F);
    expect()(timer.registers.CCR1 == period / 2 && timer.registers.CCR2 == period / 2 &&
                 timer.registers.CCR3 == period / 2,
             "zero is 50% duty");
    pwm.setabc(1.0F, -1.0F, 2.0F);
    expect()(timer.registers.CCR1 == period && timer.registers.CCR2 == 0 && timer.registers.CCR3 == period,
             "+1 is full duty, -1 none, and beyond that is clipped");
    pwm.enable_output();
    expect()(timer.registers.CCR4 == 0xffffU, "enable drives channel 4 fully on");
    pwm.disable_output();
    expect()(timer.registers.CCR4 == 0, "disable turns it off");

    pwm.update_from_phasePQ(0.5F, 0.0F, 0.0F);
    const auto sum = timer.registers.CCR1 + timer.registers.CCR2 + timer.registers.CCR3;
    expect()(timer.registers.CCR1 > period / 2 && timer.registers.CCR2 < period / 2 &&
                 timer.registers.CCR2 == timer.registers.CCR3,
             "d on the a axis: phase a high, b and c equally low");
    expect()(sum + 2 >= 3 * (period / 2) && sum <= 3 * (period / 2) + 2, "the three phases balance");

    pwm.setPhase(1.0F, 0.0F);
    expect()(timer.registers.CCR1 == period && timer.registers.CCR2 == period / 4 &&
                 timer.registers.CCR3 == period / 4,
             "setPhase at angle 0: a at +1, b and c at -1/2");
    pwm.setPhase(1.0F, constants::half_pi);
    expect()(timer.registers.CCR2 > period / 2 && timer.registers.CCR3 < period / 2, "a quarter turn moves b up, c down");

    expect()(ThreePhasePwm::envelope(5, 0, 3) == 3 && ThreePhasePwm::envelope(-1, 0, 3) == 0, "envelope clips");
    expect()(pwm.scaleToRange<float, period>(0.0F) == period / 2 && pwm.scaleToRange<float, period>(1.0F) == period,
             "scaleToRange maps -1..1 onto the period");
    expect()(pwm.truncate1(3.0F) == 1.0F && pwm.truncate1(-3.0F) == -1.0F, "truncate1 clips to -1..1");

    bool in_range = true;
    for (int i = 0; i < 50; i++) {
        pwm.updateCurrentAngle(std::sin(0.1F * static_cast<float>(i)), std::cos(0.1F * static_cast<float>(i)), 0.05F);
        in_range = in_range && timer.registers.CCR1 <= period && timer.registers.CCR2 <= period &&
                   timer.registers.CCR3 <= period;
    }
    expect()(in_range, "tracking a rotating current keeps every duty within the period");
}

void test_peripheral_drivers() {
    fake_hal_reset();
    SPI_HandleTypeDef spi{};
    NokiaLcd lcd(spi);
    expect()(fake_hal_state()->spi_inits == 1, "the LCD sets up its SPI port");
    lcd.send_bitmap48_64({});
    expect()(fake_hal_state()->spi_transmits == 1 && fake_hal_state()->spi_bytes == 504, "a 48x84 bitmap is 504 bytes in one transfer");
    expect()((fake_hal_state()->gpio_g_state & GPIO_PIN_1) != 0, "reset is released");
    expect()((fake_hal_state()->gpio_f_state & GPIO_PIN_14) != 0 && (fake_hal_state()->gpio_f_state & GPIO_PIN_13) != 0,
             "chip select ends high, data mode set");

    ADC_HandleTypeDef adc{};
    ADCDriver driver(adc);
    expect()(fake_hal_state()->adc_dma_starts == 1 && fake_hal_state()->adc_dma_length == 8 && fake_hal_state()->adc_it_starts == 1,
             "the ADC driver starts 8-channel DMA conversions");
    expect()(driver.isReady(), "and is ready");
    (void)driver.get_adc_value(3); // whatever the DMA has written
    expect()(!driver.isReady(), "reading a value clears ready");
    driver.set_callback([](uint32_t) {
        // The conversion below only has to reach a callback; what it does is not under test.
    });
    AdcDriver::conversion_complete(&adc);
    push_message(kTick);
}

void test_static_buffer() {
    StaticBuffer<int, 4> buffer;
    expect()(buffer.isEmpty(), "a new buffer is empty");
    buffer.enqueue(1);
    buffer.enqueue(2);
    expect()(!buffer.isEmpty() && buffer.dequeue() == 1 && buffer.dequeue() == 2 && buffer.isEmpty(),
             "first in, first out");
    for (int i = 0; i < 6; i++) {
        buffer.enqueue(i);
    }
    expect()(buffer.dequeue() == 3, "when full, the oldest item is dropped");
}

// ---- cppmain() ----
/** The four PWM timers cppmain() drives, and their registers. */
struct Timers {
    std::array<TIM_TypeDef, 4> registers{};
    std::array<TIM_HandleTypeDef, 4> handles{};
};

Timers &timers() {
    static Timers all;
    return all;
}

[[noreturn]] void after_one_pass() {
    expect()(fake_hal_state()->pwm_inits == 4, "cppmain sets up four PWM timers");
    expect()(fake_hal_state()->spi_transmits == 1, "and clears the LCD");
    const auto &registers = timers().registers;
    expect()(registers[3].CCR4 == 0xffffU && registers[0].CCR4 == 0, "only the fourth output is enabled");
    bool in_range = true;
    for (const auto &r : registers) {
        in_range = in_range && r.CCR1 <= period && r.CCR2 <= period && r.CCR3 <= period;
    }
    expect()(in_range, "every duty stays within the period over the test signal");
    expect()((GPIOE->BSRR & 0xffU) != 0, "the LED pattern runs");
    if (expect().failures() != 0) {
        std::cerr << expect().failures() << " expectation(s) failed\n";
        std::exit(EXIT_FAILURE);
    }
    std::cout << "all cppmain tests passed\n";
    std::exit(EXIT_SUCCESS);
}

[[noreturn]] void run_cppmain() {
    fake_hal_reset();
    auto &[registers, handles] = timers();
    for (std::size_t i = 0; i < handles.size(); i++) {
        handles[i].Instance = &registers[i];
    }
    IWDG_HandleTypeDef watchdog{};
    SPI_HandleTypeDef lcd_spi{};
    p_HW hw{};
    hw.iwdg = &watchdog;
    hw.spi3 = &lcd_spi;
    hw.tim1 = &handles[0];
    hw.tim2 = &handles[1];
    hw.tim3 = &handles[2];
    hw.tim4 = &handles[3];
    // One refresh per sample step: 300 samples, 3 steps each, plus a few.
    fake_hal_state()->refresh_limit = 300 * 3 + 5;
    fake_hal_state()->at_refresh_limit = &after_one_pass;
    cppmain(&hw);
}

} // namespace

int main() {
    test_math();
    test_angle_tracker();
    test_led_pattern();
    test_pwm_setup();
    test_pwm_outputs();
    test_peripheral_drivers();
    test_static_buffer();
    run_cppmain();
}
