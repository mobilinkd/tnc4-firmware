// Copyright 2026 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#include "cmsis_os.h"
#include "stm32l4xx_hal.h"
#include "ClockGate.hpp"

namespace mobilinkd { namespace tnc {

namespace {

ClockGateState clock_state;

void enable_clock(GatedClock clock)
{
    switch (clock)
    {
    case GatedClock::Tim6:  __HAL_RCC_TIM6_CLK_ENABLE(); break;
    case GatedClock::Tim7:  __HAL_RCC_TIM7_CLK_ENABLE(); break;
    case GatedClock::Dac1:  __HAL_RCC_DAC1_CLK_ENABLE(); break;
    case GatedClock::Opamp: __HAL_RCC_OPAMP_CLK_ENABLE(); break;
    default: break;
    }
}

void disable_clock(GatedClock clock)
{
    switch (clock)
    {
    case GatedClock::Tim6:  __HAL_RCC_TIM6_CLK_DISABLE(); break;
    case GatedClock::Tim7:  __HAL_RCC_TIM7_CLK_DISABLE(); break;
    case GatedClock::Dac1:  __HAL_RCC_DAC1_CLK_DISABLE(); break;
    case GatedClock::Opamp: __HAL_RCC_OPAMP_CLK_DISABLE(); break;
    default: break;
    }
}

void apply_clock_mask(uint8_t mask, bool enable)
{
    for (uint8_t i = 0; i != static_cast<uint8_t>(GatedClock::COUNT); ++i) {
        if (mask & uint8_t(1u << i)) {
            if (enable) enable_clock(static_cast<GatedClock>(i));
            else disable_clock(static_cast<GatedClock>(i));
        }
    }
}

} // namespace

void clock_acquire(GatedClock clock)
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    const bool enable = clock_state.acquire(clock);
    if (enable) enable_clock(clock);
    taskEXIT_CRITICAL_FROM_ISR(x);
}

void clock_release(GatedClock clock)
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    const bool disable = clock_state.release(clock);
    if (disable) disable_clock(clock);
    taskEXIT_CRITICAL_FROM_ISR(x);
}

void configure_runtime_clocks_on_connect()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    apply_clock_mask(clock_state.connect(), true);
    taskEXIT_CRITICAL_FROM_ISR(x);
}

void configure_runtime_clocks_on_disconnect()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    apply_clock_mask(clock_state.disconnect(), false);
    taskEXIT_CRITICAL_FROM_ISR(x);
}

}} // mobilinkd::tnc

// Raw clock helpers for HAL MSP hooks, sharing the same critical section as
// the managed clocks without changing ownership counts.
#define TNC_RAW_CLOCK_HELPERS(suffix, macro_enable, macro_disable)          \
    extern "C" void tnc_enable_##suffix##_clock_raw(void)                   \
    {                                                                        \
        auto x = taskENTER_CRITICAL_FROM_ISR();                              \
        macro_enable();                                                      \
        taskEXIT_CRITICAL_FROM_ISR(x);                                       \
    }                                                                        \
    extern "C" void tnc_disable_##suffix##_clock_raw(void)                  \
    {                                                                        \
        auto x = taskENTER_CRITICAL_FROM_ISR();                              \
        macro_disable();                                                     \
        taskEXIT_CRITICAL_FROM_ISR(x);                                       \
    }

TNC_RAW_CLOCK_HELPERS(opamp, __HAL_RCC_OPAMP_CLK_ENABLE, __HAL_RCC_OPAMP_CLK_DISABLE)
TNC_RAW_CLOCK_HELPERS(tim6, __HAL_RCC_TIM6_CLK_ENABLE, __HAL_RCC_TIM6_CLK_DISABLE)
TNC_RAW_CLOCK_HELPERS(tim7, __HAL_RCC_TIM7_CLK_ENABLE, __HAL_RCC_TIM7_CLK_DISABLE)
TNC_RAW_CLOCK_HELPERS(dac1, __HAL_RCC_DAC1_CLK_ENABLE, __HAL_RCC_DAC1_CLK_DISABLE)
TNC_RAW_CLOCK_HELPERS(usart3, __HAL_RCC_USART3_CLK_ENABLE, __HAL_RCC_USART3_CLK_DISABLE)

#undef TNC_RAW_CLOCK_HELPERS
