// Copyright 2020 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#include "Demodulator.hpp"
#include "ClockGate.hpp"
#include "power.h"

namespace mobilinkd { namespace tnc {

/**
 * Start the ADC DMA transfer.  The block size is equal to the number of
 * 32-bit elements in the buffer.  This is also equal to the number of
 * 16-bit elements in each DMA "half complete" transfer.  Each DMA transfer
 * results in block_size * 2 bytes being transferred.
 *
 * We must bear in mind that the DMA buffer size is expressed in DWORDs,
 * the DMA transfer size is expressed in WORDs, and the memory copy operation
 * in BYTEs.
 *
 * @param period
 * @param block_size
 */
void IDemodulator::startADC(uint32_t period, uint32_t block_size)
{
    HAL_StatusTypeDef status;

    // Ownership must be held from before the first register write through the
    // matching stopADC().  Disconnect may only gate clocks with zero owners.
    enable_adc_clk();
    clock_acquire(GatedClock::Tim6);

    audio::set_adc_block_size(block_size);

    __HAL_TIM_SET_AUTORELOAD(&htim6, period);

    status = HAL_TIM_Base_Start(&htim6);
    if (status != HAL_OK) {
        clock_release(GatedClock::Tim6);
        disable_adc_clk();
        CxxErrorHandler2(status);
    }
    status = HAL_ADC_Start_DMA(&DEMODULATOR_ADC_HANDLE, audio::adc_buffer, audio::dma_transfer_size);
    if (status != HAL_OK) {
        HAL_TIM_Base_Stop(&htim6);
        clock_release(GatedClock::Tim6);
        disable_adc_clk();
        CxxErrorHandler2(status);
    }
    INFO("IDemodulator::startADC");
}

void IDemodulator::stopADC()
{
    HAL_StatusTypeDef status;

    status = HAL_ADC_Stop_DMA(&DEMODULATOR_ADC_HANDLE);
    if (status != HAL_OK) {
        HAL_TIM_Base_Stop(&htim6);
        clock_release(GatedClock::Tim6);
        disable_adc_clk();
        CxxErrorHandler2(status);
    }
    status = HAL_TIM_Base_Stop(&htim6);
    if (status != HAL_OK) {
        clock_release(GatedClock::Tim6);
        disable_adc_clk();
        CxxErrorHandler2(status);
    }
    clock_release(GatedClock::Tim6);
    disable_adc_clk();
    INFO("IDemodulator::stopADC");
}


}} // mobilinkd::tnc
