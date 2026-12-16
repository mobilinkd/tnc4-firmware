// Copyright 2020 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#pragma once

#include "PTT.hpp"
#include "KissHardware.hpp"

#include "stm32l4xx_hal.h"
#include "cmsis_os.h"
#include "ClockGate.hpp"

#include <cstdint>

extern osMessageQId hdlcOutputQueueHandle;
extern osMessageQId dacOutputQueueHandle;
extern TIM_HandleTypeDef htim7;
extern DAC_HandleTypeDef hdac1;

namespace mobilinkd { namespace tnc {

// Monotonic transmit aborts.  An encoder records the current generation when
// it starts a frame; abort() increments the generation, invalidating every
// frame that was already in flight.  Frames queued after the abort get the new
// generation and transmit normally.
uint32_t tx_abort_generation();
void request_tx_abort();
inline bool tx_aborted(uint32_t generation)
{
    return tx_abort_generation() != generation;
}

// DAC queue entries carry an 8-bit symbol plus the low 24 bits of its frame
// abort generation in the upper bits, so abort cleanup can discard stale
// symbols without touching symbols from a newly admitted frame.
constexpr uint32_t DAC_SYMBOL_GEN_MASK = 0xFFFFFFu;

inline uint32_t encode_dac_symbol(uint8_t symbol, uint32_t generation)
{
    return ((generation & DAC_SYMBOL_GEN_MASK) << 8) | symbol;
}

inline uint8_t decode_dac_symbol(uint32_t value)
{
    return static_cast<uint8_t>(value & 0xFF);
}

void drain_stale_dac_symbols();

// Drain every pending TX queue: DAC bit queue, host frame queue, and the M17
// air-frame queue.  Queued frames are released with TxResult::ABORTED.
void drain_tx_queues();

/**
 * The modulator has three distinct interfaces.  The configuration interface
 * which is used to initialize the modulator, the bit sending interface used
 * by the HDLC encoder to transmit the bits, and the modulation interface
 * used by the DAC DMA engine to get the analog values output by the modem.
 */
struct Modulator
{
    virtual ~Modulator() {}

    /**
     * Implement all functionality required to configure the hardware and
     * the modulator.  For example, configuring the timer used by the DAC
     * should be done here.
     */
    virtual void init(const kiss::Hardware& hw) = 0;

    /**
     * Implement all functionality required to deactivate the hardware and
     * the modulator.  For example, disabling the timer used by the DAC
     * should be done here.
     */
    virtual void deinit() = 0;

    virtual void set_gain(uint16_t level) = 0;

    /**
     * Set the PTT controller used by the modulator.  It is only legal
     * to call this when the modulator is stopped.
     *
     * @param ptt
     */
    virtual void set_ptt(PTT* ptt) = 0;

    virtual PTT* get_ptt() const = 0;

    /**
     * Select the abort generation for a new frame.  A frame is aborted as soon
     * as tx_abort_generation() changes from the value passed here.
     */
    void begin_frame(uint32_t generation)
    {
        frame_generation_ = generation;
    }

    bool frame_aborted() const
    {
        return tx_aborted(frame_generation_);
    }

    /**
     * Send a single bit.
     *
     * @param bit
     */
    void send(uint8_t symbol)
    {
        if (!frame_aborted()) send_impl(symbol);
    }

    void tone(uint16_t freq)
    {
        if (!frame_aborted()) tone_impl(freq);
    }

    /// The next three functions are called by the DAC DMA interrupt handler.

    /**
     * Fill the first half of the DAC DMA buffer.
     *
     * @warning This function is called in an interrupt context.
     *
     * @param bit
     */
    virtual void fill_first(uint8_t symbol) = 0;

    /**
     * Fill the second half of the DAC DMA buffer.
     *
     * @warning This function is called in an interrupt context.
     *
     * @param bit
     */
    virtual void fill_last(uint8_t symbol) = 0;

    /**
     * The DAC bit buffer is empty.  There are no more bits to process.
     *
     * @warning This function is called in an interrupt context.
     */
    virtual void empty_first() = 0;
    virtual void empty_last() = 0;

    virtual void abort() = 0;

    // Bounded hardware stop usable from task or ISR context.  Invalidates the
    // DAC/PTT state without touching queues or frame completion; queue cleanup
    // is deferred to task context via abort() / drain_tx_queues().
    virtual void inhibit() = 0;

    virtual float bits_per_ms() const = 0;

    virtual void start_loopback() {}
    virtual void stop_loopback() {}
    virtual void loopback(const void*) {}

protected:

    virtual void send_impl(uint8_t symbol) = 0;
    virtual void tone_impl(uint16_t freq) = 0;

    uint32_t frame_generation_{0};
    bool conversion_active_{false};

    bool put_dac_value(uint32_t value)
    {
        if (frame_aborted()) return false;
        const uint32_t encoded =
            encode_dac_symbol(static_cast<uint8_t>(value), frame_generation_);
        if (osMessagePut(dacOutputQueueHandle, encoded, osWaitForever) != osOK) {
            return false;
        }
        if (frame_aborted()) {
            // The abort drained the queue while this send was blocked; discard
            // only stale symbols so any newer-generation work is preserved.
            drain_stale_dac_symbols();
            return false;
        }
        return true;
    }

    void acquire_conversion_clocks()
    {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        if (!conversion_active_) {
            clock_acquire(GatedClock::Tim7);
            clock_acquire(GatedClock::Dac1);
            conversion_active_ = true;
        }
        taskEXIT_CRITICAL_FROM_ISR(x);
    }

    void release_conversion_clocks()
    {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        if (conversion_active_) {
            conversion_active_ = false;
            clock_release(GatedClock::Dac1);
            clock_release(GatedClock::Tim7);
        }
        taskEXIT_CRITICAL_FROM_ISR(x);
    }

    /**
     * Stop the DMA conversion and the timer.  Configure DAC for no
     * trigger and set the DAC level to exactly mid-level.
     *
     * @note The DAC is set to mid-level to ensure the audio coupling
     *  capacitor is kept biased to ensure that there is no DC level
     *  ramp when we start conversions.  This is bad for FSK.
     */
    void stop_conversion()
    {
        ClockGuard tim7_guard(GatedClock::Tim7);
        ClockGuard dac_guard(GatedClock::Dac1);

        HAL_DAC_Stop_DMA(&hdac1, DAC_CHANNEL_1);
        HAL_TIM_Base_Stop(&htim7);

        DAC_ChannelConfTypeDef sConfig;

        sConfig.DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
        sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
        sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
        sConfig.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_ENABLE;
        sConfig.DAC_UserTrimming = DAC_TRIMMING_FACTORY;
        if (HAL_DAC_ConfigChannel(&hdac1, &sConfig, DAC_CHANNEL_1) != HAL_OK)
        {
          CxxErrorHandler();
        }

        if (HAL_DAC_SetValue(&hdac1, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 2048) != HAL_OK)
        {
            CxxErrorHandler();
        }
        if (HAL_DAC_Start(&hdac1, DAC_CHANNEL_1) != HAL_OK)
        {
            CxxErrorHandler();
        }
        release_conversion_clocks();
    }

};

}} // mobilinkd::tnc
