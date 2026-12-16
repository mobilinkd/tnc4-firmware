// Copyright 2018-2021 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#include "AudioInput.hpp"
#include "AudioRequestState.hpp"
#include "ClockGate.hpp"
#include "Afsk1200Demodulator.hpp"
#include "Fsk9600Demodulator.hpp"
#include "M17Demodulator.h"
#include "AudioLevel.hpp"
#include "Log.h"
#include "KissHardware.hpp"
#include "GPIO.hpp"
#include "HdlcFrame.hpp"
#include "PortInterface.hpp"
#include "Goertzel.h"
#include "DCD.h"
#include "ModulatorTask.hpp"

#include "arm_math.h"
#include "stm32l4xx_hal.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <numeric>
#include <type_traits>

extern osMessageQId ioEventQueueHandle;
extern IWDG_HandleTypeDef hiwdg;

extern "C" void SystemClock_Config(void);

// DMA Conversion first half complete.
extern "C" void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef*) {
    using namespace mobilinkd::tnc::audio;

    auto block = adcPool.allocate();
    if (!block) return;
    memmove(block->buffer, adc_buffer, dma_transfer_size);
    auto status = osMessagePut(adcInputQueueHandle, (uint32_t) block, 0);
    if (status != osOK) adcPool.deallocate(block);
}

// DMA Conversion second half complete.
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef*) {
    using namespace mobilinkd::tnc::audio;

    auto block = adcPool.allocate();
    if (!block) return;
    memmove(block->buffer, adc_buffer + half_buffer_size, dma_transfer_size);
    auto status = osMessagePut(adcInputQueueHandle, (uint32_t) block, 0);
    if (status != osOK) adcPool.deallocate(block);
}

extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef* /* hadc */) {
    using namespace mobilinkd::tnc::audio;

    // __HAL_ADC_CLEAR_FLAG(hadc, (ADC_FLAG_EOC | ADC_FLAG_EOS | ADC_FLAG_OVR));
    // HAL_DMA_Start(hadc->DMA_Handle, (uint32_t)&hadc->Instance->DR, (uint32_t)adc_buffer, ADC_BUFFER_SIZE * 2);
}

namespace mobilinkd { namespace tnc { namespace audio {

namespace {
AudioRequestState request_state;

bool post_control_message(uint32_t message)
{
    return osMessagePut(audioInputQueueHandle, message, 0) == osOK;
}
} // namespace

void request_settings_update()
{
    bool post;
    {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        post = request_state.request_update();
        taskEXIT_CRITICAL_FROM_ISR(x);
    }
    if (!post) return;
    if (!post_control_message(UPDATE_SETTINGS)) {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        request_state.update_post_failed();
        taskEXIT_CRITICAL_FROM_ISR(x);
    }
}

void request_stream_amplified_input_level()
{
    bool post;
    uint32_t token = 0;
    {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        post = request_state.request_stream();
        token = request_state.stream_token(STREAM_AMPLIFIED_INPUT_LEVEL);
        taskEXIT_CRITICAL_FROM_ISR(x);
    }
    if (!post) return;
    if (!post_control_message(token)) {
        auto x = taskENTER_CRITICAL_FROM_ISR();
        request_state.stream_post_failed();
        taskEXIT_CRITICAL_FROM_ISR(x);
    }
}

void note_stream_stop()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    request_state.note_stream_stop();
    taskEXIT_CRITICAL_FROM_ISR(x);
}

bool audio_take_update_request()
{
    bool start = false;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    if (request_state.should_start_update()) {
        request_state.begin_update();
        start = true;
    }
    taskEXIT_CRITICAL_FROM_ISR(x);
    return start;
}

void audio_begin_update_message()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    request_state.begin_update();
    taskEXIT_CRITICAL_FROM_ISR(x);
}

void audio_end_update_pass()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    request_state.end_update();
    taskEXIT_CRITICAL_FROM_ISR(x);
}

bool audio_should_start_update()
{
    bool start;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    start = request_state.should_start_update();
    taskEXIT_CRITICAL_FROM_ISR(x);
    return start;
}

bool audio_has_pending_retry()
{
    bool pending;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    pending = request_state.has_unposted_work();
    taskEXIT_CRITICAL_FROM_ISR(x);
    return pending;
}

bool post_stop_command_from_isr(uint32_t state)
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    const bool posted = osMessagePut(audioInputQueueHandle, state, 0) == osOK;
    if (posted) {
        request_state.note_stream_stop();
    } else if (state == DEMODULATOR) {
        // The DAC is already stopped; keep the RX restart request so the task
        // loop applies it after older queued commands drain.
        request_state.request_demod_fallback();
    }
    taskEXIT_CRITICAL_FROM_ISR(x);
    return posted;
}

void select_rx()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    request_state.select_rx();
    taskEXIT_CRITICAL_FROM_ISR(x);
}

void deselect_rx()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    request_state.deselect_rx();
    taskEXIT_CRITICAL_FROM_ISR(x);
}

bool audio_take_demod_fallback()
{
    bool pending;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    pending = request_state.take_demod_fallback();
    taskEXIT_CRITICAL_FROM_ISR(x);
    return pending;
}

bool audio_should_resume_rx()
{
    bool resume;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    resume = request_state.should_resume_rx();
    taskEXIT_CRITICAL_FROM_ISR(x);
    return resume;
}

bool audio_take_pending_stream()
{
    bool start = false;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    start = request_state.begin_stream();
    taskEXIT_CRITICAL_FROM_ISR(x);
    return start;
}

bool audio_take_stream_message(uint32_t seq)
{
    bool run;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    run = request_state.consume_stream_message(seq);
    taskEXIT_CRITICAL_FROM_ISR(x);
    return run;
}

bool audio_defer_stream_message(uint32_t seq)
{
    bool deferred = false;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    if (seq == (request_state.stream_seq & AudioRequestState::STREAM_SEQ_MASK)
            && request_state.stream_pending) {
        request_state.stream_pending = false;
        deferred = true;
    }
    taskEXIT_CRITICAL_FROM_ISR(x);
    return deferred;
}

void audio_end_stream()
{
    auto x = taskENTER_CRITICAL_FROM_ISR();
    request_state.end_stream();
    taskEXIT_CRITICAL_FROM_ISR(x);
}

}}} // mobilinkd::tnc::audio

extern "C" void startAudioInputTask(void const*) {

    using namespace mobilinkd::tnc::audio;
    using namespace mobilinkd::tnc;
    TNC_DEBUG("startAudioInputTask");

    adcPool.init();

    while (true) {
        // Drain queued commands before running coalesced retries, so a retry
        // cannot jump ahead of an older barrier command.
        osEvent event = osMessageGet(audioInputQueueHandle, 0);
        if (event.status != osEventMessage) {
            if (audio_take_update_request()) {
                ClockGuard opamp_guard(GatedClock::Opamp);
                ClockGuard dac_guard(GatedClock::Dac1);
                setAudioInputLevels();
                audio_end_update_pass();
                continue;
            }

            if (audio_take_pending_stream()) {
                ClockGuard opamp_guard(GatedClock::Opamp);
                ClockGuard dac_guard(GatedClock::Dac1);
                streamAmplifiedInputLevels();
                audio_end_stream();
                continue;
            }

            if (audio_take_demod_fallback()) {
                continue;
            }

            if (audio_should_resume_rx()) {
                ClockGuard opamp_guard(GatedClock::Opamp);
                ClockGuard dac_guard(GatedClock::Dac1);
                demodulatorTask();
                continue;
            }

            // Bounded wait: a coalesced request whose queue post failed is
            // retried at the top of this loop instead of relying on a lost wake.
            event = osMessageGet(audioInputQueueHandle, 10);
            if (event.status != osEventMessage) continue;
        }

        const uint32_t raw = event.value.v;
        const uint8_t adcState = raw & 0xFF;
        const uint32_t token_seq = raw >> 8;

        const bool needs_analog_clocks = adcState != IDLE && adcState != STOPPED;
        ClockGuard opamp_guard(GatedClock::Opamp, needs_analog_clocks);
        ClockGuard dac_guard(GatedClock::Dac1, needs_analog_clocks);

        switch (adcState) {
        case STOPPED:
            TNC_DEBUG("STOPPED");
            deselect_rx();
            // stop();
            break;
        case DEMODULATOR:
            INFO("DEMODULATOR");
            select_rx();
            demodulatorTask();
            break;
        case STREAM_AMPLIFIED_INPUT_LEVEL:
            TNC_DEBUG("STREAM_AMPLIFIED_INPUT_LEVEL");
            if (audio_should_start_update()) {
                // Settings changed while streaming: finish calibration before
                // restarting so the stream runs with the latest settings.
                audio_defer_stream_message(token_seq);
            } else if (audio_take_stream_message(token_seq)) {
                streamAmplifiedInputLevels();
                audio_end_stream();
            }
            break;
        case POLL_AMPLIFIED_INPUT_LEVEL:
            TNC_DEBUG("POLL_AMPLIFIED_INPUT_LEVEL");
            pollAmplifiedInputLevel();
            break;
#ifndef NUCLEOTNC
        case POLL_BATTERY_LEVEL:
            TNC_DEBUG("POLL_BATTERY_LEVEL");
            pollBatteryLevel();
            break;
#endif
        case POLL_TWIST_LEVEL:
            TNC_DEBUG("POLL_TWIST_LEVEL");
            pollInputTwist();
            break;
        case STREAM_AVERAGE_TWIST_LEVEL:
            TNC_DEBUG("STREAM_AVERAGE_TWIST_LEVEL");
            // streamAverageInputTwist();
            break;
        case STREAM_INSTANT_TWIST_LEVEL:
            TNC_DEBUG("STREAM_INSTANT_TWIST_LEVEL");
            // streamInstantInputTwist();
            break;
        case AUTO_ADJUST_INPUT_LEVEL:
            TNC_DEBUG("AUTO_ADJUST_INPUT_LEVEL");
            autoAudioInputLevel();
            break;
        case CONFIGURE_INPUT_LEVELS:
            TNC_DEBUG("CONFIGURE_INPUT_LEVELS");
            setAudioInputLevels();
            break;
        case UPDATE_SETTINGS:
            TNC_DEBUG("UPDATE_SETTINGS");
            audio_begin_update_message();
            setAudioInputLevels();
            audio_end_update_pass();
            break;
        case IDLE:
            INFO("IDLE");
            deselect_rx();
            break;
        default:
            break;
        }
    }
}

namespace mobilinkd { namespace tnc { namespace audio {

uint32_t adc_buffer[ADC_BUFFER_SIZE];               // Two samples per element.
volatile uint32_t adc_block_size = ADC_BUFFER_SIZE;          // Based on demodulator.
volatile uint32_t dma_transfer_size = adc_block_size * 2;    // Transfer size in bytes.
volatile uint32_t half_buffer_size = adc_block_size / 2;     // Transfer size in words / 2.
adc_pool_type adcPool;

void set_adc_block_size(uint32_t block_size)
{
    adc_block_size = block_size;
    dma_transfer_size = block_size * 2;
    half_buffer_size = block_size / 2;
}

q15_t normalized[ADC_BUFFER_SIZE];

IDemodulator* getDemodulator()
{
    constexpr auto mem_size = std::max({
        sizeof(Afsk1200Demodulator),
        sizeof(Fsk9600Demodulator),
        sizeof(M17Demodulator),
    });

    using storage_t = std::aligned_storage<mem_size, 4>::type;

    static storage_t mem;
    static IDemodulator* demod = nullptr;

    static uint8_t modem_type = 0;
    if (modem_type != kiss::settings().modem_type)
    {
        if (demod)
        {
            demod->~IDemodulator();
        }

        switch (kiss::settings().modem_type)
        {
        case kiss::Hardware::ModemType::AFSK1200:
            demod = new (&mem) Afsk1200Demodulator();
            break;
        case kiss::Hardware::ModemType::FSK9600:
            demod = new (&mem) Fsk9600Demodulator();
            break;
        case kiss::Hardware::ModemType::M17:
            demod = new (&mem) M17Demodulator();
            break;
        default:
            ERROR("Invalid demodulator");
            CxxErrorHandler();
        }
        modem_type = kiss::settings().modem_type;
    }

    return demod;
}

void demodulatorTask() {

    TNC_DEBUG("enter demodulatorTask");

    bool dcd_status{false};
    auto demodulator = getDemodulator();

    demodulator->start();

    while (true) {
        osEvent peek = osMessagePeek(audioInputQueueHandle, 0);
        if (peek.status == osEventMessage) break;
        if (audio_has_pending_retry()) break;

        osEvent evt = osMessageGet(adcInputQueueHandle, osWaitForever);
        if (evt.status != osEventMessage) {
            continue;
        }

        auto block = (adc_pool_type::chunk_type*) evt.value.p;
        auto samples = (int16_t*) block->buffer;

        arm_offset_q15(samples, 0 - virtual_ground, normalized, demodulator->size());
        adcPool.deallocate(block);

        auto frame = (*demodulator)(normalized);
        if (frame)
        {
            frame->source(frame->source() | hdlc::IoFrame::RF_DATA);
            if (osMessagePut(ioEventQueueHandle, (uint32_t) frame, 1) != osOK)
            {
                hdlc::release(frame);
            }
        }

        if (demodulator->locked() xor dcd_status) {
            dcd_status = demodulator->locked();
            if (dcd_status) {
                dcd_on();
            } else {
                dcd_off();
            }
        }
    }

    demodulator->stop();

    dcd_off();
    TNC_DEBUG("exit demodulatorTask");
}


void streamLevels(uint8_t cmd) {

    // Stream out Vpp, Vavg, Vmin, Vmax as four 16-bit values, left justified.

    constexpr uint32_t BLOCKS = 30;

    uint8_t data[9];
    INFO("streamLevels: start");

    auto demodulator = getDemodulator();
    demodulator->start();
    const size_t audio_exponent = demodulator->get_adc_exponent();

    while (true) {
        osEvent peek = osMessagePeek(audioInputQueueHandle, 0);
        if (peek.status == osEventMessage) break;
        if (audio_has_pending_retry()) break;

        uint32_t count = 0;
        uint32_t accum = 0;
        uint16_t vmin = std::numeric_limits<uint16_t>::max();
        uint16_t vmax = std::numeric_limits<uint16_t>::min();

        for (size_t i = 0; i != BLOCKS; ++i) {
            osEvent evt = osMessageGet(adcInputQueueHandle, 1000);
            if (evt.status != osEventMessage) break;

            count += demodulator->size();

            auto block = (adc_pool_type::chunk_type*) evt.value.p;
            auto start =  (uint16_t*) block->buffer;
            auto end = start + demodulator->size();

            vmin = std::min(vmin, *std::min_element(start, end));
            vmax = std::max(vmax, *std::max_element(start, end));
            accum = std::accumulate(start, end, accum);

            adcPool.deallocate(block);
        }

        uint16_t pp = (vmax - vmin) << audio_exponent;
        uint16_t avg = (accum / count) << audio_exponent;
        vmin <<= audio_exponent;
        vmax <<= audio_exponent;

        data[0] = cmd;
        data[1] = (pp >> 8) & 0xFF;   // Vpp
        data[2] = (pp & 0xFF);
        data[3] = (avg >> 8) & 0xFF;  // Vavg (DC level)
        data[4] = (avg & 0xFF);
        data[5] = (vmin >> 8) & 0xFF;  // Vmin
        data[6] = (vmin & 0xFF);
        data[7] = (vmax >> 8) & 0xFF;  // Vmax
        data[8] = (vmax & 0xFF);

        ioport->write(data, 9, 6, 10);
    }

    demodulator->stop();
    TNC_DEBUG("exit streamLevels");
}

levels_type readLevels(uint32_t)
{

    TNC_DEBUG("enter readLevels");

    // Return Vpp, Vavg, Vmin, Vmax as four 16-bit values, right justified.

    uint32_t BLOCKS = 30;
    uint32_t accum = 0;
    uint32_t iaccum = 0;
    uint16_t vmin = std::numeric_limits<uint16_t>::max();
    uint16_t vmax = std::numeric_limits<uint16_t>::min();

    INFO("readLevels: start");
    auto demodulator = getDemodulator();
    demodulator->start();

    for (uint32_t count = 0; count != BLOCKS; ++count)
    {
        osEvent evt = osMessageGet(adcInputQueueHandle, osWaitForever);
        if (evt.status != osEventMessage) continue;

        auto block = (adc_pool_type::chunk_type*) evt.value.p;
        auto start =  (uint16_t*) block->buffer;
        auto end = start + demodulator->size();

        vmin = std::min(vmin, *std::min_element(start, end));
        vmax = std::max(vmax, *std::max_element(start, end));
        accum = std::accumulate(start, end, accum);

        iaccum += (accum / demodulator->size());

        adcPool.deallocate(block);

        accum = 0;
    }

    demodulator->stop();
    auto status = osMessagePut(ioEventQueueHandle, CMD_RESTORE_SYSCLK, 100);
    if (status != osOK) {
        CxxErrorHandler2(HAL_TIMEOUT);
    }

    uint16_t pp = vmax - vmin;
    uint16_t avg = iaccum / BLOCKS;
    INFO("exit readLevels");

    return levels_type(pp, avg, vmin, vmax);
}


/**
 * This provides 100Hz resolution to the Goerztel filter.
 */
constexpr uint32_t TWIST_SAMPLE_SIZE = 88;

/*
 * Return twist as a the difference in dB between mark and space.  The
 * expected values are about 0dB for discriminator output and about 5.5dB
 * for de-emphasized audio.
 */
float readTwist()
{
    return getDemodulator()->readTwist();
}

/*
 * Get the input twist level as a pair of numbers -- the relative dB
 * level of the Bell 202 mark and space tones.
 *
 * This is intended to measure noise levels on an empty channel.
 *
 * When de-emphasis is applied, the noise at 1200Hz will be about 5.5dB
 * higher than at 2200Hz.  When de-emphasis is not applied (discriminator
 * output), the levels should be about the same.
 *
 * This is used to adjust the demodulator filters so that the proper
 * input twist is applied to the signal.  In general, properly modulated
 * signals are expected to be pre-emphasized so that they are equal
 * when de-emphasis is applied.
 *
 * If no de-emphasis is detected, the de-emphasis has to be applied in
 * the demodulator.
 *
 * This takes about 5 seconds to complete as it averages 100 50ms samples
 * to get a reasonable sampling of the noise.
 */
void pollInputTwist()
{
    TNC_DEBUG("enter pollInputTwist");

    float g1200 = 0.0f;
    float g2200 = 0.0f;

    GoertzelFilter<TWIST_SAMPLE_SIZE, SAMPLE_RATE> gf1200(1200.0);
    GoertzelFilter<TWIST_SAMPLE_SIZE, SAMPLE_RATE> gf2200(2200.0);

    const uint32_t AVG_SAMPLES = 100;

    IDemodulator::startADC(1817, TWIST_SAMPLE_SIZE);

    for (uint32_t i = 0; i != AVG_SAMPLES; ++i) {

      uint32_t count = 0;
      while (count < TWIST_SAMPLE_SIZE) {

          osEvent evt = osMessageGet(adcInputQueueHandle, osWaitForever);
          if (evt.status != osEventMessage) continue;

          count += ADC_BUFFER_SIZE;

          auto block = (adc_pool_type::chunk_type*) evt.value.p;
          uint16_t* data =  (uint16_t*) block->buffer;
          gf1200(data, ADC_BUFFER_SIZE);
          gf2200(data, ADC_BUFFER_SIZE);

          adcPool.deallocate(block);
      }

      g1200 += 10.0 * log10(gf1200);
      g2200 += 10.0 * log10(gf2200);

      gf1200.reset();
      gf2200.reset();
    }

    IDemodulator::stopADC();

    TNC_DEBUG("pollInputTwist: MARK=%d, SPACE=%d (x100)",
      int(g1200 * 100.0 / AVG_SAMPLES), int(g2200 * 100.0 / AVG_SAMPLES));

    int16_t g1200i = int16_t(g1200 * 256 / AVG_SAMPLES);
    int16_t g2200i = int16_t(g2200 * 256 / AVG_SAMPLES);

    uint8_t buffer[5];
    buffer[0] = kiss::hardware::POLL_INPUT_TWIST;
    buffer[1] = (g1200i >> 8) & 0xFF;
    buffer[2] = g1200i & 0xFF;
    buffer[3] = (g2200i >> 8) & 0xFF;
    buffer[4] = g2200i & 0xFF;

    ioport->write(buffer, 5, 6, 10);

    TNC_DEBUG("exit pollInputTwist");
}

void streamAmplifiedInputLevels() {
    TNC_DEBUG("enter streamAmplifiedInputLevels");
    streamLevels(kiss::hardware::POLL_INPUT_LEVEL);
    TNC_DEBUG("exit streamAmplifiedInputLevels");
}

void pollAmplifiedInputLevel() {
    TNC_DEBUG("enter pollAmplifiedInputLevel");

    uint16_t Vpp, Vavg, Vmin, Vmax;
    std::tie(Vpp, Vavg, Vmin, Vmax) = readLevels(AUDIO_IN);

    const size_t audio_exponent = getDemodulator()->get_adc_exponent();

    Vpp <<= audio_exponent;
    Vavg <<= audio_exponent;
    Vmin <<= audio_exponent;
    Vmax <<= audio_exponent;

    uint8_t data[9];
    data[0] = kiss::hardware::POLL_INPUT_LEVEL;
    data[1] = (Vpp >> 8) & 0xFF;   // Vpp
    data[2] = (Vpp & 0xFF);
    data[3] = (Vavg >> 8) & 0xFF;  // Vavg (DC level)
    data[4] = (Vavg & 0xFF);
    data[5] = (Vmin >> 8) & 0xFF;  // Vmin
    data[6] = (Vmin & 0xFF);
    data[7] = (Vmax >> 8) & 0xFF;  // Vmax
    data[8] = (Vmax & 0xFF);

    ioport->write(data, 9, 6, 10);
    TNC_DEBUG("exit pollAmplifiedInputLevel");
}

#ifndef NUCLEOTNC
void pollBatteryLevel()
{
    auto vbat = getDemodulator()->readBatteryLevel();

    uint8_t data[3];
    data[0] = kiss::hardware::GET_BATTERY_LEVEL;
    data[1] = (vbat >> 8) & 0xFF;
    data[2] = (vbat & 0xFF);

    ioport->write(data, 3, 6, 10);
}
#endif

}}} // mobilinkd::tnc::audio
