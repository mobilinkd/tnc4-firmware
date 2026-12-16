// Copyright 2015-2021 Mobilinkd LLC <rob@mobilinkd.com>
// All rights reserved.

#include "ModulatorTask.hpp"
#include "HDLCEncoder.hpp"
#include "Modulator.hpp"
#include "M17Modulator.h"
#include "M17Encoder.h"
#include "Fsk9600Modulator.hpp"
#include "AFSKModulator.hpp"
#include "KissHardware.hpp"
#include "TxAbortState.hpp"
#include "main.h"
#include "Log.h"

extern osMessageQId ioEventQueueHandle;

namespace mobilinkd { namespace tnc {

namespace {
TxAbortState tx_abort_state;
} // namespace

uint32_t tx_abort_generation()
{
    return tx_abort_state.current();
}

void request_tx_abort()
{
    tx_abort_state.abort();
}

void drain_stale_dac_symbols()
{
    constexpr size_t DAC_QUEUE_DEPTH = 128;
    static uint32_t keep[DAC_QUEUE_DEPTH];
    size_t kept = 0;
    const uint32_t current_gen = tx_abort_generation() & DAC_SYMBOL_GEN_MASK;

    auto x = taskENTER_CRITICAL_FROM_ISR();
    while (true) {
        osEvent evt = osMessageGet(dacOutputQueueHandle, 0);
        if (evt.status != osEventMessage) break;
        if (((evt.value.v >> 8) & DAC_SYMBOL_GEN_MASK) == current_gen) {
            if (kept < DAC_QUEUE_DEPTH) keep[kept++] = evt.value.v;
        }
    }
    for (size_t i = 0; i != kept; ++i) {
        osMessagePut(dacOutputQueueHandle, keep[i], 0);
    }
    taskEXIT_CRITICAL_FROM_ISR(x);
}

void drain_tx_queues()
{
    // DAC entries carry a generation; keep only current-generation symbols.
    drain_stale_dac_symbols();

    // Pop all entries under one critical section so no producer can refill a
    // freed slot between entries, then reinsert live entries in FIFO order
    // (including any null reset barrier).  Stale frames are terminalized after
    // the critical section so completion/release can use queue APIs safely.
    constexpr size_t HDLC_QUEUE_DEPTH = 8;
    void* items[HDLC_QUEUE_DEPTH];
    size_t count = 0;
    hdlc::IoFrame* stale[HDLC_QUEUE_DEPTH];
    size_t stale_count = 0;

    auto x = taskENTER_CRITICAL_FROM_ISR();
    while (count < HDLC_QUEUE_DEPTH) {
        osEvent evt = osMessageGet(hdlcOutputQueueHandle, 0);
        if (evt.status != osEventMessage) break;
        items[count++] = evt.value.p;
    }
    for (size_t i = 0; i != count; ++i) {
        auto frame = reinterpret_cast<hdlc::IoFrame*>(items[i]);
        if (frame != nullptr && tx_aborted(frame->tx_generation())) {
            if (stale_count < HDLC_QUEUE_DEPTH) stale[stale_count++] = frame;
            continue;
        }
        osMessagePut(hdlcOutputQueueHandle,
            reinterpret_cast<uint32_t>(items[i]), 0);
    }
    taskEXIT_CRITICAL_FROM_ISR(x);

    for (size_t i = 0; i != stale_count; ++i) {
        hdlc::finish_tx(stale[i], hdlc::TxResult::ABORTED);
        hdlc::release(stale[i]);
    }

    mobilinkd::drain_m17_encoder_input_queue();
}

}} // mobilinkd::tnc

mobilinkd::tnc::SimplexPTT simplexPtt;
mobilinkd::tnc::MultiplexPTT multiplexPtt;

mobilinkd::tnc::Modulator* modulator;
mobilinkd::Encoder* encoder;

// DMA Conversion half complete.
extern "C" void HAL_DAC_ConvHalfCpltCallbackCh1(DAC_HandleTypeDef*) {
    osEvent evt = osMessageGet(dacOutputQueueHandle, 0);
    if (evt.status == osEventMessage) {
        modulator->fill_first(mobilinkd::tnc::decode_dac_symbol(evt.value.v));
    } else {
        modulator->empty_first();
    }
}

extern "C" void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef*) {
    osEvent evt = osMessageGet(dacOutputQueueHandle, 0);
    if (evt.status == osEventMessage) {
        modulator->fill_last(mobilinkd::tnc::decode_dac_symbol(evt.value.v));
    } else {
        modulator->empty_last();
    }
}

extern "C" void HAL_DAC_DMAUnderrunCallbackCh1(DAC_HandleTypeDef*) {
    // ISR-safe bounded stop: invalidate the frame generation and stop the
    // hardware/PTT immediately.  Queue draining and frame completion are
    // deferred to IOEventTask, where blocking/queue APIs are legal.
    using namespace mobilinkd::tnc;
    request_tx_abort();
    if (modulator) {
        modulator->inhibit();
    }
    if (ioEventQueueHandle) {
        osMessagePut(ioEventQueueHandle, CMD_TX_ABORT, 0);
    }
}

mobilinkd::tnc::Modulator& getModulator()
{
    using namespace mobilinkd::tnc;

    static AFSKModulator afsk1200modulator(dacOutputQueueHandle, &simplexPtt);
    static Fsk9600Modulator fsk9600modulator(dacOutputQueueHandle, &simplexPtt);
    static M17Modulator m17modulator(dacOutputQueueHandle, &simplexPtt);

    switch (kiss::settings().modem_type)
    {
    case kiss::Hardware::ModemType::FSK9600:
        return fsk9600modulator;
    case kiss::Hardware::ModemType::AFSK1200:
        return afsk1200modulator;
    case kiss::Hardware::ModemType::M17:
        return m17modulator;
    default:
        CxxErrorHandler();
    }
}

mobilinkd::Encoder& getEncoder()
{
    using namespace mobilinkd::tnc;

    static hdlc::Encoder hdlcEncoder(hdlcOutputQueueHandle);
    static mobilinkd::M17Encoder m17Encoder(hdlcOutputQueueHandle);

    switch (kiss::settings().modem_type)
    {
    case kiss::Hardware::ModemType::FSK9600:
        return hdlcEncoder;
    case kiss::Hardware::ModemType::AFSK1200:
        return hdlcEncoder;
    case kiss::Hardware::ModemType::M17:
        return m17Encoder;
    default:
        ERROR("Invalid modem type %d", int(kiss::settings().modem_type));
        CxxErrorHandler();
    }
}

void setPtt(PTT ptt)
{
    switch (ptt) {
    case PTT::SIMPLEX:
        getModulator().set_ptt(&simplexPtt);
        break;
    case PTT::MULTIPLEX:
        getModulator().set_ptt(&multiplexPtt);
        break;
    }
}

void updatePtt()
{
    using namespace mobilinkd::tnc::kiss;

    if (settings().options & KISS_OPTION_PTT_SIMPLEX)
        getModulator().set_ptt(&simplexPtt);
    else
        getModulator().set_ptt(&multiplexPtt);
}

void updateModulator()
{
    using namespace mobilinkd::tnc::kiss;

    modulator = &getModulator();
    encoder = &getEncoder();
    modulator->init(settings());
    updatePtt();
    encoder->updateModulator();
    encoder->update_settings();
}

void startModulatorTask(void const*)
{
    using namespace mobilinkd::tnc::kiss;

    while (true)
    {
        modulator = &(getModulator());
        encoder = &(getEncoder());
        updatePtt();
        modulator->init(settings());
        encoder->updateModulator();
        encoder->update_settings();
        encoder->run();
    }
}
