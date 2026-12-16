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

void drain_tx_queues()
{
    // DAC bit queue contains uint8_t values, not frame pointers.
    while (osMessageGet(dacOutputQueueHandle, 0).status == osEventMessage) {}

    // Keep control sentinels and frames admitted after the abort; release only
    // stale generations so a late producer cannot have its fresh work dropped.
    constexpr size_t HDLC_QUEUE_DEPTH = 8;
    hdlc::IoFrame* keep[HDLC_QUEUE_DEPTH];
    size_t kept = 0;
    bool saw_reset = false;
    while (true) {
        osEvent evt = osMessageGet(hdlcOutputQueueHandle, 0);
        if (evt.status != osEventMessage) break;
        auto frame = reinterpret_cast<hdlc::IoFrame*>(evt.value.p);
        if (frame == nullptr) {
            saw_reset = true;
            continue;
        }
        if (tx_aborted(frame->tx_generation())) {
            hdlc::finish_tx(frame, hdlc::TxResult::ABORTED);
            hdlc::release(frame);
        } else if (kept < HDLC_QUEUE_DEPTH) {
            keep[kept++] = frame;
        } else {
            // Queue cannot hold more than HDLC_QUEUE_DEPTH entries; defensive.
            hdlc::finish_tx(frame, hdlc::TxResult::ABORTED);
            hdlc::release(frame);
        }
    }
    // Preserve the encoder reset sentinel (mode change) rather than dropping it.
    if (saw_reset) {
        osMessagePut(hdlcOutputQueueHandle, 0, osWaitForever);
    }
    for (size_t i = 0; i != kept; ++i) {
        osMessagePut(hdlcOutputQueueHandle,
            reinterpret_cast<uint32_t>(keep[i]), osWaitForever);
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
        modulator->fill_first(evt.value.v);
    } else {
        modulator->empty_first();
    }
}

extern "C" void HAL_DAC_ConvCpltCallbackCh1(DAC_HandleTypeDef*) {
    osEvent evt = osMessageGet(dacOutputQueueHandle, 0);
    if (evt.status == osEventMessage) {
        modulator->fill_last(evt.value.v);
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
