// Copyright 2016 Rob Riggs <rob@mobilinkd.com>
// All rights reserved.

#include "UsbPort.hpp"
#include "UsbPort.h"
#include "HdlcFrame.hpp"
#include "Kiss.hpp"
#include "Log.h"

#include "usbd_cdc_if.h"
#include "usb_device.h"
#include "cmsis_os.h"

extern "C" void TNC_Error_Handler(int dev, int err);

extern osMessageQId ioEventQueueHandle;
extern USBD_HandleTypeDef hUsbDeviceFS;

// Receive ring for USB CDC OUT packets.  The ISR owns the OUT endpoint and
// advances cdcRxHead; cdcTask consumes slots and advances cdcRxTail.  One slot
// always stays armed for the next USB packet, so at most CDC_RX_RING_SIZE - 1
// packets are queued or being parsed.
//
// Re-arming must happen in the ISR.  Deferring it to cdcTask leaves EP1 OUT
// disabled while the host has a packet pending, and every host retry raises a
// NAK interrupt (DOEPINT_NAK) that steals ~30% of the CPU and starves both
// cdcTask and ioEventTask (issue #14).
namespace {
constexpr uint32_t CDC_RX_RING_SIZE = 16;
}

UsbCdcRxBuffer_t cdcRxRing[CDC_RX_RING_SIZE];
volatile uint32_t cdcRxHead = 0;    // ISR-owned
volatile uint32_t cdcRxTail = 0;    // cdcTask-owned

// Count of USB packets dropped because the receive ring was full.
// Incremented in the USB interrupt, where logging is illegal.  The CDC task
// reports these from task context.
volatile uint32_t cdcDropped = 0;

extern "C" uint8_t* cdc_get_rx_buffer(void)
{
    return cdcRxRing[cdcRxHead % CDC_RX_RING_SIZE].buffer;
}

extern "C" void cdc_receive(const uint8_t* buf, uint32_t len)
{
    using namespace mobilinkd::tnc;

    // This is running in an interrupt handler.  No logging of any kind here.

    UsbCdcRxBuffer_t* slot = (UsbCdcRxBuffer_t*) const_cast<uint8_t*>(buf);
    slot->size = len;

    bool queued = false;
    if ((cdcRxHead - cdcRxTail) < (CDC_RX_RING_SIZE - 1) and
        getUsbPort()->queue() != 0 and
        osMessagePut(getUsbPort()->queue(), (uint32_t) buf, 0) == osOK)
    {
        ++cdcRxHead;
        queued = true;
    }

    if (not queued) {
        ++cdcDropped;
    }

    // Always re-arm from the ISR.  On a drop, re-arm the same slot so the host
    // is still ACKed instead of retrying against a disabled endpoint.
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, cdc_get_rx_buffer());
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
}

extern "C" void startCDCTask(void const* arg)
{
    using namespace mobilinkd::tnc;

    auto usbPort = const_cast<UsbPort*>(static_cast<UsbPort const*>(arg));

    usbPort->run();
}

namespace mobilinkd { namespace tnc {


void UsbPort::add_char(uint8_t c)
{
    switch (state_) {
    case WAIT_FBEGIN:
        if (c == FEND) state_ = WAIT_FRAME_TYPE;
        break;
    case WAIT_FRAME_TYPE:
        if (c == FEND) break;   // Still waiting for FRAME_TYPE.
        // Keep the KISS ingress port (high nibble) separate from the command
        // (low nibble): the port must never share bits with RF_DATA.
        frame_->type(c);
        frame_->port(c >> 4);
        ack_bytes_ = 0;
        state_ = WAIT_FEND;
        break;
    case WAIT_FEND:
        switch (c) {
        case FESC:
            state_ = WAIT_ESCAPED;
            break;
        case FEND:
            if (frame_->type() == kiss::FRAME_DATA_ACK and ack_bytes_ != 2) {
                // Short ACK frame: the host promised two ack bytes and sent
                // fewer.  Transmitting it would send a truncated payload and
                // leave nothing to echo, so drop it.
                WARN("KISS ACK frame with %u ack bytes", ack_bytes_);
                hdlc::release(frame_);
            } else if (osMessagePut(ioEventQueueHandle,
                reinterpret_cast<uint32_t>(frame_), osWaitForever) != osOK) {
                hdlc::release(frame_);
            }
            frame_ = hdlc::acquire_wait();
            ack_bytes_ = 0;
            state_ = WAIT_FBEGIN;
            break;
        default:
            if (not kiss::push_kiss_payload(frame_, c, ack_bytes_)) {
                hdlc::release(frame_);
                state_ = WAIT_FBEGIN;  // Drop frame;
                frame_ = hdlc::acquire_wait();
                ack_bytes_ = 0;
            }
        }
        break;
    case WAIT_ESCAPED:
        state_ = WAIT_FEND;
        switch (c) {
        case TFESC:
            // Ack bytes are opaque, so 0xDB and 0xC0 can legitimately appear
            // in them and arrive escaped.  Route them through the same helper.
            if (not kiss::push_kiss_payload(frame_, FESC, ack_bytes_)) {
                hdlc::release(frame_);
                state_ = WAIT_FBEGIN;  // Drop frame;
                frame_ = hdlc::acquire_wait();
                ack_bytes_ = 0;
            }
            break;
        case TFEND:
            if (not kiss::push_kiss_payload(frame_, FEND, ack_bytes_)) {
                hdlc::release(frame_);
                state_ = WAIT_FBEGIN;  // Drop frame;
                frame_ = hdlc::acquire_wait();
                ack_bytes_ = 0;
            }
            break;
        default:
            hdlc::release(frame_);
            state_ = WAIT_FBEGIN;  // Drop frame;
            frame_ = hdlc::acquire_wait();
            ack_bytes_ = 0;
        }
        break;
    }
}

void UsbPort::run()
{
    if (frame_ == nullptr) frame_ = hdlc::acquire_wait();

    while (true) {
        osEvent evt = osMessageGet(queue(), osWaitForever);
        if (evt.status != osEventMessage) {
            continue;
        }

        // Report drops from task context: the ISR may only count them.
        if (cdcDropped) {
            uint32_t dropped = cdcDropped;
            cdcDropped = 0;
            ERROR("USB packets dropped: %lu (CDC RX ring full)", dropped);
        }

        auto usbCdcRxBuffer = (UsbCdcRxBuffer_t*) evt.value.p;

        INFO("USB p %lu", usbCdcRxBuffer->size);

        if (isOpen()) {
            for (uint32_t i = 0; i != usbCdcRxBuffer->size; ++i) {
                add_char(usbCdcRxBuffer->buffer[i]);
            }
        }

        ++cdcRxTail;
    }
}

uint32_t cdcTaskBuffer[ 128 ] __attribute__((section(".safedata")));
osStaticThreadDef_t cdcTaskControlBlock;

// One queue entry per committed RX ring slot.  The ring keeps one slot armed,
// so at most CDC_RX_RING_SIZE - 1 packets can be queued or being parsed; a
// queue depth of CDC_RX_RING_SIZE ensures the queue is never the bottleneck.
uint8_t cdcQueueBuffer[ CDC_RX_RING_SIZE * sizeof( void* ) ];
osStaticMessageQDef_t cdcQueueControlBlock;

void UsbPort::init()
{
    if (cdcTaskHandle_) return;

    osMessageQStaticDef(cdcQueue, CDC_RX_RING_SIZE, void*, cdcQueueBuffer, &cdcQueueControlBlock);
    queue_ = osMessageCreate(osMessageQ(cdcQueue), 0);

    osMutexDef(usbMutex);
    mutex_ = osMutexCreate(osMutex(usbMutex));

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wwrite-strings"    // cmsis-os is not const-correct.

    osThreadStaticDef(cdcTask, startCDCTask, osPriorityNormal, 0, 128, cdcTaskBuffer, &cdcTaskControlBlock);
    cdcTaskHandle_ = osThreadCreate(osThread(cdcTask), this);

    #pragma GCC diagnostic pop
}

bool UsbPort::open()
{
    if (open_ or !cdcTaskHandle_) return open_;

    open_ = true;
    return open_;
}

void UsbPort::close()
{
    open_ = false;
}

bool UsbPort::write(const uint8_t* data, uint32_t size, uint8_t type, uint32_t timeout)
{
    if (!open_) return false;

    uint32_t start = osKernelSysTick();

    if (osMutexWait(mutex_, timeout) != osOK)
        return false;

    using ::mobilinkd::tnc::kiss::slip_encoder;

    auto slip_iter = slip_encoder((const char*)data, size);
    auto slip_end = slip_encoder();

    size_t pos = 0;

    TxBuffer[pos++] = 0xC0;   // FEND
    TxBuffer[pos++] = type;   // KISS Data Frame

    while (slip_iter != slip_end) {
        TxBuffer[pos++] = *slip_iter++;
        if (pos == TX_BUFFER_SIZE) {
            while (open_ and CDC_Transmit_FS(TxBuffer, pos) == USBD_BUSY) {
                if (osKernelSysTick() - start > timeout) {
                    osMutexRelease(mutex_);
                    return false;
                }
                osThreadYield();
            }
            pos = 0;
        }
    }

    // Buffer has room for at least one more byte.
    TxBuffer[pos++] = 0xC0;
    while (open_ and CDC_Transmit_FS(TxBuffer, pos) == USBD_BUSY) {
        if (osKernelSysTick() - start > timeout) {
            osMutexRelease(mutex_);
            return false;
        }
        osThreadYield();
    }

    osMutexRelease(mutex_);

    return true;
}

bool UsbPort::write(const uint8_t* data, uint32_t size, uint32_t timeout)
{
    if (!open_) return false;

    uint32_t start = osKernelSysTick();

    if (osMutexWait(mutex_, timeout) != osOK)
        return false;

    size_t pos = 0;

    auto first = data;
    auto last = data + size;

    while (first != last) {
        TxBuffer[pos++] = *first++;
        if (pos == TX_BUFFER_SIZE) {
            while (open_ and CDC_Transmit_FS(TxBuffer, pos) == USBD_BUSY) {
                if (osKernelSysTick()- start > timeout) {
                    osMutexRelease(mutex_);
                    return false;
                }
                osThreadYield();
            }
            pos = 0;
        }
    }

    while (open_ and CDC_Transmit_FS(TxBuffer, pos) == USBD_BUSY) {
        if (osKernelSysTick() - start > timeout) {
            osMutexRelease(mutex_);
            return false;
        }
        osThreadYield();
    }
    while (open_ and CDC_Transmit_FS((uint8_t*)"\r\n", 2) == USBD_BUSY) {
        if (osKernelSysTick() - start > timeout) {
            osMutexRelease(mutex_);
            return false;
        }
        osThreadYield();
    }

    osMutexRelease(mutex_);

    return true;
}

bool UsbPort::transmit_buffer(size_t pos, uint32_t start, uint32_t timeout)
{
  while (open_ and CDC_Transmit_FS(TxBuffer, pos) == USBD_BUSY) {
    if ((timeout != osWaitForever) and
      (osKernelSysTick() - start > timeout))
    {
      if (USBD_LL_IsStallEP(
        static_cast<USBD_HandleTypeDef*>(hUsbDeviceFS.pClassData),
        CDC_IN_EP))
      {
        USBD_LL_FlushEP(
          static_cast<USBD_HandleTypeDef*>(hUsbDeviceFS.pClassData),
          CDC_IN_EP);
        USBD_LL_ClearStallEP(
          static_cast<USBD_HandleTypeDef*>(hUsbDeviceFS.pClassData),
          CDC_IN_EP);
      }
      return false;
    }
    osThreadYield();
  }
  return true;
}

bool UsbPort::write(hdlc::IoFrame* frame, uint32_t timeout)
{
    if (!open_) {
        hdlc::release(frame);
        return false;
    }

    uint32_t start = osKernelSysTick();

    if (osMutexWait(mutex_, timeout) != osOK) {
      hdlc::release(frame);
      CxxErrorHandler();
      return false;
    }

    using ::mobilinkd::tnc::kiss::slip_encoder2;

    hdlc::IoFrame::iterator begin = frame->begin();
    hdlc::IoFrame::iterator end = frame->begin();
    std::advance(end, frame->size() - 2);           // Drop FCS

    auto slip_iter = slip_encoder2(begin);
    auto slip_end = slip_encoder2(end);

    size_t pos = 0;

    TxBuffer[pos++] = 0xC0;   // FEND
    TxBuffer[pos++] = static_cast<int>((frame->source() | frame->type()) & 0x7F);   // KISS Data Frame

    auto result = true;

    while (result and (slip_iter != slip_end)) {
      TxBuffer[pos++] = *slip_iter++;
      if (pos == TX_BUFFER_SIZE) {
        result = transmit_buffer(pos, start, timeout);
        pos = 0;
      }
    }

    if (result) {
      // Buffer has room for at least one more byte.  It cannot be full here.
      TxBuffer[pos++] = 0xC0;
      result = transmit_buffer(pos, start, timeout);
    }

    if (result and pos == TX_BUFFER_SIZE) {
        // Must send an empty packet to flush the endpoint.
        result = transmit_buffer(0, start, timeout);
    }

    hdlc::release(frame);
    osMutexRelease(mutex_);
    return result;
}


UsbPort* getUsbPort()
{
    static UsbPort instance;
    return &instance;
}

}} // mobilinkd::tnc
