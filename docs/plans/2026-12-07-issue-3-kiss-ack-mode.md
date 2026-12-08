# KISS ACK Mode (Issue #3) — Research + Implementation Plan

**Status:** PLAN ONLY — no code changes made.
**Branch:** `feature/ack-mode` (based on `master` @ `5385cc7`, which includes #1 refcounting and #2 TX confirmation)
**Date:** 2026-12-07
**Decisions:** settled with Rob 2026-12-07 — see §0.

---

## 0. Decisions (settled, do not re-litigate)

| # | Question | Decision |
|---|---|---|
| 1 | Failure semantics | **Always ACK.** The packet is either sent or it times out; the ACK means "the TNC has disposed of this packet". No NAK. |
| 2 | Enable/disable toggle | **No toggle, no EEPROM.** Once supported, `0x0C` is always handled as an ACK-mode request. |
| 3 | High nibble (multi-drop address) | **Echo it back.** Reply command byte = `0x0C \| (received_port << 4)`. |
| 4 | When to ACK | **Only after the packet has actually been transmitted** — not at `TxResult::SENT`, which fires before `send_tail()` and, for M17, before TXDELAY even starts. See §3.4. |
| 5 | Branch base | **Land ACK mode first**, off `master`. Do not wait for digipeater. |
| 6 | Versioning | **No `KISS_API_VERSION` bump, no `TOCALL` bump.** |
| 7 | First consumer | **Winlink** (Packet TNC Model: NORMAL or ACKMODE). |

---

## 1. What the feature is

KISS ACK Mode is a host→TNC extension of the KISS command byte where a data frame
carries a two-byte, host-chosen sequence number and the TNC echoes those two bytes
back once the frame has been transmitted.

Wire format (both directions, FEND-delimited, standard SLIP escaping applies):

```
host -> TNC   C0 0C seq_hi seq_lo <AX.25 frame> C0
TNC  -> host  C0 <0x0C | port<<4> seq_hi seq_lo  C0
```

* Command byte low nibble `0xC` = "data to be transmitted, acknowledgement required".
* High nibble is the multi-drop TNC address. We echo whatever the host sent.
* The two sequence bytes are opaque. The TNC does not interpret them, does not
  transmit them over RF, and returns them unchanged.
* No enable command, no stored state, no EEPROM change. The command byte is the request.

This is the G8BPQ extended-KISS (a.k.a. XKISS) acknowledgement mode, not a Mobilinkd
invention. Primary sources:

* G8BPQ, "Multi-Drop KISS operation" (Karl Medcalf WK5M), §"Acknowledgment Mode":
  <https://packet-radio.net/wp-content/uploads/2017/04/multi-kiss.pdf>
  — "the special $xC command byte, causing the selected TNC to return an
  acknowledgment when the frame has been sent"; "the two bytes ... are not
  transmitted, but are returned to the master by the TNC when the frame is transmitted".
* Dire Wolf `src/kiss_frame.c` (1.9): `XKISS_CMD_ACKMODE` = 12; parses
  `kiss_msg[1] << 8 | kiss_msg[2]` as `ackmodeseq`, strips both bytes before the
  AX.25 parse, and calls `kiss_ackmode_reply()` from `xmit.c::send_one_frame()`
  after `layer2_send_frame()` returns.
* F4HWN/AXLink-TNC README (2026): "The host sends `C0 0C hi lo C0`; once the frame
  has left the TNC the app answers `C0 0C hi lo C0` ... A frame dropped in RX-only
  mode is answered too, so the host never waits forever."
* Dire Wolf issue #691 (Nov 2026): ACKMODE shipped in dev/1.9 and is being pushed to
  HF node operators because hosts otherwise cannot tell when the modem is free.

**Naming:** "XKISS" is overloaded (G8BPQ extended KISS also covers multi-drop, polled
mode and checksum mode; other projects use XKISS for unrelated vendor extensions).
Use "KISS ACK mode (G8BPQ ACKMODE, command 0x0C)" in code and docs.

### Why Winlink cares

Winlink Express has a "Packet TNC Model: NORMAL or ACKMODE" setting. In ACKMODE it
starts T1/FRACK timing when the frame has actually left the TNC instead of guessing
from when it was written to the serial port. That is the whole value of the feature
for our first consumer: the ACK is a timing fence, not a delivery proof.

---

## 2. What the firmware does today

| Place | Current behaviour |
|---|---|
| `Core/TNC/Kiss.hpp:15-23` | KISS command constants: `0x00` data, `0x01-0x07` parameters, `0xFF` return. No `0x0C`. |
| `Core/TNC/UsbPort.cpp:51-105` | FEND state machine. `add_char()` stores the raw command byte via `frame_->type(c)` (line 59), then pushes every following byte as payload. `frame_->source(frame_->source() & 7)` (line 68) destroys the port nibble. |
| `Core/TNC/SerialPort.cpp:112-230` | Same state machine, duplicated. `frame->type(c)` at line 164, `source(source() & 7)` at line 173. |
| `Core/TNC/IOEventTask.cpp:604` | `if ((frame->type() & 0x0F) == IoFrame::DATA)` → enqueue to `hdlcOutputQueueHandle`; every other type goes to `kiss::handle_frame()`. |
| `Core/TNC/Kiss.cpp:70-73` | `default:` in `handle_frame()` → `hdlc::release(frame)`. **A `0x0C` frame is silently discarded today.** |
| `Core/TNC/HdlcFrame.hpp:56-58` | `IoFrame` carries `tx_completion_queue_`, `tx_result_` (#2) and `ref_count_` (#1). |
| `Core/TNC/HDLCEncoder.hpp:200-232` | `process()`: `add_fcs()`, CSMA, bit stream, `notify_completion(frame, SENT)` (line 221), `release()`, then `send_tail()`. **SENT is emitted before the closing flag is even queued.** `CSMA_TIMEOUT` at line 207. |
| `Core/TNC/M17Encoder.cpp:176,200,217` | Notifies SENT right after queueing link setup / packet / LSF. **This is the case Rob called out: M17 would ACK before TXDELAY, preamble, or the frame itself.** |
| `Core/TNC/AFSKModulator.hpp:74,190-209` | `running_`: `-1` idle, `0` half-buffered, `1` running. `empty()` transitions `0 → -1` when the DAC queue runs dry, then `stop_conversion()` + `ptt_->off()`. |
| `Core/TNC/Fsk9600Modulator.hpp:115-280` | `State::STOPPED` after the 5-block FIR flush, then `ptt_->off()`. |
| `Core/TNC/M17Modulator.h:37,180-250` | `State::STOPPED` after `FLUSH_LEN` blocks, then `ptt_->off()`. |
| `Core/TNC/Digipeater.cpp:52-58` | Working completion consumer: sets `tx_completion_queue(digipeaterQueueHandle)` + `add_ref()`, checks `tx_result() != NONE`, releases. |
| `Core/TNC/SegmentedBuffer.hpp` | No `erase`/`pop_front`. Payload bytes cannot be removed from a frame once pushed. |
| `Core/TNC/UsbPort.cpp:176-222`, `SerialPort.cpp:354-420` | `write(data, size, command_byte, timeout)` writes `C0 <cmd> <escaped data> C0`. That is all an ACK needs. |
| `Core/TNC/PortInterface.cpp:118-131` | `ioport` is a single global that flips to `NullPort` on disconnect. Only one host endpoint (USB CDC or Bluetooth SPP) is open at a time. |
| `Core/TNC/IOEventTask.cpp:226-242` | Main loop: `osMessageGet(ioEventQueueHandle, 100)`, `continue` on timeout. Where a pending-ACK flush hooks in. |

Consequences:

* Nothing needs to change to *detect* an ACK frame beyond teaching the two port
  parsers about the port nibble and the two sequence bytes, and teaching
  `IOEventTask` that `0x0C` is a data frame.
* The sequence bytes **must** be consumed in the parser. `add_fcs()` hashes the whole
  payload (`HdlcFrame.hpp:145-151`), so leaving them in corrupts the AX.25 FCS.
* The reply needs no `IoFrame`: `ioport->write({hi, lo}, 2, 0x0C | port<<4, timeout)`
  produces exactly the required frame, escaping included.
* Only one host port is open at a time, so "reply to the host that asked" needs no
  endpoint routing. A disconnect swaps `ioport` to `NullPort` and the ACK is dropped.

---

## 3. Design

### 3.1 ACK state on `IoFrame`

Add to `Core/TNC/HdlcFrame.hpp`, next to the TX-confirmation fields:

```cpp
uint16_t kiss_ack_seq_{0};
uint8_t  kiss_port_{0};     // received command-byte high nibble, for the echo
bool     kiss_ack_{false};
```

plus accessors and reset in `clear()`. Cost: ~5 bytes → 8 with padding, x48 frames ≈
384 B `.bss` worst case (same order as the 240 B added by #2).

Rationale: the ACK request travels with the frame through the modulator. No side
tables keyed by frame pointer, nothing to desync when the encoder restarts
(`osMessagePut(hdlcOutputQueueHandle, 0, ...)`) or a frame is dropped by CSMA.

### 3.2 Sequence + port capture in the two port parsers

In `UsbPort::add_char()` (`Core/TNC/UsbPort.cpp:51`) and `startSerialTask()`
(`Core/TNC/SerialPort.cpp:112`), in the `WAIT_FRAME_TYPE` state:

```cpp
frame->type(c);                                        // existing
if ((c & 0x0F) == kiss::FRAME_DATA_ACK) frame->kiss_port((c >> 4) & 0x07);
```

Then the first two payload bytes of a `0x0C` frame go to `frame->kiss_ack_seq()`
instead of `push_back()`. Required because `SegmentedBuffer` cannot drop leading bytes
and because the FCS is computed over whatever is in the buffer.

Keep the logic in one shared free function so the two copies cannot drift:

```cpp
// Kiss.hpp / Kiss.cpp
// Returns false if the frame must be dropped.
bool push_kiss_payload(hdlc::IoFrame* frame, uint8_t c, uint8_t& ack_bytes);
```

Rules:
* `ack_bytes` is a parser-local counter, reset at each FEND.
* A `0x0C` frame that ends with `ack_bytes < 2` is dropped (`release`, debug log).
* Sequence is assembled big-endian: `seq_hi` first.
* Any high nibble is accepted and echoed (decision 3).

### 3.3 Route `0x0C` into the TX queue

`Core/TNC/IOEventTask.cpp:604`:

```cpp
bool is_data = (frame->type() & 0x0F) == IoFrame::DATA
            || frame->type() == kiss::FRAME_DATA_ACK;
```

No refcount change is needed here — the ACK does not ride on the frame pointer
(§3.4). If the modulator queue rejects the frame (`osMessagePut != osOK`), queue the
ACK immediately as "disposed" instead of dropping it, per decision 1.

### 3.4 Deferring the ACK until the packet has been transmitted

This cannot be done with `TxResult::SENT`. Three facts:

1. `HDLCEncoder::process()` notifies SENT **before** `send_tail()` (the closing flag).
2. SENT fires while up to a full DAC buffer of audio is still queued and unplayed.
3. `M17Encoder::process_packet()` notifies SENT before TXDELAY, preamble and link setup
   have been played — an ACK there can arrive hundreds of ms before the packet starts.

So the ACK needs a *true* end-of-transmission signal, and it needs it without blocking
the encoder. The encoder is the only consumer of the 8-deep `hdlcOutputQueueHandle`;
blocking it for a whole frame duration back-pressures `IOEventTask`, whose
`osMessagePut(..., osWaitForever)` would then stall RF→host forwarding.

**Design: poll the modulator's drain state from the IO task.**

`Modulator` gains one accessor:

```cpp
virtual bool tx_active() const = 0;     // true while audio is still being played out
```

Implementations, straight from each modulator's existing state:
* `AFSKModulator`: `running_ >= 0` (idle is `-1`, set in `empty()` once both halves drain).
* `Fsk9600Modulator`: `state != State::STOPPED` (STOPPED after the 5-block FIR flush).
* `M17Modulator`: `state != State::STOPPED` (STOPPED after `FLUSH_LEN` blocks).

Mark the underlying members `volatile` — `running_` and both `State` members are
written in the DAC ISR and are only read from a task by luck today.

New small module `Core/TNC/KissAck.hpp` / `.cpp`:

```cpp
namespace mobilinkd::tnc::kiss {

struct PendingAck { uint16_t seq; uint8_t port; uint8_t result; };

void queue_ack(const hdlc::IoFrame& frame, hdlc::TxResult result); // called by encoders
void flush_acks_if_idle();       // called from IOEventTask; writes C0 <cmd> hi lo C0
bool acks_pending();             // lets IOEventTask shorten its wait

}
```

* Ring of 8 `PendingAck`, guarded by `taskENTER_CRITICAL` (written by the encoder
  task, read by the IO task).
* `queue_ack()` is called from a single shared helper used by both encoders' existing
  `notify_completion()`, so HDLC and M17 behave identically:

```cpp
void notify_completion(IoFrame* frame, TxResult result) {
    if (frame->kiss_ack()) kiss::queue_ack(*frame, result);          // new
    auto q = frame->tx_completion_queue();
    if (q) { frame->tx_result(result); osMessagePut(q, reinterpret_cast<uint32_t>(frame), 0); }
}
```

* `flush_acks_if_idle()` returns immediately if `getModulator().tx_active()`, else
  drains the whole ring in order. Draining the whole ring is correct: every entry's
  bits were handed to the modulator before the idle state was observed, and idle means
  every queued bit has been played out.
* Ring full (a burst of more than 8 ACK-mode frames): `queue_ack()` spins on
  `osDelay(1)` until the IO task drains. Bounded, self-correcting, never acks early.

`IOEventTask` main loop:

```cpp
kiss::flush_acks_if_idle();
osEvent evt = osMessageGet(ioEventQueueHandle, kiss::acks_pending() ? 2 : 100);
```

Latency: ≤2 ms after the audio ends, versus 100 ms if the wait were left alone. No ISR
plumbing, no new task, no new queue, no change to the completion path the digipeater
uses.

**Why not the alternatives:**
* *Block in the encoder until idle* — stalls the modulator queue and back-pressures the
  IO task during every frame; also destroys the back-to-back preamble optimisation.
* *Post from the DAC ISR* — the drain point is interrupt context, and `ioport->write()`
  reaches USB CDC and UART drivers. Non-starter.
* *Use `TxResult::SENT`* — exactly the bug Rob flagged for M17.

**CSMA timeout / abort:** nothing was (fully) transmitted, so the entry flushes on the
next loop pass as "disposed". Per decision 1 that is the correct ACK.

### 3.5 What the ACK means on the wire

"The TNC is finished with this frame": transmitted, CSMA-timed-out, aborted by a
disconnect, or rejected before it reached the modulator. It is **not** RF confirmation
— no receiver ack, no retry, no delivery proof. Document it that way so nobody builds
a protocol on the wrong assumption.

### 3.6 Echoing the port nibble

Reply command byte is `0x0C | (kiss_port_ << 4)`, where `kiss_port_` is the nibble from
the request. Mobilinkd has one radio port, so this exists only for hosts that believe
they are talking to TNC address *n* in a multi-drop lash-up. Never echo the full
received byte — the request may have carried other bits.

---

## 4. Work breakdown

### T1 — ACK state on `IoFrame`, protocol constant
* `Core/TNC/Kiss.hpp`: `const uint8_t FRAME_DATA_ACK = 0x0C;`
* `Core/TNC/HdlcFrame.hpp`: `kiss_ack_`, `kiss_ack_seq_`, `kiss_port_` + accessors,
  reset in `clear()`
* Verify: Debug build; `arm-none-eabi-size` delta ≈ +400 B bss

### T2 — Parser capture (USB + serial)
* `Core/TNC/Kiss.hpp` / `Kiss.cpp`: `push_kiss_payload()` helper
* `Core/TNC/UsbPort.cpp:51-105`, `Core/TNC/SerialPort.cpp:112-230`: port nibble
  capture, 2-byte diversion, drop frames with fewer than 2 seq bytes
* Verify: build; a plain `0x00` frame is byte-identical on air (no regression)

### T3 — Route `0x0C` into the TX queue
* `Core/TNC/IOEventTask.cpp:601-619`: `is_data` gate includes `FRAME_DATA_ACK`;
  queue a "disposed" ACK if the modulator queue rejects the frame

### T4 — Modulator drain visibility
* `Core/TNC/Modulator.hpp`: `virtual bool tx_active() const = 0;`
* `AFSKModulator.hpp`, `Fsk9600Modulator.hpp`, `M17Modulator.h`: implement; mark the
  state members `volatile`
* Verify: build all three modem types; no change to DAC behaviour

### T5 — `KissAck` module + encoder hook + IO-task flush
* New `Core/TNC/KissAck.hpp` / `KissAck.cpp`, registered in `cmake/tnc/`
* `HDLCEncoder.hpp:226-232` and `M17Encoder.h:92` `notify_completion()`: call the
  shared `queue_ack()`
* `IOEventTask.cpp` main loop: `flush_acks_if_idle()` + adaptive wait
* Verify: 3-byte reply on the wire after PTT drops, not before

### T6 — Documentation
* `docs/kiss-ack-mode.md` (no protocol doc exists on `master`). Merge into
  `docs/config-app-requirements.md` if/when the digipeater branch lands.
* Content: wire format, opaque seq, port echo, no toggle, "ACK = disposed, not RF
  confirmation", CSMA-timeout behaviour, Winlink ACKMODE setting.

### T7 — Host-side test tooling (pyserial)
* `tools/kiss_ack_test.py`:
  * single frame → exactly one ACK, correct seq, correct command byte
  * 5 back-to-back frames → 5 ACKs, in order, all after PTT drops
  * seq `0x00C0`, `0x00DB` → verified through FEND/FESC escaping
  * plain `0x00` frame → no ACK
  * high nibble 0x2 → reply command byte `0x2C`
  * frame dropped by CSMA (hold DCD with RF input, or set `ppersist=0`) → ACK still
    arrives, after the preceding frame's audio ends
  * disconnect mid-TX → no hang, pool returns to capacity
  * 500 ACK-mode frames → `ioFramePool` back to full, no leaks
* Timing assertion: ACK timestamp ≥ frame end, not at hand-off.

### T8 — Hardware verification
* TNC4 bench, AFSK1200 and FSK9600, plus an M17 pass (the M17 case is what proves
  decision 4).
* Neighbouring receiver decodes the frame when an ACK is returned (the ACK write must
  not perturb TX).
* Winlink Express with Packet TNC Model = ACKMODE: connect, exchange, confirm T1
  behaviour and no spurious timeouts.

---

## 5. Risks / pitfalls

1. **FCS corruption if seq bytes are not stripped** — strip at parse time (§3.2).
2. **Port nibble is destroyed today** by `frame->source(frame->source() & 7)`; capture
   it at `WAIT_FRAME_TYPE`, do not try to recover it later.
3. **`tx_active()` is read from a task, written in the DAC ISR.** Mark the state
   members `volatile`; do not wrap a whole frame in a critical section.
4. **Ring overflow must block**, not drop and not ack early.
5. **`ioEventQueueHandle` is 16 deep** and shared with RF frames and commands. This
   design does not post ACK traffic to it (poll-based), so no new pressure. The 2 ms
   wait applies only while an ACK is pending.
6. **Adaptive wait touches watchdog cadence** (`IOEventTask.cpp:227-232`). A shorter
   wait refreshes more often, never less. Safe.
7. **Encoder restart** (`osMessagePut(hdlcOutputQueueHandle, 0, ...)` on modem change)
   drops queued frames with no notification → their ACKs would never be queued. Sweep
   on reset, or accept the loss (see §6).
8. **Back-to-back bursts** produce one idle transition for several frames; all their
   ACKs flush together, in order, after the last frame. Correct, and worth a test.
9. **Do not write the ACK from the encoder or the DAC ISR.** IO task only.
10. **No `TOCALL` / `KISS_API_VERSION` change** per decision 6 — do not "helpfully"
    bump them; it would collide with the unmerged digipeater branch.

---

## 6. Residual questions (minor, answer during implementation)

1. Frames dropped **before** the encoder sees them (modulator queue full, frame pool
   exhausted): plan is to queue a "disposed" ACK (consistent with decision 1). Confirm.
2. Encoder **reset / modem-type change** with frames still queued: sweep the queue and
   ACK them "disposed", or leave them to the host timeout? Plan: sweep.
3. Digipeater completions still fire at `TxResult::SENT` (early). Leave as-is for now
   (out of scope, the digi only uses it to release a reference), or defer those to the
   drain in the same change? Plan: leave as-is and note it.
