# KISS ACK Mode (Issue #3) — Research + Implementation Plan

**Status:** PLAN ONLY — no code changes made.
**Branch:** `feature/ack-mode` (off `master` @ `5385cc7`, which includes #1 refcounting and #2 TX confirmation)
**Date:** 2026-12-07
**Decisions:** §0, revised 2026-12-07 per Rob. Evidence for the semantics is in §1.1.

---

## 0. Decisions

| # | Question | Decision |
|---|---|---|
| 1 | Failure semantics | **ACK only if the frame was queued for transmit.** A frame dropped before it is committed (CSMA timeout, encoder reset, protocol-state violation) produces **no ACK**. |
| 2 | Enable/disable toggle | **No toggle, no EEPROM.** Once supported, `0x0C` is always handled as an ACK-mode request. |
| 3 | High nibble (multi-drop address) | **Echo it back.** Reply command byte = `0x0C \| (received_port << 4)`. |
| 4 | When to ACK | **When the frame has been queued for transmit and its buffer is free to accept another packet.** The ACK makes no timing commitment beyond that. |
| 5 | Branch base | **Land ACK mode first**, off `master`. Do not wait for digipeater. |
| 6 | Versioning | **No `KISS_API_VERSION` bump, no `TOCALL` bump.** |
| 7 | First consumer | **Winlink** (Packet TNC Model: NORMAL or ACKMODE). |
| 8 | Modem coverage | **All modes, including M17.** |

---

## 1. What the feature is

KISS ACK Mode is a host→TNC extension of the KISS command byte: a data frame carries
two host-chosen bytes and the TNC echoes them back once it has taken the frame.

Wire format (both directions, FEND-delimited, standard SLIP escaping applies):

```
host -> TNC   C0 0C ack0 ack1 <AX.25 frame> C0
TNC  -> host  C0 <0x0C | port<<4> ack0 ack1   C0
```

* Command byte low nibble `0xC` = "data to be transmitted, acknowledgement required".
* High nibble is the multi-drop TNC address. We echo what the host sent.
* The two bytes are **opaque**. BPQ puts its own link-table index in them, low byte
  first (`kiss.c:1117-1121`: `ACKWORD & 0xff` then `ACKWORD >> 8`); Dire Wolf reads
  them as `hi<<8 | lo`. Both work only because the TNC echoes them verbatim. Store two
  bytes; do not normalise, swap, or interpret them.
* No enable command, no stored state, no EEPROM change. The command byte is the request.

### 1.1 What "ACK" actually means — the evidence

**BPQ specification** (G8BPQ, "Multi-Drop KISS operation", Karl Medcalf WK5M,
<https://packet-radio.net/wp-content/uploads/2017/04/multi-kiss.pdf>):

> "the special $xC command byte, causing the selected TNC to return an acknowledgment
> when the frame has been sent ... This allows the master to start his timing
> parameters (FRACK, etc.) at the time the frame actually left the TNC."
> "The $aa and $bb ... are not transmitted, but are returned to the master by the TNC
> when the frame is transmitted."

No statement about failures, and no definition of "sent" finer than that.

**BPQ host implementation** — what the ACK is *used for*. In `g8bpq/LinBPQ`:

* Sending a frame that needs an ACK (`KISSHF.c:1282-1296`): prefix `0x?C` with a
  16-bit link index, **and set `Buffer->Linkptr->L2TIMER = ONEMINUTE`** — "Extend
  timeout". The host arms a one-minute guard *before* handing the frame to the TNC.
* Receiving the ACK (`kiss.c:1548-1561`): `if ((Port->RXMSG[0] & 0x0f) == 0x0c)`,
  read the index, and **restore `LINK->L2TIMER = LINK->L2TIME`**.
* `kiss.c:1546` comment: "WE DONT SUPPORT ACK REQUIRED FRAMES AS A SLAVE - THEY ARE
  ONLY ACCEPTED BY TNCS". ACK mode exists for a host driving a TNC.

So BPQ's ACK means *"the TNC is no longer holding the frame; resume normal link
timing"*, and the one-minute guard exists precisely because **the ACK may never come**.

**Dire Wolf** (`dev`, 1.9; `CHANGES.md`: "This allows an application to receive
notification after a packet has been transmitted"):

* Transmit thread (`xmit.c:539`): `ok = wait_for_clear_channel(...)`. On the 60 s
  timeout the frame is **discarded at `xmit.c:643-666` and `send_one_frame()` is never
  called**, so `kiss_ackmode_reply()` never runs. **A dropped frame gets no ACK.** (The
  first draft of this plan claimed otherwise; the ack call site is unconditional inside
  `send_one_frame`, but the drop path never reaches it.)
* `send_one_frame()` (`xmit.c:1077-1083`): generate the frame audio
  (`layer2_send_frame` → `ax25_only_hdlc_send_frame`, start flag + data + FCS + end
  flag), then `server_send_monitored()`, then `ax25_get_ackmode()` →
  `kiss_ackmode_reply()`. PTT was turned on by `xmit_ax25_frames()` before the call;
  TXTAIL and `ptt_set(...,0)` happen after it returns.
* Note what Dire Wolf's structure implies: it generates audio *into a buffer* as fast
  as the CPU allows, so the ACK marks "this frame is in the transmit stream", not
  "this frame is on the air". Several frames can be acknowledged while the first is
  still playing out.

**AXLink-TNC** (F4HWN, 2026) deviates deliberately: "A frame dropped in RX-only mode
is answered too, so the host never waits forever." That is a host-liveness choice, not
a protocol requirement; Dire Wolf does not do it.

**Conclusion.** "ACK mode" means: *the TNC has accepted the frame for transmission and
released its buffer.* It is not modem-level receipt, not "the frame has finished
leaving the radio", not a delivery guarantee, and carries no timing commitment. A
frame dropped before it is committed produces no ACK. BPQ's one-minute guard is the
designed fallback for that case.

### 1.2 What clients think it means, and why the design is unfortunate

Rob's observation, recorded because it is the trap this feature sets: clients use the
ACK for two different things —

1. **"the packet has been sent"** — the BPQ doc's FRACK/T1 use, and
2. **"the TNC can accept another packet"** — the AXLink flow-control use.

(2) can be true while (1) is false, and in our firmware it routinely is: a frame is
acknowledged when the encoder has committed it to the modulator, while the modulator
still has up to a full DAC buffer queued and the host may already have a second frame
in the 8-deep `hdlcOutputQueueHandle`. Dire Wolf has the same property through its
audio buffer; the difference is only the buffer's size and where the CPU/air boundary
falls. So our behaviour is faithful to the reference implementation, but a host that
reads (1) into the ACK will be wrong by up to a queue depth of audio.

The honest documentation line: **the ACK means "accepted and committed", not "on the
air".** Anyone building retries on it is using it for something it never promised.

### 1.3 The timing assumption Rob spotted

ACK mode implicitly assumes the TNC will either transmit or drop the frame within a
bounded time, because a host that never gets an ACK has only its own guard timer. Our
bound is the CSMA timeout: 10 s in `HDLCEncoder::do_csma()` (1000 slot-units) and 40 s
in `M17Encoder::do_csma()` (1000 × 40 ms). Those bounds must actually hold — see the
`slot_time_ == 0` bug in §5.3.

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
| `Core/TNC/HDLCEncoder.hpp:200-232` | `process()`: `add_fcs()`, CSMA, bit stream, `notify_completion(SENT)` (line 221), `release()`, then `send_tail()`. SENT is emitted **before** the closing flag is queued. `CSMA_TIMEOUT` at line 207. |
| `Core/TNC/HDLCEncoder.hpp:158-180` | `do_csma()`: `while (counter < 1000) { osDelay(slot_time_ * 10); counter += slot_time_; ... }` — with `slot_time_ == 0` the counter never advances and the loop **never times out**. |
| `Core/TNC/M17Encoder.cpp:158-202` | `process_packet()`: CSMA → `send_preamble()` → `send_link_setup()` → `send_basic_packet()`/`send_full_packet()` → notify SENT. The sub-frames go to `m17EncoderInputQueueHandle` (3 deep) and `M17Encoder::encoderTask` (~line 570) is what calls `modulator.send()` (~40 ms per frame). Notifies SENT at the end of every path including the `State::ACTIVE` protocol-violation drop, which queues nothing. |
| `Core/TNC/M17Encoder.cpp:205-222` | `process_stream()` IDLE LSF: notifies SENT **between** `create_link_setup()` and `send_link_setup()` — the LSF has not been queued yet. |
| `Core/TNC/M17Encoder.cpp:380-400` | `send_stream()`: `frame->clear()`, rebuilds the frame in place, queues it, and **moves ownership** to the encoder task. No completion notification is ever sent for stream frames. |
| `Core/TNC/M17Encoder.cpp:566-585` | `encoderTask`: `for (c : *frame) modulator.send(c)` then `release(frame)`. This is the real commit/free point for stream frames. |
| `Core/TNC/Digipeater.cpp:52-58` | Working completion consumer: sets `tx_completion_queue(digipeaterQueueHandle)` + `add_ref()`, checks `tx_result() != NONE`, releases. |
| `Core/TNC/SegmentedBuffer.hpp` | No `erase`/`pop_front`. Payload bytes cannot be removed from a frame once pushed. |
| `Core/TNC/UsbPort.cpp:176-222`, `SerialPort.cpp:354-420` | `write(data, size, command_byte, timeout)` writes `C0 <cmd> <escaped data> C0`. That is all an ACK needs. |
| `Core/TNC/PortInterface.cpp:118-131` | `ioport` is a single global that flips to `NullPort` on disconnect. Only one host endpoint (USB CDC or Bluetooth SPP) is open at a time. |

Consequences:

* The two ack bytes **must** be consumed in the parser. `add_fcs()` hashes the whole
  payload (`HdlcFrame.hpp:145-151`), so leaving them in corrupts the AX.25 FCS.
* The reply needs no `IoFrame`: `ioport->write(ack, 2, cmd, timeout)` produces exactly
  the required frame, escaping included.
* Only one host port is open at a time, so "reply to the host that asked" needs no
  endpoint routing.

---

## 3. Design

### 3.1 ACK state on `IoFrame`

Add to `Core/TNC/HdlcFrame.hpp`, next to the TX-confirmation fields:

```cpp
uint8_t kiss_ack_[2]{0, 0};   // echoed verbatim, never interpreted
uint8_t kiss_port_{0};        // received command-byte high nibble, for the echo
bool    kiss_ack_req_{false};
```

plus accessors and reset in `clear()`. ~4 bytes/frame, x48 ≈ 192 B `.bss`.

Two-byte array rather than a `uint16_t`: the field is opaque, and BPQ (low first) and
Dire Wolf (high first) disagree on which end is which. Echo order must be preserved.

Also add a `clear_payload()`-style need: `M17Encoder::send_stream()` re-uses the frame
and calls `clear()`, which would drop the ack fields. Either save/restore around that
call (simplest) or split `clear()` so the ack state survives. Save/restore is fine.

### 3.2 Ack byte + port capture in the two port parsers

`UsbPort::add_char()` (`Core/TNC/UsbPort.cpp:51`) and `startSerialTask()`
(`Core/TNC/SerialPort.cpp:112`), `WAIT_FRAME_TYPE` state:

```cpp
frame->type(c);                                        // existing
if ((c & 0x0F) == kiss::FRAME_DATA_ACK) frame->kiss_port((c >> 4) & 0x07);
```

Then the first two payload bytes of a `0x0C` frame go to `frame->kiss_ack_[0..1]`
instead of `push_back()`. One shared helper so the two copies cannot drift:

```cpp
// Kiss.hpp / Kiss.cpp -- returns false if the frame must be dropped.
bool push_kiss_payload(hdlc::IoFrame* frame, uint8_t c, uint8_t& ack_bytes);
```

* `ack_bytes` is parser-local, reset at each FEND.
* A `0x0C` frame ending with `ack_bytes < 2` is dropped (`release`, debug log).
* Any high nibble is accepted and echoed (decision 3).

### 3.3 Route `0x0C` into the TX queue, with a completion

`Core/TNC/IOEventTask.cpp:604`:

```cpp
bool is_data = (frame->type() & 0x0F) == IoFrame::DATA
            || frame->type() == kiss::FRAME_DATA_ACK;
```

For an ACK-mode frame, arm the completion path exactly as the digipeater does:

```cpp
hdlc::add_ref(frame);
frame->tx_completion_queue(ioEventQueueHandle);
```

The IO task becomes the completion consumer for host frames, so the ACK wakes it
immediately instead of waiting on a poll. If the modulator queue rejects the frame
(`osMessagePut != osOK`), release twice (encoder ref + completion ref) and send no ACK
per decision 1.

### 3.4 The ACK trigger: buffer free, committed for transmit

Not a hardware event, not PTT, not end-of-audio. The trigger is the encoder's existing
completion notification (`TxResult::SENT`), which is exactly the point where the TNC
has committed the frame and is releasing its buffer. What changes is that every mode
must fire it only once the frame is actually queued, and never when the frame is
dropped.

**HDLC (`AFSK1200`/`FSK9600`)** — `HDLCEncoder::process()` currently notifies before
`send_tail()`. Move it so the closing flag is committed first, then notify, then
release:

```cpp
for (auto c : *frame) send(c);
send_tail();                                  // closing flag
notify_completion(frame, TxResult::SENT);
release(frame);
```

CSMA failure already notifies `CSMA_TIMEOUT` and drops — no ACK. Every other HDLC path
transmits, so this is the whole HDLC change.

**M17 packet mode** — `process_packet()` already notifies after preamble, LSF and all
packet sub-frames are queued, which under this contract is correct: the host's buffer
is released and the transmission is committed. Two fixes needed:

* `State::ACTIVE` (protocol violation) and `default:` (bad state) currently fall
  through to `notify_completion(SENT)` while queueing **nothing**. Report
  `TxResult::ABORTED` there so no ACK is sent for a dropped frame.
* Leave the successful path as is.

**M17 stream mode** — two separate fixes:

* IDLE LSF (`M17Encoder.cpp:210-220`): move `notify_completion()` to after
  `send_link_setup()`, so the ACK only fires once the LSF is queued.
* ACTIVE audio frames (24/26-byte): `send_stream()` moves ownership of the frame to
  `encoderTask`, which is the real commit/free point, and no notification is sent
  today. Notify from `encoderTask` after the `for (c : *frame) modulator.send(c)` loop
  and before `release(frame)`. The ack fields must survive `send_stream()`'s
  `frame->clear()` (save/restore, §3.1). This needs `notify_completion()` to be
  callable from the static task — make it a free function in `HdlcFrame.hpp`
  (`notify_tx_completion(IoFrame*, TxResult)`) and have both encoders use it.
* INACTIVE / unexpected-size frames: release with no notification — no ACK, correct.

**Rejected frames** — never ACK: CSMA timeout (both encoders), a frame rejected by the
modulator queue, a frame dropped by an encoder reset (`osMessagePut(hdlcOutputQueueHandle, 0, ...)`),
and M17 protocol-violation drops.

### 3.5 Sending the ACK

In `IOEventTask`, at the top of the frame branch, before the `RF_DATA` test:

```cpp
if (frame->tx_result() != TxResult::NONE) {
    uint8_t ack[2], cmd = 0;
    bool send = frame->kiss_ack_req() && frame->tx_result() == TxResult::SENT;
    if (send) {
        ack[0] = frame->kiss_ack(0);
        ack[1] = frame->kiss_ack(1);
        cmd = kiss::FRAME_DATA_ACK | (frame->kiss_port() << 4);
    }
    hdlc::release(frame);          // buffer is free BEFORE we tell the host
    if (send) ioport->write(ack, 2, cmd, 6);
    continue;
}
```

Release before the write so the ACK's promise ("buffer free") is literally true at the
moment the host receives it. The bytes are copied to the stack first.

### 3.6 What the ACK promises, and what it does not

Promises: the frame was accepted, committed to the transmitter, and the buffer is back
in the pool. Does not promise: that the frame is on the air, that it finished playing
out, that a receiver heard it, or any particular timing.

### 3.7 Echoing the port nibble

Reply command byte is `0x0C | (kiss_port_ << 4)`. Never echo the full received byte —
it may carry other bits. Mobilinkd has one radio port; this exists only for hosts that
believe they are addressing TNC *n* on a multi-drop line.

---

## 4. Work breakdown

### T1 — ACK state on `IoFrame`, protocol constant, shared notify
* `Core/TNC/Kiss.hpp`: `const uint8_t FRAME_DATA_ACK = 0x0C;`
* `Core/TNC/HdlcFrame.hpp`: `kiss_ack_[2]`, `kiss_port_`, `kiss_ack_req_` + accessors,
  reset in `clear()`; free function `notify_tx_completion(IoFrame*, TxResult)`
* Verify: Debug build; `arm-none-eabi-size` delta ≈ +192 B bss

### T2 — Parser capture (USB + serial)
* `Core/TNC/Kiss.hpp` / `Kiss.cpp`: `push_kiss_payload()` helper
* `Core/TNC/UsbPort.cpp:51-105`, `Core/TNC/SerialPort.cpp:112-230`: port nibble
  capture, 2-byte diversion, drop frames with fewer than 2 ack bytes
* Verify: build; a plain `0x00` frame is byte-identical on air

### T3 — Route `0x0C` and arm completion
* `Core/TNC/IOEventTask.cpp:601-619`: `is_data` gate includes `FRAME_DATA_ACK`;
  `add_ref` + `tx_completion_queue(ioEventQueueHandle)` for ACK frames; double release
  and no ACK on enqueue failure

### T4 — HDLC trigger
* `Core/TNC/HDLCEncoder.hpp:220-223`: `send_tail()` before `notify_completion()`,
  `release()` last
* Verify: digipeater completion path unaffected (it only sees the event later)

### T5 — M17 trigger
* `Core/TNC/M17Encoder.cpp:158-202`: `ABORTED` instead of `SENT` on the
  protocol-violation and bad-state drops
* `Core/TNC/M17Encoder.cpp:210-220`: LSF notify after `send_link_setup()`
* `Core/TNC/M17Encoder.cpp` `send_stream()`: preserve ack fields across `clear()`
* `Core/TNC/M17Encoder.cpp` `encoderTask`: notify before `release(frame)`
* Verify: M17 packet and stream both ACK exactly once, after queueing, never on drop

### T6 — Emit the ACK on completion
* `Core/TNC/IOEventTask.cpp`, top of the frame branch (§3.5)
* Verify: 3-byte reply on the wire after the frame is queued, with the buffer already
  back in the pool

### T7 — Fix the CSMA timeout bug (§5.3)
* `Core/TNC/HDLCEncoder.hpp:158-180`: the counter must advance even when
  `slot_time_ == 0` (count iterations, or clamp the slot to 1)
* Verify: with `slot`/`persist` = 0 and a busy channel, `do_csma()` returns false in
  ≤10 s instead of spinning forever

### T8 — Documentation
* `docs/kiss-ack-mode.md` (no protocol doc exists on `master`). Merge into
  `docs/config-app-requirements.md` if/when the digipeater branch lands.
* Content: wire format; opaque ack bytes; port echo; no toggle; **ACK = accepted,
  committed, buffer free — not on the air**; no ACK on drop and the host-side guard
  that makes that safe; the M17 paths; Winlink ACKMODE setting.

### T9 — Host-side test tooling (pyserial)
* `tools/kiss_ack_test.py`:
  * single frame → exactly one ACK, correct bytes, correct command byte
  * 5 back-to-back frames → 5 ACKs, in order
  * ack bytes `0xC0`, `0xDB` → verified through FEND/FESC escaping
  * plain `0x00` frame → no ACK
  * high nibble 0x2 → reply command byte `0x2C`
  * CSMA timeout (hold DCD with RF input, or `slot`/`persist` = 0) → **no ACK**, and
    the TNC recovers cleanly for the next frame
  * disconnect mid-TX → no hang, pool returns to capacity
  * 500 ACK-mode frames → `ioFramePool` back to full, no leaks

### T10 — Hardware verification
* TNC4 bench, AFSK1200 and FSK9600.
* M17: packet mode and stream mode, ACK exactly once each.
* Neighbouring receiver decodes the frame when an ACK is returned.
* Winlink Express with Packet TNC Model = ACKMODE: connect, exchange, confirm
  behaviour, and specifically what Winlink does when a frame is dropped (hang or
  retry). That answer may force a documented deviation (§6.2).

---

## 5. Risks / pitfalls

1. **FCS corruption if the ack bytes are not stripped** — strip at parse time (§3.2).
2. **Port nibble is destroyed today** by `frame->source(frame->source() & 7)`; capture
   at `WAIT_FRAME_TYPE`, do not try to recover it later.
3. **`do_csma()` never times out when `slot_time_ == 0`.** `counter += slot_time_`
   adds zero, so the `counter < 1000` loop spins forever (with `pperist == 0` it can
   never transmit either). Today that is a hang with no visible symptom; with ACK mode
   it becomes "host waits forever for an ACK". Must fix in T7. Note the digipeater
   config on the unmerged branch uses `slot = 0`, so this will bite for real.
4. **Do not ack from the encoder or the ISR.** `ioport->write()` takes a mutex and
   reaches USB CDC / UART drivers. IO task only.
5. **Ack byte order is not ours to normalise.** Echo `ack0`, `ack1` in received order.
6. **Double release on enqueue failure** in `IOEventTask` — the extra `add_ref` leaks a
   frame from a 48-entry pool if the modulator queue rejects the frame.
7. **`ioEventQueueHandle` is 16 deep** and shared with RF frames and commands.
   `notify_completion()` posts with a 0-tick timeout, so a full queue silently eats the
   ACK. First design to add ACK traffic to that queue; raise the depth if stress
   testing shows drops (`main.c` `osMessageQStaticDef(ioEventQueue, 16, ...)`).
8. **Encoder restart** drops queued frames with no completion → no ACK, by design.
9. **M17 stream frames re-use the host's `IoFrame`** and `send_stream()` calls
   `clear()`. Miss the save/restore and the ack silently disappears — with no ACK and
   no error.
10. **Back-to-back frames**: frame N's ACK is emitted after its closing flag while
    frame N+1 is already being queued. Correct by the contract, but test it.
11. **No `TOCALL` / `KISS_API_VERSION` change** per decision 6.

---

## 6. Residual questions

1. **Winlink's behaviour on a dropped frame** (§3.4/T10): if the bench test shows
   Winlink hanging forever with no ACK, add a documented deviation that ACKs drops
   (AXLink's choice) rather than shipping a protocol that can wedge the host.
2. **CSMA bounds differ by mode**: 10 s HDLC, 40 s M17. Leave them or align? Ack mode
   inherits whichever applies.
3. **Digipeater completions** now fire after `send_tail()` (T4). Harmless — the digi
   only releases a reference — but it changes the timing of that release slightly.
