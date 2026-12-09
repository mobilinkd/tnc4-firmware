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
| 3 | High nibble | **Echo it back.** Reply command byte = `0x0C \| (received_port << 4)`. |
| 4 | When to ACK | **When the frame has been queued for transmit and its buffer is free to accept another packet.** No timing commitment beyond that. |
| 5 | Branch base | **Land ACK mode first**, off `master`. Do not wait for digipeater. |
| 6 | Versioning | **No `KISS_API_VERSION` bump, no `TOCALL` bump.** |
| 7 | First consumer | **Winlink** (Packet TNC Model: NORMAL or ACKMODE). |
| 8 | Modem coverage | **All modes.** HDLC (AFSK1200/FSK9600) plus all M17 modes: basic packet, encapsulated packet and voice stream. |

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
* High nibble: multi-drop TNC address on a conventional TNC. **In M17 mode the firmware
  uses the high nibble as the frame-type selector** — `M17Encoder::run()` switches on
  `frame->source()`: 0x00 basic packet, 0x10 encapsulated packet, 0x20 voice stream.
  So `0x0C` is an M17 basic packet, `0x1C` an encapsulated packet, `0x2C` voice. All
  three are ACK-capable (decision 8). Echoing the nibble keeps that meaning in the
  reply.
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
* Dire Wolf generates audio into a buffer as fast as the CPU allows, so its ACK marks
  "this frame is in the transmit stream", not "this frame is on the air". Several
  frames can be acknowledged while the first is still playing out.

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
still has up to a full DAC buffer queued and the host may already have another frame
in the 8-deep `hdlcOutputQueueHandle`. Dire Wolf has the same property through its
audio buffer; the difference is only buffer size and where the CPU/air boundary falls.
A host that reads (1) into the ACK is wrong by up to a queue depth of audio.

The honest documentation line: **the ACK means "accepted and committed", not "on the
air".** Anyone building retries on it is using it for something it never promised.

### 1.3 The timing assumption Rob spotted

ACK mode implicitly assumes the TNC will either transmit or drop the frame within a
bounded time, because a host that never gets an ACK has only its own guard timer. Our
bound is the CSMA timeout: 10 s in `HDLCEncoder::do_csma()` (1000 slot-units) and 40 s
in `M17Encoder::do_csma()` (1000 × 40 ms). Those bounds must actually hold — see
§5.3.

---

## 2. What the firmware does today

| Place | Current behaviour |
|---|---|
| `Core/TNC/Kiss.hpp:15-23` | KISS command constants: `0x00` data, `0x01-0x07` parameters, `0xFF` return. No `0x0C`. |
| `Core/TNC/UsbPort.cpp:51-105` | FEND state machine. `add_char()` stores the raw command byte via `frame_->type(c)` (line 59), then pushes every following byte as payload. `frame_->source(frame_->source() & 7)` (line 68) is a **no-op**: the `source()` setter ORs into `frame_type_` instead of assigning, so the nibble survives today by accident. |
| `Core/TNC/SerialPort.cpp:112-230` | Same state machine, duplicated. `frame->type(c)` at line 164, same no-op at line 173. |
| `Core/TNC/IOEventTask.cpp:604` | `if ((frame->type() & 0x0F) == IoFrame::DATA)` → enqueue to `hdlcOutputQueueHandle`; every other type goes to `kiss::handle_frame()`. |
| `Core/TNC/Kiss.cpp:70-73` | `default:` in `handle_frame()` → `hdlc::release(frame)`. **A `0x0C` frame is silently discarded today.** |
| `Core/TNC/HdlcFrame.hpp:56-58` | `IoFrame` carries `tx_completion_queue_`, `tx_result_` (#2) and `ref_count_` (#1). |
| `Core/TNC/HDLCEncoder.hpp:200-232` | `process()`: `add_fcs()`, CSMA, bit stream, `notify_completion(SENT)` (line 221), `release()`, then `send_tail()`. SENT is emitted **before** the closing flag is queued. `CSMA_TIMEOUT` at line 207. |
| `Core/TNC/HDLCEncoder.hpp:158-180` | `do_csma()`: `while (counter < 1000) { osDelay(slot_time_ * 10); counter += slot_time_; ... }` — with `slot_time_ == 0` the counter never advances and the loop **never times out**. |
| `Core/TNC/M17Encoder.cpp:158-202` | `process_packet()`: CSMA → `send_preamble()` → `send_link_setup()` → `send_basic_packet()`/`send_full_packet()` → notify SENT. **Notifies SENT on every path**, including the `State::ACTIVE` protocol-violation drop and the bad-state default, which queue nothing. |
| `Core/TNC/M17Encoder.cpp:530-560` | `M17Encoder::run()` dispatches on `frame->source()`: 0x00 basic packet, 0x10 encapsulated packet, 0x20 voice stream, anything else released. |
| `Core/TNC/M17Encoder.cpp:205-245, 380-400` | Voice stream: `process_stream()` notifies the LSF before it is queued (`create_link_setup()` → notify → `send_link_setup()`) and never notifies audio frames; `send_stream()` re-uses the caller's frame after `frame->clear()`, rebuilds it in place and moves ownership to `encoderTask`, which is the only commit point for audio frames. |
| `Core/TNC/Digipeater.cpp:52-58` | Completion consumer: sets `tx_completion_queue(digipeaterQueueHandle)` + `add_ref()`, checks `tx_result() != NONE`, releases. |
| `Core/TNC/SegmentedBuffer.hpp` | No `erase`/`pop_front`. Payload bytes cannot be removed from a frame once pushed. |
| `Core/TNC/UsbPort.cpp:176-222`, `SerialPort.cpp:354-420` | `write(data, size, command_byte, timeout)` writes `C0 <cmd> <escaped data> C0`. That is all an ACK needs. |
| `Core/TNC/PortInterface.cpp:118-131` | `ioport` is a single global that flips to `NullPort` on disconnect. Only one host endpoint is open at a time. |
| `Core/Inc/main.h:228-270` | Command encoding `(n << 16)`, dispatched by `cmd &= 0x07FF0000`. Next free value is 36. |

Consequences:

* The two ack bytes **must** be consumed in the parser. `add_fcs()` hashes the whole
  payload (`HdlcFrame.hpp:145-151`), so leaving them in corrupts the AX.25 FCS.
* The reply needs no `IoFrame`: `ioport->write(ack, 2, cmd, timeout)` produces exactly
  the required frame, escaping included.
* Only one host port is open at a time, so "reply to the host that asked" needs no
  endpoint routing.
* The port nibble survives today only because `source()` ORs instead of assigning.
  Capture it explicitly at parse time; do not depend on that accident.

---

## 3. Design

### 3.1 ACK state on `IoFrame`

Add to `Core/TNC/HdlcFrame.hpp`, next to the TX-confirmation fields:

```cpp
uint8_t kiss_ack_[2]{0, 0};   // echoed verbatim, never interpreted
uint8_t kiss_port_{0};        // command-byte high nibble, captured at parse time
bool    kiss_ack_req_{false};
```

plus accessors and reset in `clear()`. ~4 bytes/frame, x48 ≈ 192 B `.bss`. No refcount
or completion-queue involvement (§3.3).

Two-byte array rather than a `uint16_t`: the field is opaque, BPQ (low first) and Dire
Wolf (high first) disagree on which end is which, and echo order must be preserved.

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
* Any high nibble is accepted and echoed (decision 3). In M17 mode the nibble is the
  frame-type selector: 0x0/0x1 reach the packet path, 0x2 reaches voice, and all three
  ACK (decision 8).

### 3.3 Routing and the ACK carrier

`Core/TNC/IOEventTask.cpp:604`:

```cpp
bool is_data = (frame->type() & 0x0F) == IoFrame::DATA
            || frame->type() == kiss::FRAME_DATA_ACK;
```

Routing only. **The ACK does not ride on the frame pointer.** No `add_ref`, no
`tx_completion_queue`, no completion consumer in the IO task.

Why not the refcount design: it requires every path that arms a completion to emit
exactly one, and M17 has three commit points — `process_packet()`, the LSF branch of
`process_stream()`, and `encoderTask` for voice-stream audio frames. Each would need
its own `add_ref`/release pairing, and `encoderTask` is a static task that would have
to be handed the completion queue and release the reference itself. A miss leaks a
pool frame silently out of 48, so it fails late and looks like an unrelated bug. A
small ring in the kiss layer costs a few bytes, carries no ownership semantics, and
works identically at all three commit points.

The ack bytes are copied out of the frame at the commit point and posted to the ring
(§3.4); the frame is released exactly as it is today.

### 3.4 The ACK trigger: buffer free, committed for transmit

Not a hardware event, not PTT, not end-of-audio. The trigger is the encoder's
completion notification, which is where the TNC has committed the frame and is
releasing its buffer. Every path must fire it only once the frame is actually queued,
and never when the frame is dropped.

**HDLC (`AFSK1200`/`FSK9600`)** — `HDLCEncoder::process()` notifies before
`send_tail()`. Commit the closing flag first, then notify, copy the ack out, release,
post:

```cpp
for (auto c : *frame) send(c);
send_tail();                                    // closing flag
notify_completion(frame, TxResult::SENT);       // digipeater completion, unchanged
auto ack = kiss::take_ack(*frame);              // POD copy: req, a0, a1, port
release(frame);
kiss::post_tx_ack(ack);                         // buffer already back in the pool
```

Posting after the release makes the "buffer free" promise literally true when the bytes
enter the ring. CSMA failure already notifies `CSMA_TIMEOUT` and drops — no ACK.

**M17 packet mode (0x0/0x1)** — `process_packet()` already notifies after preamble, LSF
and all packet sub-frames are queued, which is correct under this contract. Same
tailoring: take the ack, release, post. One fix: the `State::ACTIVE`
protocol-violation path and the `default:` bad-state path fall through to
`notify_completion(SENT)` while queueing **nothing** — report `TxResult::ABORTED`
there, and nothing is posted.

**M17 voice stream (0x2)** — two commit points, two fixes:

* LSF frame (`process_stream()` IDLE, 30-byte payload): today it notifies SENT
  *between* `create_link_setup()` and `send_link_setup()`, so the ACK would fire before
  the LSF was queued. Move the notify to after `send_link_setup()`, then take the ack,
  release, post — the same tail as HDLC.
* Audio frames (24/26-byte payload, `process_stream()` ACTIVE): `send_stream()` re-uses
  the caller's `IoFrame`, calls `frame->clear()` and rebuilds it in place, then moves
  ownership to `encoderTask`. The commit point is `encoderTask`, after the
  `for (c : *frame) modulator.send(c)` loop. `send_stream()` must take the ack info
  before `clear()` and restore it after the rebuild or it is silently lost;
  `encoderTask` then takes it, releases the frame and posts. Internal frames
  (preamble, LSF, packet sub-frames) carry `req == false`, so that single hook cannot
  double-post an ACK already sent by `process_packet()` or `process_stream()`.

All three M17 paths therefore ACK exactly once, at the point the frame's bits are
committed and the buffer returns to the pool.

**Rejected frames** — never ACK: CSMA timeout (both encoders), a frame rejected by the
modulator queue, a frame dropped by an encoder reset
(`osMessagePut(hdlcOutputQueueHandle, 0, ...)`), and M17 protocol-violation drops.

### 3.5 The ACK ring

New small module `Core/TNC/KissAck.hpp` / `.cpp`, registered in
`cmake/tnc/CMakeLists.txt` (which lists sources explicitly):

```cpp
namespace mobilinkd::tnc::kiss {

struct AckInfo { bool req{false}; uint8_t a0{0}, a1{0}, port{0}; };

AckInfo take_ack(const hdlc::IoFrame& frame);  // copy, no ownership
void    post_tx_ack(const AckInfo& ack);       // ring push + wake the IO task
bool    tx_acks_pending();                     // cheap check for the IO loop
void    drain_tx_acks();                       // write C0 cmd a0 a1 C0 for each
}
```

* Ring of 8 × 4 bytes, head/tail updated inside `taskENTER_CRITICAL`. Single writer
  (encoder task), single reader (IO task).
* `post_tx_ack()` pushes, then `osMessagePut(ioEventQueueHandle, CMD_KISS_ACK, 0)` so
  the IO task wakes immediately instead of waiting out its 100 ms tick. New command
  `#define CMD_KISS_ACK (36 << 16)` in `Core/Inc/main.h`, next free value after 35.
* Ring full: bounded spin on `osDelay(1)`, then drop and log. A dropped ACK is
  recoverable (host guard timer); a wedged encoder is not, so do not spin forever.
* `drain_tx_acks()` copies the ring into a local array inside the critical section and
  writes outside it — `ioport->write()` can block on USB/UART and must not run with
  interrupts masked.
* In `IOEventTask`: `case CMD_KISS_ACK: kiss::drain_tx_acks(); break;` **and** a
  `drain_tx_acks()` call at the top of the loop (guarded by `tx_acks_pending()`). The
  top-of-loop drain is the belt to the token's braces: if the token is lost because the
  16-deep IO queue is full, the ACK still goes out within one tick instead of never.

### 3.6 What the ACK promises, and what it does not

Promises: the frame was accepted, committed to the transmitter, and the buffer is back
in the pool. Does not promise: that the frame is on the air, that it finished playing
out, that a receiver heard it, or any particular timing.

### 3.7 Echoing the port nibble

Reply command byte is `0x0C | (kiss_port_ << 4)`. Never echo the full received byte —
it may carry other bits. In M17 mode this is how a `0x1C` (encapsulated packet) frame
gets a `0x1C` reply.

---

## 4. Work breakdown

### T1 — ACK state on `IoFrame`, protocol constant
* `Core/TNC/Kiss.hpp`: `const uint8_t FRAME_DATA_ACK = 0x0C;`
* `Core/TNC/HdlcFrame.hpp`: `kiss_ack_[2]`, `kiss_port_`, `kiss_ack_req_` + accessors,
  reset in `clear()`
* Verify: Debug build; `arm-none-eabi-size` delta ≈ +192 B bss

### T2 — Parser capture (USB + serial)
* `Core/TNC/Kiss.hpp` / `Kiss.cpp`: `push_kiss_payload()` helper
* `Core/TNC/UsbPort.cpp:51-105`, `Core/TNC/SerialPort.cpp:112-230`: port nibble
  capture, 2-byte diversion, drop frames with fewer than 2 ack bytes
* Verify: build; a plain `0x00` frame is byte-identical on air

### T3 — Route `0x0C` as data
* `Core/TNC/IOEventTask.cpp:601-619`: `is_data` gate includes `FRAME_DATA_ACK`; no
  refcount or completion changes

### T4 — `KissAck` module + `CMD_KISS_ACK`
* New `Core/TNC/KissAck.hpp` / `.cpp`, added to `cmake/tnc/CMakeLists.txt`
* `Core/Inc/main.h`: `#define CMD_KISS_ACK (36 << 16)`
* Ring 8, critical sections, bounded spin on full

### T5 — HDLC trigger
* `Core/TNC/HDLCEncoder.hpp:220-223`: `send_tail()` → `notify_completion()` →
  `take_ack()` → `release()` → `post_tx_ack()`
* Verify: digipeater completion path unaffected

### T6 — M17 triggers (all modes)
* `Core/TNC/M17Encoder.cpp:158-202` (`process_packet`): `ABORTED` instead of `SENT` on
  the protocol-violation and bad-state drops; take/release/post ordering on the
  success path
* `Core/TNC/M17Encoder.cpp:205-222` (`process_stream` LSF): notify after
  `send_link_setup()`, then take/release/post
* `Core/TNC/M17Encoder.cpp` (`send_stream`): take the ack before `clear()`, restore it
  after the rebuild so `encoderTask` can post it
* `Core/TNC/M17Encoder.cpp:566-585` (`encoderTask`): take, release, post after the
  `modulator.send()` loop
* Verify: `0x0C`, `0x1C` and `0x2C` each ACK exactly once; internal frames never ACK;
  pool intact across all three modes

### T7 — Emit the ACK
* `Core/TNC/IOEventTask.cpp`: `CMD_KISS_ACK` case + top-of-loop `drain_tx_acks()`
* Verify: 3-byte reply on the wire after the frame is queued, with the buffer already
  back in the pool

### T8 — Fix the CSMA timeout bug (§5.3)
* `Core/TNC/HDLCEncoder.hpp:158-180`: the counter must advance even when
  `slot_time_ == 0` (count iterations, or clamp the slot to 1)
* Verify: with `slot`/`persist` = 0 and a busy channel, `do_csma()` returns false in
  ≤10 s instead of spinning forever

### T9 — Documentation
* `docs/kiss-ack-mode.md` (no protocol doc exists on `master`). Merge into
  `docs/config-app-requirements.md` if/when the digipeater branch lands.
* Content: wire format; opaque ack bytes; port echo and its M17 meaning; no toggle;
  **ACK = accepted, committed, buffer free — not on the air**; no ACK on drop and the
  host-side guard that makes that safe; all three M17 modes; Winlink ACKMODE setting.

### T10 — Host-side test tooling (pyserial)
* `tools/kiss_ack_test.py`:
  * single frame → exactly one ACK, correct bytes, correct command byte
  * 5 back-to-back frames → 5 ACKs, in order
  * ack bytes `0xC0`, `0xDB` → verified through FEND/FESC escaping
  * plain `0x00` frame → no ACK
  * CSMA timeout (hold DCD with RF input, or `slot`/`persist` = 0) → **no ACK**, and
    the TNC recovers cleanly for the next frame
  * disconnect mid-TX → no hang, pool returns to capacity
  * 500 ACK-mode frames → `ioFramePool` back to full, no leaks

### T11 — Hardware verification
* TNC4 bench, AFSK1200 and FSK9600.
* M17: basic packet (0x0C), encapsulated packet (0x1C) and voice stream (0x2C) each ACK
  exactly once; pool intact across all three.
* Neighbouring receiver decodes the frame when an ACK is returned.
* Winlink Express with Packet TNC Model = ACKMODE: connect, exchange, confirm
  behaviour, and specifically what Winlink does when a frame is dropped (hang or
  retry). That answer may force a documented deviation (§6.1).

---

## 5. Risks / pitfalls

1. **FCS corruption if the ack bytes are not stripped** — strip at parse time (§3.2).
2. **The port nibble survives today only because `source()` ORs instead of assigning.**
   Capture it at `WAIT_FRAME_TYPE`; do not "fix" that no-op line and do not recover the
   nibble later. In M17 mode the nibble also selects packet vs stream.
3. **`do_csma()` never times out when `slot_time_ == 0`.** `counter += slot_time_`
   adds zero, so the `counter < 1000` loop spins forever (with `pperist == 0` it can
   never transmit either). Today that is a silent hang; with ACK mode it becomes "host
   waits forever for an ACK". Must fix in T8. The digipeater config on the unmerged
   branch uses `slot = 0`, so this will bite for real.
4. **Do not ack from the encoder or the ISR.** `ioport->write()` takes a mutex and
   reaches USB CDC / UART drivers. The encoder only pushes to the ring; the IO task
   writes.
5. **Never drain the ring with interrupts masked.** Copy out under
   `taskENTER_CRITICAL`, write outside it.
6. **Ack byte order is not ours to normalise.** Echo `ack0`, `ack1` in received order.
7. **Ring full must not spin forever** — bounded wait, then drop and log.
8. **`ioEventQueueHandle` is 16 deep** and shared with RF frames and commands. The
   `CMD_KISS_ACK` token can be lost; the top-of-loop drain covers that case, which is
   why the token is not the only path.
9. **Encoder restart** drops queued frames with no notification → no ACK, by design.
10. **`send_stream()` calls `frame->clear()` on the caller's frame.** Take the ack
    fields before that call and restore them after the rebuild, or a voice-stream ACK
    disappears silently — no ACK, no error.
11. **`encoderTask` is the only commit point for voice-stream frames.** Do not post
    from `send_stream()`: the buffer is still owned by the encoder task there, so the
    ACK would claim "buffer free" while it is not.
12. **No `TOCALL` / `KISS_API_VERSION` change** per decision 6.

---

## 6. Residual questions

1. **Winlink's behaviour on a dropped frame** (§3.4/T11): if the bench test shows
   Winlink hanging forever with no ACK, add a documented deviation that ACKs drops
   (AXLink's choice) rather than shipping a protocol that can wedge the host.
2. **CSMA bounds differ by mode**: 10 s HDLC, 40 s M17. Leave them or align? ACK mode
   inherits whichever applies.
