# KISS ACK Mode (Issue #3) — Research + Implementation Plan

**Status:** PLAN + one prerequisite fix — no ACK-mode code changes yet.
**Branch:** `feature/ack-mode` (off `master` @ `5385cc7`, which includes #1 refcounting and #2 TX confirmation)
**Date:** 2026-12-07 (rev 7, 2026-12-11: review findings scoped into T7; M17 packet framing fix landed in `ce291c8`)
**Decisions:** §0 (Rob). Semantics evidence: §1.1. Design shape: §3.0.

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
| `Core/TNC/HdlcFrame.cpp:18-21`, `HdlcFrame.hpp:207-215` | **`hdlc::release()` is the single path back to the pool**: it calls `IoFramePool::release()`, which decrements `ref_count_`, calls `clear()` and pushes the frame onto the free list. 50 call sites in 15 files, all through this one function; nothing calls the pool directly. No call site runs in ISR context (all in `demodulatorTask`, `startSerialTask`, `startIOEventTask`, `encoderTask`, `M17Encoder::run`, `startDigipeaterTask`, `testToneTask`). |
| `Core/TNC/HDLCEncoder.hpp:200-232` | `process()`: `add_fcs()`, CSMA, bit stream, `notify_completion(SENT)` (line 221), `release()`, then `send_tail()`. SENT is emitted **before** the closing flag is queued, and the frame is released before it too. `CSMA_TIMEOUT` at line 207. |
| `Core/TNC/HDLCEncoder.hpp:226-232`, `M17Encoder.h:92` | `notify_completion()` sets `tx_result_` **only when a completion queue is attached**. |
| `Core/TNC/HDLCEncoder.hpp:158-180` | `do_csma()`: `while (counter < 1000) { osDelay(slot_time_ * 10); counter += slot_time_; ... }` — with `slot_time_ == 0` the counter never advances and the loop **never times out**. |
| `Core/TNC/M17Encoder.cpp:158-202` | `process_packet()`: CSMA → `send_preamble()` → `send_link_setup()` → `send_basic_packet()`/`send_full_packet()` → notify SENT → release. **Notifies SENT on every path**, including the `State::ACTIVE` protocol-violation drop and the bad-state default, which queue nothing. |
| `Core/TNC/M17Encoder.cpp:530-560` | `M17Encoder::run()` dispatches on `frame->source()`: 0x00 basic packet, 0x10 encapsulated packet, 0x20 voice stream, anything else released. |
| `Core/TNC/M17Encoder.cpp:205-245, 380-400, 566-590` | Voice stream: `process_stream()` LSF branch releases the host frame **before** `send_link_setup()` queues the LSF; audio frames go through `send_stream()`, which calls `frame->clear()`, rebuilds the frame in place and moves ownership to `encoderTask`; `encoderTask` is the only place an audio frame is released. |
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
* Frame lifetime has exactly one choke point. That is where the ACK belongs.

---

## 3. Design

### 3.0 Shape of the design

The contract is "ACK when the frame has been queued for transmit and its buffer is
free". The buffer is freed in exactly one function (`hdlc::release()`), so the ACK is
posted there, guarded by `kiss_ack_req && tx_result == SENT`. No encoder path posts an
ACK, and no future path can forget to.

That leaves two things per mode: **ordering** (the frame must be released only after
its last sub-frame is queued) and **state** (`tx_result` must say SENT only when
something was actually queued, and the ack fields must survive buffer reuse). Counting
those is bounded and stable; counting "post sites" is not, because it moves with
scope.

### 3.1 ACK state on `IoFrame`

Add to `Core/TNC/HdlcFrame.hpp`, next to the TX-confirmation fields:

```cpp
uint8_t kiss_ack_[2]{0, 0};   // echoed verbatim, never interpreted
uint8_t kiss_port_{0};        // command-byte high nibble, captured at parse time
bool    kiss_ack_req_{false};
```

plus accessors and reset in `clear()`. ~4 bytes/frame, x48 ≈ 192 B `.bss`. No refcount
or completion-queue involvement.

Two-byte array rather than a `uint16_t`: the field is opaque, BPQ (low first) and Dire
Wolf (high first) disagree on which end is which, and echo order must be preserved.

### 3.2 Ack byte + port capture in the two port parsers

`UsbPort::add_char()` (`Core/TNC/UsbPort.cpp:51`) and `startSerialTask()`
(`Core/TNC/SerialPort.cpp:112`), `WAIT_FRAME_TYPE` state:

```cpp
frame->type(c);                                        // existing
if ((c & 0x0F) == kiss::FRAME_DATA_ACK) frame->kiss_port(c >> 4);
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
* Capture all four bits. `IoFrame::RF_DATA` is `0x80`, and `IOEventTask.cpp:590` tests
  it before the data gate, so a host command byte of `0x8C` is currently routed as an
  RF frame. Do not put host ingress in the same bits as `RF_DATA`; see §7 R4.

### 3.3 Routing, and the ACK post inside `release()`

`Core/TNC/IOEventTask.cpp:604` gate only:

```cpp
bool is_data = (frame->type() & 0x0F) == IoFrame::DATA
            || frame->type() == kiss::FRAME_DATA_ACK;
```

No `add_ref`, no `tx_completion_queue`, no completion consumer in the IO task.

The ACK is produced by the release path:

```cpp
// HdlcFrame.cpp
void release(IoFrame* frame)
{
    TxAck ack;
    if (ioFramePool().release(frame, &ack) and ack.req)   // refcount hit 0
        post_tx_ack(ack);                                 // ring push + wake IO task
}
```

`IoFramePool::release()` captures the ack info **inside** its critical section, before
`clear()`, and only when the refcount reaches zero:

```cpp
bool release(frame_type* frame, TxAck* ack_out)
{
    bool freed = false;
    auto x = taskENTER_CRITICAL_FROM_ISR();
    if (--frame->ref_count_ == 0) {
        if (ack_out and frame->kiss_ack_req_ and frame->tx_result_ == TxResult::SENT)
            *ack_out = TxAck{true, kiss_ack_[0], kiss_ack_[1], kiss_port_};
        frame->clear();
        free_list_.push_back(*frame);
        freed = true;
    }
    taskEXIT_CRITICAL_FROM_ISR(x);
    return freed;
}
```

Why here:

* 50 release call sites, one function. A drop path releases with `tx_result` NONE,
  `CSMA_TIMEOUT` or `ABORTED`, so the guard rejects it with no code at all.
* A path added later is covered without anyone remembering to post.
* A digipeater reference delays the post to the final release — still exactly once.
* Runtime cost on the hot path is two boolean reads; the queue post happens only when
  an ACK is actually due.

The alternative (each encoder calls take/post around its own release) was the previous
revision of this plan. It worked, but it made the ACK's correctness depend on a
per-mode edit list that changed every time the scope changed, and it had no answer for
"what if a new release path appears".

### 3.4 Making the release point mean "committed"

With the post in `release()`, the work is ordering and state:

**`notify_completion()` (both encoders)** — set `tx_result_` unconditionally, not only
when a completion queue is attached. Otherwise ACK-mode frames never record SENT.

**HDLC (`HDLCEncoder::process()`)** — the frame is released before `send_tail()`, so
the closing flag is not yet committed when the ACK would fire. Move the release:

```cpp
for (auto c : *frame) send(c);
send_tail();                                  // closing flag
notify_completion(frame, TxResult::SENT);
release(frame);                               // release() posts the ACK
```

CSMA failure already notifies `CSMA_TIMEOUT` — no ACK.

**M17 packet mode (`process_packet()`)** — releases after preamble, LSF and all packet
sub-frames are queued, which is correct. One fix: the `State::ACTIVE`
protocol-violation branch and the `default:` bad-state branch fall through to
`notify_completion(SENT)` while queueing **nothing**. Hoist the result and report
`ABORTED` there.

**M17 voice stream LSF (`process_stream()` IDLE)** — releases the host frame before
`send_link_setup()` queues the LSF. Move the release after it.

**M17 voice stream audio (`send_stream()`)** — `frame->clear()` wipes the ack fields
before the frame is handed to `encoderTask`. Take them before the clear and restore
them after the rebuild. `encoderTask` needs no change: it already calls `release()`.

Release-site inventory for M17Encoder.cpp, for the record: 12 `release()` calls, of
which 8 handle a host-originated frame (117 `run()` unknown source, 177 CSMA timeout,
201 packet success, 218 LSF, 223/240/244 unexpected size/INACTIVE, 589 `encoderTask`
for voice audio) and 4 release internal frames on queue-put failure (258, 282, 353,
395). Only three are successful commits (201, 218, 589); the other five carry no SENT
result and are handled by the guard, with no edits.

**Rejected frames** — never ACK: CSMA timeout (both encoders), a frame rejected by the
modulator queue, a frame dropped by an encoder reset
(`osMessagePut(hdlcOutputQueueHandle, 0, ...)`), and M17 protocol-violation drops.

### 3.5 The ACK ring

> **SUPERSEDED IN IMPLEMENTATION (rev 8, `eb6451e`).** The ring and wake token
> below were not used. `post_tx_ack()` posts one IO event directly: bits 0..15
> carry the two ack bytes and bits 16..26 carry command codes 36..51 for the
> port nibble. `IOEventTask` decodes it and calls `kiss::write_tx_ack()`. The
> `TxAck` ring files were removed. Failure policy is unchanged: queue full
> drops and logs the ACK.

The ring is a frame-lifetime concern, so it lives in the hdlc layer. KISS formatting
stays in the kiss layer.

```cpp
// Core/TNC/TxAck.hpp / TxAck.cpp  (namespace mobilinkd::tnc::hdlc)
struct TxAck { bool req{false}; uint8_t a0{0}, a1{0}, port{0}; };

void post_tx_ack(const TxAck& ack);   // ring push + CMD_TX_ACK
bool tx_acks_pending();
bool pop_tx_ack(TxAck& out);          // one entry, false when empty
```

```cpp
// Core/TNC/Kiss.cpp  (namespace kiss)
void drain_tx_acks();                 // pop each, write C0 cmd a0 a1 C0
```

* Ring of 8 × 4 bytes, head/tail under `taskENTER_CRITICAL`. Single writer (whichever
  task releases the frame), single reader (IO task).
* `post_tx_ack()` pushes, then `osMessagePut(ioEventQueueHandle, CMD_TX_ACK, 0)` so the
  IO task wakes immediately instead of waiting out its 100 ms tick. New command
  `#define CMD_TX_ACK (36 << 16)` in `Core/Inc/main.h`, next free value after 35.
* Ring full: drop and log. Do not spin — `release()` is on everyone's path, and a
  blocked release is worse than a lost ACK (the host has a guard timer).
* `drain_tx_acks()` pops into a local array and writes outside the critical section:
  `ioport->write()` can block on USB/UART.
* `IOEventTask`: `case CMD_TX_ACK: kiss::drain_tx_acks(); break;` **and** a
  `drain_tx_acks()` call at the top of the loop (guarded by `hdlc::tx_acks_pending()`).
  The top-of-loop drain covers a lost token (16-deep shared IO queue).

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

### T4 — `TxAck` ring + post from `release()` (superseded: direct IO event, see §3.5)
* New `Core/TNC/TxAck.hpp` / `.cpp` (hdlc namespace), added to
  `cmake/tnc/CMakeLists.txt`
* `Core/TNC/HdlcFrame.hpp`: `FramePool::release()` gains the `TxAck*` out-parameter and
  the refcount-zero capture (§3.3); `clear()` must not be reached before the capture
* `Core/TNC/HdlcFrame.cpp`: `release()` posts when the pool reports it freed an
  ACK-requesting frame
* `Core/Inc/main.h`: `#define CMD_TX_ACK (36 << 16)`
* Verify: frames released with `tx_result == NONE` never post; pool sizes unchanged

### T5 — Emit the ACK (superseded: direct IO event, see §3.5)
* `Core/TNC/Kiss.cpp`: `drain_tx_acks()` (pop + `ioport->write`)
* `Core/TNC/IOEventTask.cpp`: `CMD_TX_ACK` case + top-of-loop drain
* Verify: 3-byte reply on the wire after release, with the buffer already in the pool

### T6 — HDLC commit ordering
* `Core/TNC/HDLCEncoder.hpp:220-223`: `send_tail()` → `notify_completion()` →
  `release()`
* Verify: digipeater completion path unaffected

### T7 — M17: report submission, not intent (§7 R1, R2)

The ACK contract is "committed to the transmitter". M17 cannot honour that today.
The subframe helpers are fire-and-forget (`send_preamble`, `send_link_setup`,
`send_packet_frame` all return `void` and only log a failed `osMessagePut`), and the
voice path releases its carrier frame with no `tx_result` at all. T7 is therefore not
a reordering exercise, it is a reporting exercise. Line numbers are against `ce291c8`.

**T7.1 — subframe helpers report success**

`bool send_preamble()`, `bool send_link_setup()`, `bool send_packet_frame(...)`,
`bool send_basic_packet(...)`, `bool send_full_packet(...)`: `true` when every required
subframe reached `m17EncoderInputQueueHandle`.

* Preamble failure is logged but non-fatal: the LSF sync burst still acquires.
* LSF failure is fatal: skip the data frames, they are undecodable without it.
* A missing data subframe is fatal: the packet cannot be reassembled without it.

**T7.2 — `process_packet` reports the aggregate**

* `bool ok = send_preamble(); ok = send_link_setup() && ok;` then the packet body,
  folding each `send_packet_frame()` result into `ok`.
* Single exit: `notify_completion(frame, ok ? SENT : ABORTED); release(frame);`
  at `:213-214`. One release, one completion.
* The `State::ACTIVE` protocol-violation branch (`:205-209`) and the `default` bad-state
  branch (`:210-212`) currently fall through to the unconditional `SENT` at `:213`. Both
  must notify `ABORTED` and release instead: the frame was never submitted.
* CSMA timeout (`:189-190`) and the out-of-range size guard (`:167-177`) already notify
  their result and release. Leave them; they post no ACK.

**T7.3 — voice stream: set `SENT` before the release in `encoderTask`**

**SUPERSEDED — do not implement as written.** Commit 2 on `fix/m17-packet-mode-defects`
(`docs/plans/2026-12-11-m17-packet-mode-defects.md`, D2) stops `send_stream()` recycling
the host frame and moves the `0x2C` release to `process_stream()`. After that, `encoderTask`
releases only internal air frames and there is no `tx_result` to set. If the fixes branch
lands first, this task disappears; if not, it is needed as described.

`encoderTask` (`:583-608`) releases the carrier frame at `:607` with `tx_result` still
`NONE`, so a `0x2C` frame can never post an ACK. Set `SENT` immediately before that
release. Internal frames (preamble, LSF, packet subframes, BERT) never carry
`kiss_ack_req`, so an unconditional set is safe there.

**T7.4 — `send_stream` must carry the ack request across `clear()`**

**SUPERSEDED — do not implement as written.** D2 (commit 2 on
`fix/m17-packet-mode-defects`) removes the `clear()` on the host frame entirely, so there
are no ack fields to preserve. Keep this text only as a description of the hazard if the
fixes branch is not merged first.

`frame->clear()` at `:399` resets `frame_type_`, `tx_completion_queue_`, `tx_result_`
and `ref_count_`, and will wipe the new ack fields. Save `{req, ack0, ack1, port}`
before `:399` and restore them after `:401`.
Do **not** restore `tx_result_` or `tx_completion_queue_`: `clear()` is right to reset
those, and a stale `SENT` is exactly the false ACK this section exists to prevent.
If `osMessagePut` at `:407` fails, `send_stream` releases the carrier itself at `:413`
with `tx_result` `NONE` — correct per decision 1, no ACK, but the host is left waiting,
so this is the path the host-side guard timer has to cover.

**T7.5 — `process_stream` LSF ordering**

**Also folded into D2** (commit 2, `fix/m17-packet-mode-defects`) because it is the same
false-`SENT` class as R1. If the fixes branch lands first, skip this task.

`:230-232` notifies `SENT` and releases the host LSF frame *before* `send_link_setup()`
is queued. Reorder to:

```cpp
// Preamble failure is tolerated: the LSF sync burst still acquires.
if (!back2back && !send_preamble()) WARN("M17 preamble not queued; continuing");
create_link_setup(frame, type);
bool ok = send_link_setup();
notify_completion(frame, ok ? TxResult::SENT : TxResult::ABORTED);
release(frame);
if (ok) state = State::ACTIVE;
```

The preamble policy must match D1's: a lost preamble costs acquisition margin, not data
integrity, so it must not turn a queued frame into a failure.

**T7.6 — release-site inventory (do not re-derive)**

| site | frame | result set | ACK? |
|---|---|---|---|
| `:117` `run()` default | host | none | no — unknown source selector |
| `:131` keep-alive LSF | internal | none | no |
| `:175-176` size guard | host | `ABORTED` | no |
| `:189-190` CSMA timeout | host | `CSMA_TIMEOUT` | no |
| `:213-214` packet commit | host | `SENT`/`ABORTED` | **yes, once** |
| `:230-231` stream LSF | host | `SENT`/`ABORTED` | **yes, once** |
| `:236` bad LSF size | host | none | no |
| `:253` bad audio size | host | none | no |
| `:257` `INACTIVE` | host | none | no |
| `:271` preamble queue fail | internal | none | no |
| `:295` LSF queue fail | internal | none | no |
| `:371` subframe queue fail | internal | none | no |
| `:413` stream queue fail | host (carrier) | none | no, by design |
| `:607` encoder release | host carrier today; internal air frame after D2 | **none today** | **yes after T7.3; no ACK once D2 lands** |

**Verify:** `0x0C`, `0x1C`, `0x2C` each ACK exactly once; internal frames never ACK;
an injected `osMessagePut` failure in the LSF or a data subframe produces `ABORTED` and
no ACK; the pool returns to capacity in all three modes.

### T8 — Fix the CSMA timeout bug (§5.3)
* `Core/TNC/HDLCEncoder.hpp:158-180`: the counter must advance even when
  `slot_time_ == 0` (count iterations, or clamp the slot to 1)
* Verify: with a sustained busy channel and `slot`/`persist` = 0, `do_csma()` returns
  false in bounded time instead of spinning forever. Note the real bound: the loop
  delays `ceil(1000/slot) * slot * 10 ms`, worst case **12.45 s at slot 249**
  (`slot_time_` is `uint8_t`), so "10 s" was never accurate. M17's loop is
  1000 x 40 ms = **40 s**. See §7.3.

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
  * 100 ACK-mode frames → `ioFramePool` back to full, no leaks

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
4. **The post lives on every frame's release path.** A bug there affects all frames,
   not just ACK-mode frames. Keep the guard exactly `kiss_ack_req && tx_result == SENT`
   and keep the failure mode non-blocking: ring full drops the ACK, it never stalls the
   release.
5. **`release()` is ISR-safe today because all 50 call sites are in tasks.**
   `taskENTER_CRITICAL_FROM_ISR` suggests it was written to be callable from an
   interrupt, but the queue post is not ISR-safe. If a release ever moves into an ISR,
   the post has to move out of `release()` again.
6. **Do not ack from the encoder.** `ioport->write()` takes a mutex and reaches USB CDC
   / UART drivers. The release only pushes to the ring; the IO task writes.
7. **Never drain the ring with interrupts masked.** Copy out under
   `taskENTER_CRITICAL`, write outside it.
8. **Ack byte order is not ours to normalise.** Echo `ack0`, `ack1` in received order.
9. **`ioEventQueueHandle` is 16 deep** and shared with RF frames and commands. The
   `CMD_TX_ACK` token can be lost; the top-of-loop drain covers that case, which is why
   the token is not the only path.
10. **`send_stream()` calls `frame->clear()` on the caller's frame.** Take the ack
    fields before that call and restore them after the rebuild, or a voice-stream ACK
    disappears silently — no ACK, no error.
11. **A digipeater reference delays the ACK to the final release.** Still exactly once.
    Not an issue on `master` (no digi fork), but check when the digipeater branch lands.
12. **No `TOCALL` / `KISS_API_VERSION` change** per decision 6.
13. **`acquire_wait()` spins forever on an empty frame pool.** All four M17 subframe
    builders call it (`M17Encoder.cpp:263, 279, 360, 572`), so a pool exhaustion stalls
    the encoder inside `process_packet()` with the host frame still owned and no
    completion reported. That is a hang rather than a false ACK, but under ACK mode it
    is indistinguishable from a lost frame until the guard timer fires. Out of scope for
    T1–T11; it must be in the T9 documentation and the T10 pool-leak check.

---

## 6. Residual questions

1. **Winlink's behaviour on a dropped frame** (§3.4/T11): if the bench test shows
   Winlink hanging forever with no ACK, add a documented deviation that ACKs drops
   (AXLink's choice) rather than shipping a protocol that can wedge the host.
2. **CSMA bounds differ by mode**: 10 s HDLC (actually up to 12.45 s, §7.3), 40 s M17.
   Leave them or align? ACK mode inherits whichever applies.

---

## 7. External review — Amy, 2026-12-11

**Verdict: ACCEPT WITH CHANGES.**

Reviewer read this plan and the cited sources at `2eb601b` on `origin/feature/ack-mode`.
She did **not** build, run hardware, stress a transport, or test Winlink, so T11 remains
the only real proof. Every `file:line` below was re-checked by me against the tree;
nothing here is taken on the reviewer's word. Items marked VERIFIED are confirmed.

Status: **R3 fixed** in `ce291c8`; **R1 and R2 scoped into T7** (T7.1–T7.5) because they
are M17 encoder work, not reordering; **R4–R8 open** — R4 is now tracked as issue #11
and the other M17 items as #8–#10, with the analysis in
`docs/plans/2026-12-11-m17-packet-mode-defects.md`. Line numbers in this section are
against `ce291c8`.

Two notes for whoever executes this:

* **T7.3, T7.4 and T7.5 are superseded by the D2 commit** on
  `fix/m17-packet-mode-defects`. Land that branch first and those three tasks vanish;
  T7.1, T7.2 and T7.6 still apply.
* **The framing fix now exists on both branches** (`ce291c8` here, `958aef0` there).
  Rebase `feature/ack-mode` onto `fix/m17-packet-mode-defects` and drop this branch's copy
  rather than merging two identical changes.

### 7.1 Blockers

**R1. M17 reports SENT without proof of submission — T7 was not sufficient. VERIFIED.**

`send_preamble()`, `send_link_setup()` and `send_packet_frame()` all return `void`.
On an `osMessagePut` failure each releases the subframe and logs, and the caller cannot
see it (`M17Encoder.cpp:261-374`). `process_packet()` then calls
`notify_completion(frame, SENT)` unconditionally at `:213`, and the `State::ACTIVE`
protocol-violation and `default` bad-state branches fall through to it as well. A frame
whose LSF or one data subframe never reached the encoder queue is still acked, and so is
one that was never submitted at all.

Scoped in **T7.1/T7.2**: `bool` returns from every subframe helper, folded into one `ok`
at the single exit, with `ABORTED` on the two fall-through branches. Preamble failure is
deliberately tolerated (the LSF sync burst still acquires); LSF or data-subframe failure
is fatal.

**R2. Voice stream never ACKs, and its LSF ACKs too early. VERIFIED.**

`send_stream()` recycles the caller's frame (`frame->clear()` at `:399`) and queues it;
`encoderTask` releases it at `:607` with `tx_result` still `NONE`, so the choke point
sees `NONE` and posts nothing. Preserving ack fields across `clear()` is necessary but
not sufficient: something has to set `SENT` before that release.
Separately, `process_stream()` notifies `SENT` and releases the LSF at `:230-231`
*before* `send_link_setup()` is queued at `:232` — an ACK ahead of commit.

Scoped in **T7.3–T7.5**: `SENT` before the encoder release; save/restore
`{req, ack0, ack1, port}` around `clear()` while leaving `tx_result` and the completion
queue cleared; reorder the LSF path and set `ACTIVE` only when the LSF actually queued.

**R3. `send_full_packet()` remaining-length bug. VERIFIED, pre-existing. FIXED 2026-12-11.**

`it` is advanced 30 bytes at `:318` but `i` starts at 0 at `:319`, so
`frame->size() - i` at `:322` counts the LSF again and `std::advance(it, len)` can pass
`end()` (UB). `create_link_setup()` FULL_PACKET (`:422-429`) also advances 30 bytes with
no size check. Not caused by ACK mode, but it decides whether `0x1C` ever ACKs truthfully.

Fixed by introducing `m17::LSF_SIZE`, `PACKET_CHUNK_SIZE`, `MAX_PACKET_DATA`,
`MAX_PACKET_FRAMES` and `packet_metadata()` in `M17.h`; starting `i` at `LSF_SIZE`;
casting the `std::advance` distance to `ptrdiff_t` (32-bit target, where `size_t` and
`ptrdiff_t` are both 32 bits, but the cast keeps the intent explicit); and rejecting a
frame whose payload is outside 1..823 bytes in `process_packet()` with `ABORTED` so no
ACK is posted. `LinkSetupFrame::frame_t`, `lsf_t` and `lsf_buffer_t` now derive from
`LSF_SIZE` instead of carrying their own literal.

**Frame numbering changed in the spec.** M17 v2.2.0 (9 Dec 2026, superseding the 2.0.11
cover on the published PDF) defines byte 25 as a 1-bit EOF flag plus a 5-bit Packet
Frame/Byte Counter: the frame index 0..31 while EOF is 0, and the number of valid bytes
1..25 when EOF is 1. The old "frame number 32+N means last frame" wording is gone.
The bytes on the air are identical either way, because `(32 + len) << 2` equals
`0x80 | (len << 2)` for every len in 1..25, so this is a re-interpretation rather than an
interop break. What is new and normative is the ceiling and the padding: 1..33 packet
frames, at most 823 bytes of application data, and the last chunk zero padded to 25
bytes (the firmware previously re-sent stale bytes from the preceding chunk).

**R4. High nibble 8-15 is misrouted and §3.2 truncated it. VERIFIED.**

`IoFrame::RF_DATA == 0x80` (`HdlcFrame.hpp:48`) and `IOEventTask.cpp:590` tests
`source() & RF_DATA` *before* the data gate, so a host command byte of `0x8C` takes the
RF output path. Decision 3 says any high nibble is accepted.
§3.2 captured `(c >> 4) & 0x07`, folding ports 8-15 onto 0-7 (`0x8C` echoed as `0x0C`);
corrected inline to `c >> 4`. Fix the routing too: host ingress must not share bits with
`RF_DATA`.

**R5. ACKs are not bound to the connection that sent the frame. VERIFIED structurally.**

**RESOLVED — not a requirement (owner decision, 2026-12-15).** KISS is a single-host-port
protocol. The firmware does not track connection or session identity and will not add
one; the ACK goes to whichever host port is active when it is written, and
disconnect/reconnect behavior is host-side. No code change.

`ioport` is swapped by `openSerial()` / `openNull()` (`PortInterface.cpp:92-133`), frames
carry no session identity, and the ACK resolves `ioport` at write time. A frame that
finishes after a disconnect or port switch acks to the wrong link, or nowhere. A
generation captured at ingress and checked at write would fix it, but it changes the
`TxAck` record — decision needed (7.4).

### 7.2 Should-fix

**R6. "Non-blocking" post is not non-blocking, and ACK capacity is unproven.**

`osMessagePut(q, msg, 0)` is not zero-wait in this CMSIS wrapper: `millisec /
portTICK_PERIOD_MS` gives 0, which is forced to 1 tick (`cmsis_os.c:1067-1089`), so in
task context it can block one tick. That applies to `notify_completion()`
(`HDLCEncoder.hpp:230`) and to the proposed `CMD_TX_ACK`. The ring is 8 deep, the HDLC
output queue is 8, `ioEventQueueHandle` is 16, and the number of in-flight
ACK-requesting frames is not bounded by 8 once digipeater refs and M17 are counted.
Decide: reserve at admission, or ship lossy ACKs after commit (7.4).

**R7. UART write leaks the port mutex on a short-write timeout. VERIFIED.**

`SerialPort.cpp:399-402` returns `false` without `osMutexRelease(mutex_)`, unlike the two
DMA-busy exits at `:385` and `:408`. Every later write on that port blocks forever,
ACKs included. Pre-existing; must be fixed before T5 relies on this path.

**R8. Parser and mode-change gaps. Accepted, not re-verified line by line.**

Check the USB ingress enqueue result; reset parser state and the ack-prefix counter on
UART error; run escaped and literal bytes through the same helper; drop frames with
fewer than two ack bytes before they reach the FCS. A modem change suspends the M17
worker (`M17Encoder.cpp:152`) and is neither `ABORTED` nor a flush — define whether
pending work drains or is cancelled and released, and prove queued audio frames are
returned. Suspending the task is not proof.

### 7.3 Corrections to this plan's numbers

* T8's "<= 10 s" was wrong: the loop delays `ceil(1000/slot) * slot * 10 ms`, worst case
  **12.45 s at slot 249**. M17 is 1000 x 40 ms = **40 s** despite its 10 s comment.
* T10's negative control ("set `slot`/`persist` = 0") does not produce a timeout:
  `do_csma()` returns true immediately when `!dcd()` (`HDLCEncoder.hpp:162`) before
  either setting matters. A negative test needs sustained busy DCD.

### 7.4 Decisions needed from Rob

1. **Session binding (R5): DECIDED — no session binding.** The firmware does not track
   connection/session identity. ACKs go to the active host port; reconnect recovery is
   host-side. No implementation change.
2. **ACK capacity (R6):** reserve ring slots at admission (holding or rejecting frames
   when full), or ship lossy ACKs after commit and document it?
3. **Drop policy (§6.1):** the reviewer says decide "no ACK on drop" now, delete the
   fallback, and make Winlink timeout/recovery an interoperability gate *before*
   implementation. I agree with deleting the fallback, with one caveat: deciding the
   policy does not stop a host from hanging, so the Winlink observation still has to
   happen. Deciding early only stops us from shipping the wrong thing by default.
4. **Application-layer data type specifier (§3.3.2 of the spec).** Packet Mode data is
   "a 1..n byte data type specifier ... followed by payload", with 0x01 = AX.25 and
   0x06 = Winlink. Everything the TNC sends arrived over KISS as AX.25, so the specifier
   would be the constant 0x01 — no negotiation needed. It would still change the on-air
   bytes for every packet, so it needs a bench test against another M17 implementation
   before it lands. Tracked with the frame-type work in #11.

### 7.5 Suggested re-sequence

Ownership, commit-point, session and overload rules first; then T8 and the T10 negative
controls before enabling T3. T5 cannot verify a real host reply before T6/T7 land, so it
needs a synthetic release control. Add queue-saturation, failed-write, reset/reconnect
cases, and separate M17 LSF / audio / EOT coverage. T11 checks RF decode independently
of ACK receipt — they are different assertions.
