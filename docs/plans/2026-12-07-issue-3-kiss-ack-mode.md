# KISS ACK Mode (Issue #3) — Research + Implementation Plan

**Status:** PLAN ONLY — no code changes made.
**Branch:** `feature/ack-mode` (off `master` @ `5385cc7`, which includes #1 refcounting and #2 TX confirmation)
**Date:** 2026-12-07
**Decisions:** §0. Items 1 and 4 were revised 2026-12-07 after reading the BPQ and Dire Wolf source — see §1.1 for the evidence.

---

## 0. Decisions

| # | Question | Decision |
|---|---|---|
| 1 | Failure semantics | **ACK only when the frame is actually transmitted.** A dropped frame produces no ACK. (Revised — see §1.1. Rob's original "always ACK" is what AXLink does, not what BPQ/Dire Wolf do.) |
| 2 | Enable/disable toggle | **No toggle, no EEPROM.** Once supported, `0x0C` is always handled as an ACK-mode request. |
| 3 | High nibble (multi-drop address) | **Echo it back.** Reply command byte = `0x0C \| (received_port << 4)`. |
| 4 | When to ACK | **When the frame is committed to the transmitter, PTT already on** — the same point Dire Wolf uses. Not at PTT drop. (Revised.) |
| 5 | Branch base | **Land ACK mode first**, off `master`. Do not wait for digipeater. |
| 6 | Versioning | **No `KISS_API_VERSION` bump, no `TOCALL` bump.** |
| 7 | First consumer | **Winlink** (Packet TNC Model: NORMAL or ACKMODE). |

---

## 1. What the feature is

KISS ACK Mode is a host→TNC extension of the KISS command byte: a data frame carries
two host-chosen bytes and the TNC echoes them back once the frame has been sent.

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

This is the load-bearing question, so here is everything the sources actually say.

**BPQ specification** (G8BPQ, "Multi-Drop KISS operation", Karl Medcalf WK5M,
<https://packet-radio.net/wp-content/uploads/2017/04/multi-kiss.pdf>):

> "the special $xC command byte, causing the selected TNC to return an acknowledgment
> when the frame has been sent ... This allows the master to start his timing
> parameters (FRACK, etc.) at the time the frame actually left the TNC."
> "The $aa and $bb ... are not transmitted, but are returned to the master by the TNC
> when the frame is transmitted."

Nothing about failures. The stated purpose is **queue release / timer start**, not
delivery.

**BPQ host implementation** — what the ACK is *used for*. In `g8bpq/LinBPQ`:

* Sending a frame that needs an ACK (`KISSHF.c:1282-1296`): prefix `0x?C` with a
  16-bit link index, **and set `Buffer->Linkptr->L2TIMER = ONEMINUTE`** — "Extend
  timeout". The host arms a one-minute guard *before* handing the frame to the TNC.
* Receiving the ACK (`kiss.c:1548-1561`): `if ((Port->RXMSG[0] & 0x0f) == 0x0c)`,
  read the index, and **restore `LINK->L2TIMER = LINK->L2TIME`**.
* `kiss.c:1546` comment: "WE DONT SUPPORT ACK REQUIRED FRAMES AS A SLAVE - THEY ARE
  ONLY ACCEPTED BY TNCS". ACK mode exists for a host driving a TNC.

So BPQ's ACK means: *"the TNC is no longer holding the frame; resume normal link
timing."* The one-minute guard exists precisely because **the ACK may never come** —
the protocol is built to tolerate a missing ACK.

**Dire Wolf** (`dev`, 1.9; `CHANGES.md`: "This allows an application to receive
notification after a packet has been transmitted"):

* Transmit thread (`xmit.c:539`): `ok = wait_for_clear_channel(...)`. If it times out
  after 60 s, the frame is **discarded at `xmit.c:643-666` and `send_one_frame()` is
  never called** — so `kiss_ackmode_reply()` never runs. **A dropped frame gets no
  ACK.** (I got this wrong in the first draft of this plan; the ack call site is
  unconditional within `send_one_frame`, but the drop path never reaches it.)
* `send_one_frame()` (`xmit.c:1077-1083`): generate the frame audio
  (`layer2_send_frame` → `ax25_only_hdlc_send_frame`, start flag + data + FCS + end
  flag), then `server_send_monitored()`, then `ax25_get_ackmode()` →
  `kiss_ackmode_reply()`. PTT was already turned on by `xmit_ax25_frames()`, and
  TXTAIL + `ptt_set(...,0)` happen *after* `send_one_frame()` returns.
* So Dire Wolf ACKs at: **PTT on, whole frame (including closing flag) already in the
  transmit audio stream, TXTAIL still pending.** Not at PTT drop, and not at
  "handed to the driver".

**AXLink-TNC** (F4HWN, 2026) deviates deliberately: "A frame dropped in RX-only mode
is answered too, so the host never waits forever." That is a host-liveness choice, not
a protocol requirement, and Dire Wolf does not do it.

**Conclusion.** "ACK mode" means *the TNC has sent the frame* — the point where the
frame is committed to the transmitter. It is not "the modem acknowledged receipt"
(that is what the KISS frame itself does at the serial level), not "the frame has
finished leaving the radio", and not a delivery guarantee. A frame that never goes out
produces no ACK, and BPQ's one-minute guard is the designed fallback.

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
| `Core/TNC/M17Encoder.cpp:196-202` | `process_packet()`: CSMA → `send_preamble()` → `send_link_setup()` → `send_basic_packet()`/`send_full_packet()` → notify SENT. Note the M17 encoder hands frames to `m17EncoderInputQueueHandle`, and `M17Encoder::encoderTask` (line ~570) is what actually calls `modulator.send()` (~40 ms per 48-byte frame). **So for M17, SENT means "handed to the M17 encoder queue", which can be well before the bits reach the modulator.** |
| `Core/TNC/M17Encoder.cpp:210-220` | `process_stream()` IDLE LSF: notifies SENT **between** `create_link_setup()` and `send_link_setup()` — the LSF has not even been queued for transmission yet. |
| `Core/TNC/Digipeater.cpp:52-58` | Working completion consumer: sets `tx_completion_queue(digipeaterQueueHandle)` + `add_ref()`, checks `tx_result() != NONE`, releases. |
| `Core/TNC/SegmentedBuffer.hpp` | No `erase`/`pop_front`. Payload bytes cannot be removed from a frame once pushed. |
| `Core/TNC/UsbPort.cpp:176-222`, `SerialPort.cpp:354-420` | `write(data, size, command_byte, timeout)` writes `C0 <cmd> <escaped data> C0`. That is all an ACK needs. |
| `Core/TNC/PortInterface.cpp:118-131` | `ioport` is a single global that flips to `NullPort` on disconnect. Only one host endpoint (USB CDC or Bluetooth SPP) is open at a time. |

Consequences:

* The two sequence bytes **must** be consumed in the parser. `add_fcs()` hashes the
  whole payload (`HdlcFrame.hpp:145-151`), so leaving them in corrupts the AX.25 FCS.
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

### 3.2 Sequence + port capture in the two port parsers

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

### 3.4 The ACK trigger

Dire Wolf ACKs after the frame — closing flag included — has been pushed into the
transmit stream with PTT on. Our equivalent point:

**HDLC path.** `HDLCEncoder::process()` already has everything; it just notifies one
step too early. Move the notification after `send_tail()`:

```cpp
for (auto c : *frame) send(c);
send_tail();                                  // closing flag
notify_completion(frame, TxResult::SENT);
release(frame);
```

That is the whole change. PTT is on (the first `send()` turned it on), the CSMA wait
already succeeded, and the complete frame including the closing flag is committed to
the modulator. This is at or after Dire Wolf's point, never before. No modulator
changes, no new interface, no polling, no ring buffer.

**M17 path.** Do not pretend. `process_packet()` notifies when the frame has been
handed to `m17EncoderInputQueueHandle`, and `encoderTask` is what feeds the modulator
(~40 ms per frame), with TXDELAY inside the first `modulator.send()`. So M17 cannot
share the HDLC trigger without propagating the ack request into the synthesized M17
frames and notifying from `encoderTask`. `process_stream()` is worse: it notifies
between `create_link_setup()` and `send_link_setup()`.

Recommendation: **implement ACK mode on the HDLC path and document M17 as
unsupported** (a `0x0C` frame in M17 mode is transmitted as plain data, no ACK). Winlink
is AX.25/HDLC; nothing in the field sends KISS ACK frames to an M17 modem. If Rob wants
M17 parity, it is a separate, larger change (see §6).

### 3.5 What the ACK means on the wire

"The TNC has committed this frame to the transmitter." It is **not** RF confirmation,
not a delivery guarantee, and not "the frame has finished playing out" — PTT is still
on and TXTAIL is still to come when the ACK goes back. Document it exactly that way,
because the difference matters the moment someone tries to build retries on it.

### 3.6 Dropped frames

No ACK. Specifically: `TxResult::CSMA_TIMEOUT` (10 s of channel-busy in
`do_csma()`), a frame rejected by the modulator queue, and a frame discarded by an
encoder restart. Match Dire Wolf and BPQ, which both leave the host to its own guard
timer (BPQ arms a one-minute one before sending).

The one known risk: if Winlink has no guard timer, a dropped frame hangs the session
until the operator intervenes. That is testable on the bench with Winlink (T7) and, if
it turns out to hang, the fix is a documented deviation — ACK the drop — not a silent
change. Note AXLink already made that choice for exactly this reason.

### 3.7 Echoing the port nibble

Reply command byte is `0x0C | (kiss_port_ << 4)`. Never echo the full received byte —
it may carry other bits. Mobilinkd has one radio port; this exists only for hosts that
believe they are addressing TNC *n* on a multi-drop line.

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

### T3 — Route `0x0C` and arm completion
* `Core/TNC/IOEventTask.cpp:601-619`: `is_data` gate includes `FRAME_DATA_ACK`;
  `add_ref` + `tx_completion_queue(ioEventQueueHandle)` for ACK frames; double release
  and no ACK on enqueue failure

### T4 — Move the HDLC completion to the commit point
* `Core/TNC/HDLCEncoder.hpp:220-223`: `send_tail()` before `notify_completion()`,
  `release()` last
* Verify: existing digipeater completion path unaffected (it only sees the event later)

### T5 — Emit the ACK on completion
* `Core/TNC/IOEventTask.cpp`, top of the frame branch: on `tx_result() != NONE`, if
  `SENT && kiss_ack_req_` write `ioport->write(ack, 2, 0x0C | port<<4, 6)`; otherwise
  debug-log and write nothing; release the completion ref
* Verify: 3-byte reply on the wire while the frame is still transmitting

### T6 — Documentation
* `docs/kiss-ack-mode.md` (no protocol doc exists on `master`). Merge into
  `docs/config-app-requirements.md` if/when the digipeater branch lands.
* Content: wire format; opaque ack bytes; port echo; no toggle; ACK = committed to
  transmitter, PTT still on; no ACK on drop and the host-side guard that makes that
  safe; M17 unsupported; Winlink ACKMODE setting.

### T7 — Host-side test tooling (pyserial)
* `tools/kiss_ack_test.py`:
  * single frame → exactly one ACK, correct bytes, correct command byte
  * ACK arrives while the frame is still being transmitted (timestamp between PTT-on
    and frame end)
  * 5 back-to-back frames → 5 ACKs, in order
  * ack bytes `0xC0`, `0xDB` → verified through FEND/FESC escaping
  * plain `0x00` frame → no ACK
  * high nibble 0x2 → reply command byte `0x2C`
  * CSMA timeout (hold DCD with RF input, or `ppersist=0`) → **no ACK**, and the TNC
    recovers cleanly for the next frame
  * disconnect mid-TX → no hang, pool returns to capacity
  * 500 ACK-mode frames → `ioFramePool` back to full, no leaks

### T8 — Hardware verification
* TNC4 bench, AFSK1200 and FSK9600.
* Neighbouring receiver decodes the frame when an ACK is returned (the ACK write must
  not perturb TX — it happens mid-frame now).
* Winlink Express with Packet TNC Model = ACKMODE: connect, exchange, confirm timing
  behaviour and, specifically, what Winlink does when a frame is dropped (does it hang
  or retry?). That answer decides §3.6.

---

## 5. Risks / pitfalls

1. **FCS corruption if the ack bytes are not stripped** — strip at parse time (§3.2).
2. **Port nibble is destroyed today** by `frame->source(frame->source() & 7)`; capture
   at `WAIT_FRAME_TYPE`, do not try to recover it later.
3. **Do not ack from the encoder or the ISR.** `ioport->write()` takes a mutex and
   reaches USB CDC / UART drivers. It now runs mid-transmission, in the IO task.
4. **Ack byte order is not ours to normalise.** Echo `ack0`, `ack1` in received order.
5. **Double release on enqueue failure** in `IOEventTask` — the extra `add_ref` leaks a
   frame from a 48-entry pool if the modulator queue rejects the frame.
6. **`ioEventQueueHandle` is 16 deep** and shared with RF frames and commands.
   `notify_completion()` posts with a 0-tick timeout, so a full queue silently eats the
   ACK. This is the first design that adds ACK traffic to that queue. If stress testing
   shows drops, raise the depth (main.c `osMessageQStaticDef(ioEventQueue, 16, ...)`).
7. **Encoder restart** (`osMessagePut(hdlcOutputQueueHandle, 0, ...)` on modem change)
   drops queued frames with no completion → no ACK. Accept (decision 1); the host's
   guard timer covers it.
8. **Back-to-back frames**: frame N's ACK is emitted after frame N's closing flag while
   frame N+1 is already being queued. Correct and cheap, but test it.
9. **No `TOCALL` / `KISS_API_VERSION` change** per decision 6.
10. **M17 is not covered** by this design; do not let a `0x0C` frame silently ACK early
    in M17 mode (see §6.1).

---

## 6. Residual questions

1. **M17:** implement ACK mode for HDLC only and document M17 as unsupported
   (recommended), or do the extra work to propagate the ack request into the M17
   frame path and notify from `M17Encoder::encoderTask`? The second option also fixes
   the `process_stream()` early-notify.
2. **Winlink's behaviour on a dropped frame** (§3.6): if the bench test shows Winlink
   hanging forever with no ACK, add a documented deviation that ACKs drops (AXLink's
   choice) rather than shipping a protocol that can wedge the host.
3. **Digipeater completions** still fire at SENT. After T4 they fire after
   `send_tail()`, which is harmless (the digi only releases a ref). No further action.
