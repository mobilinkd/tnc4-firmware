# KISS ACK Mode (Issue #3) — Research + Implementation Plan

**Status:** PLAN ONLY — no code changes made.
**Branch:** `feature/ack-mode` (based on `master` @ `5385cc7`, which includes #1 refcounting and #2 TX confirmation)
**Date:** 2026-12-07

---

## 1. What the feature is

KISS ACK Mode is a host→TNC extension of the KISS command byte where a data frame
carries a two-byte, host-chosen sequence number and the TNC echoes those two bytes
back once it is finished with the frame.

Wire format (both directions, FEND-delimited, standard SLIP escaping applies):

```
host -> TNC   C0  0C  seq_hi  seq_lo  <AX.25 frame>  C0
TNC  -> host  C0  0C  seq_hi  seq_lo                C0
```

* Command byte low nibble `0xC` = "data to be transmitted, acknowledgement required".
* The high nibble is the multi-drop TNC address (0 for a conventional single-port TNC).
* The two sequence bytes are opaque. The TNC does not interpret them, does not
  transmit them over RF, and must return them unchanged.
* There is **no enable command and no "ACK mode" state**. ACK routing is per-frame,
  signalled by the command byte itself. Nothing is stored in EEPROM.

This is the G8BPQ extended-KISS (a.k.a. XKISS) acknowledgement mode, not a Mobilinkd
invention. Primary sources:

* G8BPQ, "Multi-Drop KISS operation" (Karl Medcalf WK5M), §"Acknowledgment Mode":
  <https://packet-radio.net/wp-content/uploads/2017/04/multi-kiss.pdf>
  — "the special $xC command byte, causing the selected TNC to return an
  acknowledgment when the frame has been sent"; "the two bytes ... are not
  transmitted, but are returned to the master by the TNC when the frame is transmitted".
* Dire Wolf `src/kiss_frame.c` (v1.9): `XKISS_CMD_ACKMODE` = 12; parses
  `kiss_msg[1] << 8 | kiss_msg[2]` as `ackmodeseq`, strips both bytes before the
  AX.25 parse, and calls `kiss_ackmode_reply()` from `xmit.c::send_one_frame()`
  after `layer2_send_frame()` returns, emitting a 2-byte payload with the same
  command byte.
* F4HWN/AXLink-TNC README (2026): "The host sends `C0 0C hi lo C0`; once the frame
  has left the TNC the app answers `C0 0C hi lo C0` ... A frame dropped in RX-only
  mode is answered too, so the host never waits forever."
* Dire Wolf issue #691 (Nov 2026) confirms ACKMODE shipped in dev/1.9 and is being
  pushed to HF node operators specifically because hosts otherwise cannot tell when
  the modem is free.

**Naming:** "XKISS" is overloaded (G8BPQ extended KISS includes multi-drop, polled
mode, and checksum mode; some projects use XKISS for their own vendor extensions).
Use "KISS ACK mode (G8BPQ ACKMODE, command 0x0C)" in code and docs.

### What it is used for

1. **Host pacing / flow control.** AXLink (IP over AX.25) uses ACKMODE to know when
   the TNC has finished the previous frame instead of guessing at timing.
2. **Correct T1/FRACK timing.** Winlink Express has a "TNC model: ACKMODE" setting;
   the link timer starts when the frame actually left the TNC, not when it was
   handed to the serial port.
3. **Beacon / digipeater delivery confirmation.** Our own issue asks for this: a
   beacon or digipeated frame that was dropped by CSMA is currently indistinguishable
   from one that went out.

---

## 2. What the firmware does today

| Place | Current behaviour |
|---|---|
| `Core/TNC/Kiss.hpp:15-23` | KISS command constants: `0x00` data, `0x01-0x07` parameters, `0xFF` return. No `0x0C`. |
| `Core/TNC/UsbPort.cpp:51-105` | FEND state machine. `add_char()` stores the raw command byte via `frame_->type(c)` at line 59, then pushes every following byte as payload. |
| `Core/TNC/SerialPort.cpp:112-230` | Same state machine, duplicated. `frame->type(c)` at line 164. |
| `Core/TNC/IOEventTask.cpp:604` | `if ((frame->type() & 0x0F) == IoFrame::DATA)` → enqueue to `hdlcOutputQueueHandle`; every other type goes to `kiss::handle_frame()`. |
| `Core/TNC/Kiss.cpp:70-73` | `default:` in `handle_frame()` → `hdlc::release(frame)`. **A `0x0C` frame is silently discarded today** (`type()` = `0x0C` is neither DATA nor a known parameter). |
| `Core/TNC/HdlcFrame.hpp:56-58` | `IoFrame` already carries `tx_completion_queue_` and `tx_result_` from issue #2, plus `ref_count_` from issue #1. |
| `Core/TNC/HDLCEncoder.hpp:200-232` | `process()` does `add_fcs()`, CSMA, the bit stream, then `notify_completion(frame, SENT)` (line 221) **before** `send_tail()`, and releases the frame. `notify_completion()` posts the frame pointer to `frame->tx_completion_queue()` with a 0-tick timeout. `TxResult::CSMA_TIMEOUT` is reported at line 207. |
| `Core/TNC/M17Encoder.cpp:176,200,217` | Same notification pattern for M17 (SENT / CSMA_TIMEOUT). |
| `Core/TNC/Digipeater.cpp:52-58` | Working example of a completion consumer: sets `tx_completion_queue(digipeaterQueueHandle)` and `add_ref()` before enqueue, then on receipt checks `tx_result() != NONE` and releases. |
| `Core/TNC/SegmentedBuffer.hpp` | No `erase`/`pop_front`. Payload bytes cannot be removed from a frame once pushed. |
| `Core/TNC/UsbPort.cpp:296-353`, `SerialPort.cpp:500-593` | Host-bound IoFrames are written with command byte `(source() | type()) & 0x7F`, FEND/SLIP-escaped, and the last 2 bytes (FCS) dropped. |
| `Core/TNC/KissHardware.cpp:139-181` | Reply helpers (`reply8`/`reply16`/`reply`) all use `ioport->write(data, len, cmd, ...)`; `UsbPort::write(data,size,type,timeout)` writes `C0 <type> <escaped data> C0`. |
| `Core/TNC/PortInterface.cpp:118-131` | `ioport` is a single global that flips to `NullPort` on disconnect. Only one host endpoint (USB CDC or Bluetooth SPP) is open at a time. |

Consequences for the implementation:

* Nothing needs to change to *detect* an ACK frame beyond teaching the two port
  parsers about the two sequence bytes, and teaching `IOEventTask` that `0x0C` is a
  data frame.
* The sequence bytes **must** be consumed in the parser. `add_fcs()` hashes the
  whole frame payload (`HdlcFrame.hpp:145-151`), so leaving the seq bytes in the
  buffer would corrupt the AX.25 FCS.
* The reply needs no `IoFrame` at all: `ioport->write({hi, lo}, 2, 0x0C, timeout)`
  produces exactly the required KISS frame, with escaping handled by `slip_encoder`.
* Only one host port is open at a time, so "reply to the host that asked" needs no
  endpoint routing. A disconnect swaps `ioport` to `NullPort` and the ack is
  harmlessly dropped.

---

## 3. Design

### 3.1 Per-frame ACK state on `IoFrame`

Add to `Core/TNC/HdlcFrame.hpp`, next to the existing TX-confirmation fields:

```cpp
uint16_t kiss_ack_seq_{0};
bool kiss_ack_{false};
```

plus accessors and reset in `clear()`. Cost: ~4 bytes (padding) x 48 frames ≈ 192 B
`.bss` — the same order as the #2 additions (240 B).

Rationale: the completion notification already carries the `IoFrame*`, so the ACK
request travels with the frame through the modulator and comes back on the completion
event. No side tables, no FIFO correlation, no desync when the encoder restarts
(`osMessagePut(hdlcOutputQueueHandle, 0, ...)` at `KissHardware.cpp:921`) or when a
frame is dropped by CSMA.

### 3.2 Sequence capture in the two port parsers

In `UsbPort::add_char()` and `startSerialTask()` (the duplicated state machines),
after `WAIT_FRAME_TYPE`, if the command byte's low nibble is `0x0C`, route the first
two payload bytes into `frame->kiss_ack_seq()` instead of `push_back()`.

Required because `SegmentedBuffer` cannot drop leading bytes. Keep it to a shared
free function so the two copies cannot drift:

```cpp
// Kiss.hpp -- returns false if the frame must be dropped.
bool push_kiss_payload(hdlc::IoFrame* frame, uint8_t c, uint8_t& ack_bytes);
```

Rules:
* `ack_bytes` is a parser-local counter reset at each FEND.
* If the frame ends with `ack_bytes < 2` for a `0x0C` frame → drop it
  (`hdlc::release`), log at debug level.
* `kiss_ack_seq()` is assembled big-endian: `seq_hi` first.
* High nibble of the command byte is accepted and ignored; the reply is always
  sent with `0x0C` (single-port device; documented divergence for multi-drop).

### 3.3 Data-frame routing

`IOEventTask.cpp:604` currently gates on `(frame->type() & 0x0F) == IoFrame::DATA`.
Change the gate to:

```cpp
bool is_data = (frame->type() & 0x0F) == IoFrame::DATA
            || frame->type() == kiss::FRAME_DATA_ACK;
```

Then, for ACK frames only, before enqueuing to `hdlcOutputQueueHandle`:

```cpp
hdlc::add_ref(frame);                          // completion consumer holds a ref
frame->tx_completion_queue(ioEventQueueHandle); // reuse the IO task as the consumer
```

and if the `osMessagePut` to the modulator queue fails, release twice (encoder ref
+ completion ref) so the pool cannot leak.

### 3.4 Sending the acknowledgement

At the top of the frame branch in `IOEventTask` (before the existing
`frame->source() & IoFrame::RF_DATA` test), mirroring `Digipeater.cpp:52-58`:

```cpp
if (frame->tx_result() != TxResult::NONE) {
    if (frame->kiss_ack()) {
        uint8_t reply[2] = { uint8_t(frame->kiss_ack_seq() >> 8),
                             uint8_t(frame->kiss_ack_seq() & 0xFF) };
        ioport->write(reply, 2, kiss::FRAME_DATA_ACK, 6);  // 6-tick timeout
    }
    hdlc::release(frame);
    continue;   // never falls through to the RF/host forwarding path
}
```

Why the IO task and not the modulator task: `ioport->write()` takes a mutex and can
block (USB busy, BLE DMA). Calling it from the encoder right after `notify_completion`
would stall the bit stream **between the last data bit and the closing flag**, risking
a DAC underrun mid-frame. The IO task already owns all other host replies
(`KissHardware.cpp` reply helpers run in that context).

### 3.5 Failure semantics — the one real design decision

The G8BPQ spec has **no NAK**. The only two behaviours that exist in the field are:

* **Dire Wolf** — sends the ACK after `layer2_send_frame()` returns, whether the frame
  was transmitted or dropped.
* **AXLink-TNC** — same, and explicitly documents "a frame dropped ... is answered too,
  so the host never waits forever".

So the options are:

| Option | Behaviour | Field compatibility |
|---|---|---|
| **A (recommended)** | ACK on every `TxResult` (SENT, CSMA_TIMEOUT, ABORTED). ACK means "the TNC is finished with this frame". | Byte-identical to Dire Wolf / AXLink / BPQ. Host never hangs. |
| B | ACK only on `SENT`; silence on failure. | Compatible, but a dropped frame stalls the host until its own timeout. |
| C | ACK on `SENT`, NAK (new opcode, e.g. `0x0D`) on failure. | **Invents protocol.** `0x0D` is "Invalid 13" in Dire Wolf; no host parses it. AXLink would still hang. |

Option A is the only one that does not break hosts, and it is what the issue's
"delivery guarantee" use case actually needs: the host wants to know when it may send
the next frame. If we also want "did it really go out", that belongs in a status
counter (or the existing `GET_ERROR_MSG` / a new hardware command), not in the ACK.

If Rob wants a NAK anyway, it must be a Mobilinkd extension documented as such, and
it must not replace the ACK — otherwise non-Mobilinkd hosts hang.

### 3.6 Timing: what "transmitted" means

`notify_completion(SENT)` fires in `HDLCEncoder::process()` (`HDLCEncoder.hpp:221`)
after the last data bit is queued to the modulator, but *before* `send_tail()` and
before the DAC has played out the last samples (PTT drops later, in
`AFSKModulator::empty()`). So the ACK is emitted a few tens of milliseconds before
the last bit is actually on the air. Dire Wolf has the same property (it acks after
the audio is handed to the sound device).

That is acceptable for pacing and for T1 timing, but it is **not** RF confirmation
and must not be documented as such. If true post-PTT confirmation is wanted, this
feature needs a modulator-level "queue drained / PTT dropped" event, which does not
exist today (the DAC `empty()` callback is in interrupt context).

---

## 4. Work breakdown

Nothing here starts until the open questions in §6 are answered.

### T1 — Protocol constant + ACK state on `IoFrame`
* `Core/TNC/Kiss.hpp`: add `const uint8_t FRAME_DATA_ACK = 0x0C;`
* `Core/TNC/HdlcFrame.hpp`: `kiss_ack_seq_`, `kiss_ack_` + accessors, reset in `clear()`
* Verify: Debug build; `arm-none-eabi-size` delta ≈ +192 B bss
* Test: none yet (fields unused)

### T2 — Parser sequence capture (USB + serial)
* `Core/TNC/Kiss.hpp` / `Kiss.cpp`: `push_kiss_payload()` helper
* `Core/TNC/UsbPort.cpp:51-105`, `Core/TNC/SerialPort.cpp:112-230`: per-frame
  `ack_bytes` counter, divert first two bytes, drop frames with fewer than two
* Verify: build; bench-test that a plain `0x00` frame is byte-identical on the air
  (no regression), and that a `0x0C` frame is assembled with the correct seq

### T3 — Route `0x0C` into the TX queue
* `Core/TNC/IOEventTask.cpp:601-619`: `is_data` gate includes `FRAME_DATA_ACK`;
  `add_ref` + `tx_completion_queue(ioEventQueueHandle)` for ACK frames; double
  release on enqueue failure

### T4 — Emit the acknowledgement
* `Core/TNC/IOEventTask.cpp`: completion branch at the top of the frame handling
* Choose Option A/B/C from §3.5 before writing
* Verify: logic-analyzer / pyserial capture shows `C0 0C hi lo C0` after TX

### T5 — Versioning and discovery
* `Core/TNC/KissHardware.hpp:37`: bump `KISS_API_VERSION` minor (0x0202 → 0x0203)
* `Core/TNC/KissHardware.hpp:199`: `TOCALL` bump (currently `APML30`)
* No capability bit available (all 16 `CAP_*` bits are allocated); discovery is via
  API version, same as the other extended commands
* **Conflict risk:** the unmerged digipeater branch also touches `KissHardware.hpp`
  and may bump the same two values. Land ACK mode first, or rebase deliberately.

### T6 — Documentation
* This repo has no protocol reference doc on `master`; the KISS protocol reference
  (`docs/config-app-requirements.md`) lives only on `feature/digipeater-integration`.
  Add the `0x0C` section there if that lands first, otherwise add
  `docs/kiss-ack-mode.md` and merge the two later.
* Document: wire format, sequence semantics, no-enable-command, single-port high-nibble
  behaviour, "ACK = TNC finished, not RF confirmation", and the failure semantics
  chosen in §3.5.

### T7 — Host-side test tooling
* `tools/` (or the existing `tests/` once the harness branch merges) gets a Python
  script: open the port, send N frames with `0x0C` and unique seqs, verify one ACK
  per frame, correct order, correct seq, correct escaping when seq contains
  `0xC0`/`0xDB`, and no ACK for plain `0x00` frames.
* Case list: single frame; 5 back-to-back frames; seq 0x00C0 and 0x00DB (escape
  path); frame dropped by CSMA (feed RF into the receiver to hold DCD, or set
  `txdelay`/`persist` to force a timeout); USB and Bluetooth transports; disconnect
  mid-TX (no crash, no stuck frame pool).

### T8 — Hardware verification
* TNC4 on the bench, AFSK1200 and FSK9600, and M17 mode for build/regression only.
* Verify a neighbouring receiver actually decodes the frame when an ACK is returned
  (i.e. the ACK write does not perturb TX).
* Confirm frame-pool does not leak: repeat 500 ACK-frame TXs and check
  `hdlc::ioFramePool().size()` returns to capacity.

---

## 5. Risks / pitfalls

1. **FCS corruption if seq bytes are not stripped.** `add_fcs()` hashes the payload.
   Stripping must happen at parse time (§3.2).
2. **Double release on enqueue failure** in `IOEventTask` — the extra `add_ref` leaks
   a frame from a 48-entry pool if the modulator queue rejects the frame.
3. **Shared `ioEventQueueHandle` (16 deep)** also carries RF frames and commands.
   `notify_completion()` posts with a 0-tick timeout, so a full queue silently drops
   the ACK. Under heavy RF load this is possible. Mitigations: raise the depth to 24,
   or move acks to a dedicated 8-deep queue drained by a small task (adds ~700 B RAM).
   Decide when stress-testing.
4. **`send_delay_` back-to-back path**: a second frame skips CSMA, so its `SENT`
   arrives sooner; ordering is still FIFO, so seq correlation stays correct.
5. **Encoder restart** (`osMessagePut(hdlcOutputQueueHandle, 0, ...)` on modem-type
   change) drops queued frames without a completion event → no ACK. Same class as
   the CSMA-drop question; decide whether to sweep the queue and ack them.
6. **M17 mode**: the KISS path is shared, so `0x0C` frames will be accepted in M17
   mode and acked on completion. Fine by construction, but test it.
7. **Don't write the ack from the encoder task** — see §3.4.
8. **API version / TOCALL conflicts** with the unmerged digipeater branch.

---

## 6. Open questions (need Rob before implementation)

1. **Failure semantics** (§3.5): Option A (ACK on every result, matching Dire Wolf /
   AXLink / BPQ), B (ACK only on SENT), or C (invent a NAK opcode)? I recommend A,
   and if "did it really go out" matters, put that in a status counter instead.
2. **"Enabled/disabled" from the issue text**: the standard has no enable command —
   the command byte *is* the request. Do we implement it per-frame (recommended, no
   EEPROM, no config-app change) or add an EEPROM toggle as the issue literally asks?
   If a toggle exists, what does a `0x0C` frame do when the toggle is off: drop,
   treat as `0x00`, or ACK anyway?
3. **High nibble / multi-drop address**: ignore it and always reply `0x0C`
   (recommended for a single-port TNC), or echo the received high nibble?
4. **ACK timing point**: accept "handed to the modulator" (`TxResult::SENT`), or spend
   the effort to plumb a real post-DAC/PTT-drop completion? The latter is a modulator
   API change from interrupt context and would also improve the digipeater.
5. **Branch base**: this branch is off `master`. The digipeater work
   (`feature/digipeater-integration`) is unmerged and touches `KissHardware.hpp`,
   `IOEventTask.cpp`, and the protocol doc. Land ACK mode first, or rebase this branch
   onto the digipeater branch? (ACK mode does not depend on any digipeater code.)
6. **ACK of dropped frames**: should a frame dropped by CSMA, an encoder restart, or a
   disconnect still produce an ACK? (AXLink explicitly acks drops so hosts never wait;
   Option A implies yes.)
7. **Versioning**: is a `KISS_API_VERSION` minor bump + `TOCALL` change wanted for a
   KISS-protocol-only extension, or are those reserved for config-API changes?
8. **Host support**: is the first consumer Winlink Express, AXLink, LinBPQ, or our own
   tooling? That determines whether we must match Dire Wolf byte-for-byte or can
   assume a Mobilinkd-aware host.
