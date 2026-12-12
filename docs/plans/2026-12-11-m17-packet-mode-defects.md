# M17 Packet Mode — defects found while planning KISS ACK mode

**Status:** findings + commit-by-commit implementation plan. No code written.
**Date:** 2026-12-11
**Origin:** discovered while reviewing `feature/ack-mode` (see
`docs/plans/2026-12-07-issue-3-kiss-ack-mode.md` §7). None of these are caused by ACK
mode; all four are pre-existing and independent of it.
**Tracking:** #8 (D1), #9 (D2), #10 (D3), #11 (D4).
**Target branch:** `fix/m17-packet-mode-defects`, one commit per issue, off `master`.
This branch must not carry ACK-mode work; the ACK plan is `feature/ack-mode`.

## Constraint: the payload is always AX.25

Everything the TNC transmits that came in over KISS is an AX.25 frame. That fixes the
scope of two questions below: the M17 high nibble selects *who owns the LSF*, not what
type of payload is inside, and the application-layer data type specifier (spec 3.3.2)
would be a constant `0x01` (AX.25) if we emit one at all. Nothing here needs to
distinguish APRS from raw AX.25 from Winlink.

---

## Implementation commits

All four fixes land on **one branch**, `fix/m17-packet-mode-defects`, one commit per
issue. Nothing is implemented yet — this section is the execution plan.

**Branch setup.** Base `origin/master` (`5385cc7`). The branch already exists locally
with one commit:

| # | commit | contents |
|---|---|---|
| 0 | `958aef0` | the packet framing fix from `ce291c8` (spec 2.9 EOF/counter encoding, LSF size constant, 823-byte guard, zero padding). D3 builds on it. |

Commit 0 exists because `feature/ack-mode` is carrying that fix as a prerequisite. When
this branch lands, `feature/ack-mode` should be rebased onto it and its own copy of the
fix dropped, so the same change does not appear twice in history.

Each commit must pass `cmake --preset Debug && ninja -C build/Debug` before the next one
starts. The four commits are ordered so that D1's error propagation is available to D2,
D3 and D4.

### Commit 1 — D1: propagate buffer-growth failures (#8)

**Files:** `Core/TNC/HdlcFrame.hpp`, `Core/TNC/M17Encoder.cpp`, `Core/TNC/M17Encoder.h`.

1. `Frame::add_fcs()` (`HdlcFrame.hpp:145-151`) becomes `bool add_fcs()`. It currently
   pushes two bytes unchecked and then sets `crc_` and `complete_ = true` — a frame that
   ran out of chunks is marked complete and valid. Return `false` on a failed push and
   set neither field.
2. File-local helpers in `M17Encoder.cpp`, above the builders:
   `bool append(IoFrame*, const CONTAINER&)` folding `push_back()` results, and
   `bool queue_air_frame(IoFrame*, const char* what)` wrapping the `osMessagePut` that
   currently repeats four times.
3. Convert to `bool`: `send_preamble()`, `send_link_setup()`, `send_packet_frame()`,
   `send_basic_packet()`, `send_full_packet()`, `send_stream()`. `send_stream()` must
   release the host frame and return `false` on any early exit, because its caller
   transfers ownership and currently assumes the callee consumes it — an early return
   without a release leaks the frame.
4. Bound the stream payload copy: `M17Encoder.cpp:387-388` copies
   `frame->end() - begin + 6` into `std::array<uint8_t, 18>`. Check the length first
   (`frame->size() - 6 == 18`) and fail rather than overrun.
5. `process_packet()` accumulates `bool ok` across preamble, LSF and the packet body and
   makes the single `notify_completion(frame, ok ? SENT : ABORTED); release(frame);` exit.
   The `State::ACTIVE` protocol-violation and `default` bad-state branches currently fall
   through to unconditional `SENT`; both set `ok = false`.
6. Preamble failure is logged and tolerated (the LSF sync burst still acquires). LSF
   failure is fatal and skips the packet body.
7. Handle the new `bool` at the other caller: `HDLCEncoder::process()`
   (`HDLCEncoder.hpp:203-222`) currently calls `frame->add_fcs()` and then transmits and
   reports `SENT` regardless. On failure it must notify `ABORTED`, release, and return
   before touching the modulator.
8. Stop at the first failed subframe in both packet loops. Do not enqueue the suffix of a
   packet whose prefix already failed; a partial packet is a transmission, not a retry.
9. `add_fcs()` failure means the frame is unrecoverable: there is no `pop_back`, so a
   half-written FCS leaves the buffer one byte long. Document that callers must discard
   the frame, never retry it in place. Do not set `crc_`/`complete_` on failure.

**Explicitly deferred:** `create_bert_frame()` (`M17Encoder.cpp:572-577`) and the
keep-alive LSF retry (`:131`) keep their unchecked pushes in this commit. BERT is a test
mode with no host frame behind it, and the retry path is being reworked with the stream
start. Say so in the commit message rather than implying every builder is converted.

**Out of scope here:** the stream-start ordering (the LSF path in `process_stream()`)
belongs to Commit 2, which owns the whole stream path. This commit only makes those calls
compile with a `bool` return.

**Verify:** build clean; then exhaust the chunk pool and confirm `ABORTED`, no ACK and
pool recovery.

### Commit 2 — D2: stop recycling the host frame, and fix stream start (#9)

**Files:** `Core/TNC/M17Encoder.cpp`, `Core/TNC/HdlcFrame.hpp` (if a try-acquire helper is
added), `Core/TNC/M17Encoder.h`.

`send_stream()` currently `clear()`s the caller's frame at `:399` and rebuilds it as the
air frame, so the host buffer is held until the modulator drains it. Restructure:

1. Acquire a separate air frame, build STREAM_SYNC + `m17_frame` into it, and queue it.
2. Derive EOT from a local EOS flag captured from the payload (`data[0] & 0x80`) rather
   than from `state`, append EOT_SYNC before queueing, and only then set
   `state = State::IDLE`. Define what happens if the EOT-bearing frame fails to queue:
   the stream is over on this side and the next audio frame will be dropped as
   `INACTIVE`, so the failure must be reported, not swallowed.
3. Do not touch the host frame's buffer. Leave its ownership with `process_stream()`.
4. `process_stream()`'s `State::ACTIVE` branches call `send_stream()`, then
   `notify_completion(frame, ok ? SENT : ABORTED); release(frame);` — the same shape as
   `process_packet()`.
5. **Stream start (review finding A1).** The `State::IDLE` LSF branch (`:225-233`)
   notifies `SENT` and releases the host frame *before* `send_link_setup()` is attempted,
   and enters `ACTIVE` unconditionally. Reorder: build `create_link_setup()`, queue the
   LSF, then `notify_completion(frame, ok ? SENT : ABORTED); release(frame);` and enter
   `ACTIVE` only when `ok`. This is the same false-`SENT` class as D1; it lives here
   because this commit owns the stream path.
6. `encoderTask` then releases only internal air frames, so the ACK plan's T7.3
   `tx_result` special case and the whole T7.4 save/restore around `clear()` disappear.

**Allocation policy (review finding A2).** The current path needs no extra memory: it
frees the host frame's chunk and rebuilds in place. The new path holds the host frame
*and* an air frame, so each voice frame needs one extra descriptor and one extra 256-byte
chunk, transiently. `acquire_wait()` (`HdlcFrame.cpp:36-42`) only yields — it never fails
— so on an empty pool the encoder spins at `osPriorityNormal` while `audioInputTask` and
`modulatorTask` run at `osPriorityAboveNormal` (`main.c:677`, `:681`) and the KISS parser
keeps allocating frames. Specify one of:

* a non-blocking acquire (the pool already has `FramePool::acquire()` returning `nullptr`
  when empty; the `hdlc::acquire()` wrapper aborts instead), reporting `ABORTED` and
  releasing the host frame; or
* a reserved air-frame slot so the allocation cannot fail.

Do not ship this commit with a spinning acquire on the new path.

**Verify:** build clean. A 24-byte voice frame returns its buffer to the pool as soon as
it is queued, not after 40 ms of modulator output. The air frame still carries STREAM_SYNC
+ 46 bytes, or 50 with EOT. EOS: the EOT frame is queued, `state` goes `IDLE`, and a
following LSF starts a new stream. A failed stream-start LSF reports `ABORTED`, does not
enter `ACTIVE`, and the next audio frame is dropped cleanly. Exercise a queued successor
across EOS and with the pool deliberately starved. `back2back` and `delay_ms` are input
queue lookahead (`:110-147`), not air timing, so they should not change — but a pool stall
must not earn the dropped frame another 40 ms of transmit budget.

### Commit 3 — D3: bound the counters (#10)

**Files:** `Core/TNC/M17Encoder.cpp`, plus the host test brought into the tree.

1. In both packet loops (`:309-322`, `:335-348`) refuse to encode a non-final frame whose
   index would be 32: `if (!last && frame_number >= 32) return false;`. The check lives
   at the loop, not just at the caller.
2. Repeat the size limits in the senders (`send_basic_packet`, `send_full_packet`) so a
   direct caller cannot bypass the `process_packet()` guard: minimum as well as maximum,
   checked before `add_fcs()` or any iterator advance. Full mode needs **more than** 30
   bytes (LSF plus at least one payload byte); basic mode needs at least one.
3. Mark the drop paths `ABORTED` instead of releasing silently: the `INACTIVE` case and
   the unexpected-size cases in `process_stream()` (`:236`, `:253`, `:256-257`). Note in
   the commit message that `ABORTED` is internal only — it posts no host-visible failure
   under "no ACK on drop", so the host still relies on its own timeout. Document that.
4. State that the stream Frame Number is host-owned and only the EOS bit is inspected
   (`:390`), in the comment next to it and in T9's documentation.
5. Add the host framing test to the tree with a compile line that does not disturb the
   firmware build (a `test/` source plus a documented `g++ -std=c++17 -I Core/TNC`
   invocation, or a CMake option — decide when implementing).

**Verify:** 823-byte payload plus the 2-byte FCS is exactly 33 x 25, so the final chunk is
full and does not exercise padding — use a shorter payload (e.g. 810 bytes) for the
zero-padding case. Indices run 0..31 with the 33rd frame carrying EOF and a byte count, so
there is no index 32. 824 bytes is rejected, as is a full-mode frame of exactly 30 bytes.
The pool survives all of it.

### Commit 4 — D4: separate the ingress nibble from `RF_DATA` (#11)

**Files:** `Core/TNC/HdlcFrame.hpp`, `Core/TNC/UsbPort.cpp`, `Core/TNC/SerialPort.cpp`,
`Core/TNC/M17Encoder.cpp`.

The mechanism, confirmed: `type(uint8_t t)` is
`frame_type_ |= ((frame_type_ & 0xF0) | t)` — `t` is never masked. The parsers pass the
whole KISS command byte (`UsbPort.cpp:59`, `SerialPort.cpp:164`), so `0x1C` lands in
`frame_type_` as `0x1C` and `source()` returns `0x10` **by accident**; `0x8C` lands as
`0x8C`, `source()` returns `0x80`, and `IOEventTask.cpp:590` sends it to the RF path. The
later `source(source() & 7)` (`UsbPort.cpp:68`, `SerialPort.cpp:173`) is a no-op, because
`source(t)` also ORs.

1. Add `kiss_port_` (4 bits) to `Frame` with an accessor, reset in `clear()`. Capture
   `c >> 4` in both parsers at `WAIT_FRAME_TYPE`.
2. Mask in `type(t)` and make `source(t)` assign rather than OR.
3. Delete the two `source(source() & 7)` lines.
4. `M17Encoder::run()` switches on `frame->port()` (0x0 basic, 0x1 full, 0x2 stream)
   instead of `source()`, and the default branch reports `ABORTED` rather than releasing
   silently.
5. Regression-check every other `source()` user: `AudioInput.cpp:218` sets `RF_DATA`,
   `IOEventTask.cpp:593` masks `0x70` before writing to the host, the KISS reply byte is
   `(source() | type()) & 0x7F` in `UsbPort.cpp:323` / `SerialPort.cpp:526`, and
   `M17FrameDecoder` tags its frames `PACKET`/`STREAM`/`BERT` (`:303`, `:394`, `:417`,
   `:448`, `:562`).

**Out of scope:** emitting the spec 3.3.2 data type specifier (`0x01`, AX.25). It changes
the on-air bytes of every packet and needs a bench test against another implementation
before it can land; note it on the issue.

**RF egress stays on `source()`** (review finding). `AudioInput.cpp:218` adds `RF_DATA`
to a received frame's existing tag, and `IOEventTask.cpp:593` masks `0x70` before writing
to the host; the KISS reply byte is `(source() | type()) & 0x7F`. None of that moves to
`port()`. A frame that comes off the air has no ingress port, and `port()` must default to
0 so a non-KISS producer (`Digipeater.cpp:60-69` building a fresh frame) is treated as
basic packet. Add `M17FrameDecoder.h:492` (`source(0)` on a good basic RX packet) to the
audit list.

**Verify, and this is the part that must not be overstated:** at `958aef0` the TX gate
admits only low-nibble `DATA` (`IOEventTask.cpp:604`) and `kiss::handle_frame()` releases
anything it does not recognise (`Kiss.cpp:70-73`), so a `0x8C` frame does not reach the M17
encoder on this branch no matter what D4 does. On this branch verify that `0x00`, `0x10`
and `0x20` still dispatch, that `0x8C` no longer takes the RF path (it is released as an
unknown command instead), and that received frames still reach the host with their
original KISS command byte. The `*C` dispatch and the port-8 ACK can only be verified after
ACK ingress lands (issue #3).

---

## D1 — Buffer growth is unchecked, so a frame can be built short and sent anyway

`Core/TNC/SegmentedBuffer.hpp:100-111`: `push_back()` returns `false` when the chunk
pool is exhausted. Every M17 frame builder ignores that return value:

* `M17Encoder.cpp:264` — preamble: `for (size_t i = 0; i != 48; ++i) frame->push_back(0x77);`
* `M17Encoder.cpp:286-287` — LSF: the two sync bytes and the 46-byte payload loop
* `M17Encoder.cpp:362-363` — packet frame sync and payload
* `M17Encoder.cpp:400-404` — the stream frame and its EOT sync
* `M17Encoder.cpp:574-575` — the BERT frame
* `HdlcFrame.hpp:147-148` — `add_fcs()` pushes the two CRC bytes with no check, so a
  frame can go on the air with no FCS at all and the receiver's CRC check fails for a
  reason nobody can see

The pool is 48 chunks of 256 bytes (`HdlcFrame.hpp:218`), shared by every frame in
flight. Exhausting it does not raise an error anywhere; the frame simply stops growing
and is transmitted at whatever length it reached. Under ACK mode that would be reported
as `SENT`, which is a false ACK for a corrupt packet.

`M17Encoder.cpp:387-388` is the same class of problem with a fixed-size destination:
`std::array<uint8_t, 18> data; std::copy(it, frame->end(), data.begin());` has no bound
check. It is safe today only because `process_stream()` gates on size 24/26 and resizes
26 to 24 at `:247` — and the `resize()` return value is ignored. Any future caller that
passes a longer frame overruns the stack array by `size - 24` bytes.

Precedent: `ce291c8` fixed the two out-of-bounds iterator advances in the packet path
(`send_full_packet()` counting the LSF twice, `create_link_setup()` advancing 30 bytes
with no size check). This item is the rest of that family.

**Fix sketch:** check every `push_back`/`add_fcs` in the builders, return `bool` to
`process_packet()`, and report `ABORTED` (no ACK) when a required byte could not be
stored. Bound the `send_stream()` copy with `std::min`. Never send a frame whose length
is not the expected one.

**Test:** fill the chunk pool, submit a frame, assert `ABORTED`, no ACK, and full pool
recovery afterwards. Repeat for the preamble, LSF and data-frame paths.

---

## D2 — `send_stream()` recycles the host's frame as the air frame

`M17Encoder.cpp:376-416`. The voice path takes the `IoFrame` handed up from KISS, reads
the 24-byte payload, then at `:399` calls `frame->clear()` and rebuilds *that same
buffer* as the 50-byte air frame (STREAM_SYNC + 46 bytes, plus EOT_SYNC when ending),
and queues it at `:407-410`. `encoderTask` releases it after the modulator has consumed
it, at `:607`.

Four consequences, in increasing order of nastiness:

1. **The host payload is destroyed** at `clear()`, so anything the KISS layer needed to
   remember about that frame — the ack bytes, the port nibble, the completion queue,
   `tx_result` — is gone unless it is copied out first. That is why T7.4 in the ACK plan
   has to save and restore those fields around `:399`. Any future per-frame metadata
   inherits the same trap.
2. **The buffer's return to the pool is coupled to air time.** A 24-byte host frame that
   would otherwise be released immediately is held for the ~40 ms of modulator output,
   plus whatever is queued behind it. At 25 frames per second that is the steady state,
   but it means the pool holds `in-flight audio + KISS backlog` rather than just the
   backlog, and `acquire_wait()` spinning (`M17Encoder.cpp:263, 279, 360, 574`) turns a
   pool shortfall into a stall.
3. **The ACK contract gets a special case.** Every other host frame is acked at the end
   of `process_packet()`; a voice frame is acked from `encoderTask` instead, after the
   last byte is queued to the modulator, because there is nowhere else the release
   happens. That is two choke points instead of one, and the reason T7.3 exists.
4. `resize()` at `:247` only lowers `size_` and does not free a chunk
   (`SegmentedBuffer.hpp:83-98`). **Withdrawn on review:** 24 and 26 bytes both live in
   the first 256-byte chunk, so there is no extra chunk to hold. Nothing to fix here.

**Fix sketch:** build the air frame in a frame acquired separately, copy the payload
out, and release the host frame at the commit point like every other path. That removes
the metadata save/restore, the second release site, and the lifetime coupling in one
move. If it stays, T7.4 has to be right forever and every new field has to know about
it.

**Note:** the `packet_frame` scratch array reuse in the packet loops was already fixed
in `ce291c8` (it was re-sending stale bytes from the previous chunk in the last frame's
tail). This item is the host-buffer version of the same mistake, and it is worse.

---

## D3 — Frame counters: bounded by luck in packet mode, unowned in stream mode

### Packet mode

Spec 2.9.1 (v2.2.0) defines byte 25 as a 1-bit EOF flag plus a 5-bit Packet Frame/Byte
Counter: the frame index `0..31` while EOF is 0, the valid-byte count `1..25` when EOF
is 1. A transmission is 1 to 33 packet frames carrying at most 823 bytes, and the last
chunk is zero padded.

`ce291c8` encoded this properly in `m17::packet_metadata()` (`M17.h`) and enforced the
ceiling once, in `process_packet()` (`M17Encoder.cpp:167-177`): payload larger than
`m17::MAX_PACKET_DATA` is rejected with `ABORTED`. 823 data bytes plus the 2-byte FCS is
exactly 33 x 25, so non-final indices top out at 31 and the encoding cannot collide with
EOF.

What is still missing:

* Nothing asserts `frame_number < 32` inside the loops
  (`M17Encoder.cpp:309-322` and `:335-348`). The guard is at the caller, so any future
  direct caller of `send_basic_packet()` / `send_full_packet()` gets a frame index of 32
  that reads as EOF on the air, silently truncating the packet. One `if` per iteration
  would make the invariant local instead of a convention.
* The 33-frame ceiling is not stated anywhere a reader of the sender would find it; it
  is implied by `MAX_PACKET_DATA`.
* No regression test exists in the tree. The one written during review lives outside the
  repo and covers 1..825 bytes, the EOF encoding, wire compatibility with the old
  `(32 + len) << 2` trick, and the guard cases.

### Stream mode

The 16-bit stream Frame Number is **inside the host's 18-byte payload**, not generated
by the encoder. The only thing the firmware does with it is inspect the MSB for
end-of-stream at `M17Encoder.cpp:390` (`if (data[0] & 0x80) state = State::IDLE;`).

Nothing validates monotonicity, the `0x7FFF` wrap, or that a payload frame does not have
the EOS bit set. A host that sets EOS one frame early ends the stream; the next audio
frame arrives while `state == INACTIVE`, hits `:225` (needs 30 bytes for an LSF), and is
released at `:256-257` with no completion and no ACK. Under ACK mode that is a silently
dropped frame in the middle of a voice session, and the TNC has no way to tell the host
it happened.

**Fix sketch:** assert the frame index bound in both packet loops; state the 33-frame
limit next to `MAX_PACKET_DATA` and assert it in the senders too; decide whether stream
FN validation belongs in the TNC at all (I would say no — it is host data — but the
release-on-INACTIVE path should report `ABORTED` so an ACK-mode host learns the stream
died). Commit the packet framing test to the tree with a host build target.

**Test:** 823-byte payload produces 33 frames, indices 0..31, last EOF with count 25,
zero padding; 824 bytes is rejected; a voice frame delivered while `INACTIVE` reports
`ABORTED` and does not post an ACK.

---

## D4 — The frame-type nibble shares bits with `RF_DATA`

Three selectors reach the M17 encoder, all carried in the KISS command byte's high
nibble and read back through `IoFrame::source()` (`frame_type_ & 0xF0`):

| KISS cmd | `source()` | path | meaning |
|---|---|---|---|
| `0x0C` | `0x00` | `process_packet(BASIC_PACKET)` | TNC synthesizes the LSF |
| `0x1C` | `0x10` | `process_packet(FULL_PACKET)` | host supplies the 30-byte LSF first |
| `0x2C` | `0x20` | `process_stream(VOICE_STREAM)` | 24-byte audio frame |
| anything else | — | `run()` default | released, no completion, no ACK |

`M17Encoder::run()` dispatches on `frame->source()` at `M17Encoder.cpp:98-119`.

**The collision.** `IoFrame::Source::RF_DATA` is `0x80` (`HdlcFrame.hpp:48`) and
`IOEventTask.cpp:590` tests `frame->source() & RF_DATA` *before* the data gate, so any
host command byte from `0x8C` to `0xFC` is written to the RF output instead of the TX
path. The ACK plan captures the full high nibble for the reply (decision 3), which makes
`0x8C` a legal value to echo — and today it never reaches the encoder at all.

**Why `type()` cannot answer the question.** `type()` masks `frame_type_ & 0x0F`
(`HdlcFrame.hpp:98`), so `0x0C`, `0x1C` and `0x2C` are indistinguishable after masking —
they all compare equal to `FRAME_DATA_ACK`. The selector must always be read from
`source()`, and any code that tests `type() == 0x0C` is testing "is this data", not
"which data".

**Why the setters are dangerous.** `source(uint8_t s)` is
`frame_type_ |= ((frame_type_ & 0x0F) | s)` and `type(uint8_t t)` has the same shape
(`HdlcFrame.hpp:98-102`). They OR instead of assigning, so a second call cannot clear a
previously set bit. The port nibble survives today only because nothing clears
`frame_type_` between capture and dispatch; that is a coincidence, not a design. The ACK
plan captures the port at `WAIT_FRAME_TYPE` for exactly this reason.

**Scope is narrower than it looks.** Everything the TNC sends arrived over KISS as
AX.25, so the nibble is not a payload-type selector at all: `0x00` means "TNC builds the
LSF for this AX.25 frame", `0x10` means "the host already sent me one", and `0x20` is
voice, which is never AX.25. That also makes the spec 3.3.2 data type specifier a
constant — `0x01` (AX.25) — if we decide to emit one; it would still change the on-air
bytes for every packet, so it needs an interoperability check before it lands.

**Fix sketch:**

1. Stop sharing bits: keep the KISS ingress nibble/port in its own field (or clear the
   ingress nibble before the `RF_DATA` test), so `0x8C` is routed as host data and the
   RF-origin flag means only "this frame came off the air".
2. Make `source()` and `type()` assign rather than OR. Assert the invariant in a
   debug build either way.
3. Map the three selectors explicitly in `run()` and report `ABORTED` (no ACK) for
   anything else instead of silently releasing, so an ACK-mode host is not left waiting
   with no explanation.
4. Decide on the AX.25 data type specifier (0x01) separately, with a bench test against
   another M17 implementation.

**Test:** on this branch, `0x8C` no longer takes the RF path (it is released as an unknown
command), `0x00`/`0x10`/`0x20` still dispatch, and received frames still carry their
original KISS command byte to the host. An unknown selector (`0x3C`) reports `ABORTED` with
no ACK, and a `0x1C` frame shorter than 30 bytes is rejected. The `*C`-to-port-8 ACK needs
ACK ingress (issue #3) and cannot be tested here.

---

## Review 2 — Amy, 2026-12-11

**Verdict: ACCEPT WITH CHANGES.** Read at `ee7f52e` / `958aef0`; no build, fault injection
or RF test. Every finding below was re-checked against the tree before it was accepted.

### Accepted and folded in

**A1 (high) — stream start still reports false `SENT`.** The `process_stream()` LSF branch
(`M17Encoder.cpp:225-233`) notifies and releases the host frame before `send_link_setup()`
is attempted, then enters `ACTIVE` unconditionally. I had scoped this to the ACK plan's
T7.5; the review is right that it is the same false-success class as D1. Folded into
Commit 2, which now owns the whole stream path.

**A2 (high) — D2 doubles the transient allocation.** The current path frees the host
frame's chunk and rebuilds in place. The new path holds host and air frame at once, so
each voice frame needs one extra descriptor and one extra 256-byte chunk. `acquire_wait()`
only yields, so an empty pool spins the encoder instead of failing. Commit 2 now requires
a non-blocking acquire with `ABORTED`, or a reserved air-frame slot.

**A3 (high) — the other `add_fcs()` caller ignores the new bool.** `HDLCEncoder::process()`
(`HDLCEncoder.hpp:203-222`) calls `add_fcs()`, transmits the frame and reports `SENT`
regardless. Commit 1 now covers it, and specifies early termination on the first failed
subframe plus discard semantics: there is no `pop_back`, so a half-written FCS means the
frame is discarded, never retried in place.

**A4 (medium) — D4's `*C` test cannot pass on this branch.** `IOEventTask.cpp:604` admits
only low-nibble `DATA`, and `Kiss.cpp:70-73` releases unrecognised types, so `0x8C` never
reaches the encoder until ACK ingress lands. Commit 4's verify list is corrected to what
this branch can actually prove.

### Corrections to the review

**C1 — the producer does not outrank the encoder.** The review cites `main.c:681` as the
producer; that line is `modulatorTask` at `osPriorityAboveNormal`. The KISS/IO frame
producer is `ioEventTask` at `osPriorityLow` (`main.c:673`), i.e. *below* `encoderTask` at
`osPriorityNormal`. The hazard is real but the mechanism is different: `acquire_wait()`
spins at Normal while `audioInputTask` and `modulatorTask` run above it and the USB/UART
parsers keep allocating frames, so the pool can stay empty for as long as that
higher-priority work lasts. The requirement is unchanged; Commit 2 now states the
rationale correctly.

**C2 — my D2 point 4 was wrong.** I claimed the 26→24 shrink holds an extra chunk. It does
not: both sizes live in the first 256-byte chunk (`SegmentedBuffer.hpp:100-111`, the offset
is `size_ & 0xFF`). Withdrawn in place above.

### Deliberately left out

The keep-alive LSF retry (`:131`), BERT (`:572-577`), the global `acquire_wait()` redesign
and the spec 3.3.2 AX.25 data type specifier stay out of these four commits. The first two
keep unchecked pushes and the commit message must say so rather than implying every builder
is converted.

### Handoff to the ACK plan

D2 supersedes T7.3 and T7.4 (the `encoderTask` `tx_result` set and the save/restore around
`clear()`). T7.5's preamble policy must match D1's, which tolerates a failed preamble. The
T7.6 inventory row for `:607` changes from "host carrier, needs `SENT`" to "internal air
frame, no ACK". And the framing fix now exists on both branches, so `feature/ack-mode` has
to be rebased onto `fix/m17-packet-mode-defects` and its own copy dropped.
