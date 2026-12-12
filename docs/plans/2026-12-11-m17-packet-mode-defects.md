# M17 Packet Mode — defects found while planning KISS ACK mode

**Status:** findings only, no fixes except where noted.
**Date:** 2026-12-11
**Origin:** discovered while reviewing `feature/ack-mode` (see
`docs/plans/2026-12-07-issue-3-kiss-ack-mode.md` §7). None of these are caused by ACK
mode; all four are pre-existing and independent of it.
**Branch note:** these belong on their own branches off `master`, not on the ACK
branch, which only carries the plan plus one prerequisite fix (`ce291c8`).

## Constraint: the payload is always AX.25

Everything the TNC transmits that came in over KISS is an AX.25 frame. That fixes the
scope of two questions below: the M17 high nibble selects *who owns the LSF*, not what
type of payload is inside, and the application-layer data type specifier (spec 3.3.2)
would be a constant `0x01` (AX.25) if we emit one at all. Nothing here needs to
distinguish APRS from raw AX.25 from Winlink.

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
4. `resize()` at `:247` only lowers `size_` and does not free the chunk it drops
   (`SegmentedBuffer.hpp:83-98`), so the 26-byte "old-style with CRC" path holds an
   extra chunk until `clear()` gets around to releasing the whole thing.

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


