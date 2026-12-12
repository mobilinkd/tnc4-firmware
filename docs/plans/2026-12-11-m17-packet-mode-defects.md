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
