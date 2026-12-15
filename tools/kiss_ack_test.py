#!/usr/bin/env python3
"""KISS ACK mode acceptance tests for the TNC4.

Sends host->TNC KISS frames and checks the acknowledgement the firmware owes
under "ACK when the frame has been queued for transmit and its buffer is
free": one reply per accepted frame, correct echo bytes, correct command byte,
and no reply at all for frames that were dropped or that never asked.

Wire format (both directions, FEND-delimited, SLIP escaping):

    host -> TNC   C0 0C a0 a1 <AX.25 frame> C0
    TNC  -> host  C0 (0C | port<<4) a0 a1   C0

The two ack bytes are opaque: this tool never interprets them, only echoes.

Usage:
    kiss_ack_test.py --port /dev/ttyACM2
    kiss_ack_test.py --port /dev/ttyACM2 --skip-flood

Exit status is 0 only when every executed case passes.
"""

import argparse
import sys
import time

import serial

FEND = 0xC0
FESC = 0xDB
TFEND = 0xDC
TFESC = 0xDD

FRAME_DATA = 0x00
FRAME_DATA_ACK = 0x0C
FRAME_TX_DELAY = 0x01
FRAME_P_PERSIST = 0x02
FRAME_SLOT_TIME = 0x03


# ---------------------------------------------------------------- KISS framing

def escape(data: bytes) -> bytes:
    out = bytearray()
    for b in data:
        if b == FEND:
            out += bytes((FESC, TFEND))
        elif b == FESC:
            out += bytes((FESC, TFESC))
        else:
            out.append(b)
    return bytes(out)


def frame(payload: bytes) -> bytes:
    return b"\xc0" + escape(payload) + b"\xc0"


class KissReader:
    """Incremental SLIP deframer."""

    def __init__(self, port):
        self.port = port
        self.buf = bytearray()
        self.escaped = False
        self.frames = []

    def read_frame(self, deadline):
        """Return the next complete frame, or None at the deadline."""
        while True:
            if self.frames:
                return self.frames.pop(0)
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.port.timeout = min(0.05, remaining)
            chunk = self.port.read(self.port.in_waiting or 1)
            for b in chunk:
                if b == FEND:
                    if self.buf:
                        self.frames.append(bytes(self.buf))
                        self.buf.clear()
                    continue
                if self.escaped:
                    self.buf.append(FEND if b == TFEND else FESC)
                    self.escaped = False
                elif b == FESC:
                    self.escaped = True
                else:
                    self.buf.append(b)
            if self.frames:
                return self.frames.pop(0)

    def drain(self, seconds=0.2):
        """Discard anything already queued."""
        deadline = time.monotonic() + seconds
        while self.read_frame(deadline) is not None:
            pass


# ------------------------------------------------------------------ AX.25 frame

def ax25_call(call, ssid=0, last=False):
    padded = (call.upper() + " " * 6)[:6]
    out = bytes(ord(ch) << 1 for ch in padded)
    ssid_byte = 0x60 | ((ssid & 0x0F) << 1) | (1 if last else 0)
    return out + bytes((ssid_byte,))


def ui_frame(payload: bytes, dest="APRS", src="N0CALL", ssid=1) -> bytes:
    """AX.25 UI frame without an FCS; the TNC appends it."""
    return (ax25_call(dest, 0, last=False) + ax25_call(src, ssid, last=True)
            + bytes((0x03, 0xF0)) + payload)


# ------------------------------------------------------------------- test cases

class Bench:
    def __init__(self, port, verbose=False):
        self.port = port
        self.reader = KissReader(port)
        self.verbose = verbose
        self.failures = []

    # -- low level

    def write_frame(self, payload):
        self.port.write(frame(payload))
        self.port.flush()

    def set_param(self, command, value):
        self.write_frame(bytes((command, value)))
        time.sleep(0.02)

    def config_fast_tx(self):
        """Best case for timing: no slot delay, 1-persistent, short TX delay."""
        self.set_param(FRAME_TX_DELAY, 1)
        self.set_param(FRAME_P_PERSIST, 255)
        self.set_param(FRAME_SLOT_TIME, 1)

    def send_ack_frame(self, a0, a1, payload, port=0, drain=True):
        if drain:
            self.reader.drain(0.05)
        self.write_frame(bytes((FRAME_DATA_ACK | (port << 4), a0, a1)) + payload)

    def expect_ack(self, timeout=6.0):
        """Wait for an ACK.

        6 s by default: the ACK is emitted on commit, but commit waits for the
        TX queue, and five back-to-back frames at 1200 baud can take seconds to
        drain.  A 2 s default made the escaping and later cases report "no ack"
        on a unit that was answering correctly.
        """
        deadline = time.monotonic() + timeout
        while True:
            f = self.reader.read_frame(deadline)
            if f is None:
                return None
            if (f[0] & 0x0F) == FRAME_DATA_ACK:
                return f
            # anything else (a hardware reply, RF ingress) is not our ACK

    def expect_no_ack(self, timeout=1.5):
        deadline = time.monotonic() + timeout
        while True:
            f = self.reader.read_frame(deadline)
            if f is None:
                return True
            if (f[0] & 0x0F) == FRAME_DATA_ACK:
                if self.verbose:
                    print(f"        unexpected frame: {f.hex(' ')}")
                return False
            if self.verbose:
                print(f"        ignored frame:    {f.hex(' ')}")

    # -- assertions

    def check(self, name, ok, detail=""):
        status = "PASS" if ok else "FAIL"
        print(f"  [{status}] {name}" + (f" -- {detail}" if detail and not ok else ""))
        if not ok:
            self.failures.append(name)
        return ok

    # -- cases

    def case_single(self):
        print("\n1. single ACK-mode frame -> exactly one ACK")
        self.send_ack_frame(0x11, 0x22, ui_frame(b"ACK SINGLE"))
        ack = self.expect_ack()
        if ack is None:
            self.check("ack received", False)
            return
        self.check("ack received", True)
        self.check("reply length is 3", len(ack) == 3, f"got {len(ack)}")
        self.check("command byte is 0x0C", ack[0] == FRAME_DATA_ACK,
                   f"got 0x{ack[0]:02X}")
        self.check("ack bytes echoed", ack[1:3] == bytes((0x11, 0x22)),
                   f"got {ack[1:3].hex(' ')}")
        self.check("no extra ACK", self.expect_no_ack(0.5))

    def case_back_to_back(self):
        print("\n2. five back-to-back frames -> five ACKs, in order")
        sent = [(i, 0xA0 + i) for i in range(5)]
        self.reader.drain(0.05)
        for a0, a1 in sent:
            self.send_ack_frame(a0, a1, ui_frame(b"ACK SEQ %d" % a0), drain=False)
        got = []
        for _ in range(len(sent)):
            ack = self.expect_ack(timeout=3.0)
            if ack is None:
                break
            got.append(tuple(ack) if len(ack) == 3 and ack[0] == FRAME_DATA_ACK else None)
        expected = [(FRAME_DATA_ACK, a0, a1) for a0, a1 in sent]
        self.check(f"{len(sent)} ACKs received", len(got) == len(sent),
                   f"got {len(got)}")
        self.check("in order, bytes intact", got == expected, f"got {got}")
        self.check("no extra ACK", self.expect_no_ack(0.5))

    def case_escaping(self):
        print("\n3. ack bytes 0xC0/0xDB survive SLIP escaping")
        for a0, a1 in ((0xC0, 0xC0), (0xDB, 0xDB), (0xC0, 0xDB), (0xDB, 0xC0)):
            self.send_ack_frame(a0, a1, ui_frame(b"ACK ESC"))
            ack = self.expect_ack()
            ok = (ack is not None and len(ack) == 3
                  and ack[0] == FRAME_DATA_ACK
                  and ack[1:3] == bytes((a0, a1)))
            self.check(f"{a0:02X} {a1:02X} echoed intact", ok,
                       "no ack" if ack is None else ack.hex(" "))

    def case_plain_no_ack(self):
        print("\n4. plain 0x00 frame -> no ACK")
        self.reader.drain(0.05)
        self.write_frame(bytes((FRAME_DATA,)) + ui_frame(b"NO ACK WANTED"))
        self.check("no ACK for plain data", self.expect_no_ack(1.5))

    def case_short_ack_dropped(self):
        print("\n5. malformed 0x?C prefix -> dropped, no ACK")
        self.reader.drain(0.05)
        self.write_frame(bytes((FRAME_DATA_ACK, 0x01)))
        self.check("no ACK for one-byte payload", self.expect_no_ack(1.5))
        self.write_frame(bytes((FRAME_DATA_ACK,)))
        self.check("no ACK for empty payload", self.expect_no_ack(1.5))
        # Two ack bytes and no data after them: the ACK prefix is complete but
        # the AX.25 frame is empty.  It must be dropped before CRC/transmit.
        self.write_frame(bytes((FRAME_DATA_ACK, 0x55, 0x66)))
        self.check("no ACK for ack prefix with no data", self.expect_no_ack(1.5))
        # and the parser must still be healthy afterwards
        self.send_ack_frame(0x77, 0x88, ui_frame(b"AFTER SHORT"))
        ack = self.expect_ack()
        self.check("parser recovers", ack is not None and len(ack) == 3
                   and ack[0] == FRAME_DATA_ACK and ack[1:3] == b"\x77\x88")

    def case_port_nibble(self):
        print("\n6. port nibble is echoed (0x1C -> 0x1C)")
        # Port 1 is M17 encapsulated packet.  In AFSK1200 it is just a data
        # frame; what is under test is the echo, not the carrier.
        self.send_ack_frame(0x33, 0x44, ui_frame(b"PORT NIBBLE"), port=1)
        ack = self.expect_ack()
        if ack is None:
            self.check("ack received", False)
            return
        self.check("reply is exactly C0 1C 33 44 C0", len(ack) == 3
                   and ack[0] == 0x1C and ack[1:3] == bytes((0x33, 0x44)),
                   f"got {ack.hex(' ')}")

    def case_flood(self, count=100):
        print(f"\n7. {count} paced ACK-mode frames (one outstanding) -> {count} ACKs, no pool leak")
        started = time.monotonic()
        missing = 0
        for i in range(count):
            a0, a1 = i & 0xFF, (i >> 8) & 0xFF
            self.send_ack_frame(a0, a1, ui_frame(b"FLOOD %d" % i))
            ack = self.expect_ack(timeout=3.0)
            if (ack is None or len(ack) != 3
                    or ack[0] != FRAME_DATA_ACK
                    or ack[1] != a0 or ack[2] != a1):
                missing += 1
                if missing > 3:
                    break
        elapsed = time.monotonic() - started
        self.check(f"all {count} frames ACKed", missing == 0,
                   f"{missing} missing")
        print(f"        ({count} frames in {elapsed:.1f}s, "
              f"{count / elapsed:.0f} frames/s)")
        # A leaked frame buffer would show up here: the pool is 48 frames, so a
        # single leak per frame would exhaust it long before frame 50.
        self.send_ack_frame(0xFE, 0xED, ui_frame(b"AFTER FLOOD"))
        ack = self.expect_ack()
        self.check("still alive after flood", ack is not None
                   and len(ack) == 3 and ack[0] == FRAME_DATA_ACK
                   and ack[1:3] == b"\xfe\xed")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM2")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--skip-flood", action="store_true")
    # Keep the default under 30 s of keyed TX.  The frame pool is 48 deep, so
    # 100 frames is enough to expose a per-frame leak without a long transmit.
    ap.add_argument("--flood-count", type=int, default=100)
    ap.add_argument("--verbose", action="store_true",
                    help="print every frame seen while waiting for silence")
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0.05) as port:
        bench = Bench(port, verbose=args.verbose)
        print(f"KISS ACK mode acceptance tests on {args.port}")
        bench.config_fast_tx()
        bench.reader.drain(0.2)

        bench.case_single()
        bench.case_back_to_back()
        bench.case_escaping()
        bench.case_plain_no_ack()
        bench.case_short_ack_dropped()
        bench.case_port_nibble()
        if not args.skip_flood:
            bench.case_flood(args.flood_count)

    print()
    if bench.failures:
        print(f"FAILED: {len(bench.failures)} check(s): "
              + ", ".join(bench.failures))
        return 1
    print("ALL CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
