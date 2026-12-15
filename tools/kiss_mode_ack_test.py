#!/usr/bin/env python3
"""Test KISS ACK mode across AFSK1200, FSK9600, and M17 modes."""
import glob
import sys
import time
import serial

FEND, FESC, TFEND, TFESC = 0xC0, 0xDB, 0xDC, 0xDD
MODEM_1200, MODEM_9600, MODEM_M17 = 1, 3, 5
FRAME_DATA, FRAME_DATA_ACK = 0x00, 0x0C


def escape(data):
    out = bytearray()
    for b in data:
        if b == FEND:
            out += bytes((FESC, TFEND))
        elif b == FESC:
            out += bytes((FESC, TFESC))
        else:
            out.append(b)
    return bytes(out)


def kiss(payload):
    return b"\xc0" + escape(payload) + b"\xc0"


class Reader:
    def __init__(self, port):
        self.port = port
        self.buf = bytearray()
        self.esc = False
        self.frames = []

    def frame(self, deadline):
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
                if self.esc:
                    self.buf.append(FEND if b == TFEND else FESC)
                    self.esc = False
                elif b == FESC:
                    self.esc = True
                else:
                    self.buf.append(b)
            if self.frames:
                return self.frames.pop(0)

    def drain(self, seconds=0.2):
        deadline = time.monotonic() + seconds
        while self.frame(deadline) is not None:
            pass


class Bench:
    def __init__(self, port):
        self.port = port
        self.reader = Reader(port)
        self.failures = []

    def check(self, name, ok, detail=""):
        print(f"  [{'PASS' if ok else 'FAIL'}] {name}" + (f" -- {detail}" if detail and not ok else ""))
        if not ok:
            self.failures.append(name)
        return ok

    def send(self, payload):
        self.port.write(kiss(payload))
        self.port.flush()

    def expect_reply(self, pred, timeout=3.0):
        deadline = time.monotonic() + timeout
        while True:
            f = self.reader.frame(deadline)
            if f is None:
                return None
            if pred(f):
                return f

    def set_modem(self, modem):
        self.send(bytes((0x06, 0xC1, 0x82, modem)))
        f = self.expect_reply(lambda x: len(x) >= 3 and x[0] == 0x06 and x[1] == 0xC1 and x[2] == 0x81)
        self.check(f"set modem {modem} reply", f is not None and len(f) >= 4 and f[3] == modem,
                   f"got {f.hex(' ') if f else None}")
        time.sleep(0.5)
        self.send(bytes((0x06, 0xC1, 0x81)))
        f = self.expect_reply(lambda x: len(x) >= 4 and x[0] == 0x06 and x[1] == 0xC1 and x[2] == 0x81)
        self.check(f"get modem {modem}", f is not None and f[3] == modem,
                   f"got {f.hex(' ') if f else None}")

    def fast_tx(self):
        self.send(bytes((0x01, 1)))   # txdelay
        self.send(bytes((0x02, 255))) # ppersist
        self.send(bytes((0x03, 1)))   # slot
        self.send(bytes((0x05, 1)))   # duplex: no CSMA/DCD wait for bench
        time.sleep(0.1)

    def send_ack(self, port, a0, a1, payload):
        self.send(bytes((FRAME_DATA_ACK | (port << 4), a0, a1)) + payload)

    def expect_ack(self, cmd, a0, a1, timeout=10.0):
        f = self.expect_reply(lambda x: len(x) >= 3 and (x[0] & 0x0F) == FRAME_DATA_ACK, timeout)
        if f is None:
            return False, "no ack"
        ok = len(f) == 3 and f[0] == cmd and f[1] == a0 and f[2] == a1
        return ok, f.hex(" ")

    def no_extra_ack(self, timeout=0.7):
        f = self.expect_reply(lambda x: len(x) >= 1 and (x[0] & 0x0F) == FRAME_DATA_ACK, timeout)
        return f is None, f.hex(" ") if f else ""

    # ---------------- tests
    def test_hdlc(self, modem, label):
        print(f"\n[{label} mode]")
        self.set_modem(modem)
        self.fast_tx()
        self.reader.drain(0.2)

        self.send_ack(0, 0x11, 0x22, b"\x00\x01\x02\x03\x04\x05\x06\x07\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f")
        ok, detail = self.expect_ack(0x0C, 0x11, 0x22)
        self.check(f"{label}: single 0x0C ACK", ok, detail)
        extra, d = self.no_extra_ack()
        self.check(f"{label}: no extra ACK", extra, d)

        sent = [(0xA0 + i, 0xB0 + i) for i in range(5)]
        self.reader.drain(0.1)
        for a0, a1 in sent:
            self.send_ack(0, a0, a1, b"\x00\x01\x02\x03\x04\x05\x06\x07\x08\x09\x0a\x0b\x0c\x0d\x0e\x0f")
        got = []
        for a0, a1 in sent:
            f = self.expect_reply(lambda x: len(x) >= 3 and (x[0] & 0x0F) == FRAME_DATA_ACK, 8.0)
            if f is None:
                break
            got.append((f[0], f[1], f[2]))
        expected = [(0x0C, a0, a1) for a0, a1 in sent]
        self.check(f"{label}: five back-to-back ACKs in order", got == expected, f"got {got}")
        extra, d = self.no_extra_ack()
        self.check(f"{label}: no extra ACK after burst", extra, d)

    def test_m17(self):
        print("\n[M17 mode]")
        self.set_modem(MODEM_M17)
        self.fast_tx()
        self.reader.drain(0.2)

        # Discriminator: M17Encoder drops unknown KISS ports with ABORTED.
        # HDLCEncoder ignores the port nibble and would ACK this frame.
        self.reader.drain(0.1)
        self.send_ack(3, 0xDE, 0xAD, b"UNKNOWN PORT")
        extra, d = self.no_extra_ack(1.0)
        self.check("M17 unknown port 3: no ACK", extra, d)

        # Basic packet: port 0x00 (KISS command 0x0C)
        self.send_ack(0, 0x10, 0x01, b"HELLO M17 BASIC PACKET")
        ok, detail = self.expect_ack(0x0C, 0x10, 0x01, 10.0)
        self.check("M17 basic packet: ACK 0x0C", ok, detail)
        extra, d = self.no_extra_ack()
        self.check("M17 basic packet: no extra ACK", extra, d)

        # Encapsulated packet: port 0x01 (KISS command 0x1C), 30-byte LSF + payload
        lsf = bytes(range(30))
        self.send_ack(1, 0x10, 0x02, lsf + b"ENCAPSULATED PAYLOAD")
        ok, detail = self.expect_ack(0x1C, 0x10, 0x02, 10.0)
        self.check("M17 encapsulated packet: ACK 0x1C", ok, detail)
        extra, d = self.no_extra_ack()
        self.check("M17 encapsulated packet: no extra ACK", extra, d)

        # Voice stream: port 0x02 (KISS command 0x2C)
        lsf2 = bytes(range(0x20, 0x3E))
        self.send_ack(2, 0x10, 0x03, lsf2)
        ok, detail = self.expect_ack(0x2C, 0x10, 0x03, 10.0)
        self.check("M17 voice LSF: ACK 0x2C", ok, detail)

        audio = bytearray(24)
        audio[0:6] = b"\x01\x02\x03\x04\x05\x06"
        self.send_ack(2, 0x10, 0x04, bytes(audio))
        ok, detail = self.expect_ack(0x2C, 0x10, 0x04, 10.0)
        self.check("M17 voice audio: ACK 0x2C", ok, detail)

        audio[6] = 0x80  # EOS bit is MSB of byte 6 (start of 18-byte stream payload)
        self.send_ack(2, 0x10, 0x05, bytes(audio))
        ok, detail = self.expect_ack(0x2C, 0x10, 0x05, 10.0)
        self.check("M17 voice EOS: ACK 0x2C", ok, detail)
        extra, d = self.no_extra_ack()
        self.check("M17 voice EOS: no extra ACK", extra, d)

        # Back to IDLE; a basic packet must still work.
        self.send_ack(0, 0x10, 0x06, b"AFTER STREAM")
        ok, detail = self.expect_ack(0x0C, 0x10, 0x06, 10.0)
        self.check("M17 basic after stream: ACK 0x0C", ok, detail)

    def restore(self):
        print("\n[restore AFSK1200]")
        self.set_modem(MODEM_1200)
        self.reader.drain(0.3)


def main():
    port_path = glob.glob('/dev/serial/by-id/*Mobilinkd*')[0]
    print(f"mode ACK test on {port_path}")
    with serial.Serial(port_path, 115200, timeout=0.05) as port:
        bench = Bench(port)
        bench.reader.drain(0.2)
        try:
            bench.test_hdlc(MODEM_1200, "AFSK1200")
            bench.test_hdlc(MODEM_9600, "FSK9600")
            bench.test_m17()
        finally:
            bench.restore()
    print()
    if bench.failures:
        print("FAILED: " + ", ".join(bench.failures))
        return 1
    print("ALL MODE CHECKS PASSED")
    return 0


if __name__ == '__main__':
    sys.exit(main())
