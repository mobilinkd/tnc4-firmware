# KISS ACK Mode

KISS ACK mode is a host-to-TNC extension of the KISS command byte. A data frame
can ask the TNC to echo two host-chosen bytes back once the frame has been
accepted and committed to the transmitter. It is enabled per frame; there is no
configuration command, stored setting, or API version change.

## Wire format

Frames are FEND (`0xC0`) delimited and use standard KISS SLIP escaping
(`0xDB 0xDC` for `0xC0`, `0xDB 0xDD` for `0xDB`) on the command byte, ack
bytes, and payload.

```
host -> TNC   C0 0C a0 a1 <AX.25 frame> C0
TNC  -> host  C0 <0x0C | port<<4> a0 a1   C0
```

* **Command byte low nibble `0xC`** means "data to transmit, acknowledgement
  required". `0x00` plain data never produces an ACK.
* **`a0` and `a1` are opaque.** The TNC stores and echoes them in arrival order
  without interpreting or swapping them. BPQ sends them low byte first; Dire
  Wolf reads them high byte first. Both work because the TNC echoes them
  verbatim.
* **The high nibble is the KISS port.** It is echoed in the reply as
  `0x0C | (port << 4)`. Any high nibble is accepted.
* A `0x?C` frame with fewer than two payload bytes, or no data after the two
  ack bytes, is malformed and is dropped without an ACK.

## M17 frame types

In M17 mode the high nibble selects the frame type:

| Command | M17 frame type |
|---|---|
| `0x0C` | basic packet |
| `0x1C` | encapsulated packet |
| `0x2C` | voice stream (LSF, audio, EOS) |

All three are ACK-capable. Other M17 ports are dropped without an ACK.
AFSK1200 and FSK9600 accept any port nibble for data and echo it unchanged.

## What the ACK means

**ACK = accepted, committed, buffer free.** The frame has been queued for
transmit and its buffer has been returned to the pool. The host may send the
next frame.

The ACK does **not** mean the frame is on the air, has finished transmitting,
was received by anyone, or carries any timing commitment. A TNC can acknowledge
several frames while an earlier frame is still playing out of the DAC buffer.
Hosts that need delivery confirmation must still use link-layer acknowledgements
with a guard timer.

## When no ACK is sent

A frame dropped before commit produces no ACK:

* plain `0x00` data frames (no ACK requested)
* CSMA timeout (channel busy past the slot budget)
* aborted or rejected transmit (including M17 protocol violations, invalid
  payload sizes, and unknown M17 ports)
* malformed `0x?C` frames with fewer than two ack bytes or no data after them
* IO event queue full, or the host transport write fails, when the ACK is
  posted (logged and dropped)

ACK delivery is best-effort: a committed frame can still lose its ACK if the
shared IO queue or the host transport fails. Because an ACK can be absent,
hosts must run a guard timer. BPQ arms a one-minute timer before handing over
an ACK-mode frame and restores the normal link timer when the ACK arrives. A
missing ACK is resolved by retry or timeout, not by waiting forever.

## Supported modes

* AFSK1200
* FSK9600
* M17 basic packet, encapsulated packet, voice stream

Winlink Express uses this with Packet TNC Model set to `ACKMODE`.

## Implementation notes

* Both host parsers (USB CDC and serial UART) strip the two ack bytes before
  the FCS is computed and capture the port nibble on the frame.
* The acknowledgement is posted from the single frame-release path
  (`hdlc::release()`), only when the frame requested an ACK and its transmit
  result is `SENT`.
* There is one active host port; the TNC does not track connection or session
  identity. The ACK is written to whichever host port is active when it is sent.
* The releasing task posts one IO event carrying the port nibble in the
  command code (codes 36..51) and the two ack bytes in the lower word; the IO
  task writes the reply to the host port.
* HDLC frames are released after the closing flag is queued. M17 packet and
  voice paths release only after their last sub-frame is queued.
