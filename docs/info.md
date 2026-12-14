<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

Sends and receives low-speed USB (1.5 Mbit/s) packets, with a 16-byte transmit FIFO and a 16-byte
receive FIFO, from a 50 MHz clock. The chip adds and checks SYNC, NRZI coding, bit stuffing, CRC5,
CRC16 and end-of-packet. It does **not** enumerate, so a PC will not recognise it as a device.

**Sending.** Queue the PID byte and the payload with `PUSH`, then pulse `GO`. Do not add the CRC.
For a token queue three bytes: the PID, then `ADDR[6:0] | ENDP[0] << 7`, then `ENDP[3:1]` in bits
2:0 (the top five bits of that byte are ignored). For a handshake queue only the PID. `GO` is ignored while a packet is arriving, and
bytes pushed while `TX_BUSY` is high join the current packet.

**Receiving.** With `SEL` low, `uo` shows the oldest received byte; pulse `POP` to remove it. Each
packet is stored as PID, payload and CRC bytes. With `SEL` high, `uo` shows the status byte:

| Bit | Meaning |
|---|---|
| 0 | transmitting |
| 1 | a received byte is waiting |
| 2 | the waiting byte is the last of its packet |
| 3 | the last packet was good |
| 4 | CRC error |
| 5 | bit stuffing error |
| 6 | bad PID |
| 7 | a received byte was dropped |

Bits 3-7 are cleared when the next packet starts. After a dropped byte (bit 7) the FIFO may hold a
cut-off packet with no last-byte flag, so pop until it is empty. A good data packet has at most 8 payload bytes, so
it always fits. Read it before the next one arrives.

## How to test

Connect two chips' `DP` and `DM` pins together with a pull-up on `DM`. Queue a packet on one, pulse
`GO`, and read it from the other. Hold `ui` and each strobe steady for at least 4 clock cycles.

## External hardware

For a USB cable: 3.3 V signalling with series resistors on D+ and D-, a 1.5 kOhm pull-up on D- when
acting as a low-speed device, or 15 kOhm pull-downs on both when acting as a host. Check the values
against the USB 2.0 specification, chapter 7, before wiring it to a computer.
