# SPDX-FileCopyrightText: © 2026 Siddhartha
# SPDX-License-Identifier: Apache-2.0
"""Low-speed USB packet model, written separately from the Verilog.

The CRCs here shift MSB-first as drawn in the USB specification; the Verilog
uses the mirrored (LSB-first) form. Line states are "J", "K" and "0" (SE0).
"""

TOKEN_PIDS = {"OUT": 0xE1, "IN": 0x69, "SOF": 0xA5, "SETUP": 0x2D}
DATA0, DATA1 = 0xC3, 0x4B
ACK, NAK, STALL = 0xD2, 0x5A, 0x1E


def bits_of(data):
    """Bytes to bits, least significant bit first (USB wire order)."""
    return [(byte >> i) & 1 for byte in data for i in range(8)]


def bytes_of(bits):
    assert len(bits) % 8 == 0, f"{len(bits)} bits is not a whole number of bytes"
    return [sum(bits[i + j] << j for j in range(8)) for i in range(0, len(bits), 8)]


def _crc(bits, width, poly):
    top, mask = 1 << (width - 1), (1 << width) - 1
    reg = mask
    for bit in bits:
        feedback = bit ^ (1 if reg & top else 0)
        reg = (reg << 1) & mask
        if feedback:
            reg ^= poly
    inverted = reg ^ mask
    return [(inverted >> i) & 1 for i in range(width - 1, -1, -1)]   # MSB first


def crc5_bits(bits):
    return _crc(bits, 5, 0x05)


def crc16_bits(bits):
    return _crc(bits, 16, 0x8005)


def token(pid, addr, endp):
    fields = [(addr >> i) & 1 for i in range(7)] + [(endp >> i) & 1 for i in range(4)]
    return [pid] + bytes_of(fields + crc5_bits(fields))


def data_packet(pid, payload):
    payload = list(payload)
    return [pid] + payload + bytes_of(crc16_bits(bits_of(payload)))


def stuff(bits):
    out, ones = [], 0
    for bit in bits:
        out.append(bit)
        ones = ones + 1 if bit else 0
        if ones == 6:
            out.append(0)
            ones = 0
    return out


def unstuff(bits):
    out, ones, i = [], 0, 0
    while i < len(bits):
        bit = bits[i]
        out.append(bit)
        ones = ones + 1 if bit else 0
        i += 1
        if ones == 6:
            assert i < len(bits) and bits[i] == 0, "missing stuffed bit"
            i += 1
            ones = 0
    return out


SYNC = [0, 0, 0, 0, 0, 0, 0, 1]


def encode(packet, stuffing=True):
    """Packet bytes (with CRC) to one line state per bit time."""
    bits = SYNC + bits_of(packet)
    if stuffing:
        bits = stuff(bits)
    level, states = "J", []
    for bit in bits:
        if not bit:
            level = "K" if level == "J" else "J"
        states.append(level)
    return states + ["0", "0", "J"]


def runs(samples):
    out = []
    for s in samples:
        if out and out[-1][0] == s:
            out[-1][1] += 1
        else:
            out.append([s, 1])
    return out


def decode_samples(samples, clocks_per_bit=100 / 3):
    """Per-clock samples of a driven packet to bytes, checking the timing."""
    segments = runs(samples)
    assert segments[0][0] == "J", "a packet must start from idle J"
    bits, i = [], 1
    while segments[i][0] != "0":
        length = segments[i][1]
        n = round(length / clocks_per_bit)
        assert n >= 1 and abs(length - n * clocks_per_bit) <= 1.5, f"bad bit timing: {length} clocks"
        bits += [0] + [1] * (n - 1)          # a transition is 0, no transition is 1
        i += 1
    assert abs(segments[i][1] - 2 * clocks_per_bit) <= 1.5, "SE0 must last two bit times"
    assert segments[i + 1][0] == "J" and abs(segments[i + 1][1] - clocks_per_bit) <= 1.5
    assert i + 2 == len(segments), "extra signalling after end of packet"
    bits = unstuff(bits)
    assert bits[:8] == SYNC, f"bad SYNC {bits[:8]}"
    return bytes_of(bits[8:])
