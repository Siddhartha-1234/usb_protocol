# SPDX-FileCopyrightText: © 2026 Siddhartha
# SPDX-License-Identifier: Apache-2.0
"""Tests for the low-speed USB packet transceiver.

usb_model.py plays the other end of the cable.
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, Timer

import usb_model as usb

DP, DM, PUSH, POP, GO, SEL = range(6)
TX_BUSY, RX_AVAIL, RX_LAST, PKT_OK, CRC_ERR, STUFF_ERR, PID_ERR, OVERFLOW = range(8)

BIT_PS = 666_667                      # one bit at 1.5 Mbit/s
LINES = {"J": (0, 1), "K": (1, 0), "0": (0, 0)}      # (D+, D-)


class Chip:
    def __init__(self, dut):
        self.dut = dut
        self.uio = 1 << DM            # idle J

    def set(self, bit, value):
        self.uio = (self.uio & ~(1 << bit)) | (value << bit)
        self.dut.uio_in.value = self.uio

    def line(self, state):
        dp, dm = LINES[state]
        self.uio = (self.uio & ~3) | dp | (dm << 1)
        self.dut.uio_in.value = self.uio

    async def cycles(self, n):
        await ClockCycles(self.dut.clk, n)
        await FallingEdge(self.dut.clk)

    async def reset(self):
        cocotb.start_soon(Clock(self.dut.clk, 20, unit="ns").start())
        self.dut.ena.value = 1
        self.dut.ui_in.value = 0
        self.dut.uio_in.value = self.uio
        self.dut.rst_n.value = 0
        await self.cycles(5)
        self.dut.rst_n.value = 1
        await self.cycles(5)

    async def strobe(self, bit):
        self.set(bit, 1)
        await self.cycles(4)
        self.set(bit, 0)
        await self.cycles(4)

    async def push(self, data):
        for byte in data:
            self.dut.ui_in.value = byte
            await self.cycles(2)
            await self.strobe(PUSH)

    async def status(self):
        self.set(SEL, 1)
        await self.cycles(4)
        value = int(self.dut.uo_out.value)
        self.set(SEL, 0)
        await self.cycles(4)
        return value

    async def flag(self, bit):
        return (await self.status() >> bit) & 1

    async def read_packets(self):
        """Empty the receive FIFO, splitting on the last-byte flag."""
        packets, current = [], []
        for _ in range(64):
            status = await self.status()
            if not (status >> RX_AVAIL) & 1:
                assert not current, f"packet without an end flag: {current}"
                return packets
            current.append(int(self.dut.uo_out.value))
            if (status >> RX_LAST) & 1:
                packets.append(current)
                current = []
            await self.strobe(POP)
        raise AssertionError("receive FIFO never empties")

    def driving(self):
        oe = int(self.dut.uio_oe.value) & 3
        assert oe in (0, 3), "D+ and D- must be driven together"
        return oe == 3

    async def transmit(self):
        """Pulse GO and record D+/D- on every clock while the chip drives."""
        self.set(GO, 1)
        samples = []
        for _ in range(12_000):
            await FallingEdge(self.dut.clk)
            if self.driving():
                pins = int(self.dut.uio_out.value) & 3
                samples.append({2: "J", 1: "K", 0: "0"}[pins])
            elif samples:
                break
        self.set(GO, 0)
        await self.cycles(30)
        return samples

    async def send_states(self, states, bit_ps=BIT_PS, gap=6):
        """Drive line states into the chip, as another USB device would."""
        await Timer(7, unit="ns")     # not lined up with the chip's clock
        for state in states:
            self.line(state)
            await Timer(bit_ps, unit="ps")
        self.line("J")
        await FallingEdge(self.dut.clk)
        await self.cycles(33 * gap)


def random_packet(rng):
    kind = rng.choice(["token", "data", "handshake"])
    if kind == "token":
        return usb.token(rng.choice(list(usb.TOKEN_PIDS.values())),
                         rng.randrange(128), rng.randrange(16))
    if kind == "data":
        payload = [rng.choice([0xFF, 0x7F, 0xFC, rng.randrange(256)])
                   for _ in range(rng.randrange(9))]
        return usb.data_packet(rng.choice([usb.DATA0, usb.DATA1]), payload)
    return [rng.choice([usb.ACK, usb.NAK, usb.STALL])]


def host_bytes(packet):
    """What the host must queue: the chip appends the CRC itself."""
    if packet[0] & 3 == 3:                       # data: drop CRC16
        return packet[:-2]
    if packet[0] & 3 == 1:                       # token: CRC5 bits are ignored
        return [packet[0], packet[1], packet[2] & 0x07]
    return packet


@cocotb.test()
async def test_model_against_published_values(dut):
    """The test model must be right before it can judge the design."""
    check = b"123456789"
    low, high = usb.bytes_of(usb.crc16_bits(usb.bits_of(check)))
    assert low | (high << 8) == 0xB4C8
    assert sum(b << i for i, b in enumerate(usb.crc5_bits(usb.bits_of(check)))) == 0x19
    assert usb.token(0x2D, 0, 0) == [0x2D, 0x00, 0x10]
    setup = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]
    assert usb.data_packet(usb.DATA0, setup)[-2:] == [0xDD, 0x94]


@cocotb.test()
async def test_reset_state(dut):
    chip = Chip(dut)
    await chip.reset()
    assert not chip.driving()
    assert await chip.status() == 0
    await chip.strobe(GO)                        # nothing queued
    await chip.cycles(100)
    assert not chip.driving()


@cocotb.test()
async def test_tx_known_packets(dut):
    chip = Chip(dut)
    await chip.reset()
    setup = [0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x40, 0x00]
    cases = [
        ([usb.ACK], [usb.ACK]),
        ([0x2D, 0x00, 0x00], [0x2D, 0x00, 0x10]),
        ([usb.DATA0] + setup, [usb.DATA0] + setup + [0xDD, 0x94]),
        ([usb.DATA1], [usb.DATA1, 0x00, 0x00]),          # zero-length data
        ([usb.DATA0] + [0xFF] * 8, usb.data_packet(usb.DATA0, [0xFF] * 8)),
    ]
    for queued, expected in cases:
        await chip.push(queued)
        got = usb.decode_samples(await chip.transmit())
        assert got == expected, f"sent {got}, expected {expected}"
        assert await chip.flag(TX_BUSY) == 0
        assert await chip.flag(RX_AVAIL) == 0, "the chip received its own packet"


@cocotb.test()
async def test_tx_random_packets(dut):
    rng = random.Random(3)
    chip = Chip(dut)
    await chip.reset()
    for _ in range(40):
        packet = random_packet(rng)
        await chip.push(host_bytes(packet))
        got = usb.decode_samples(await chip.transmit())
        assert got == packet, f"sent {got}, expected {packet}"


@cocotb.test()
async def test_tx_handshake_discards_extra_bytes(dut):
    chip = Chip(dut)
    await chip.reset()
    await chip.push([usb.NAK, 0x12, 0x34])
    assert usb.decode_samples(await chip.transmit()) == [usb.NAK]
    await chip.push([usb.ACK])
    assert usb.decode_samples(await chip.transmit()) == [usb.ACK]


@cocotb.test()
async def test_rx_packets(dut):
    """Every packet type, including heavy bit stuffing."""
    rng = random.Random(4)
    chip = Chip(dut)
    await chip.reset()
    packets = [[usb.ACK], usb.token(0x2D, 0, 0), usb.data_packet(usb.DATA0, []),
               usb.data_packet(usb.DATA1, [0xFF] * 8)]
    packets += [random_packet(rng) for _ in range(40)]
    for packet in packets:
        await chip.send_states(usb.encode(packet))
        status = await chip.status()
        assert (status >> PKT_OK) & 1, f"{packet}: status {status:08b}"
        assert status >> CRC_ERR & 0b1111 == 0, f"{packet}: error flag set {status:08b}"
        assert await chip.read_packets() == [packet]


@cocotb.test()
async def test_rx_clock_offset(dut):
    """Low speed allows the other end to be 1.5 % fast or slow."""
    chip = Chip(dut)
    await chip.reset()
    for scale in (0.985, 1.015):
        for packet in (usb.data_packet(usb.DATA0, [0xFF] * 8),
                       usb.data_packet(usb.DATA1, [0x00, 0x55, 0xAA, 0xFF, 1, 2, 3, 4])):
            await chip.send_states(usb.encode(packet), bit_ps=round(BIT_PS * scale))
            assert await chip.flag(PKT_OK), f"failed at {scale}"
            assert await chip.read_packets() == [packet]


@cocotb.test()
async def test_rx_errors(dut):
    chip = Chip(dut)
    await chip.reset()

    async def drain():
        while await chip.flag(RX_AVAIL):
            await chip.strobe(POP)

    good = usb.data_packet(usb.DATA0, [1, 2, 3])
    bad_crc = good[:-1] + [good[-1] ^ 0x01]
    bad_token = usb.token(0x2D, 5, 1)
    bad_token[1] ^= 0x04
    cases = [
        ("bad data CRC", usb.encode(bad_crc), CRC_ERR),
        ("bad token CRC", usb.encode(bad_token), CRC_ERR),
        ("bad PID check bits", usb.encode([0xD3]), PID_ERR),
        ("no bit stuffing", usb.encode(usb.data_packet(usb.DATA0, [0xFF] * 4), stuffing=False),
         STUFF_ERR),
    ]
    for name, states, flag in cases:
        await chip.send_states(states, gap=12)
        status = await chip.status()
        await drain()
        assert (status >> flag) & 1, f"{name}: status {status:08b}"
        assert not (status >> PKT_OK) & 1, f"{name}: marked good"
        # and the next good packet is received normally
        await chip.send_states(usb.encode(good))
        status = await chip.status()
        assert status >> CRC_ERR & 0b0111 == 0 and (status >> PKT_OK) & 1, f"after {name}"
        assert await chip.read_packets() == [good]

    # the packet stops without an end-of-packet: the receiver must recover
    await chip.send_states(usb.encode(good)[:-3], gap=20)
    await drain()
    await chip.send_states(usb.encode(good))
    assert await chip.flag(PKT_OK)
    assert await chip.read_packets() == [good]


@cocotb.test()
async def test_rx_overflow(dut):
    """Two unread 11-byte packets do not fit in 16 entries."""
    chip = Chip(dut)
    await chip.reset()
    packet = usb.data_packet(usb.DATA0, range(8))
    await chip.send_states(usb.encode(packet))
    assert await chip.flag(OVERFLOW) == 0
    await chip.send_states(usb.encode(packet))
    assert await chip.flag(OVERFLOW) == 1
