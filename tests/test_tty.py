"""Tests of the bit level TTY board and the monitor's L command model."""

import pytest

from kimulator.tty import (
    SAD,
    SBD,
    START,
    Board,
    Host,
    Line,
    Listing,
    Uart,
    delay_cycles,
    dump_cycles,
    half_cycles,
    outch_cycles,
    pack_cycles,
    pack_value,
    prtbyt_cycles,
    prtpnt_cycles,
)

PERIOD = 400


def test_line_idles_high_and_follows_transitions():
    line = Line()
    assert line.at(0) == 1
    line.set(10, 0)
    line.set(12, 0)  # no change, no new edge
    line.set(20, 1)
    assert line.times[1:] == [10, 20]
    assert [line.at(t) for t in (9, 10, 19, 20)] == [1, 0, 0, 1]


def test_uart_frames_bytes_back_to_back():
    uart = Uart(10, stop=2, gap=lambda: 5)
    uart.send(b"\x01", 100)
    # start, bit 0 high, seven low data bits, stop bits high
    assert [uart.line.at(100 + 10 * i + 1) for i in range(11)] == [
        0, 1, 0, 0, 0, 0, 0, 0, 0, 1, 1,
    ]  # fmt: skip
    assert uart.busy == 100 + 11 * 10 + 5
    uart.send(b"\x00", 0)  # queued after the last
    assert uart.busy == 100 + 2 * (11 * 10 + 5)


def test_memory_maps_tty_and_drops_rom_writes():
    board = Board(PERIOD)
    board.uart.send(b"\x00", 0)
    board.mpu.processorCycles = PERIOD * 5
    assert board.mem[SAD] in (0, 0x80)
    board.mem[0x0200] = 5  # RAM
    board.mem[0x1C00] = 5  # ROM space, dropped
    assert board.mem[0x0200] == 5 and board.mem[0x1C00] == 0
    assert 0x0200 in board.mem.written and 0x1C00 not in board.mem.written
    board.mem[SBD] = 0
    assert board.pb0.levels[-1] == 0
    assert START == 0x1C4F


def test_board_runs_code_and_hears_output():
    board = Board(PERIOD)
    # LDA #$00 / STA SBD, then loop, so PB0 drops once
    board.load(0x0200, bytes([0xA9, 0x00, 0x8D, SBD & 0xFF, SBD >> 8, 0x4C, 0x05, 2]))
    board.mpu.pc = 0x0200
    assert board.run(100_000, stops=(0x9999,)) == 0x0205
    assert board.out(board.mpu.processorCycles) == 0


def test_received_decodes_bytes_the_board_sends():
    board = Board(PERIOD, echo=False)
    for i, bit in enumerate([0] + [(0x41 >> n) & 1 for n in range(8)] + [1]):
        board.pb0.set(1000 + i * PERIOD, bit)
    board.mpu.processorCycles = 1000 + 20 * PERIOD
    got = board.received()
    assert [byte for byte, _ in got] == [0x41]
    assert not board.received()


def test_echo_masks_output_by_input():
    board = Board(PERIOD)
    board.uart.send(b"\x00", 0)
    assert board.out(PERIOD // 2) == 0
    assert Board(PERIOD, echo=False).out(0) == 1


class Echo:
    """A sender that answers every byte with the next one up."""

    started = True

    def receive(self, byte):
        """Reply with the next byte."""
        return bytes([(byte + 1) & 0xFF])

    def expire(self):
        """Reply to a timeout."""
        return b"!"


def test_host_converses_with_a_board():
    board = Board(PERIOD, echo=False)
    # JSR-free loop: send one byte on PB0 then spin
    bits = [0] + [(0x41 >> n) & 1 for n in range(8)] + [1]
    for i, bit in enumerate(bits):
        board.pb0.set((i + 1) * PERIOD, bit)
    board.load(0x0200, bytes([0x4C, 0x00, 0x02]))
    board.mpu.pc = 0x0200
    host = Host(board, Echo(), timeout=10 * PERIOD)
    with pytest.raises(TimeoutError):
        host.converse(stops=(0x1234,), limit=40 * PERIOD)
    assert host.heard[:1] == b"\x41"


def test_pack_value_and_cycles():
    assert pack_value(ord("A"), 0) == 0xA
    assert pack_value(ord("7"), 0xA) == 0xA7
    assert pack_value(ord("Z"), 0xA7) == 0xA7
    assert pack_value(ord("A"), 0xFFFF) == 0xFFFA
    assert pack_cycles(0x20) < pack_cycles(ord("5")) < pack_cycles(ord("Z")) + 100
    assert pack_cycles(ord("A")) != pack_cycles(ord("5"))


def test_cycle_helpers_grow_with_the_count():
    assert delay_cycles(10) > delay_cycles(5)
    assert half_cycles(10) > half_cycles(5)
    assert outch_cycles(10) > 8 * delay_cycles(10)
    assert prtbyt_cycles(10, 0xAB) > prtbyt_cycles(10, 0x12)
    assert prtpnt_cycles(10, 0x1234) > 2 * prtbyt_cycles(10, 0)
    assert dump_cycles(10, {0x200: 1}, 0x200, 0x200) > prtpnt_cycles(10, 0x200)


def record(point, data):
    """An L record, ;LLAAAA data checksum, then the empty closing record."""
    body = bytes([len(data), point >> 8, point & 0xFF]) + bytes(data)
    last = bytes([0, 0, 1])
    return b";%s%04X" % (body.hex().upper().encode(), sum(body)) + b";%s%04X\r" % (
        last.hex().upper().encode(),
        sum(last),
    )


def test_listing_loads_a_record_at_the_bit_level():
    count = 10
    uart = Uart(delay_cycles(count) + 22, stop=2)
    uart.send(b"L" + record(0x0300, b"\x01\x02\x03"), 1000)
    model = Listing(count, uart.line)
    model.run(0)
    assert model.mem == {0x0300: 1, 0x0301: 2, 0x0302: 3}
    assert model.reply == "KIM"
    assert model.chars[0][0] == ord("L")


def test_listing_reports_a_bad_checksum():
    count = 10
    uart = Uart(delay_cycles(count) + 22, stop=2)
    uart.send(b"L;0103000102030000\r", 1000)
    model = Listing(count, uart.line)
    model.run(0)
    assert model.reply == "ERR"


def test_listing_gives_up_when_the_line_goes_quiet():
    uart = Uart(500)
    uart.send(b"L;", 100)
    model = Listing(10, uart.line)
    assert model.run(0) > 0
    assert model.reply is None
