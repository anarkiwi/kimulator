"""Tests of the TTY lines on sim.Kim and the host's SimLink."""

import pytest

from kimulator.iec import ATN, Drive
from kimulator.link import CLOCK, SimLink, attach
from kimulator.sim import INPUT, SAD, SBD, Kim
from kimulator.tty import Tty

WIRE = bytes.fromhex("ad40170aa9002a8d42174c0002")  # TTY in to TTY out, for ever
GETCH_CALL = bytes.fromhex("205a1e4c0302")


def wired(rate=2400, echo=False, **kw):
    """A Kim running WIRE, and the host's link to it."""
    kim = Kim(WIRE, 0x0200, tty=attach(rate, echo=echo, **kw))
    return kim, SimLink(kim)


def test_ports_map_onto_the_lines():
    kim = Kim(tty=Tty(100))
    kim.write(SAD, b"\x15")
    assert kim.mem[SAD] == 0x95
    kim.tty.uart.send(b"\x00", 0)
    kim.mpu.processorCycles = 150
    assert kim.mem[SAD] == 0x15
    kim.mem[SBD] = 0xFE
    assert kim.tty.pb0.levels[-1] == 0 and kim.read(SBD) == b"\xfe"


def test_bus_port_still_answers_beside_the_tty():
    kim = Kim(drives=Drive(), tty=attach(9600))
    kim.mem[0x1701] = 0x38
    kim.mem[0x1700] = 0x08
    assert not kim.bus.lines(kim.cycles + 10) & ATN
    kim.mem[0x1700] = 0x00
    assert kim.bus.lines(kim.cycles + 20) & ATN


def test_without_a_tty_the_ports_are_memory():
    kim = Kim()
    kim.mem[SBD] = 0x55
    assert kim.mem[SBD] == 0x55 and kim.tty is None


def test_bytes_cross_the_wire_without_echo():
    kim, link = wired()
    assert link.send(b"hello\x00\xff")
    assert link.recv(7, 0.1) == b"hello\x00\xff"
    assert link.recv(1, 0.01) == b""
    assert link.heard == 7 and kim.cycles > 7 * 10 * 417


def test_echo_is_swallowed():
    _, link = wired(echo=True)
    assert link.send(b"abc")
    assert link.recv(1, 0.02) == b""


def test_a_host_too_far_off_garbles():
    _, link = wired()
    link.set_rate(2400 * 1.08)
    link.send(b"\x55\xaa")
    link.set_rate(2400)
    assert link.recv(2, 0.05) != b"\x55\xaa"


def test_rate_and_timing():
    kim, link = wired(9600, err=0.01)
    assert link.rate == 9505 and link.char_time == 10 * kim.tty.period / CLOCK
    link.set_rate(38400, 2)
    assert link.rate == 38400 and link.char_time == pytest.approx(11 / 38400)
    link.run(0.001)
    assert link.now == kim.cycles / CLOCK >= 0.001


def test_discard_waits_for_quiet():
    _, link = wired(9600)
    link.send(bytes(range(20)))
    link.discard()
    assert not link.rx
    link.send(b"x")
    assert link.recv(1, 0.01) == b"x"


def test_a_trap_stops_the_machine():
    kim = Kim(GETCH_CALL, 0x0200, tty=attach(9600))
    link = SimLink(kim)
    assert link.recv(1, 1.0) == b""
    assert link.reason == INPUT and kim.cycles < 10_000
    link.discard()
    assert not link.send(b"z")


def test_latency_delays_the_host():
    kim, link = wired(9600)
    link.latency = 0.002
    began = kim.cycles
    link.send(b"q")
    assert link.recv(1, 0.1) == b"q"
    assert kim.tty.uart.line.times[1] >= began + 2000
