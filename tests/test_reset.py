"""Tests of reset, NMI, drive reset and power, and adapter wiring."""

import pytest

from kimulator.host import BusTimeout, HostBitbang
from kimulator.iec import ALL, ATN, CLK, DATA, OK, POWER_ON, Bus, Drive
from kimulator.sim import (
    CYCLES,
    MONITOR,
    NMI,
    NMI_ENTRY,
    RESET,
    RETURN,
    RST_ENTRY,
    Kim,
    Port,
    Wiring,
)

PRG = bytes([0x00, 0x20]) + bytes(range(256)) * 3
FILES = {b"HELLO": PRG, b"HI": b"\x01\x04ab"}

# Release the bus, start the /1024 timer, then count in $10 forever.
SPIN = bytes.fromhex("a9388d0117a9008d0017a9ff8d03178d0f17a242e6104c1402")
# Count X up from 0 and return.
COUNT = bytes.fromhex("a200e8d0fd60")
# Bump $20 and return from the interrupt.
HANDLER = bytes.fromhex("e62040")


def rig(jiffy=False, **kw):
    """A bus with one drive and a host master."""
    d = Drive(dict(FILES), **kw)
    return d, HostBitbang(Bus([d]), jiffy=jiffy)


def test_reset_mid_run_resets_port_bus_and_cpu():
    k = Kim(SPIN, drives=[])
    assert k.run(1000) == CYCLES
    assert k.bus.host == ALL and k.port.reg == [0, 0x38, 0, 0xFF]
    assert k.mem[0x1707] == 0
    m = k.mpu
    a, x, y, sp = m.a, m.x, m.y, m.sp
    t = k.cycles + 500
    assert k.run(10_000, reset_at=t) == RESET
    assert t <= k.cycles - 7 < t + 6
    t_rst = k.bus.times[-1]
    assert t <= t_rst == k.cycles - 7
    assert k.bus.host_at(t_rst - 1) == ALL and k.bus.host == 0
    assert k.port.reg == [0, 0, 0, 0]
    assert k.mem[0x1700] == 0x3F
    assert k.mem[0x1707] == 0x80
    assert (m.pc, m.a, m.x, m.y) == (RST_ENTRY, a, x, y)
    assert m.sp == (sp - 3) & 0xFF and m.p & 0x04
    assert k.read(0x10)[0] > 0
    assert k.run() == RESET and k.cycles == t_rst + 7


def test_reset_at_beyond_max_cycles_is_not_taken():
    k = Kim(SPIN, drives=[])
    assert k.run(1000, reset_at=5000) == CYCLES
    assert k.port.reg[1] == 0x38
    k.mpu.p = 0xC9
    k.reset()
    assert k.run() == RESET
    assert k.mpu.p == 0xC9 | 0x34


def test_reset_asserts_the_lines_a_drive_sees():
    k = Kim(SPIN)
    assert k.run(2000) == CYCLES
    k.reset()
    k.bus.sync(k.cycles + 2000)
    assert k.bus.lines(k.cycles + 2000) == 0
    assert k.drive.in_atn


def test_nmi_interrupts_a_call_and_rti_resumes_it():
    k = Kim(drives=[])
    k.write(0x300, COUNT)
    k.write(0x400, HANDLER)
    sp = k.mpu.sp
    r = k.call(0x300, nmi_at=k.cycles + 300)
    assert r.reason == NMI and k.mpu.pc == NMI_ENTRY
    assert k.mpu.sp == (sp - 5) & 0xFF and k.mpu.p & 0x04
    pushed_p = k.read(0x100 + k.mpu.sp + 1)[0]
    ret = int.from_bytes(k.read(0x100 + k.mpu.sp + 2, 2), "little")
    assert pushed_p & 0x30 == 0x20 and not pushed_p & 0x04
    assert ret in (0x302, 0x303)
    assert 0 < r.x < 0xFF
    k.mpu.pc = 0x400
    assert k.run() == RETURN
    assert k.read(0x20) == b"\x01"
    assert k.mpu.x == 0 and not k.mpu.p & 0x04
    assert k.mpu.sp == sp


def test_nmi_and_reset_in_one_run_take_the_earlier():
    k = Kim(SPIN, drives=[])
    t = k.cycles
    assert k.run(10_000, nmi_at=t + 400, reset_at=t + 200) == RESET
    k = Kim(SPIN, drives=[])
    assert k.run(10_000, nmi_at=t + 200, reset_at=t + 400) == NMI
    assert k.port.reg[1] == 0x38


def test_nmi_now():
    k = Kim(drives=[])
    k.nmi()
    assert k.run() == NMI and k.cycles == 7


def transfer_and_interrupt(d, h, interrupt):
    """Read part of a file, interrupt the drive, then release the host lines."""
    h.open(8, 0, b"HELLO")
    h.talk(8, 0x60)
    for _ in range(5):
        h.recv()
    assert d.gen is not None and d.chans and d.jact == h.jiffy
    interrupt()
    assert d.gen is None and not d.chans and d.out == ALL
    assert d.status == POWER_ON
    h.set(release=ALL)
    h.delay(1000)


def recovers(d, h):
    """A full host session works after the interruption."""
    assert h.status() == POWER_ON
    assert h.status() == OK
    assert h.load(b"HELLO") == PRG
    assert d.files == FILES
    assert not d.errors


@pytest.mark.parametrize("jiffy", [False, True])
def test_reset_line_mid_transfer(jiffy):
    d, h = rig(jiffy)

    def pulse():
        h.bus.set_reset(True, h.t)
        h.bus.set_reset(True, h.t)
        assert d.held and not d.running
        h.set(release=ALL)
        h.delay(100)
        with pytest.raises(BusTimeout, match="device not present"):
            h.atn(0x28)
        h.set(release=ALL)
        h.bus.set_reset(False, h.t)
        assert d.running

    transfer_and_interrupt(d, h, pulse)
    recovers(d, h)


def test_drive_reset_mid_transfer():
    d, h = rig()
    transfer_and_interrupt(d, h, lambda: d.reset(h.t))
    recovers(d, h)


def test_reset_drops_an_unclosed_write():
    d, h = rig()
    h.open(8, 1, b"NEW")
    h.listen(8, 0x61)
    h.send(0x00)
    h.send(0x20)
    d.reset(h.t)
    h.set(release=ALL)
    h.delay(1000)
    recovers(d, h)


def test_drive_attached_while_reset_is_held():
    bus = Bus()
    bus.set_reset(True, 0)
    d = bus.attach(Drive())
    assert not d.running
    bus.set_reset(False, 10)
    assert d.running and d.now == 10


def test_power_off_and_on():
    d, h = rig()

    def off():
        d.power(False, h.t)
        d.power(False, h.t)
        assert not d.powered and not d.running

    transfer_and_interrupt(d, h, off)
    with pytest.raises(BusTimeout, match="device not present"):
        h.load(b"HELLO")
    h.set(release=ALL)
    h.delay(5000)
    h.bus.sync(h.t)
    assert not d.errors and d.reads is None
    d.power(True, h.t)
    assert d.running and d.now == h.t
    recovers(d, h)


def test_power_on_while_reset_is_held_stays_deaf():
    d, h = rig()
    d.power(False, 0)
    h.bus.set_reset(True, 10)
    d.power(True, 20)
    assert d.powered and not d.running
    h.delay(100)
    with pytest.raises(BusTimeout, match="device not present"):
        h.atn(0x28)
    h.set(release=ALL)
    h.bus.set_reset(False, h.t)
    recovers(d, h)


class NonInverting(Wiring):
    """Buffers passing the pin level (low asserts), reads optionally inverted."""

    def __init__(self, invert_read=False):
        self.invert_read = invert_read

    def host(self, pins):
        return (pins >> 3) & ALL

    def read(self, pins, lines):
        return super().read(pins, ~lines if self.invert_read else lines)


# Release, wait, assert ATN and CLK, wait for DATA pulled: per adapter variant.
ATN_POLL = bytes.fromhex("a9388d0117a9008d0017a200cad0fda9188d0017ad001730fb4c4f1c")
ATN_POLL_NI = bytes.fromhex("a9388d0117a9388d0017a200cad0fda9208d0017ad001730fb4c4f1c")
ATN_POLL_NI_INV = ATN_POLL_NI[:-5] + bytes.fromhex("10fb4c4f1c")


@pytest.mark.parametrize(
    "wiring,program",
    [
        (None, ATN_POLL),
        (NonInverting(), ATN_POLL_NI),
        (NonInverting(True), ATN_POLL_NI_INV),
    ],
)
def test_wiring_end_to_end(wiring, program):
    k = Kim(program, drives=Drive(latency=50), wiring=wiring)
    assert k.run(100_000) == MONITOR
    t_atn = k.bus.times[-1]
    assert k.bus.host_at(t_atn) == DATA
    assert 50 <= k.cycles - t_atn <= 65
    assert k.drive.in_atn and not k.drive.errors


def test_wrong_program_for_wiring_misses_the_drive():
    k = Kim(ATN_POLL_NI, drives=Drive(latency=50), wiring=NonInverting(True))
    assert k.run(100_000) == MONITOR
    assert k.cycles - k.bus.times[-1] < 50


@pytest.mark.parametrize(
    "wiring,host,pa",
    [
        (None, 0, 0x3F),
        (NonInverting(), ALL, 0xFF),
        (NonInverting(True), ALL, 0x3F),
    ],
)
def test_wiring_power_on_and_reset_state(wiring, host, pa):
    k = Kim(drives=[], wiring=wiring)
    assert k.bus.host == host and k.mem[0x1700] == pa
    k.mem[0x1701] = 0x38
    k.mem[0x1700] = 0x08
    assert k.bus.host != host
    k.reset()
    assert k.bus.host == host and k.mem[0x1700] == pa


def test_port_takes_a_wiring():
    p = Port(Bus(), wiring=NonInverting())
    p.write(0x1701, 0x38)
    assert p.bus.host == 0
    p.write(0x1700, 0x28)
    assert p.bus.host == ATN | DATA
    assert p.read(0x1700) == 0xAF
    assert Port(Bus()).wiring.host(0x08) == CLK | DATA
