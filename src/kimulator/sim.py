"""KIM-1 machine: jennings 6502 with monitor traps and a serial bus user port.

Default user port wiring (``Wiring``): PA3/PA4/PA5 drive ATN/CLK/DATA through
inverting open collector buffers (pin high asserts the line); PA6/PA7 read
CLK/DATA. Pass another wiring to model a different adapter. Pass a
``tty.Tty`` to model the TTY lines bit by bit as well (``link.SimLink`` is
the host's end of them).
"""

from collections import defaultdict, deque
from typing import NamedTuple

from jennings.devices.mpu6502 import MPU
from jennings.memory import ObservableMemory

from .iec import ALL, CLK, DATA, Bus, Drive

GETCH, OUTCH, CRLF, PRTBYT, START = 0x1E5A, 0x1EA0, 0x1E2F, 0x1E3B, 0x1C4F
SAD, SBD = 0x1740, 0x1742
SENTINEL = 0xFFF0
IO = range(0x1700, 0x1740)
ROM = range(0x1800, 0x2000)
CHAR_CYCLES = 8300
ACCESS_CYCLE = 3
CYCLES, INPUT, MONITOR, RETURN, ROM_CALL = "cycles", "input", "monitor", "return", "rom"
NMI, RESET = "nmi", "reset"
NMI_ENTRY, RST_ENTRY = 0x1C1C, 0x1C22
INTERRUPT_CYCLES = 7
FLAG_B, FLAG_U, FLAG_I = 0x10, 0x20, 0x04


def push_word(mpu, value):
    """Push a 16-bit value on the 6502 stack, high byte first."""
    for byte in (value >> 8, value):
        mpu.memory[0x100 + mpu.sp] = byte & 0xFF
        mpu.sp = (mpu.sp - 1) & 0xFF


def pop_word(mpu):
    """Pull a 16-bit value from the 6502 stack."""
    lo = mpu.memory[0x100 + (mpu.sp + 1 & 0xFF)]
    hi = mpu.memory[0x100 + (mpu.sp + 2 & 0xFF)]
    mpu.sp = (mpu.sp + 2) & 0xFF
    return lo | hi << 8


class Memory(ObservableMemory):
    """ObservableMemory with a fast path for unobserved addresses."""

    def __init__(self):
        super().__init__()
        self._read_subscribers = defaultdict(list)
        self._write_subscribers = defaultdict(list)

    def __getitem__(self, address):
        cbs = self._read_subscribers.get(address)
        if cbs:
            result = None
            for cb in cbs:
                r = cb(address)
                if r is not None:
                    result = r
            if result is not None:
                return result
        return self._subject[address]

    def __setitem__(self, address, value):
        cbs = self._write_subscribers.get(address)
        if cbs:
            for cb in cbs:
                r = cb(address, value)
                if r is not None:
                    value = r
        self._subject[address] = value


class Wiring:
    """Port A to bus adapter; this default is the 7406 one described above.

    pins: port A levels from ``Port.pins`` (bit n is PAn). lines, and what
    ``host`` returns: ATN|CLK|DATA masks, set = released. Subclass and
    override both methods to model another adapter.
    """

    def host(self, pins):
        """Released-line mask driven onto the bus for port A pin levels."""
        return (~pins >> 3) & ALL

    def read(self, pins, lines):
        """Byte a port A read returns for pin levels and bus line state."""
        return pins & 0x3F | (lines & (CLK | DATA)) << 5


class Port:
    """6530 at $1700: port A on the serial bus, port B and interval timer.

    Timer writes at offsets 4-15 select divider 1/8/64/1024 by the low two
    address bits; odd reads give the underflow flag in bit 7. ``wiring``
    connects port A to the bus (default ``Wiring()``).
    """

    def __init__(self, bus, mpu=None, wiring=None):
        self.bus, self.mpu = bus, mpu
        self.wiring = Wiring() if wiring is None else wiring
        self.reg = [0, 0, 0, 0]
        self.timer = (0, 0, 0)

    def now(self):
        """Bus time of the current memory access."""
        return self.mpu.processorCycles + ACCESS_CYCLE if self.mpu else 0

    @staticmethod
    def pins(out, ddr):
        """Pin levels of a port: output bit where DDR=1, pulled up elsewhere."""
        return (out & ddr | ~ddr) & 0xFF

    def host_mask(self):
        """Released-line mask driven onto the bus by port A through the wiring."""
        return self.wiring.host(self.pins(self.reg[0], self.reg[1])) & ALL

    def reset(self, t):
        """RES at time t: data and direction registers clear, so every pin is
        a pulled up input, and the timer restarts as at power on (expired,
        counting down each cycle)."""
        self.reg = [0, 0, 0, 0]
        self.timer = (t, 0, 0)
        self.bus.set_host(self.host_mask(), t)

    def read(self, address):
        """Memory read hook."""
        r = address & 0x3F
        if r == 0:
            lines = self.bus.lines(self.now())
            return self.wiring.read(self.pins(self.reg[0], self.reg[1]), lines) & 0xFF
        if r == 2:
            return self.pins(self.reg[2], self.reg[3])
        if r < 4:
            return self.reg[r]
        if r < 16:
            t0, value, shift = self.timer
            e = self.now() - t0
            if e <= value << shift:
                return 0 if r & 1 else value - (e >> shift)
            return 0x80 if r & 1 else (0xFF - (e - (value << shift) - 1)) & 0xFF
        return None

    def write(self, address, value):
        """Memory write hook."""
        r = address & 0x3F
        if r < 4:
            self.reg[r] = value
            if r < 2:
                self.bus.set_host(self.host_mask(), self.now())
        elif r < 16:
            self.timer = (self.now(), value, (0, 3, 6, 10)[r & 3])


class CallResult(NamedTuple):
    """Outcome of Kim.call."""

    reason: str
    a: int
    x: int
    y: int
    p: int
    cycles: int

    @property
    def carry(self):
        """Carry flag."""
        return bool(self.p & 1)


class Kim:  # pylint: disable=too-many-instance-attributes
    """KIM-1 with RAM, monitor ROM traps and a serial bus on the user port.

    drives: a Drive, a list of drives, or None for one default drive.
    ram: optional (start, end) inclusive ranges accepting writes; others are ROM.
    wiring: the port A to bus adapter (see ``Wiring``); None for the 7406 one.
    tty: a ``tty.Tty`` on the 6530-002's TTY bits (PA7 in, PB0 out), timed in
    cycles; the monitor's GETCH and OUTCH stay traps either way.
    """

    def __init__(
        self,
        image=b"",
        org=0x0200,
        drives=None,
        ram=None,
        char_cycles=CHAR_CYCLES,
        wiring=None,
        tty=None,
    ):  # pylint: disable=too-many-arguments,too-many-positional-arguments
        self.mem = Memory()
        self.mpu = MPU(memory=self.mem, pc=org)
        if drives is None:
            drives = [Drive()]
        elif isinstance(drives, Drive):
            drives = [drives]
        wiring = Wiring() if wiring is None else wiring
        bus = Bus(drives, host=wiring.host(Port.pins(0, 0)) & ALL)
        self.port = Port(bus, self.mpu, wiring)
        self.bus = self.port.bus
        self.mem.subscribe_to_read(IO, self.port.read)
        self.mem.subscribe_to_write(IO, self.port.write)
        self.tty = tty
        if tty is not None:
            self.mem.subscribe_to_read([SAD], self._tty_read)
            self.mem.subscribe_to_write([SBD], self._tty_write)
        if ram is not None:
            ok = bytearray(0x10000)
            for lo, hi in ram:
                ok[lo : hi + 1] = b"\1" * (hi + 1 - lo)
            ok[IO.start : IO.stop] = b"\1" * len(IO)
            sub = self.mem._subject  # pylint: disable=protected-access
            self.mem.subscribe_to_write(
                [a for a in range(0x10000) if not ok[a]], lambda a, _: sub[a]
            )
        self.char_cycles = char_cycles
        self.inq = deque()
        self.out = bytearray()
        self.traps = dict.fromkeys(ROM, lambda: ROM_CALL)
        self.traps.update(
            {
                GETCH: self._getch,
                OUTCH: self._outch,
                CRLF: self._crlf,
                PRTBYT: self._prtbyt,
                START: lambda: MONITOR,
                NMI_ENTRY: lambda: NMI,
                RST_ENTRY: lambda: RESET,
                SENTINEL: lambda: RETURN,
            }
        )
        self.write(org, image)

    def _tty_read(self, address):
        now = self.mpu.processorCycles + ACCESS_CYCLE
        return self.read(address)[0] & 0x7F | self.tty.level(now) << 7

    def _tty_write(self, _, value):
        self.tty.drive(self.mpu.processorCycles + ACCESS_CYCLE, value)

    @property
    def drives(self):
        """Drives on the bus."""
        return self.bus.drives

    @property
    def drive(self):
        """First drive on the bus."""
        return self.bus.drives[0]

    @property
    def output(self):
        """Text written by OUTCH and friends."""
        return self.out.decode("latin-1")

    @property
    def cycles(self):
        """Elapsed CPU cycles (microseconds)."""
        return self.mpu.processorCycles

    def type(self, text):
        """Queue input characters for GETCH."""
        self.inq.extend(text.encode("latin-1") if isinstance(text, str) else text)

    def read(self, address, n=1):
        """Read raw memory without side effects."""
        return bytes(self.mem._subject[address : address + n])  # pylint: disable=W0212

    def write(self, address, data):
        """Write raw memory without side effects."""
        self.mem._subject[address : address + len(data)] = data  # pylint: disable=W0212

    def _rts(self, chars):
        m = self.mpu
        m.x, m.y = 0xA5, 0x5A
        m.pc = (pop_word(m) + 1) & 0xFFFF
        m.processorCycles += chars * self.char_cycles

    def _getch(self):
        if not self.inq:
            return INPUT
        self.mpu.a = self.inq.popleft()
        self.out.append(self.mpu.a)
        return self._rts(1)

    def _outch(self):
        self.out.append(self.mpu.a)
        return self._rts(1)

    def _crlf(self):
        self.out += b"\r\n"
        return self._rts(2)

    def _prtbyt(self):
        self.out += b"%02X" % self.mpu.a
        return self._rts(2)

    def reset(self):
        """Pulse RST now; the next ``run`` stops at once with reason RESET.

        The 6530 resets this cycle (default wiring: ATN, CLK, DATA asserted).
        The 6502 takes 7 cycles: SP drops by 3, I sets, A/X/Y and other flags
        (D too, as on NMOS) stay; PC is $FFFC=$1FFC's monitor entry RST_ENTRY.
        """
        m = self.mpu
        self.port.reset(m.processorCycles)
        m.sp = (m.sp - 3) & 0xFF
        m.p |= FLAG_I
        m.pc = RST_ENTRY
        m.processorCycles += INTERRUPT_CYCLES

    def nmi(self):
        """Take an NMI now; the next ``run`` stops at once with reason NMI.

        Pushes PC and P (B clear), sets I and takes $FFFA=$1FFA's monitor entry
        NMI_ENTRY in 7 cycles. To handle it, set ``mpu.pc`` to a handler and
        run on: its RTI resumes the interrupted code, a ``call`` included.
        """
        m = self.mpu
        push_word(m, m.pc)
        m.memory[0x100 + m.sp] = m.p & ~FLAG_B | FLAG_U
        m.sp = (m.sp - 1) & 0xFF
        m.p |= FLAG_I
        m.pc = NMI_ENTRY
        m.processorCycles += INTERRUPT_CYCLES

    def _steps(self, end):
        mpu, traps = self.mpu, self.traps
        step, get = mpu.step, traps.get
        while mpu.processorCycles < end:
            h = get(mpu.pc)
            if h is None:
                step()
            elif r := h():
                return r
        return None

    def run(self, max_cycles=10_000_000, nmi_at=None, reset_at=None):
        """Execute until a trap stops the machine or max_cycles elapse.

        nmi_at, reset_at: absolute cycles (as ``cycles``) to raise an NMI or
        pulse RST, taken at the first instruction boundary at or after each
        and before max_cycles elapse.
        """
        mpu = self.mpu
        end = mpu.processorCycles + max_cycles
        events = sorted(
            (t, f)
            for t, f in ((nmi_at, self.nmi), (reset_at, self.reset))
            if t is not None
        )
        reason = None
        while reason is None and mpu.processorCycles < end:
            if events and events[0][0] <= mpu.processorCycles:
                events.pop(0)[1]()
                continue
            reason = self._steps(min(end, events[0][0]) if events else end)
        self.bus.sync(mpu.processorCycles)
        return reason or CYCLES

    def call(
        self, address, a=0, x=0, y=0, carry=False, max_cycles=10_000_000, **events
    ):  # pylint: disable=too-many-arguments,too-many-positional-arguments
        """JSR to address and run until it returns; return CallResult.

        events: nmi_at and reset_at, passed to ``run``.
        """
        m = self.mpu
        push_word(m, SENTINEL - 1)
        m.pc, m.a, m.x, m.y = address, a, x, y
        m.p = m.p & 0xFE | int(carry)
        c0 = m.processorCycles
        reason = self.run(max_cycles, **events)
        return CallResult(reason, m.a, m.x, m.y, m.p, m.processorCycles - c0)
