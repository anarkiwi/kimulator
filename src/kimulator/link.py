"""The host's end of a simulated KIM-1's TTY line, as a byte transport.

``SimLink`` runs a ``sim.Kim`` built with a ``tty.Tty`` only while the host
waits, so replies and drives keep bit-level simulated time.  Its interface
matches kimtape's ``fastlink.Link``.
"""

from .sim import CYCLES
from .tty import Tty

CLOCK = 1_000_000


def attach(rate, stop=1, echo=True, err=0.0, gap=lambda: 0):
    """A ``Tty`` for ``sim.Kim(tty=...)`` whose host runs at rate, err slow."""
    return Tty(CLOCK / rate * (1 + err), stop, echo, gap)


class SimLink:
    """Bytes to and from a ``sim.Kim`` over its ``tty``.

    latency: seconds the host takes to start sending; step: cycles run between
    looks at the line.  ``reason`` is set once ``Kim.run`` stops for a trap.
    """

    def __init__(self, kim, latency=0.001, step=2000, echo=None):
        self.kim = kim
        self.latency, self.step = latency, step
        self.echo = kim.tty.echo if echo is None else echo
        self.rx = bytearray()
        self.reason = None
        self.heard = 0

    @property
    def tty(self):
        """The machine's TTY lines."""
        return self.kim.tty

    @property
    def rate(self):
        """Bits a second the host sends at."""
        return round(CLOCK / self.tty.period)

    @property
    def char_time(self):
        """Seconds a character from the host takes on the line."""
        return (9 + self.tty.uart.stop) * self.tty.period / CLOCK

    @property
    def now(self):
        """Simulated seconds since the machine started."""
        return self.kim.cycles / CLOCK

    def set_rate(self, rate, stop=1):
        """Switch the host to another rate and stop bit count."""
        self.tty.set_rate(CLOCK / rate, stop)

    def run(self, seconds):
        """Run the machine for up to this long, collecting what it sends."""
        end = self.kim.cycles + seconds * CLOCK
        while self.reason is None and self.kim.cycles < end:
            reason = self.kim.run(min(self.step, max(1, int(end - self.kim.cycles))))
            if reason != CYCLES:
                self.reason = reason
            got = self.tty.received(self.kim.cycles)
            self.rx += bytes(b for b, _ in got)
            self.heard += len(got)

    def send(self, data):
        """Send data after the host's latency; True if its echo came back."""
        self.tty.uart.send(data, self.kim.cycles + self.latency * CLOCK)
        if not self.echo:
            return True
        wait = self.latency + (len(data) + 4) * self.char_time
        return self.recv(len(data), wait) == bytes(data)

    def recv(self, count, timeout):
        """Up to count bytes, fewer if timeout simulated seconds pass first."""
        end = self.kim.cycles + timeout * CLOCK
        while len(self.rx) < count and self.kim.cycles < end and self.reason is None:
            self.run(min(self.step, end - self.kim.cycles) / CLOCK)
        out = bytes(self.rx[:count])
        del self.rx[:count]
        return out

    def discard(self, quiet=None):
        """Drop input until the line has been quiet for ``quiet`` seconds."""
        quiet = 20 * self.char_time if quiet is None else quiet
        while self.reason is None:
            before = self.heard
            self.run(quiet)
            if self.heard == before:
                break
        self.rx.clear()
