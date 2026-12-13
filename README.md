# kimulator

A KIM-1 simulator in Python, built on the [jennings](https://pypi.org/project/jennings/)
6502, with a Commodore serial bus (IEC) disk drive model. Extracted from
[kimdos](https://github.com/anarkiwi/kimdos), where it is the test oracle for a
6502 disk library.

- `kimulator.sim`: `Kim`, a KIM-1 with RAM, monitor ROM traps (GETCH, OUTCH,
  CRLF, PRTBYT), a 6530 interval timer and the serial bus on the user port
  through a pluggable `Wiring` (default: a 7406 adapter, PA3-PA5 drive
  ATN/CLK/DATA, PA6/PA7 read CLK/DATA). `reset()` and `nmi()` (or
  `run(reset_at=, nmi_at=)`) stop at the monitor entries with `RESET`/`NMI`.
- `kimulator.iec`: the bus, with a RESET line (`Bus.set_reset`), and `Drive`, a
  1541/SD2IEC style drive with CBM DOS channels, directory, status, JiffyDOS
  (LPC and AVR timings), `reset()` and `power()`, checked against line timing
  in microseconds.
- `kimulator.tty`: `Board`, a KIM-1 with its TTY lines modelled bit by bit in CPU
  cycles, and `Listing`, the ROM monitor's L command timed from its listing.
- `kimulator.host`: a scripted host-side bus master (standard and JiffyDOS),
  a reference for the drive model.

```python
from kimulator.iec import Drive
from kimulator.sim import Kim, RESET, RETURN

kim = Kim(program, org=0x2000, drives=Drive(files={b"HELLO": b"\x00\x20..."}))
result = kim.call(0x2000, a=1)
assert result.reason == RETURN
print(kim.output, kim.cycles)

kim.reset()
assert kim.run() == RESET
```

## Install

```sh
pip install kimulator
```

## Development

```sh
pip install -e ".[dev]"
pytest
```

## Releasing

Bump `version` in `pyproject.toml`, then publish a GitHub release tagged
`v<version>`. `release.yml` builds, checks and uploads to PyPI via
[trusted publishing](https://docs.pypi.org/trusted-publishers/): configure a
publisher on PyPI for owner `anarkiwi`, repository `kimulator`, workflow
`release.yml`, environment `pypi` (create that environment in the repository's
settings).
