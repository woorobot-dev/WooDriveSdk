# read_status

Tiny playground communication test: continuously print one WooDrive
controller's live status. Read-only -- sends `WooDrive::getFault()` and
`WooDrive::getMotorStatusAll()` (both GET requests) on a loop and nothing
else. No SET requests, no motor enable, no speed/position commands.

This is **not** part of the SDK (`core/`, `linux/`, `ros2/`) -- it lives
entirely under `playground/` (see `../COLCON_IGNORE` / `../README.md`) and
is not built or discovered by anything else in the repo.

## What it reuses from the SDK

- `PosixSerialTransport`, `StdClock`, `WooDrive` -- same construction
  pattern as `../check_id/check_id.cpp` and
  `linux/examples/Example02_ReadStatus.cpp` (which already dumps a
  one-shot `MotorStatus` block and has a *disabled* continuous-loop stub
  at the bottom -- this tool is effectively that stub, finished and made
  standalone, but only for the status/fault fields, not every config
  block).
- `WooDrive::getId(uint8_t id, uint8_t& outValue)` -- one reachability
  check before the loop starts (same as `../check_id`).
- `WooDrive::getFault(uint8_t id, uint8_t& outValue)` and
  `WooDrive::getMotorStatusAll(uint8_t id, MotorStatus& s)` -- the two
  calls polled every cycle. No new protocol logic; no framing/CRC code
  was written for this tool.

- `WooDrive::getFirmwareVersion()` / `getProtocolVersion()` /
  `getCommunicationWatchdog()` -- three extra GETs, once, right after the
  reachability check. They print one line like
  `id=1: FW 1.1.3, protocol 1.1, watchdog OFF` so you can see which
  firmware the drive runs (it decides, for example, whether the Vel Curr
  sub-target is a max acceleration in rpm/s, firmware >= 1.1.1) and whether
  the drive's communication watchdog is on. Still read-only.

## Fields printed (from `WooDrive::MotorStatus`)

| Column | Source field | Meaning |
|---|---|---|
| `t(s)` | (local) | Seconds since this tool started |
| `fault` | `getFault()` | Current fault code (0 = no fault) |
| `position` | `s.position` | Position, engineering units per protocol |
| `velocity` | `s.velocity` | Velocity, engineering units per protocol |
| `iqA` / `idA` / `busA` | `s.iqCurrent` / `s.idCurrent` / `s.busCurrent` | Currents (A) |
| `busV` | `s.busVoltage` | Bus voltage (V) |
| `tempC` | `s.temperature` | Controller temperature |
| `elapsedMs` | `s.elapsedTime` | Controller-reported elapsed time |
| `pulses` | `s.pulseCount` | Raw encoder pulse count |

(`s.vqVoltage`/`s.vdVoltage`/`s.uPhaseCurrent`/`s.wPhaseCurrent`/
`s.totalTime`/`s.remainTime` also exist on `MotorStatus` but aren't
printed here to keep each line readable -- see
`linux/examples/Example02_ReadStatus.cpp` if you need the full block.)

## Known limitation (same as ../check_id)

`getFault()`/`getMotorStatusAll()` return a plain `bool`; a `false` here
could mean either a real timeout or a response that failed CRC/length
validation -- `core/`'s public API can't tell them apart (see
`../check_id/README.md` for the full explanation). A failed poll just
prints `READ FAIL` and the loop keeps going.

## Build

```bash
cd playground/read_status
make
```

## Run

```bash
# default: 9600 baud, 2 Hz
./read_status /dev/ttyUSB0 1

# match this session's hardware (1,000,000 bps), poll faster
./read_status /dev/ttyUSB0 1 --baud 1000000 --rate-hz 5
```

Ctrl+C to stop (prints a final failure-count summary line and exits 0).
Exits `1` immediately if the port won't open or the device doesn't answer
the initial `getId()` reachability check.

## Sample output

```
read_status -- port=/dev/ttyUSB0 id=1 baud=1000000 rate=5.00Hz (Ctrl+C to stop)
    t(s)  fault     position   velocity      iqA      idA     busA     busV    tempC elapsedMs       pulses
    0.20      0        12345      20.10    1.230    0.050    1.100    24.50    32.10      1024        12345
    0.40      0        12360      20.05    1.225    0.049    1.098    24.51    32.11      1224        12362
...
^C
Stopped (Ctrl+C). 0 consecutive read failure(s) at exit.
```
