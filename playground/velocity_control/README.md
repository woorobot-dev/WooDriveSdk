# velocity_control

Playground test: command one WooDrive controller to spin at a **signed
(relative) velocity** -- positive/negative is the direction, no separate
direction argument -- and watch live status feedback while it runs.

**Unlike `../check_id` and `../read_status`, this tool drives the motor.**
It enables the device and sends a real speed command. Read those two
first if you haven't -- this one reuses their reachability-check and
status-polling patterns, but adds the part they deliberately left out.

This is **not** part of the SDK (`core/`, `linux/`, `ros2/`) -- it lives
entirely under `playground/` (see `../COLCON_IGNORE` / `../README.md`) and
is not built or discovered by anything else in the repo.

## What it reuses from the SDK / this repo

- `PosixSerialTransport`, `StdClock`, `WooDrive`, `WooDrive::getId()` --
  same construction + reachability check as `../check_id`, `../read_status`.
- `WooDrive::getFault()` / `WooDrive::getMotorStatusAll()` -- same status
  polling and print format as `../read_status/read_status.cpp`.
- `WooDrive::setMotorBrake()` / `setMotorEnable()` /
  `setMotorMotionAllSigned()` / `setMotorMotionAll()` -- the enable/stop
  sequence follows the firmware V1.1.3 recommendation (see "Firmware V1.1.3
  alignment"), not the older `dual_motor_node.cpp` order. No protocol logic is reimplemented;
  every register access goes through `core/`'s existing high-level API.

`setMotorMotionAllSigned(id, accelTime, decelTime, motionMode, subTarget,
mainTarget)` is what makes "relative velocity" possible with one number:
`mainTarget`'s sign IS the direction, unlike the unsigned
`setMotorMotionAll()` which needs a separate `dir` byte.

## Usage

```bash
velocity_control <port> <id> <rpm> [--baud <rate>] [--rate-hz <n>]
                  [--accel-ms <n>] [--decel-ms <n>]
                  [--sub-target <rpm/s>] [--motion-mode <mode>]
                  [--stop-mode brake|coast]
```

| Flag | Default | Meaning |
|---|---|---|
| `<rpm>` | *(required)* | Signed target velocity -- sign is direction |
| `--baud` | `9600` | Must match the controller's actual bps |
| `--rate-hz` | `2.0` | Status feedback print rate |
| `--accel-ms` / `--decel-ms` | `500` / `500` | Ramp time (ms) |
| `--sub-target` | `500.0` | Max acceleration in rpm/s (firmware >= 1.1.1) -- *not* a current limit. See "Firmware V1.1.3 alignment" |
| `--motion-mode` | `116` (`0x74`, Vel Curr Abs) | Absolute velocity target with an acceleration cap. Velocity family only (`0x70`..`0x7D`). |
| `--stop-mode` | `brake` | `brake` = final `brake=0`, `coast` = final `enable=0` |

```bash
cd playground/velocity_control
make

# spin forward at 20 rpm, default 9600 baud
./velocity_control /dev/ttyUSB0 1 20

# spin backward at 20 rpm, this session's hardware bps, faster feedback
./velocity_control /dev/ttyUSB0 1 -20 --baud 1000000 --rate-hz 5
```

## Firmware V1.1.3 alignment

- **Sub-target is max acceleration** for modes `0x74`/`0x75` on firmware
  >= 1.1.1 (unit 0.01 rpm/s; the SDK scales your `rpm/s` value by 100) --
  *not* a current limit (those are separate registers `0x7E`/`0x80`/`0x82`).
  On firmware <= 1.1.0 the field was a legacy value (raw 1 = 0.1 rad/s²); the
  tool reads the firmware version at startup and warns for such drives. The
  old default `5.0` would now be a crawling 5 rpm/s, so the default is `500`.
- **Read-only probe at startup:** firmware version (`0xF7`-`0xF9`) and the
  communication watchdog (`0x08`) are only *read*, never written (writing the
  watchdog triggers a flash save). If a watchdog is on, the status polling
  feeds it; the tool warns if the polling interval is more than 1/3 of the
  watchdog period (raise `--rate-hz`).
- **Start order:** `enable=1`, `brake=1` (release), then the command.
- **Stopping (`--stop-mode`):** `dir=0` -> wait until ~0 rpm (up to
  `--decel-ms` + 1.5 s; a second Ctrl+C skips the wait; skipped after a
  fault) -> **one** final action: `brake` (default) = `setMotorBrake(id, 0)`,
  or `coast` = `setMotorEnable(id, 0)`. Only one is sent because `enable=0`
  and `brake=0` are not additive -- the drive acts on whichever was written
  *last*. With no gravity load either is fine; with a load prefer `brake`.
- `--motion-mode` is limited to the velocity family (`0x70`..`0x7D`):
  `dir=0` means "stop" there but "go to origin" in position modes.

## What happens, step by step

1. Opens the port, confirms the device answers `getId()` -- if not, exits
   immediately and **nothing is commanded** (motor never touched).
2. `setMotorEnable(id, 1)` then `setMotorBrake(id, 1)` -- enable, release
   brake.
3. One `setMotorMotionAllSigned(...)` call with the requested rpm -- the
   controller ramps to it over `--accel-ms` on its own; this tool doesn't
   resend the command every cycle.
4. Polls `getFault()` + `getMotorStatusAll()` at `--rate-hz` and prints one
   line per poll (same columns as `../read_status`, minus `elapsedMs`/
   `pulses` to keep the line shorter) until Ctrl+C.
5. **Any exit path -- Ctrl+C, or a nonzero fault code seen mid-loop --
   always runs the same stop sequence before the process ends:**
   `dir=0` (ramp to 0) -> wait for ~0 rpm -> `brake=0` or `enable=0` per
   `--stop-mode`. Each step's ok/FAILED is printed; if any step
   failed, a warning tells you to verify the motor actually stopped
   (e.g. with `../read_status`) before walking away.

Exit code: `0` on a clean Ctrl+C stop, `1` if the reachability check
failed, the initial enable/motion command failed, or a fault stopped it.

## Safety notes / what this does NOT do

- **No command timeout in this tool.** This is a single blocking CLI
  command, not a long-running service -- there's no second input stream
  that could go stale the way a ROS2 topic can. The motor runs at the
  commanded rpm until you Ctrl+C or a fault fires; this tool does not stop
  on its own after any elapsed time. (The drive's own communication
  watchdog, if enabled, will brake it when communication stops -- this tool
  only reads that setting, never writes it.)
- **No rpm clamp.** `dual_motor_node.cpp` has a `max_rpm` parameter that
  clamps every incoming target; this tool does not -- whatever `<rpm>` you
  type is sent as-is. Pick a small number first.
- **Best-effort stop only.** The stop sequence in step 5 above is not
  retried if a call fails (this tool is single-threaded with no comm
  thread to fall back on, unlike `dual_motor_node.cpp`). Watch the
  `ok`/`FAILED` line it prints.
- Same `getFault()`/`getMotorStatusAll()` timeout-vs-CRC-error caveat as
  `../read_status` applies to the status feedback while running.

## Sample output

```
velocity_control -- port=/dev/ttyUSB0 id=1 baud=1000000 rpm=20.00 accel=500ms decel=500ms max_accel=500.00rpm/s motion_mode=116 rate=5.00Hz stop_mode=brake (Ctrl+C to stop)
id=1: FW 1.1.3, watchdog OFF
    t(s)  fault     position   velocity      iqA      idA     busA     busV    tempC
    0.20      0        12345      18.40    1.230    0.050    1.100    24.50    32.10
    0.40      0        12410      20.02    1.180    0.048    1.080    24.51    32.10
...
^C
Stopping (Ctrl+C).
Stop sequence: dir=0 ok, brake=0 (brake) ok
```
