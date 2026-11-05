# jog_control

Playground test: interactive keyboard jog control with live status
feedback. **W** adds `+step` rpm to the target, **S** subtracts `step`
rpm, **SPACE** zeroes the target immediately (stays running), **Q** (or
Ctrl+C) stops and quits.

**This drives the motor**, same as `../velocity_control`. Read
`../check_id/README.md` and `../read_status/README.md` first if you
haven't -- this tool builds directly on both of them plus
`../velocity_control`.

This is **not** part of the SDK (`core/`, `linux/`, `ros2/`) -- it lives
entirely under `playground/` (see `../COLCON_IGNORE` / `../README.md`) and
is not built or discovered by anything else in the repo.

## What it reuses

- `PosixSerialTransport`, `StdClock`, `WooDrive`, `getId()` reachability
  check, `getFault()`/`getMotorStatusAll()` polling, the
  enable/motion/stop sequence -- all copied from
  `../velocity_control/velocity_control.cpp` (which itself copies
  `ros2/projects/amr_2wheel_robot/src/dual_motor_node.cpp`'s
  `onEnable()`/`finalStop()`). No protocol logic reimplemented.
- `WooDrive::setMotorMotionAllSigned()` -- same signed-rpm call as
  `../velocity_control`, just fired on every W/S/SPACE press instead of
  once at startup.

The only genuinely new piece here is **raw single-keypress terminal
input** (`<termios.h>` + `select()`), which isn't a WooDrive/SDK concern
at all -- it's how the tool reads W/S without you having to press Enter.

## Usage

```bash
jog_control <port> <id> [--baud <rate>] [--step <rpm>] [--max-rpm <rpm>]
            [--rate-hz <n>] [--accel-ms <n>] [--decel-ms <n>]
            [--sub-target <rpm/s>] [--motion-mode <mode>] [--stop-mode brake|coast]
```

| Flag | Default | Meaning |
|---|---|---|
| `--baud` | `9600` | Must match the controller's actual bps |
| `--step` | `5.0` | rpm added/subtracted per W/S press |
| `--max-rpm` | `200.0` | Target is clamped to +/-this. `0` (or negative) disables the clamp -- repeated W presses can then push the target arbitrarily high, so leave this on unless you have a specific reason not to |
| `--rate-hz` | `10.0` | Status print / key-check tick rate (faster than `../read_status`'s 2Hz default since this is interactive) |
| `--accel-ms` / `--decel-ms` | `500` / `500` | Ramp time per step change |
| `--sub-target` | `500.0` | Max acceleration in rpm/s (firmware >= 1.1.1) -- *not* a current limit. See "Firmware V1.1.3 alignment" |
| `--motion-mode` | `116` (`0x74`, Vel Curr Abs) | Velocity family only (`0x70`..`0x7D`) |
| `--stop-mode` | `brake` | `brake` = final `brake=0`, `coast` = final `enable=0` |

```bash
cd playground/jog_control
make
./jog_control /dev/ttyUSB0 1 --baud 1000000
```

## Controls (while running)

```
W      target += step
S      target -= step
SPACE  target = 0   (sends dir=0, immediate, keeps running)
Q      stop and quit (same as Ctrl+C)
```

Each press sends exactly one `setMotorMotionAllSigned()` call with the
new target -- the controller ramps to it over `--accel-ms`/`--decel-ms`
on its own, same as `../velocity_control`.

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

1. Opens the port, confirms the device answers `getId()` -- exits
   immediately (nothing commanded) if not.
2. `setMotorEnable(id, 1)` then `setMotorBrake(id, 1)` -- enable, release brake.
3. Sends an initial `dir=0` stop -- motor starts enabled but stationary;
   you build the target up yourself with W/S.
4. Puts the terminal in raw mode (no line buffering, no echo) and loops at
   `--rate-hz`: read one key if pressed, update+send target if it was
   W/S/SPACE, poll `getFault()`+`getMotorStatusAll()`, print one status
   row. `select()` with a timeout does double duty as both "wait for a
   key" and the loop's sleep -- no busy-wait.
5. **Any exit path -- Q, Ctrl+C, a nonzero fault code, or even failing to
   set up raw mode at all -- always restores the terminal and runs the
   same stop sequence as `../velocity_control`:**
   `dir=0` -> wait for ~0 rpm -> `brake=0` or `enable=0` per `--stop-mode`.

Exit code: `0` on a clean Q/Ctrl+C stop, `1` on a reachability/enable/
motion-command failure, a fault, or if raw mode couldn't be set up.

## Safety notes

- **`--max-rpm` clamp is ON by default (200)**, unlike `../velocity_control`
  which has no clamp at all -- jog control lets you rack the target up
  arbitrarily by holding W, so a default ceiling matters more here.
- **No command timeout in this tool.** Unlike `amr_2wheel_robot`'s ROS2
  node, there's no "stale command -> auto zero" behavior -- the target stays
  wherever you last set it (via W/S/SPACE) until you change it or quit,
  unless the drive's own communication watchdog is enabled (it then brakes
  by itself when communication stops).
- Terminal is restored on every normal exit path (`RawModeGuard`'s
  destructor). If the process is killed uncommonly hard (e.g. `kill -9`)
  the terminal can be left in raw/no-echo mode -- run `stty sane` (or
  `reset`) if your shell looks broken afterward.
- Same `getFault()`/`getMotorStatusAll()` timeout-vs-CRC-error caveat as
  `../read_status` applies to the status feedback while running.

## Sample output

```
jog_control -- port=/dev/ttyUSB0 id=1 baud=1000000 step=5.00 max_rpm=100.000000 accel=500ms decel=500ms max_accel=500.00rpm/s motion_mode=116 rate=10.00Hz stop_mode=brake
id=1: FW 1.1.3, watchdog OFF
Controls: W=+5.0  S=-5.0  SPACE=zero  Q/Ctrl+C=stop & quit
    t(s)   target  fault     position   velocity      iqA      idA     busA     busV    tempC
    0.10     0.00      0        12345       0.02    0.010    0.005    0.100    24.50    32.10
    1.30     5.00      0        12360       4.90    0.220    0.030    0.310    24.50    32.10
    2.50    10.00      0        12395       9.80    0.410    0.040    0.520    24.51    32.11
...
^C
Stopping (Q/Ctrl+C).
Stop sequence: dir=0 ok, brake=0 (brake) ok
```
