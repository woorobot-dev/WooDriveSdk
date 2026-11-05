# dual_jog_control

Playground test: interactive keyboard jog control for **two** WooDrive
controllers at once (default IDs 1 and 2 on one bus), using an
**incremental/relative velocity motion mode (117 / 0x75)** instead of the
absolute mode `../velocity_control` and `../jog_control` use.

Controls are a 3x3 grid matching the keys' physical QWERTY layout:

```
  Q fwd-left curve    W forward           E fwd-right curve
  A turn left          S STOP              D turn right
  Z back-left curve   X backward          C back-right curve

  R (outside the grid): software reset both controllers
  F brake both   G release brake (drive) both
  V disable both   B enable both
```

**This drives both motors.** Read `../check_id`, `../read_status`,
`../velocity_control`, and `../jog_control` first if you haven't --
this tool builds on all four.

This is **not** part of the SDK (`core/`, `linux/`, `ros2/`) -- it lives
entirely under `playground/` (see `../COLCON_IGNORE` / `../README.md`) and
is not built or discovered by anything else in the repo.

## The key difference from ../jog_control: relative motion mode

`../jog_control` uses motion mode 116 (absolute target) and accumulates
the running target **in software**, resending the full total every
keypress. This tool uses motion mode **117 (relative/incremental
target)** instead: every keypress sends the exact same raw delta value
every time -- **never a running total** -- and the *controller's own
firmware* adds it to whatever velocity it's already at.

`S` is different from every other key: it doesn't send a delta at all.
The protocol has a dedicated stop direction, **`dir=0` (`DIR_ZERO`)**,
distinct from `dir=1`(CCW)/`dir=2`(CW). `S` sends that directly via the
unsigned `setMotorMotionAll(id, accelTime, decelTime, motionMode,
subTarget, mainTarget, dir)` with `dir=0` explicitly. This is **not** the
same as calling `setMotorMotionAllSigned(id, ..., 0.0f)`: that wrapper's
sign check (`mainTarget >= 0.0f`) treats exactly-0 as the CCW branch, so
it can only ever produce `dir=1, magnitude=0` -- never `dir=0`. See
`sendDirZeroStop()` in the source. The startup/post-reset zero and the
exit/fault stop sequence go through the same `sendDirZeroStop()`, for the
same reason.

## Key -> (id1 delta rpm, id2 delta rpm)

Sign convention: CCW = `+`, CW = `-` (same as `../velocity_control` /
`../jog_control`). `step` defaults to 5; the four corner keys use
`step/2`.

| Key | id1 | id2 | Meaning |
|---|---|---|---|
| `Q` | `+step` (CCW) | `+step/2` (CCW) | forward-left curve |
| `W` | `+step` (CCW) | `+step` (CCW) | forward |
| `E` | `+step/2` (CCW) | `+step` (CCW) | forward-right curve |
| `A` | `+step` (CCW) | `-step` (CW) | turn left in place |
| `S` | `dir=0` | `dir=0` | **STOP** (dedicated direction, not a delta) |
| `D` | `-step` (CW) | `+step` (CCW) | turn right in place |
| `Z` | `-step` (CW) | `-step/2` (CW) | back-left curve |
| `X` | `-step` (CW) | `-step` (CW) | backward |
| `C` | `-step/2` (CW) | `-step` (CW) | back-right curve |

**Verified against hardware:** the table above (left/right axis on
Q/E, A/D, Z/C) is the corrected version -- an earlier draft had id1/id2
swapped on that axis (e.g. `A` produced a real right turn instead of
left) and was fixed after testing on the actual robot. `W`/`X`/`S` were
never affected since both wheels get the same value there.

`R` is **not** part of the delta table above -- it's a different WooDrive
call entirely (`setReset()`, not `setMotorMotionAllSigned()`). Pressing
`R` sends `ResetCommand::SoftwareReset` (`core/WooDriveSdk.h`, address
`0x00`) to **both** id1 and id2, waits for them to reboot, then
re-runs the same enable+zero sequence used at startup (a reset leaves a
controller disabled, so without this, every key after `R` would silently
do nothing).

The reboot wait is no longer a blind 300 ms: the tool polls `getId()` on
both ids every 200 ms (up to 5 s) and only re-enables once **both** answer
again (if one stays silent it prints a warning and does **not** re-enable).
With `--force` there are no replies to poll, so it waits a fixed 3 s.

`F`/`G`/`V`/`B` are also outside the delta table -- plain per-wheel state
toggles sent to **both** ids, fire-and-forget, no ramping involved:

| Key | Call (both ids) | Effect |
|---|---|---|
| `F` | `setMotorBrake(id, 0)` | Brake |
| `G` | `setMotorBrake(id, 1)` | Release brake ("drive") |
| `V` | `setMotorEnable(id, 0)` | Disable |
| `B` | `setMotorEnable(id, 1)` | Enable |

`setMotorBrake`'s polarity is `0 = brake, 1 = drive` -- verified against
hardware (opposite of what the name alone suggests). The startup enable
sequence and `R`'s post-reset re-enable both already used `1`
(drive/released), so they were correct from the start; only `F`/`G`
needed fixing after this was confirmed.

There is **no letter key for quit** -- `S`/`R`/`F`/`G`/`V`/`B` all keep
the session running. Use **Ctrl+C** to stop both and end the program.

## Usage

```bash
dual_jog_control <port> [--id1 <n>] [--id2 <n>] [--baud <rate>]
                  [--step <rpm>] [--max-rpm <rpm>] [--rate-hz <n>]
                  [--accel-ms <n>] [--decel-ms <n>] [--sub-target <rpm/s>]
                  [--motion-mode <mode>] [--stop-mode brake|coast] [--force]
```

| Flag | Default | Meaning |
|---|---|---|
| `--id1` / `--id2` | `1` / `2` | Protocol IDs (must differ) |
| `--baud` | `9600` | Must match the controllers' actual bps |
| `--step` | `5.0` | rpm delta for Q/W/E/A/D/Z/X/C (corners use `step/2`) |
| `--max-rpm` | `100.0` | Safety clamp (see below). `0`/negative disables it |
| `--rate-hz` | `10.0` | Status print / key-check tick rate |
| `--accel-ms` / `--decel-ms` | `1000` / `1000` | Ramp time per delta |
| `--sub-target` | `500.0` | **Max acceleration in rpm/s** (firmware >= 1.1.1, raw unit 0.01 rpm/s) -- *not* a current limit. Only a cap; the ramp is shaped by `--accel-ms`/`--decel-ms`. Must be > 0 (0 is treated as the minimum by the drive) |
| `--motion-mode` | `117` (`0x75`, relative velocity) | Velocity family only (`0x70`..`0x7D`); position modes are refused because `dir=0` means "go to origin" there |
| `--stop-mode` | `brake` | How the run ends, see "Stopping" below |
| `--force` | off | Skip the startup `getId()` reachability check (see below) |

### `--force`

Skips step 1 below (the `getId()` check on both IDs) and goes straight to
enabling and commanding. This is only meaningful because
`setMotorEnable`/`setMotorBrake`/`setMotorMotionAllSigned`/`setReset` are
all fire-and-forget **SET** writes (`sendOnly()` in `core/`) -- they don't
wait for a response at all. `getId()` is the *only* call in this tool
that needs one back, so `--force` is really just "don't require proof
anything is listening before I start sending."

Useful over a link where responses don't come back reliably or quickly
(e.g. testing over a radio/LoRa bridge instead of a direct wired bus) but
you still want SET commands to go out.

**With `--force`, the interactive loop sends no GET requests at all** --
not `getId()` at startup, and not `getFault()`/`getMotorStatusAll()` on
every tick either (skipped entirely, not just ignored-on-failure). There
is no status table in this mode; each key that actually sends a command
prints its own one-line confirmation instead (`sent 'W' -> id1 +5.00  id2
+5.00`), which is the only feedback you get that a keypress registered.
Two knock-on effects worth knowing:
- The `--max-rpm` clamp can no longer see real measured speed (nothing is
  ever polled), so it can only check each raw delta against the limit on
  its own -- it cannot catch an accumulated speed that drifted past the
  limit over many presses.
- Fault-triggers-both-stop can't work with no feedback loop -- `R` or
  Ctrl+C are the only ways to intervene while `--force` is running.

The `ok`/`FAILED` the stop sequence (and `R`'s re-enable) print likewise
only mean the local `write()` succeeded -- **not** that a controller
received or acted on it.

```bash
cd playground/dual_jog_control
make
./dual_jog_control /dev/ttyUSB0 --baud 1000000
```

## Firmware V1.1.3 alignment

- **Sub-target is max acceleration** for modes `0x74`/`0x75` on firmware
  >= 1.1.1 (unit 0.01 rpm/s; the SDK scales your `rpm/s` value by 100).
  Current limits live in separate registers (`0x7E`/`0x80`/`0x82`). On
  firmware <= 1.1.0 the same field was a legacy value (raw 1 = 0.1 rad/s²):
  the tool reads the firmware version at startup and prints a warning for
  such drives. The old default `5.0` therefore meant "5 A"-ish on old
  firmware but would be a crawling 5 rpm/s now, so the default is `500`.
- **Read-only probe at startup** (not with `--force`): firmware version
  (`0xF7`-`0xF9`) and the communication watchdog (`0x08`). **Nothing is
  ever written** -- writing the watchdog triggers a flash save.
- **Watchdog:** if a drive's watchdog is on, any valid frame for its id
  (the per-tick status GET) feeds it. The tool warns if the polling
  interval is more than 1/3 of the watchdog period (raise `--rate-hz`).
  If it trips anyway the drive sets `brake=0` itself and forgets the
  relative-velocity baseline; to resume press `G` (`brake=1`) then a
  movement key. With `--force` nothing is polled, so an enabled watchdog
  will brake the motors whenever no key is pressed for that long.
- **Start order:** `enable=1`, `brake=1` (release), then `dir=0`.

## Stopping (`--stop-mode`)

Order on exit (Ctrl+C or fault): `dir=0` on both -> wait until both read
about 0 rpm (up to `--decel-ms` + 1.5 s; second Ctrl+C skips the wait; skipped
after a fault; with `--force` it just waits the decel time) -> **one** final
action:

| `--stop-mode` | Final action | Result |
|---|---|---|
| `brake` (default) | `setMotorBrake(id, 0)` | motors braked, torque stays on |
| `coast` | `setMotorEnable(id, 0)` | torque off, motors free-wheel |

Only one is sent on purpose: `enable=0` and `brake=0` are not additive --
the drive acts on whichever was written **last**, so sending both just makes
the first one meaningless. With no gravity load either is fine; with a
load prefer `brake`.

## What happens, step by step

1. Opens the port, confirms **both** `--id1` and `--id2` answer `getId()`
   -- names whichever one failed and exits immediately (nothing
   commanded) if either doesn't, same pattern as
   `ros2/projects/amr_2wheel_robot/src/dual_motor_node.cpp`. Skipped
   entirely if `--force` is given.
2. Enables id1 (`setMotorEnable` then `setMotorBrake(id, 1)`), then id2. If id2's
   enable fails after id1 already succeeded, id1 is stopped before
   exiting -- never left enabled with nothing controlling it.
3. Sends one `dir=0` stop (`sendDirZeroStop()`) to each wheel (both start
   enabled but stationary).
4. Raw-mode keyboard loop at `--rate-hz`: one key per tick.
   - `Q/W/E/A/D/Z/X/C` -> looked up in the table above, sent as two
     `setMotorMotionAllSigned()` calls (id1, id2) -- unless the safety
     clamp blocks it (see below).
   - `S` -> `sendDirZeroStop()` to both (`dir=0` direct, not a delta).
   - `R` -> `setReset()` to both, ~300ms wait, then re-enable+re-zero
     both (see above).
   - `F`/`G`/`V`/`B` -> `setMotorBrake`/`setMotorEnable` to both, per
     the table above.
   - Every tick regardless of key (unless `--force`, see above): polls
     `getFault()`+`getMotorStatusAll()` for both wheels and prints one row.
5. **Any exit path -- Ctrl+C, a nonzero fault on either wheel, or raw
   mode failing to set up -- always runs the same stop sequence for
   BOTH wheels:** zero (`dir=0` direct, via `sendDirZeroStop()` above)
   -> wait for ~0 rpm -> `brake=0` or `enable=0` per `--stop-mode`.
   Fault on *either* wheel stops *both* -- same safety principle as
   `dual_motor_node.cpp`.

Exit code: `0` on a clean Ctrl+C stop, `1` on a reachability/enable/
motion-command failure, a fault, or a raw-mode setup failure.

## Safety notes

- **`--max-rpm` clamp is ON by default (100)**, checked per-wheel before
  sending. Because this tool never tracks its own "current target" (the
  controller accumulates deltas, not this program), the clamp check uses
  the **most recently polled velocity** (up to one tick stale, ~1/rate-hz
  seconds) as a stand-in for "current speed." If either wheel's predicted
  result would exceed the limit, **neither** wheel's delta is sent for
  that keypress (both-or-nothing, so the two wheels never drift out of
  the intended ratio because one got silently dropped) and a message is
  printed. `S` (stop) always goes through regardless of the clamp.
- **No command timeout in this tool.** The controller keeps whatever
  velocity your last keys accumulated until you press more keys, `S`, or
  Ctrl+C -- unless the drive's own communication watchdog is enabled (see
  above), in which case it brakes by itself when communication stops.
- Terminal raw mode is restored on every normal exit path. If the process
  is killed uncommonly hard (`kill -9`), run `stty sane` if your shell
  looks broken afterward.
- Same `getFault()`/`getMotorStatusAll()` timeout-vs-CRC-error caveat as
  `../read_status` applies to the status feedback while running.

## Sample output

```
dual_jog_control -- port=/dev/ttyUSB0 id1=1 id2=2 baud=1000000 step=5.00 max_rpm=100.000000 accel=1000ms decel=1000ms max_accel=500.00rpm/s motion_mode=117 rate=10.00Hz stop_mode=brake
id1=1: FW 1.1.3, watchdog OFF
id2=2: FW 1.1.3, watchdog OFF
Controls (id1=1 / id2=2 delta rpm per press) -- 3x3 grid:
  Q +5.0/+2.5 (fwd-left)   W +5.0/+5.0 (forward)   E +2.5/+5.0 (fwd-right)
  A +5.0/-5.0 (turn left)  S  0 / 0 (STOP)           D -5.0/+5.0 (turn right)
  Z -5.0/-2.5 (back-left)  X -5.0/-5.0 (backward)  C -2.5/-5.0 (back-right)
  R software reset both ids, then re-enable+re-zero both (outside the grid)
  F brake both   G release brake (drive) both   V disable both   B enable both
  Ctrl+C to stop both and quit (S is STOP, R is reset -- neither one quits)
    t(s)      f1       vel1     iq1A    busV1      f2       vel2     iq2A    busV2
    0.10       0        0.02    0.010    24.50       0        0.02    0.010    24.50
    1.20       0        4.90    0.220    24.50       0        4.92    0.220    24.50
    2.40       0        9.85    0.410    24.51       0        9.88    0.410    24.51
...
^C
Stopping (Ctrl+C).
Stop sequence -- id1: zero=ok brake=0 (brake)=ok | id2: zero=ok brake=0 (brake)=ok
```
