# Mocap Height Hold Validation

`mocap_height_hold_validation.py` is a separate copy of the manual flight
controller from commit `4b712ff`. It keeps the manual takeoff and 3 ft helper,
changes the log name and screen labels, and disables the figure-8 launch key.
It now uses the props-off orientation calibration from
`orientation_20261009T143148Z` to convert VRPN orientation into the Crazyflie's
body yaw frame. The same conversion is applied to the manual and autonomous
figure-8 scripts.

## Position-frame correction (2026-10-21)

The previous position map was wrong: it treated raw mocap `+Z` as height. In
the no-flight hand-movement check, the operator moved the drone 22 cm toward
cage front without lifting it. That movement appeared on raw `+Z`, while raw
`Y` barely changed. The active map is now:

```text
local +X (front) = raw +Z
local +Y (left)  = raw +X
local +Z (up)    = raw +Y  # physically confirmed by the 2026-10-21 up move
```

The 2026-10-21 12:23 no-flight run confirmed left/right, front/back, and up:
the physical lift was `+0.201 m` local Z and `+0.201 m` raw Y. The captured
origin was the floor. The run stopped only because the old validator asked for
a move below that floor origin; that was an impossible test instruction. The
upward axis is established, and downward is the opposite sign on that same
axis. The October 21 powered position-hold log's apparent 2.17 m climb was
2.168 m of forward travel; its reframed height changed by only 0.069 m.

The 2026-10-09 position-hold run exposed an XY roll-sign error: while the craft
drifted along local +Y, the controller commanded saturated negative roll,
which accelerated it farther along +Y. The validation and active figure-8
scripts now use the previously flight-validated `ROLL_SIGN=-1` and
`PITCH_SIGN=+1` mapping. This correction still needs a fresh low position-hold
flight check.

### Height-stage run, 2026-10-21 12:32

`flight_runs/height_hold_20261021T163238Z` did not record an active 3 ft hold:
the CSV contains no `T` key event and `prefigure8_height_hold_active` stayed
off. It records repeated `KEY_UP` events, which raised the manual thrust target
to `39,700`; the operator did not press the height-hold key. Horizontal drift
peaked at `1.737 m` (local X reached `-1.734 m`), and the XY safety guard began
descent after target error exceeded `0.55 m`. Height peaked at `1.025 m` during
the descent response.

The trace also exposed a stale orientation-frame composition. The Oct 9
orientation fit's world quaternion was retained after the position map changed.
With that combination, a level start pose transformed to about `+86 deg` pitch,
and the calculated yaw jumped by up to `174 deg` between mocap samples while
Crazyflie yaw telemetry remained within about `+/-14 deg`. The world quaternion
is now compensated for the corrected position map in the height, manual, and
autonomous scripts. This preserves the Oct 9 body fit while removing the extra
world-frame rotation that corrupted yaw and therefore the X/Y body-frame
correction.

For the next height-stage run, use `R` once for the `34,000` ready-thrust
target, then `T` once after liftoff. Confirm the display says `Z hold: on` and
`3ft ready: YES`. With the hold active, Up/Down adjust the height target by
`3 cm`; before the hold is active, they change thrust. Do not hold Up to climb.

Run Stage 1 from the repository root:

```bash
./run_mocap_height_hold_validation.sh
```

The launcher defaults to `position` stage. Select the 3 ft height hold directly
with `MOCAP_VALIDATION_STAGE=height`; its figure-8 key is disabled. Stage 1
remains available for a separate low position-hold checkout.

Each invocation creates a separate `flight_runs/height_hold_<UTC timestamp>/`
bundle. It saves the exact controller source, terminal session, OS/kernel and
clock information, Python package versions, Git revision/status, network
interfaces/routes, and USB device list. The CSV and generated plot go inside
that run's `flight_logs/` directory. Run bundles stay local and are ignored by
Git.

Stage 1 locks X/Y hold to the takeoff position while the operator controls
thrust. `R`, `T`, `F`, and `H` are disabled so the X/Y target stays at the
startup origin. `Up` adds 100 raw thrust, `Down`
subtracts 300, and `PgUp` adds 500; `PgDn` starts a slow descent. The manual
thrust command is capped at 36,000 raw, but that value is not a height setting
and can cause a climb. Stage 1 has a 1.00 m height trigger. It starts a
software descent; it is not a hard altitude cutoff.

Stage 1 uses stronger X/Y gains (`Kp=18`, `Kd=9`, large-error scale `2.0`) than
Stage 2 (`Kp=14`, `Kd=7`, large-error scale `1.7`). The 12-degree attitude cap
is unchanged.

Stage 1 disables descent triggers based on X/Y drift, X/Y target error, and cage
coordinates. The controller continues to use fresh mocap to hold the startup
X/Y point, with the normal attitude-command limits. If mocap goes stale, it
cannot hold position and the stale-mocap descent remains active. Run only in a
clear, contained flight area because the XY boundary triggers are off.
`Q` returns to the startup X/Y point and lands when centered and slow; `Esc`
requests a safety descent; `PgDn` starts a manual slow descent.

Recent runs found two safety-descent failures: the correction was first reset
repeatedly, then after that fix the baseline thrust stayed high enough to hover
above the floor. The script now initializes safety descent once and ramps its
baseline thrust down. This revised descent has not been flight validated. Keep
the test low and inside the clear flight area. `Space` cuts motor thrust
immediately, so use it only if the aircraft becomes unsafe; the aircraft will
fall.

Advance only after a Stage 1 log shows at least 10 seconds of fresh mocap, no
safety event, height below 1.00 m, horizontal error below 0.15 m, and vertical
speed below 0.10 m/s.

After reviewing a clean Stage 1 log, Stage 2 tests the 0.9144 m (3 ft) hold:

```bash
MOCAP_VALIDATION_STAGE=height ./run_mocap_height_hold_validation.sh
```

In Stage 2, press `T` explicitly and confirm the display says `Z hold: on` and
`3ft ready: YES` continuously for at least 10 seconds, with fresh mocap and no
safety event. Its height ceiling is 1.00 m and its climb/stale-mocap trigger is
lowered. `F` remains disabled. We will consider a figure-8 only after reviewing
the Stage 2 data. `Q` returns to the startup X/Y point and lands when centered
and slow; if mocap is stale, it requests safety descent instead of attempting a
blind return. `Esc` requests a safety descent. `PgDn` starts a manual slow descent. `Space`
cuts motor thrust immediately and is only for an emergency.

The CSV is written under the run bundle's `flight_logs/` directory. Review height,
vertical speed, raw thrust, battery voltage, mocap freshness, and safety events
before changing the autonomous takeoff handoff. This script has not yet been
validated in flight.

The logger also requests separate 100 ms Crazyflie log blocks for estimator
position and velocity, estimator and stabilizer attitude, gyro and
accelerometer, battery and power state, and commanded motor outputs. Each CSV
row includes the latest values plus device timestamps, packet counts, and age for each block;
unsupported or unavailable optional blocks are recorded as warnings. Fresh
estimator position and battery telemetry are required before arming. The
`motor.m1` through `motor.m4` fields are commanded outputs, not measured motor
RPM or thrust.
