# One-Button Autonomous Figure-8

This guide records the current autonomous-flight baseline for
[`mocap_one_button_autonomous_figure8.py`](mocap_one_button_autonomous_figure8.py).
It is a separate mission wrapper around the proven low-level controller in
`mocap_manual_thrust_assisted_figure8.py`; it is not a high-level-commander
flight path.

## Position-frame correction (2026-10-21)

The earlier active map treated raw mocap `+Z` as height. The operator moved the
drone 22 cm toward cage front without lifting it; the movement appeared on raw
`+Z` while raw `Y` barely changed. Current code maps local `+X` (front) from
raw `+Z`, local `+Y` (left) from raw `+X`, and local `+Z` (up) from raw `+Y`.
The 2026-10-21 props-off lift measured `+0.201 m` local Z and `+0.201 m` raw
Y, confirming physical up = raw `+Y`. The physical down direction is raw
`-Y`; the floor origin means no validation step should ask for motion below it.

The October 21 position-hold trace was not a real 2.17 m climb: after
reframing, it shows 2.168 m forward travel and 0.069 m total vertical change.
The October 21 height-stage run then exposed a stale world-frame quaternion:
the level drone transformed to about 86 degrees pitch and calculated yaw jumped
while Crazyflie yaw remained steady. The corrected world quaternion is now in
the height, manual, and autonomous scripts. Reconfirm the 3 ft hold and X/Y
position response before starting this figure-8 mission.

## Controls

- `F`: take off, climb to the 3 ft target, fly one figure-8, return to the
  locked origin, and land.
- `G`: take off and fly continuous figure-8s; press `G` again to return to the
  locked origin and land.
- `Q` / Esc: request the rapid controlled safety return to the locked origin,
  then descend. This operator-only profile uses more bounded return authority
  and a faster descent, but still requires fresh mocap and a confirmed ground
  contact before stopping the motors.
- `X`: cancel the mission and begin a controlled safety descent at the current
  position. With stale mocap, this uses the existing local blind-descent profile
  rather than attempting a blind lateral return.
- Space: deliberate immediate motor cut for an emergency only.

The script still requires the connection and arming confirmations at zero
thrust. It does not arm itself at process startup.

## Confirmed Baseline

The successful expanded-route baseline is
`flight_logs/autonomous-figure8-20260805-092340.csv`. The matching 3D image is
`flight_logs/autonomous-figure8-20260805-092340-3d-path.png`; logs and images
are local artifacts and are intentionally not committed.

That `F` mission completed normally with `return_home_landing_complete`:

| Metric | Figure-8 result |
| --- | ---: |
| Planned size | `8.40 m x 5.40 m` |
| Planning reserve | `0.30 m` inside the measured corridor |
| Mocap stale samples | `0` |
| Safety-descent samples | `0` |
| Path-clock scale, p50 / p95 | `0.94x / 1.25x` |
| Horizontal speed, p50 / p95 / peak | `1.33 / 2.10 / 2.43 m/s` |
| Target error, p50 / p95 / peak | `0.33 / 0.43 / 0.50 m` |
| Height above start, p05 / p50 / p95 | `0.86 / 0.98 / 1.09 m` |
| Roll or pitch at the `16 deg` cap | `0%` |

The route is deliberately bounded by the measured start-relative corridor:
`+X 5.0 m`, `-X 4.5 m`, `+Y 3.0 m`, and `-Y 3.5 m`. The `8.40 m x 5.40 m`
shape is the largest documented fresh-mocap route, with the `0.30 m` reserve
applied to the tighter back and left sides. It must not be enlarged toward the
theoretical diagonal corners: the direct coverage survey found those corners
narrower than the independent axis measurements.

The mission retains the figure-8 Z PID and bank-angle thrust compensation. The
landing configuration that produced the precise return and touchdown above is
part of this baseline and should not be retuned while evaluating path speed.

## Coverage-Informed Revalidation

The confirmed baseline remains `FIGURE8_NOMINAL_SPEED_SCALE = 1.25`. Both the
`1.375` test in `flight_logs/autonomous-figure8-20260805-092916.csv` and the
`1.32` test in `flight_logs/autonomous-figure8-20260805-094312.csv` reached a
prolonged stale-mocap interval near `x=-3.75 m`, `y=-1.84 m` in the back-right
part of the figure-8. The latter already slowed its path clock near the
planning reserve, so speed governing alone cannot make that optical blind zone
reliable.

The active, unverified revalidation route is `7.05 m x 5.40 m`, with an
asymmetric X extent of `+3.90 m` forward and `-3.15 m` backward. The direct
back-right survey last stayed fresh at `x=-3.687 m`. The clean
`20260813-100326` loop reached only `x=-2.925 m` at its back apex with fresh
mocap and no safety event, so the earlier `0.45 m` historical tracking
allowance was unnecessarily conservative for this stable fixed-time path. The
expanded route keeps a `0.23 m` tracking allowance and `0.307 m` of remaining
direct-survey recovery clearance, still above the documented `0.30 m` minimum.

The forward extent is also coverage-informed. The clean
`20260806-162602` trace and the following two stale runs showed a consistent
`0.20..0.24 m` outward offset in the lower positive-X turn. The stale runs last
reported fresh poses at `(4.36, -0.94) m` and `(4.30, -1.15) m` before losing
mocap. Reducing the target forward extent by `0.30 m` predicts an actual path
inside that repeatable envelope. This uses previous mocap traces only as a
closed-loop route-planning reference; the controller never replays old roll or
pitch commands while current mocap is stale. Its target uses a smooth
squared-sine bias rather than switching amplitudes at the center, so it begins
and ends at the origin while retaining a continuous velocity through both
shared-center crossings.

The hard corridor, raw-error governor, Z controller, `16 deg` combined tilt
limit, and stale-descent trigger are unchanged. The fresh 3 mm / low-vertical-
speed touchdown confirmation now applies after both normal and completed safety
returns, so a safety landing stops motors at confirmed contact instead of
continuing the fallback raw-thrust ramp. The forward/backward extents are logged
as `figure8_forward_extent_m` and `figure8_backward_extent_m`; clearance and
governor values remain logged as `figure8_planning_clearance_m` and
`figure8_planning_speed_limit_scale`. Do not promote this new geometry to the
baseline until its CSV confirms fresh mocap, stable height, a complete figure
shape, return, and landing outcomes.

## Autonomous 3 ft Climb Guard

`flight_logs/autonomous-figure8-20260805-100142.csv` did not reach the
figure-8. During `takeoff-climb`, the differentiated mocap vertical velocity
reported one `0.742 m/s` sample at `0.258 m` height, immediately after
successive `~0.20 m/s` samples. The inherited `0.60 m/s` climb-rate guard
therefore correctly invoked the safety-return/descent path, even though the
rate was not sustained.

The ceiling remains `0.60 m/s` for every flight phase. Only the automatic
3 ft climb now requires `0.12 s` of continuous excess before it invokes that
same safety path. A real climb-rate fault still descends; a single differentiated
mocap outlier no longer ends the mission before it reaches the proven height
hold. The CSV records `climb_rate_limit_m_s` and
`climb_rate_violation_for_s` for verification.

The `20260805-115414` attempt never reached the 3 ft controller. It held all
the former 10 cm low-hover, vertical-speed, horizontal-speed, and X/Y-error
requirements for `0.578 s`, just short of the former `0.60 s` confirmation,
then repeatedly reset as ready thrust settled near the threshold. The
confirmation is `0.50 s`, and the height handoff is now `8 cm`. This is still
twice the fully blended X/Y-assist height and remains subject to the same
fresh-mocap, vertical-speed, horizontal-speed, and X/Y-error gates. It starts
the unchanged manual 3 ft PID sooner rather than increasing takeoff thrust.

## Short Dropout And Height Recovery

`flight_logs/autonomous-figure8-20260805-100747.csv` completed normally with
no safety event, including a `0.31 s` figure-8 stale interval. The stale
location is inside the documented brief-coverage region and is already within
the `3.50 s` figure-8 resume window. During the bounded `1.20 s` coast, a
newly fresh pose can phase-relock to only the next `1.50 m` of the same curve,
but only when it is already within `0.55 m` of that continuation. It then
restores the ordinary `0.30 m` progress lead. A farther or longer recovery
continues the manual-style timeline and retains the existing target-error,
stale-timeout, and safety-descent protections.

During that short coast, the autonomous wrapper now holds the vertical support
from the last fresh setpoint, adjusted for the coast's bounded level attitude.
It never commands more than the preceding fresh thrust and only applies while
the existing `1.20 s` coast is active. This removes the prior immediate drop
to the `34000` raw base thrust without making a blind lateral command more
aggressive. The CSV records the applied
`mocap_stale_figure8_coast_thrust_raw` value.

### Short-Recovery Speed Handoff (Pending Flight Validation)

The `20260810-102448` completion contained a `0.29 s` stale interval on the
physical-left transit. The forward-path re-lock succeeded, but the fast arc
scheduler restarted at `0 m/s`; that made the `4.6-8.5 s` path section take
`5.23 s`, versus `4.40-4.45 s` in the two preceding clean runs. This is a
recovery restart cost, not evidence that the mapped physical-left corridor can
support a longer blind lateral flight.

For only a short stale interval (`<= 0.40 s`) that passes the existing
forward-path re-lock and a tighter `<= 0.10 m` recovery residual, the scheduler
now starts at up to `70%` of its last fresh speed, capped at `1.00 m/s`. The
rejoined target initially sits `0.10 m` inside the ordinary permitted lead, so
the handoff has room to accelerate without a target jump. It changes no stale
attitude command, dropout duration, corridor margin, raw-error safety guard,
or return/descent policy. Longer, remote, or low-speed re-locks still restart
at zero exactly as before. The CSV records the eligibility, activation, and
seed speed for the next flight validation.

### Surveyed Turn Continuation (Pending Flight Validation)

The historical stale entries that repeat near path phase `15.2 s` are not
straight-line gaps: they begin in the lower positive-X turn at relative
positions `x=+4.00..+4.50 m`, `y=-1.50..-0.75 m`. The `20260810` clean runs
reach that area with a settled height near `0.97 m`, about `0.9..1.2 m/s`
horizontal speed, and roughly `0.33 m` target error. A generic `2 deg` blind
coast cannot maintain that curved continuation, but extending the stale period
or allowing unrestricted blind attitude would be unsafe.

The fast experiment therefore adds a one-shot continuation that activates
only when the last fresh figure-8 sample is inside that measured phase,
position, height, speed, target-error, and path-projection envelope. It keeps
a clipped version of the immediately preceding turn command for at most
`0.25 s` after stale detection, capped at `7 deg` roll or pitch and the
existing `20 deg/s` yaw-rate limit. It then reverts to the unchanged `2 deg`,
`1.20 s` generic coast. The `3.50 s` figure-8 recovery deadline, phase-relock
validation, stale safety descent, corridor guard, and landing behavior are
unchanged. This first experiment does not raise the coverage-approach speed;
it must first show a clean, bounded re-lock in the new CSV fields
`mocap_stale_surveyed_turn_entry_eligible` and
`mocap_stale_surveyed_turn_continuation_active`.

### Faster Coverage Entry (Pending Flight Validation)

`flight_logs/autonomous-figure8-20260810-101445.csv` completed with no stale
or safety-descent samples. Over the mapped approach (`13.25-15.75` path s),
peak combined command tilt was `13.19 deg`, minimum planning clearance was
`0.571 m`, height remained `0.957..1.077 m`, and target error peaked at
`0.362 m`. The static arc profile predicts that raising the local coverage cap
from `1.30x` to `1.45x` increases the usable target cap from `2.31` to
`2.58 m/s` at the open `13.25 s` entry, while curvature continues to cap the
tightest part of the turn around `1.01 m/s`. A `1.50x` setting would add no
further useful speed there.

The fast branch therefore uses `1.45x` only for this existing mapped approach.
It does not change the route, target-error governor, corridor and planning
limits, stale timing, surveyed-turn continuation, safety return, height
control, or landing. Confirm the new CSV still shows bounded error, height,
and re-lock before raising any coverage-turn limit again.

### Post-Coverage Recovery Boost (Pending Flight Validation)

The first fresh segment after the mapped coverage turn, path time
`16.05-16.50 s`, is the remaining bounded acceleration candidate. In
`20260810-101930`, `13/19` samples in that interval met the existing
high-authority gates: fresh mocap, at least `1.12 m` planning clearance,
`0.83 m` or more height, at most `0.30 m` target error, and at most `0.067 m`
path-projection error. It therefore adds this interval to the existing
high-authority window list at the ordinary `1.30x` multiplier with its
unchanged `0.20 s` fade, acceleration, braking, and `20 deg` combined-tilt
limit. The more aggressive open-center `1.45x` multiplier does not apply here.

The window begins after the coverage-approach blend has fully ended. It remains
fresh-mocap-only and instantly closes on any error, clearance, height, stale,
descent, or terminal-approach gate failure; no stale or safety setting changes.

The same run also lost height later in the `x-/y-` lobe while the figure-8 Z
correction was saturated at `+2200` raw for `0.84 s`; minimum height was
`0.630 m` for a `0.96 m` target. The Z PID gains and tilt compensation are
unchanged, but its bounded correction limit is now `+2800` raw so it can arrest
that measured descent. Review the height distribution, correction saturation,
and touchdown outcome before changing the path speed.

The follow-up run still reached a low point in the same back-side transit, but
the upward correction did not saturate (`+2302` raw maximum). Its cause was
the opposite side of the controller: a brief high point caused `-908` raw of
thrust removal, then vertical momentum carried the vehicle below target. The
figure-8 Z controller is now asymmetric: it retains `+2800` raw for recovery
but limits thrust removal to `-600` raw. Takeoff, return, safety-descent, and
their symmetric Z limits are unchanged.

`flight_logs/autonomous-figure8-20260806-155603.csv` then completed normally
with no stale-mocap samples, but exposed the other failure mode of that gentle
negative cap. In the top-back region (`x < -2.2 m`, `y > 0`), height reached
`1.478 m`; in the bottom-back region (`x < -2.2 m`, `y < 0`), it reached
`1.848 m`, versus the roughly `0.914 m` target. The Z correction was pinned at
exactly `-600` raw throughout the top-back region and for nearly all of the
bottom-back region, so it had no remaining authority to arrest the sustained
climb.

The figure-8 controller now keeps the established `-600` raw limit until the
craft is more than `0.08 m` above target, then smoothly expands its permitted
downward correction to `-1200` raw by `0.30 m` above target. This applies only
to `height_assist_mode == "figure8"`; takeoff, return, landing, stale coast,
and controlled safety descent retain their existing limits. The CSV records
`figure8_altitude_descent_correction_limit_raw` so the next flight can verify
that the cap increased only during a material height excess and that the
stronger correction does not produce a later low-side rebound. Keep the path
clock unchanged for that validation flight.

The apparent physical-left snag in the same trace was not a stale-mocap pause:
at `0.024 m` target error, the autonomous cage-speed governor slowed the clock
to `0.35x` solely because observed clearance reached the `0.30 m` planning
reserve. It now uses the exact working assisted-figure-8 governor: normal
speed through `0.30 m`, then smooth reduction toward `0.75x` at `0.10 m`.
The hard corridor guard, its grace interval, and the figure-8 stale-resume
window are unchanged.

The clean `F` run in `flight_logs/autonomous-figure8-20260805-113112.csv`
reached only `0.432 m` peak target error and had no stale or safety rows, but
the raw-error governor began slowing at `0.25 m` for roughly two thirds of the
path. The next timing candidate therefore starts that governor at `0.30 m`.
Its `0.65 m` full-slowdown point, `0.85 m` independent safety threshold,
geometry, maximum path clock, altitude controller, and corridor rules are
unchanged. This is intended to remove avoidable path-clock delay rather than
raise the peak commanded speed.

`flight_logs/autonomous-figure8-20260805-114052.csv` then completed normally
with a `0.31 s` documented dropout, no safety descent, and a shorter figure-8
segment (`26.38 s` versus `26.88 s` in the preceding clean run). Its peak
target error was `0.468 m`, and the Z recovery peak was `+2406` raw, below the
`+2800` raw bound. The next isolated timing step is a `4%` nominal path-clock
increase from `1.25x` to `1.30x`; the geometry, the `0.30 m` governor onset,
full slowdown point, altitude limits, combined-tilt cap, corridor, and safety
guards are unchanged. The run reached `15.3 deg` pitch, close to the `16 deg`
figure-8 cap, so larger speed changes should wait for the next log.

That same run's repeated back-to-center low point was a Z-response timing
issue, not the short optical dropout: the descent began at path time `20 s`
while the craft was still `0.066 m` above its `0.903 m` target, then reached
`0.640 m` at path time `22.5 s`. The figure-8 controller adds a bounded
downward-velocity preview to its proportional error only: `0.25 s`, capped at
`0.05 m`. The clean `20260805-115757` run still fell to `0.564 m` against its
`0.827 m` target late in the back-side transit, even though the upward
correction peaked at only `+2381` of its allowed `+2800` raw. The
figure-8-only P gain is therefore `7500 raw/m`; it increases recovery before
the limit rather than relaxing any safety bound. The autonomous path also keeps
the settled 3 ft target instead of replacing it with the instantaneous height
at path start. In `115757`, that avoids an immediate target drop from `0.914 m`
to `0.827 m`. The integral still uses the measured height error, and the preview
is off for ascent, takeoff, return, landing, safety descent, and stale mocap.
The CSV records `figure8_altitude_velocity_preview_m` and
`figure8_altitude_control_error_m` alongside the actual height error.

## One-Loop Landing Timing

### Frozen Landing Baseline (2026-08-06)

`flight_logs/autonomous-figure8-20260806-094733.csv` is the accepted
normal-return landing baseline. It completed with
`return_home_landing_complete` after a `3.96 s` descent. Fresh mocap triggered
the motor stop at `0.0021 m` above the per-flight recorded floor and
`-0.030 m/s` vertical speed; the rate-brake correction peaked at `+4512 raw`,
below its `+5200 raw` cap. The final X/Y position was `0.104 m` from the locked
launch point, within the existing `0.12 m` landing gate.

Keep the near-ground flare target, motor-cut guard, and return gate frozen
while tuning figure-8 speed, geometry, or height behavior. The upper-flare
descent envelope is separately documented below as a landing-specific timing
candidate; do not make further landing changes until that run is reviewed.

## Faster Loop Budget

The accepted `20260806-094733` one-loop mission took `48.67 s` end to end:
`16.64 s` through takeoff and 3 ft readiness, `25.71 s` on the figure-8,
`2.30 s` returning to the locked start, and the frozen `3.96 s` landing.
The normal figure-8 remained fresh, had no safety event, and used at most
`13.2 deg` combined tilt. The terminal segment alone reached the `16 deg`
limit and finished with `0.27 m` target error and `0.91 m/s` horizontal speed,
which created the separate return phase.

The first isolated timing change was therefore a `2.5` path-second `F` terminal
approach, increased from `2.0`. At its `1.30x` entry clock this adds about
`0.58 s` of in-path braking to reduce the terminal residual before the
stationary-target return. It does not affect `G`, the cruise path clock,
the geometry, the Z controller, corridor/governor limits, any safety behavior,
or the frozen landing constants. Review the next log's terminal start/end
error and speed, return-home duration, path duration, height, and touchdown
before changing the cruise speed.

`flight_logs/autonomous-figure8-20260806-095427.csv` completed safely with
that terminal change. It reduced the terminal residual to `0.18 m` and
`0.64 m/s`, but its return phase was still `2.39 s`; do not extend the terminal
further until the takeoff timing is stable enough for a fair comparison. The
run's true inefficiency was the 10 cm low-hover gate: it spent `12.00 s` in
ready-thrust X/Y hold before beginning the 3 ft climb, despite repeatedly
meeting the velocity and X/Y gates at `8–9 cm`. The next isolated change lowers
only that stable-handoff height to `8 cm`. It retains the `0.50 s` continuous
settle time, fresh-mocap requirement, velocity and X/Y limits, manual 3 ft PID,
climb-rate guard, figure-8 timing, and frozen landing.

`flight_logs/autonomous-figure8-20260806-100020.csv` confirmed that handoff:
the one-loop mission completed safely in `45.47 s`, entered the 3 ft climb at
`8.62 s`, and started the figure-8 at `13.63 s`. The `2.5` path-second terminal
approach also reduced the return-only phase to `1.59 s`. Do not raise the cruise
clock yet: the path included `1.04 s` of documented stale mocap, reached
`0.67 m` peak target error, and the normal path used the full `16 deg` combined
tilt limit. The next isolated efficiency change increases only the grounded
0-to-`24000` raw ramp from `6000` to `7500 raw/s`; the existing airborne ramp,
all flight controllers, safety paths, and frozen landing remain unchanged.

`flight_logs/autonomous-figure8-20260806-100405.csv` completed normally after
that ground-ramp change in `45.36 s`: takeoff-neutral time fell from `4.50 s`
to `3.62 s`, the 3 ft climb began at `8.01 s`, and the figure-8 began at
`12.81 s`. The route remained governed rather than cruise-limited: it accrued
`3.95` path-seconds of delay, mostly from the deliberately retained error and
planning-clearance limits. Raising the recovery slew would save only about
`0.1` path-seconds in a replay of this log, so leave it unchanged. The startup
ease-in is the useful isolated timing change: it had `0.45 m` peak error and
`10.3 deg` peak combined tilt, well below its `0.85 m` startup error guard and
`16 deg` cap. Reduce only its duration from `8` to `7 s`; this reaches the same
nominal path speed one second earlier and removes about `0.5 s` of nominal
mission time without raising cruise speed, changing the governing limits, or
altering landing and safety behavior.

`flight_logs/autonomous-figure8-20260806-100858.csv` validated that shorter
startup: from the operator's start command it completed in `43.40 s`, the
moving-path stage fell from `23.55 s` to `22.79 s`, and it reached the same
`24 s` path coordinate with less governor delay (`3.71 s` versus `3.95 s`).
The startup remained inside the existing limits (`0.46 m` peak target error,
`11.6 deg` peak combined tilt). Its longer wall-clock total was caused by an
operator wait before launch and a run-specific slower return gate, neither of
which is a path-speed regression. The next measurable fixed dwell is the
autonomous 3 ft Ready confirmation: both recent runs met the unchanged height,
vertical-speed, X/Y-speed, and start-error gates for `0.50 s` before launch,
then waited an additional `0.25 s`. Reduce only that confirmation from `0.75`
to `0.50 s`; it remains a continuous control-window check and is still more
conservative than manual `F`, which starts at the first Ready state.

`flight_logs/autonomous-figure8-20260806-101336.csv` confirmed that shortened
Ready confirmation without a path regression: it completed normally, reached
the figure-8 at `14.36 s` after a separate `0.43 s` operator wait, and needed
only `22.84 s` for the moving-path stage. The route stayed below `0.46 m` peak
tracking error and `13.76 deg` peak combined tilt, while its `3.68` path-seconds
of delay show that the retained error and coverage governors, not cruise speed,
still set the pace. The terminal profile already preserves continuous entry
velocity and zero target exit velocity; changing it would risk reintroducing
the return snag rather than reliably saving time. Two successive 7 s startup
runs instead stayed below `0.46 m` error and `11.94 deg` tilt, so reduce only
the smooth startup duration from `7` to `6 s`. It reaches the same nominal path
speed one second earlier, for another approximate `0.5 s` gain, without
changing maximum speed, geometry, height control, corridor/error governors,
safety behavior, or landing.

### Curved Path Progress Governor

The cage-edge probe already avoids stop-and-correct behavior by keeping its
straight-line target no more than `0.30 m` ahead of live mocap progress. The
autonomous figure-8 now applies that same limit along the existing curved path:
it projects each fresh pose onto only the nearby forward phase window, then
holds the path clock until the target is again within `0.30 m` of measured arc
progress. The window is deliberately phase-local so the shared center cannot
project onto the wrong lobe.

This governor does not change the figure-8 geometry, mapped corridor,
direct-survey back-right reserve, X/Y gains, Z control, terminal approach, or
landing tune. During a short stale interval it can phase-relock only to a
nearby forward continuation; it does not accept a remote or wrong-lobe pose as
valid progress. The existing stale coast, stale timeout, return, and
safety-descent rules remain authoritative.
Review `figure8_progress_governor_active`,
`figure8_progress_measured_arc_m`, `figure8_progress_target_arc_m`, and
`figure8_progress_projection_error_m` in the next CSV before considering this
behavior validated in flight.

### Curvature-Limited Turn Lead (Pending Flight Validation)

The clean `20260806-154908` run completed normally, but its top-forward turn
looked too far outside the intended figure-8. That was not an X/Y gain or
corridor problem: the fixed `0.30 m` arc lead explained it. The asymmetric
route's forward turn has a calculated radius of `0.423 m`, so carrying a
vehicle `0.30 m` behind the target creates an expected normal displacement of
about `0.106 m`; the log measured `0.090 m` outward there. The broader back
turn has a `0.911 m` radius, where the same lead predicts only `0.049 m`.

The progress governor now limits its permitted arc lead by local analytic
curvature, choosing a lead that produces no more than about `0.04 m` of normal
geometric offset. It keeps the established `0.30 m` lead on straight and broad
sections, becomes about `0.27 m` at the back turn, and about `0.184 m` at each
tight forward turn. This is a smooth path-clock limit, not a change to route
geometry, gain, corridor, speed cap, stale handling, or safety thresholds. It
should make the visible path conform more closely at the forward corners
without turning the center crossings into stop-and-correct behavior.

`flight_logs/autonomous-figure8-20260806-165037.csv` completed normally with
fresh mocap, a normal landing, and no safety event, but its upper positive-X
exit still cut outside the intended arc. From path time `3.25 s` to `3.75 s`,
the craft led the target by up to `0.35 m` in X while remaining up to `0.24 m`
below it. The target tangent was already inward and upward.

The first local correction raised velocity feedforward from `0.70` to `0.90`
through that exit. `flight_logs/autonomous-figure8-20260806-165945.csv` showed
that this was the wrong direction: top-right error increased from `0.402 m` to
`0.422 m`, outward lead reached `0.377 m`, and combined tilt rose from
`14.14 deg` to `15.81 deg`, nearly consuming the fixed `16 deg` limit. That
experiment is removed rather than compounded.

The replacement is a path-clock cap, not a geometry or gain change. It blends
from normal speed beginning at path time `2.00 s`, holds `1.25x` from
`2.35-4.25 s`, then blends back after `4.25 s`. At the forward apex, its
analytic lateral demand is `1.88 m/s^2`, down from `2.30 m/s^2` at the
otherwise-active `1.38x` cap, leaving the controller enough attitude margin to
trace the rounded arc. It does not affect the lower positive-X coverage cap,
route geometry, bounds, height loop, stale handling, or safety descent. The
CSV records `figure8_top_right_turn_speed_limit_scale` for validation.

`flight_logs/autonomous-figure8-20260806-170700.csv` validated the timing
diagnosis: the top-right peak error fell to `0.380 m` and combined tilt to
`11.76 deg`, but a repeatable `0.30 m` outward / `0.21 m` low-side offset
remained after the apex. The manual baseline uses the same `sin^3` target
geometry, so it must not be reshaped to chase this local error. The new
correction therefore applies a smooth `1.30x` multiplier only to the
position-feedback term over path time `2.75-4.50 s` (fully active from
`3.00-4.25 s`). The target-velocity term remains at `0.70`, avoiding the
near-saturation regression from the prior feedforward experiment. Static replay
of this run predicts a `14.3 deg` peak command, below the unchanged `16 deg`
cap. The CSV records `figure8_top_right_turn_position_gain_scale` for the next
flight's direct validation.

`flight_logs/autonomous-figure8-20260807-091057.csv` validated the complete
upper-right correction: mocap remained fresh, no safety descent occurred, and
the mission ended with `return_home_landing_complete`. The local position gain
reached its planned `1.30x` maximum while combined tilt stayed below the
unchanged cap (`15.11 deg` maximum). The apex-area peak error remained bounded
at `0.395 m`, but the important exit measurement at path time `4.25 s`
improved from a `0.282 m` outward / `0.106 m` low-side offset to `0.187 m` /
`0.006 m`; this is the visible recovery that rounds the top-right lobe. Height
through the same turn stayed between `0.835 m` and `0.982 m` above start. Keep
the `1.25x` top-right path cap and the `1.30x` position-gain window unchanged
while tuning another part of the mission.

### Mission-Time Baseline

`flight_logs/autonomous-figure8-20260807-091057.csv` is the frozen reference
for mission-transition timing. The one-loop mission started its figure-8 at
`13.812 s`, spent `26.572 s` on the figure-8 and terminal approach, then spent
`2.899 s` returning to the origin and `4.225 s` descending from `0.836 m` to
the `3 mm` motor-cut threshold. It ended normally with fresh mocap and no
safety descent. Route geometry, the top-right correction, corridor limits,
stale handling, safety return, and the final ground-contact rule remain
unchanged in the next candidate.

The new timing baseline has four bounded adjustments:

- The path clock adds only three clear-transit changes: `0.0-1.40 s` rises
  from `1.65x` to `1.75x`; `8.50-9.25 s` rises from `1.50x` to `1.60x`; and
  the existing `10.50-11.50 s` `1.60x` window extends through `12.50 s`.
  Each is outside the mapped dropout, terminal, and frozen top-right windows.
  The base clock, the top-right `1.25x` cap, lower positive-X `1.30x` cap,
  error, turn, planning, cage, and center-crossing governors are unchanged.
- From zero to `20000` raw thrust, the ground ramp is `9000 raw/s`; it then
  returns to the existing `7500 raw/s` ramp through the `20000-24000` raw
  lift-off range. This never raises the tested airborne ready-thrust slew.
- During only the automatic 3 ft climb, a feed-forward contribution of at most
  `+450 raw` is allowed while below `0.65 m`. It is full only through `0.45 m`,
  fades smoothly to zero by `0.65 m`, and independently falls to zero as
  measured vertical speed reaches `0.42 m/s`. The inherited `0.60 m/s`
  climb-rate guard, manual PID gains, and both settle gates are unchanged.
- The normal-return flare begins at `0.65 m` rather than `0.95 m`, but it
  joins the old descent-speed profile exactly at `0.05 m`. The final 5 cm
  profile, `3 mm` / `0.10 m/s` contact cut, raw-thrust descent, and every
  safety-descent behavior are therefore frozen.

`flight_logs/autonomous-figure8-20260807-092551.csv` validated all four
changes. It ended with `return_home_landing_complete`, had zero stale-mocap and
zero safety-descent samples, and kept the new `1.75x` / `1.60x` clear-transit
windows inside their intended path phases. From the mission trigger, figure-8
start improved from `13.324 s` to `10.705 s`; landing start to motor cut
improved from `5.429 s` to `3.551 s`; and end-to-end mission time improved
from `48.310 s` to `43.205 s`. The climb boost peaked at `0.506 m/s`, still
below the unchanged `0.60 m/s` safety ceiling. The landing cut was at `0.002 m`
and `-0.068 m/s`, matching the prior no-bounce contact behavior.

The next speed changes must be path-only and isolated. The terminal segment is
not a candidate: path phase `21-24 s` reached `-0.81 m/s` vertical speed, and
the frozen top-right still reached the `16 deg` combined-tilt cap. Preserve
both regions along with the mapped corridor, lower positive-X dropout cap, and
final ground profile while testing any further clock increase.

### Rolling-Start Climb Authority Guard (Pending Flight Validation)

`flight_logs/autonomous-figure8-20260813-095128.csv` invoked the normal
controlled safety return during the initial rolling climb, before any route or
coverage fault. The trigger was a sustained mocap climb rate above the
unchanged `0.60 m/s` ceiling. The log shows the figure-8 altitude correction
near `+2800 raw` while predictive bank-support compensation briefly reached
about `+1370 raw`; the combined vertical thrust was enough to cross the guard
despite the small feed-forward climb boost already fading out.

The safety ceiling and its `0.12 s` confirmation are unchanged. Only below the
existing `0.65 m` rolling-start handoff, the autonomous wrapper now limits the
positive figure-8 Z correction to `+2000 raw` and tilt support to `+400 raw`.
At and above that handoff, the normal `+2800 raw` Z authority and full tilt
compensation resume unchanged. This is intentionally a launch stabilization
change, not a route-speed or safety relaxation. Verify
`autonomous_rolling_start_z_limited`, vertical speed, height recovery, and a
normal landing before pursuing another path-clock increase.

### Fixed-Time Contour Tracking (Pending Flight Validation)

The complete `20260813-095725` mission held the current path duration at
`22.83 s`, but its plan-view trace still lagged the target by about `0.30 m`
along the route. The visible form error was largest through the upper turn and
the center-to-lower transition. The existing target-velocity feedforward
reduces tangential lag but does not request the inward acceleration needed to
trace a curve; the position controller therefore waits for cross-track error
before applying that bank.

The figure-8 controller now adds an analytic, signed-curvature bank command
from the current target speed. It is fresh-mocap-only, disabled during the
terminal arrival, limited to `3 deg`, and blended with the existing PD command
before the unchanged `16/20 deg` combined-tilt ceiling. It changes neither the
route, the 24 s path clock, coverage handling, hard corridor, return, landing,
nor safety descent. The CSV field `figure8_contour_feedforward_deg` records
the applied signed bank contribution. Compare cross-track error and lobe
shape against `20260813-095725` before making any further speed change.

### Back-Side Route Expansion (Pending Flight Validation)

`20260813-100326` completed the fixed-time loop with fresh mocap and no safety
descent, but its actual back apex was only `-2.925 m` despite the measured
hard corridor extending to `-4.50 m` and the direct fresh-mocap reference at
`-3.687 m`. The route therefore expands only the negative-X target extent by
`0.25 m`, from `-2.90 m` to `-3.15 m` relative to the origin. The width changes from
`6.80 m` to `7.05 m`; height, forward extent, path period, route scheduler,
form controller, landing, and safety logic are unchanged.

This is not a hard-boundary relaxation. The configuration still preserves
`0.307 m` after its `0.23 m` back-side tracking allowance at the direct survey
reference. Confirm the new trace remains fresh and rounded at both back apices
before expanding this direction again.

### Upper Positive-X Corner Radius (Pending Flight Validation)

The clean `20260813-100735` trace confirmed the expanded back-side route, but
the upper positive-X turn still entered outside the requested arc: near path
phase `3.20 s`, actual X was `4.17 m` while the target was `3.87 m`. The craft
was still moving about `1.07 m/s` against a `0.74 m/s` target and pitch was at
the retained `16 deg` limit. This is an entry-radius problem, not a reason to
raise the tilt cap or relax the hard cage boundary.

The target now widens only that upper positive-X apex by `0.25 m`, to
`+4.15 m`. Its smooth local offset is zero at both center crossings, the upper
negative-X side, and the complete lower lobe, so the mapped lower positive-X
coverage turn is unchanged. Curvature and speed calculations use the widened
path numerically, preserving the fixed `24 s` path clock while allowing the
same speed to flow around a larger upper-right radius. The target remains
inside the measured `+5.00 m` hard corridor and `+4.70 m` planning inset. The
CSV records this configured extremum as
`figure8_upper_forward_target_extent_m`; verify the actual upper apex, rounded
form, fresh mocap, and error before making another geometry or speed change.

The following `20260813-102035` run confirmed that the wider target reduced
top-right cross-track error (p95 `0.273 m` to `0.168 m`) and removed pitch
saturation (`-16 deg` to `-13.5 deg`), but the visual improvement was modest.
The later `20260813-102858` run showed why: the local `1.65x` contour
multiplier was clipped by the global `3 deg` contour cap while the craft still
reached the apex about `0.20 m` outside the target. Its p95 cross-track error
slightly increased to `0.197 m`, so more contour authority is not useful.

The correction therefore starts earlier: the upper-right local clock cap now
ramps in at path phase `2.20 s` and holds `1.15x` through `4.20 s`, while the
position-feedback window begins at `2.45 s` and rises smoothly to `1.40x`.
This sheds entry momentum before the apex and pulls the craft inward through
the complete curve instead of making a saturated late correction. The local
contour multiplier is neutral again (`1.0x`); its CSV field remains for
verification. Route geometry, the global `3 deg` contour cap, hard corridor,
landing, and safety behavior are unchanged.

The `20260813-113755` trace showed that local shoulder and sine-power changes
were not the right abstraction: the controller followed them closely, but the
composite target still had changing curvature through the top-right turn. The
upper positive-X route is now explicit: a tangent-matched cubic curve from the
shared center to `(+4.65,+1.35)`, a second tangent-matched cubic curve to the
top-right waypoint `(+1.10,+2.70)`, then a literal straight top-edge segment
from that waypoint to the upper center `(0,+2.70)`, all in start-relative
metres. This preserves the forward planning envelope, lobe height, and shared
center crossings while stating the intended "move right, then go straight"
top-right geometry directly. Offline finite-difference checks confirm velocity
continuity at the center, X apex, waypoint, and upper center (join mismatch
below `0.00002 m/s`) and retain the target envelope
`X[-3.15,+4.65]`, `Y[-2.70,+2.70]`. Curvature, target velocity, and the
fast-arc profile remain numerically derived from this exact target; the upper
back-left and lower-lobe formulas are unchanged.

The `20260813-114357` trace confirmed the remaining limiter is entry momentum,
not the target shape: at the upper-right apex, actual horizontal speed was
`1.14 m/s` against a `0.55 m/s` target while the combined roll/pitch command
reached the retained `16 deg` cap. The previous outbound high-authority window
ended at `1.90 s`, exactly where the blended turn brake began, leaving no
braking margin. The outbound window now ends at `1.40 s`; the turn cap starts
at `1.70 s` and uses `1.05x` through the upper-right arc. Offline profile
checks reduce the phase-`2.0 s` speed cap from `1.94` to `1.66 m/s` and the
phase-`2.5 s` cap from `1.31` to `1.20 m/s`. The target geometry, hard
boundary, stale-mocap handling, and controlled descent are unchanged.

The `20260813-104915` run confirmed that the reshaped target fixed the earlier
vertical problem: at the upper-right X apex, actual and target Y were both
about `1.32 m`. The remaining defect is a repeatable `~0.19 m` outward normal
offset, not an ellipse-shape or Y-timing error. A local normal-error term now
adds up to `1.4 deg` of inward command only while the upper-right window is
active and the craft is outside the desired arc. It is zero for inside/tangent
error, uses the same target-derived normal as the contour feed-forward, and is
subject to the unchanged combined `16 deg` tilt cap. The CSV field
`figure8_top_right_outward_normal_correction_deg` records it for the next
flight review.

The clean `20260813-105359` trace used the corrected upper-right arc but
showed that it was still not using the available forward corner: its actual
apex was only `+4.32 m`, leaving `0.68 m` to the hard forward wall and `0.38 m`
to the planning inset. The first `+4.40 m` target apex still did not give the
upper-right lobe enough visible shoulder. The upper positive-X local extension
is therefore now `0.75 m`, giving a `+4.65 m` target apex. It remains inside
the `+4.70 m` planning limit; the hard measured boundary remains `+5.00 m`.
The documented back-side coverage constraint is separate and unchanged; this
is not a global width increase or a hard-boundary relaxation.


### Upper Back-Left Curvature (Pending Flight Validation)

The `20260813-120115` back-left entry had the inverse shape defect. It stayed
fresh but rounded late into the back apex, then reached about `15.7 deg` pitch
on exit. The implicit sinusoidal upper-left formula is therefore replaced with
the reverse of the validated explicit upper-right topology: a literal straight
from upper center to `(-1.10,+2.70)`, a tangent-matched cubic curve to the
existing `(-3.15,+1.35)` back apex, and a tangent-matched cubic return to the
shared center. The back extent is intentionally unchanged because it retains
the direct-survey coverage reserve. The route joins share velocity, the target
envelope remains `X[-3.15,+4.65]`, `Y[-2.70,+2.70]`, and the clock, safety
limits, stale-mocap handling, and independent upper-right shaping are
unchanged. Curvature, target velocity, and the fast-arc profile continue to be
derived numerically from the exact target.

The first explicit-route validation, `20260813-120451`, stayed fresh but still
showed a small stagger at the back apex: the craft reached `-3.24 m` against a
`-3.16 m` target while the inherited `1.20x` upper-back position-gain pulse was
active. That pulse was designed for the former sinusoidal target and is now
redundant. It has been returned to `1.00x`; the normal PD loop, contour term,
arc-speed governor, hard boundary, and safety handling remain unchanged.

The `20260813-120819` trace then isolated the remaining stagger to the route
itself. Fresh mocap remained available, but the top-edge straight entered a
cubic with a curvature step, making the fast-arc profile brake from roughly
`1.53 m/s` toward `0.50 m/s`. The two upper-left curve pieces now use quintic
Hermite segments: the top-edge straight and center crossing have zero endpoint
acceleration, while both sides of the back apex share a `+0.60 m/s^2` inward-X
acceleration and the same downward apex velocity. This makes position,
velocity, and acceleration continuous at every upper-left join without
changing the route envelope, safety limits, stale handling, or controller
gains.

The canceled `20260813-121147` run isolated a separate issue at the
upper-center/left-top handoff: mocap went stale for `0.46 s` near path phase
`5.56 s`. The generic stale coast reduced the last fresh top-edge command to
its `2 deg` cap, so the craft drifted before the existing forward-path rejoin
correctly reacquired it. The mapped left-top gap now has a narrow continuation
gate. Only when its saved phase, speed, target error, and projection error
match the documented gap does it retain the last fresh command for at most
`0.65 s`, capped at `7 deg`; it then falls back to the normal coast. This does
not extend the blind-flight duration, stale deadline, hard bounds, rejoin
residual gate, safety return, or controlled descent. The CSV field
`mocap_stale_left_transit_continuation_active` records every activation.

### Upper Back-Left Arc Entry (Pending Flight Validation)

The same `20260813-102035` trace showed a separate upper negative-X/back-left
issue. Near its planned apex at path phase `9.00 s`, the craft was still about
`0.17 m` inside the back target. Later it reached `+15.94 deg` pitch while the
contour term was already at its `3 deg` cap. Mirroring the upper-right contour
increase would therefore be clipped and would not correct the entry.

Historically, the controller applied a `1.20x` position-feedback multiplier
from path phase `8.65` through `9.25 s`, smoothly blended over `0.20 s`, to
pull the former sinusoidal target toward the back apex. The explicit upper-left
route supersedes that correction: the multiplier is now neutral (`1.00x`) and
the CSV field `figure8_upper_back_turn_position_gain_scale` remains available
to confirm that it stays neutral during flight.

### Straightaway Lead Candidate (Pending Flight Validation)

The next candidate builds from the clean
`flight_logs/autonomous-figure8-20260807-092551.csv` baseline without changing
route geometry, the mapped corridor, stale-mocap handling, raw target-error
guard, height controller, or landing. It uses the existing path-progress
governor more efficiently in the three measured open transits:

- `0.00-0.90 s`: clock cap increases from `1.75x` to `1.85x`, then returns
  through the existing `1.75x` outbound transit before the upper positive-X
  turn approach.
- `8.50-9.00 s`: clock cap increases from `1.60x` to `1.65x`.
- `16.15-16.60 s`: clock cap increases from `1.50x` to `1.60x`, after the
  lower positive-X coverage cap and before the next constrained approach.

In those windows only, fresh mocap with at most `0.20 m` path-projection error
and at least `0.80 m` planning clearance may extend the normal `0.30 m` arc
lead to `0.40 m` and apply up to `1.10x` position feedback. Both effects use a
`0.12 s` in-window fade and are disabled immediately when either measured
condition is not met. The lead remains curvature-limited, and the velocity
feedforward is intentionally unchanged: increasing it previously degraded the
upper-right turn. This permits a small tangential follow allowance rather than
cross-track drift or a widened route.

In the baseline log, these candidate windows had `0.000-0.103 m`
path-projection error and `1.079 m` minimum planning clearance, so the
activation gate has meaningful margin. Review
`figure8_straightaway_active`, `figure8_straightaway_window_fraction`,
`figure8_straightaway_lookahead_m`,
`figure8_straightaway_position_gain_scale`, the progress-governor delay,
height, combined tilt, and the normal return/landing result before promoting
this candidate. Do not speed the top-right turn, mapped lower positive-X
dropout, planning-reserve segments, or the `21-24 s` terminal phase.

`flight_logs/autonomous-figure8-20260807-094136.csv` completed normally with
fresh mocap and no safety descent. The outbound `0.0-0.9 s` boost reached
`1.85x`, stayed below `7.6 deg` combined tilt, and reduced its observed wall
time from `3.049 s` to `2.877 s`. The `8.5-9.0 s` boost remained low-tilt but
was progress-governed, so it did not yet reduce wall time. The attempted
post-dropout `16.15-16.60 s` boost reached the `16 deg` combined-tilt cap and
saved only about `0.02 s`; it is therefore removed rather than being carried
into the next test.

The next isolated timing candidate shortens only the figure-8 startup easing
from `6.0 s` to `5.0 s`. This moves the established outbound `1.85x` clock
earlier without increasing its cap or applying more energy to a turn. The
latest outbound data had `0.343 m` maximum target error, `0.096 m` maximum
path-projection error, and `2.70 m` planning clearance, leaving margin for
this timing-only change. Keep the upper positive-X turn, mapped dropout,
planning-reserve, terminal, Z controller, return, and landing configurations
unchanged while validating it.

### Asymmetric Curvature Turn Cap (Pending Flight Validation)

`flight_logs/autonomous-figure8-20260806-160330.csv` completed with the new
height cap, normal return/landing, and no safety descent. The back-side height
peak fell from `1.848 m` in the preceding run to `1.243 m` in the top-back
region and `1.185 m` in the bottom-back region. The log included a bounded
`2.30 s` stale interval at the tight positive-X outer turn, which remained
inside the established `3.50 s` resume window; it is not a reason to relax
that turn's speed or its coverage governor.

The old turn cap was symmetric: it limited both positive-X and negative-X
outer turns to `1.38x`. The geometry is not symmetric. At the tight
positive-X extrema, a `1.50x` clock requires `2.99 m/s^2` lateral
acceleration, exceeding the retained `2.53 m/s^2` turn budget; the previous
`1.38x` cap needs about `2.53 m/s^2` and is retained. At the broad negative-X
extrema, `1.50x` needs only `1.39 m/s^2`, so it has substantial authority
margin. The cap is now calculated from local analytic curvature and the target
path speed: only the broad negative-X turns return to the existing `1.50x`
nominal rate. The outer-turn blend, nominal cruise, error governor, corridor
governors, route geometry, stale recovery, height controller, landing, and all
safety behavior are unchanged.

`flight_logs/autonomous-figure8-20260806-161009.csv` validated that asymmetric
cap with a fresh complete run, normal return/landing, and no safety descent.
Its `0.30 m` median and `0.413 m` p95 target errors remained below the `0.42 m`
error-governor onset for almost the entire path. Its final shared-center
crossing did reach the `16 deg` combined-tilt cap, so that sensitive phase must
not receive a nominal-speed increase. The speed audit found that
planning-reserve protection owned about `10.1 s` of observed slow-clock time,
while tracking-error recovery owned `0.85 s` and the tight-turn cap only
`0.17 s`. Do not relax those coverage or error protections: the planning cap
remains important around the mapped corridor edge.

Do not raise nominal path speed yet: the final shared-center crossing reached
the `16 deg` combined-tilt cap for six samples while the center-flow rule held
the path clock at `1.50x`. A blanket nominal increase would increase command
saturation at that known-sensitive transition rather than produce a reliable
whole-path gain.

`flight_logs/autonomous-figure8-20260806-161855.csv` validated the planning
floor increase from `1.00x` to `1.05x`: it completed normally without safety
descent and retained a `0.404 m` p95 target error. Its `2.48 s` stale interval
occurred at the known tight positive-X outer turn, so that turn and its
coverage limits remain unchanged. The top planning reserve reached `0.001 m`
clearance and a `16 deg` command, while the final center crossing again reached
`16 deg`; neither is a safe candidate for more speed.

### Phase-Limited Clear Transit Boost (Pending Flight Validation)

`flight_logs/autonomous-figure8-20260806-162602.csv` completed fresh with
normal return/landing and no safety descent, validating the phase-cap mechanism
itself. It also refined the eligible phases: the original `10.0-13.5 s` boost
was too broad. From `12.0 s` onward it held `1.60x` while pitch reached the
`16 deg` cap and altitude rose to `1.219 m`, so that portion is returned to
base speed. The `10.5-11.5 s` subsection remained below `11.5 deg`, but it was
recovering from `0.78 m` height and briefly exceeded the error-governor onset,
so it remains at the validated `1.60x` rather than receiving a further increase.

The phase caps are now deliberately asymmetric: `0.0-1.75 s` runs at `1.65x`,
where the latest log stayed below `9 deg`, at least `2.18 m` from the planning
inset, and near the height target; `10.5-11.5 s` and `20.0-21.0 s` run at
`1.60x`. The latter remains capped at `1.60x` because it is high but descending
with the Z correction already at its downward bound. Each window uses a `0.25`
path-second smooth blend.

`flight_logs/autonomous-figure8-20260806-163123.csv` then confirmed that the
positive-X lower turn is still the operational mocap edge. The last fresh pose
was at path time `15.17 s`, position `(4.36, -0.94) m`, with the target already
turning inward at `(4.16, -1.17) m`; mocap remained stale for `4.24 s` and the
existing `3.50 s` resume guard correctly requested controlled safety descent.
The target clock was already limited to `1.05x` by the planning-clearance
governor, so this was not caused by a clear-transit boost or relaxed safety
threshold. The controller now adds a separate smooth `1.30x` cap over path
time `13.25-15.75 s`, giving the controller earlier braking before that mapped
optical-risk turn. The route, point order, hard corridor, stale timeout,
controlled safety descent, and the three clear-transit boosts are unchanged.
The CSV records `figure8_forward_coverage_speed_limit_scale` for validation.

All other phases retain the established `1.50x` base or a lower existing
protection cap, including the top reserve, tight turns, and final shared center.

The speed adjustments are additional path-speed caps rather than replacement
governors: the active target rate remains the minimum of the clear-transit
caps, positive-X coverage-approach cap, raw-error, turn, planning-reserve, and
cage limits. Consequently they cannot alter the parametric route, target-point
order, hard corridor, stale recovery, height control, landing, or safety
behavior. The CSV records `figure8_clear_transit_speed_limit_scale` and
`figure8_forward_coverage_speed_limit_scale` for validation.

### Bounded Stale Phase Recovery (Pending Flight Validation)

`flight_logs/autonomous-figure8-20260806-153448.csv` encountered the known
brief coverage gap for `0.96 s` and then correctly entered safety descent for
`1.143 m` target error sustained for `0.72 s`. The safety guard is retained.
The cause was the recovery target: it held the pre-dropout phase at `15.44 s`,
while the newly fresh pose lay only `0.21 m` from the forward continuation at
path phase `16.24 s`. Its target error was therefore `1.11 m` immediately
after reacquisition.

For recoveries inside the existing `3.50 s` figure-8 resume window, the
controller searches only `0.50 m` back and `2.50 m` forward from the last
fresh phase. It accepts a phase-relock only when the fresh pose is within
`0.55 m` of that continuation, then restores the ordinary `0.30 m` target
lead. Command coasting remains limited to `1.20 s`; the longer window only
allows a fresh-pose phase reconciliation and never commands blind motion.
This is not a wider coverage claim, a changed route, or a relaxed safety
limit. A remote or poorly aligned reacquisition continues the manual-style
path timeline and still uses the existing safety guard.

`flight_logs/autonomous-figure8-20260806-154414.csv` exposed a mismatch in
the first version of this logic. Its stale state lasted `2.32 s`, within the
already configured `3.50 s` resume window but beyond the `1.20 s` command
coast. The recovered pose was only `0.135 m` from the same-lobe forward curve
continuation, `2.20 m` ahead of the last fresh phase. Because phase-relock was
incorrectly gated by the shorter coast duration and limited to `1.50 m`, the
controller instead resumed the old path clock with `3.07 m` initial target
error and correctly requested safety return after the unchanged `0.70 s`
grace. The revised bounded window admits this replay while retaining the
`0.55 m` residual check, the `0.30 m` ordinary target lead, and every safety
limit.

### Faster-Loop Candidate (Pending Flight Validation)

The smooth `20260806-152829` F mission took `48.3 s` end to end: `27.7 s` in
the figure-8 and `7.3 s` in return/landing. Fresh mocap stayed available and
no safety descent occurred, but the path clock accumulated `7.18 s` of delay.
The new candidate raises low-curvature cruise from `1.30x` to `1.50x` and
raises the error-clock slowdown band from `0.30-0.65 m` to `0.42-0.70 m`.
This removes the conflict where the error governor slowed for the same
intentional `0.30 m` arc lead permitted by the progress governor.

It does not run `1.50x` through the outer turns. Curve analysis found that
unlimited `1.50x` would demand `3.03 m/s^2` lateral acceleration at the
tightest point, above the `2.81 m/s^2` available at the existing `16 deg`
combined-tilt cap. The turn clock therefore tapers to `1.38x` there, limiting
the predicted demand to `2.56 m/s^2`. Geometry, mapped boundaries, height
controller, landing, stale handling, progress lookahead, and all safety
thresholds are unchanged. This remains a flight-test candidate until its CSV
confirms the expected tracking and height margins.

### Faster Normal Landing Candidate (Pending Flight Validation)

The clean `20260806-152829` normal return landed precisely and stopped its
motors at the recorded floor, but its descent from `0.82 m` took `4.40 s`.
The later `20260807-091057` timing baseline confirmed that a full descent
still spends roughly one second in the final 5 cm. The candidate now changes
only the upper flare: it starts at `0.65 m` instead of `0.95 m`, then joins the
former `0.95 m` profile exactly at `0.05 m`. The `0.05 m` to touchdown speed
envelope, `3 mm` height / `0.10 m/s` motor-cut guard, return-home gate,
raw-thrust ramp, and automatic safety-descent logic are unchanged. This
shortens the high-altitude portion without retuning the validated contact
behavior.

The `F` mission now reshapes only its final `3.0` path-seconds into a finite
terminal approach. Its cubic profile matches the moving target's entry speed,
then reaches the locked origin at zero target velocity before the usual
return-and-land gate runs. This addresses the `20260805-092340` trace, where
the drone reached the origin area at about `2.1 m/s` and then spent nearly four
seconds correcting its momentum before descent could begin.

During that autonomous return, retain the settled figure-8 Z target until the
normal return-home error and horizontal-speed gate starts descent. This is the
one-button equivalent of the manual pilot carrying hover thrust while the
script returns X/Y. The `20260806-102016` landing regression showed why it is
required: the old wrapper cleared Z hold at terminal completion, a `3.31 s`
return drifted from `1.05 m` to `0.18 m`, and the landing flare began at
`0.16 m` while descending at `0.60 m/s`. It saturated too late, rebounded, and
the climb-rate safety guard correctly took over. The correction changes only
normal return altitude support; it preserves the return gate, near-ground
flare and motor cut, raw-thrust descent, and all safety-descent behavior.

The descent profile uses the same return gate and raw-thrust descent as the
manual controller. Once the home error and horizontal speed gates pass, it
disables height hold and ramps raw thrust from the current level at
`1400 raw/s` (`DESCENT_RAMP_RAW_PER_S`). Above `65 cm`, the raw ramp remains
unbraked. From `65 cm` to `5 cm`, a one-directional rate brake adds thrust
only when measured descent exceeds a height-shaped limit, transitioning from
`0.28 m/s` to the original `5 cm` target. The original profile then continues
from `5 cm` to `0.04 m/s` at the floor. It has no height target, integral, or
negative correction, so the raw ramp still owns the descent and the brake
cannot create a low hover by pulling thrust down. Retaining the final profile
is deliberate: the `20260806-093532` approach reached `0.57 m/s` by `45 cm`
and could not shed that momentum before contact, which caused several bounces.
Once fresh mocap reports the craft within `3 mm` of the flight-start floor and
no faster than `0.10 m/s` vertically, it immediately sends neutral zero-thrust
packets and ends the normal return landing. The trace from `20260806-094044`
showed that waiting for `0.10 s` of settled contact kept thrust applied during
the first rebound and produced a `7 cm` hop. The tighter cutoff avoids that
powered rebound while limiting an unsupported final drop to `3 mm`; if the
speed guard is not satisfied, the manual-style raw-thrust descent continues
instead of issuing an early motor stop.
The raw-ramp approach restores the behavior seen in the successful manual logs
`mocap-assisted-figure8-20260720-085944.csv` and
`mocap-assisted-figure8-20260715-113807.csv`. Safety faults retain their
separate controlled descent path. Review
`auto_land_terminal_active`,
`auto_land_terminal_progress`, and `auto_land_terminal_duration_s` with the
return-home time in the next `F` log.

## F And G Mission Parity

`F` and `G` enter the same autonomous mission setup. Both use the same
ready-thrust lift, low-hover handoff, 3 ft settle gate, figure-8 profile,
height controller, bank-thrust compensation, path-speed governors,
stale-mocap coast/resume logic, safety-return policy, and landing controller.

The modes differ only in how a mission ends. `F` starts a one-loop terminal
profile during its final `3.0` path-seconds so the target reaches the origin
with zero velocity before the normal return-and-land gate. `G` deliberately
does not apply that profile at each 24-second path wrap: its target is already
position and velocity continuous there, and braking would create a visible snag
once per loop. Pressing `G` a second time leaves the moving target immediately,
then uses the same stationary-target return-to-origin and landing sequence.

## Fault Return Policy

Every automatic fault and `Q` / Esc request now uses the locked mission origin
as its safety-return target. With fresh mocap, the controller holds the
currently observed height, returns to the origin with the limited safety-return
authority, then performs the existing controlled safety descent there. Fresh
contact at or below `3 mm` above the recorded ground, with vertical speed no
greater than `0.10 m/s`, now uses the same immediate motor-stop confirmation as
a normal return. The `20260806-163845` safety landing exposed the previous gap:
it reached `0.0003 m` height with `27059` raw thrust because the contact check
excluded `safety_descent_active`. The check now includes a completed safety
return, but remains disabled while mocap is stale or the craft is still moving
toward the origin. The `20260805-092916` failure reacquired at `0.296 m` but
skipped its return under the old `0.45 m` height gate; the gate is now `0.25 m`,
so that same recovered case will return before descending.

The only exception is an active mocap loss or a confirmed height below `0.25 m`:
the controller must not command a blind lateral move or fly back across the
cage essentially at ground level. In that case it uses the local controlled
safety descent. Space remains a deliberate immediate motor cut and never
attempts a return.

## Fast-Controller Experiment (Pending Flight Validation)

`src/aimslab/crazyflie-clients-python/src/aimslab/examples/mocap_one-button_figure8_fast.py`
is an experimental speed branch. It retains the locked autonomous route, all
measured cage bounds, the mapped lower positive-X mocap dropout protection,
the top-right turn cap, terminal approach, height hold, and the return-to-origin
safety policy documented above. The manual assisted script remains unchanged.

The experiment adds deliberately local changes:

- The asymmetric X bias now uses `smoothstep(sin(2*phase)^2)` rather than a
  raw squared sine. It preserves the center crossings and the exact `+3.90 m`,
  `-2.90 m`, and `+/-2.70 m` route extrema, while reducing the analytic peak
  curvature of the forward lobe from about `2.24 1/m` to `1.93 1/m`.
- A 20-degree combined-tilt cap, 1.30x speed cap, and 2.20/2.80 m/s^2 target
  acceleration/braking are available only in path windows 0.90-1.90 s,
  8.50-9.25 s, 11.50-12.90 s, and 16.05-16.50 s. Each window has a 0.20 s
  smooth fade. The wide center-to-lower-lobe window can use a 1.50x cap; the
  short post-coverage window uses 1.40x; the earlier windows remain at 1.30x.
- The high-authority overlay requires fresh mocap, no descent or terminal
  approach, height at least 0.65 m, path projection error at most 0.15 m,
  and at least 1.00 m planning-inset clearance. It enters only at 0.30 m or
  less target error and remains active up to 0.34 m, preventing one-sample
  gate chatter while staying below the normal 0.42 m slowdown governor.
  Failing any other gate returns the current command to the proven 16-degree
  / 1.40 / 1.80 baseline immediately.
- The figure-8 height compensator anticipates the tilt implied by current path
  curvature and target speed. It takes the larger of that estimate and the
  previously sent attitude, remains capped by the existing 4000-raw thrust
  limit, and never changes return, landing, stale-mocap, or safety descent
  behavior.
- Target-velocity feedforward blends from the baseline 0.70 to 0.90 only while
  high authority is active. The `0.90` value is never used in the frozen
  top-right turn, coverage approach, terminal approach, return, or landing.
- The autonomous ready-thrust ramp is 4500 raw/s, up from 3500 raw/s. It still
  targets the same 34000 raw value and retains the existing climb-rate guard,
  height gates, rolling-start cap, and 3 ft controller.
- The upper-left wall-parallel transit has a separate, fresh-mocap-only
  `5.05-7.35 s` planning-floor experiment. It lifts only the planning-inset
  floor from `1.05x` toward `1.50x`; it does not alter the hard-corridor,
  tracking-error, stale-mocap, or safety-return governors. The floor is active
  only above `0.75 m`, at or below `0.30 m` target error and `0.10 m` path
  projection error, with at least `0.25 m` physical cage clearance, and only
  after the target's outward local-Y speed is at most `0.30 m/s`. Any stale or
  degraded current sample immediately restores the ordinary planning governor.
- The lower-side post-coverage transit has a separate `17.25-19.10 s` floor
  that rises toward `1.60x` only with fresh mocap, height at least `0.80 m`,
  target error at most `0.30 m`, projection error at most `0.10 m`, and at
  least `0.60 m` physical cage clearance. It remains inactive while the target
  still moves outward toward the physical right wall, preserving the mapped
  positive-X coverage approach and all hard-corridor behavior.

`flight_logs/autonomous-figure8-20260811-102412.csv` completed normally with
no stale or safety rows after the left-transit improvement. Its lower recovery
section had `0.29 m` mean target error, `0.09 m` maximum projection error,
`0.75 m` minimum hard-corridor clearance, and only `6.9 deg` peak combined
tilt. The next isolated change extends that same fresh-only lower-side window
from `17.50-18.80 s` to `17.25-19.10 s` and raises its planning floor from
`1.40x` to `1.60x`; no corridor, error, dropout, stale-recovery, terminal,
landing, or safety threshold changes.

`flight_logs/autonomous-figure8-20260813-091013.csv` showed the remaining
left-side delay was a real `0.71 s` stale interval, not a cage or tracking
governor. The final fresh entry at path `5.74 s` carried `1.57 m/s` scheduler
speed; the fresh re-lock projected to path `6.21 s` with only `0.051 m`
residual, but exceeded the generic `0.40 s` fast-rejoin limit and restarted at
zero. A left-gap-specific handoff now applies only for stale entries in
`5.55-5.95 s`, only after a fresh forward re-lock within `0.10 m`, and only up
to `0.85 s` stale. It seeds at `80%` of its saved speed, capped at `1.25 m/s`.
It does not change blind commands, the `1.20 s` coast, corridor/error limits,
or any stale safety deadline. The CSV records both left-gap eligibility and
activation fields for the next validation.

`flight_logs/autonomous-figure8-20260813-091730.csv` completed with no stale
or safety rows and reduced the figure-8 wall time to `23.99 s`. It left three
fresh-only straight-transit margins that do not justify changing any turn cap:
the upper-left wall-parallel section had `0.019 m` mean projection error and
`3.5 deg` mean predictive tilt, the open center/lower entry had `2.25 m`
minimum clearance with only `2.7 deg` peak predictive tilt, and the lower
recovery section had at most `0.057 m` projection error with `0.75 m` minimum
clearance. The next test raises only their existing live-gated profiles:
upper-left planning floor `1.50x -> 1.60x`, center/lower high-authority
multiplier `1.50x -> 1.60x`, and lower recovery planning floor `1.60x ->
1.70x`. The upper positive-X turn and back-side exit are deliberately frozen:
they reached `0.46 m` and `0.51 m` target error respectively, so they are not
valid speed-up candidates. All height, error, clearance, fresh-mocap, route,
stale, and safety gates remain unchanged.

The following aggressive transit-only experiment raises the same guarded
profiles to upper-left `1.75x`, open center/lower `1.75x`, and lower recovery
`1.85x` (the existing nominal ceiling). It does not widen a window, permit
blind motion, or alter a turn cap. Each extra profile still exists only while
fresh mocap, altitude, target-error, projection-error, clearance, and
direction-of-motion checks pass on the current control tick.

The `20260813-092916` run completed normally, but its `24.13 s` figure-8 was
not faster than the preceding `23.99 s` run. The phase floors were not the
remaining limiter: the left and lower restricted sections were instead capped
at `2.30 m/s` by the fast-arc profile, while their geometric curvature caps
were `3.03-4.62 m/s` and `2.41-4.24 m/s` respectively. The next aggressive
change raises only that restricted-transit cap to `2.70 m/s`. It applies only
to path phases `5.0-8.5 s` and `17.3-19.1 s`; the left exit still falls to its
lower curvature cap, while upper positive-X turns and the mapped positive-X
coverage approach remain controlled by their separate static caps.

`flight_logs/autonomous-figure8-20260813-093253.csv` also completed normally,
but increasing that cap did not improve its `24.04 s` figure-8 time. The
controller was not cap-limited: the target lead remained at `0.27-0.30 m`,
effectively pinned to the global `0.30 m` carrot, while commanded tilt averaged
only `3-6 deg` in the left, center, and lower straight transits. The next
aggressive experiment raises the carrot only inside those live-gated sections:
`0.45 m` left/lower and `0.50 m` center. It is unavailable for stale mocap,
corners, coverage approaches, terminal approach, low height, insufficient
hard-corridor clearance, projection error above `0.10 m`, or target error
above `0.50 m`; the normal `0.85 m` target-error safety trigger is unchanged.
The CSV records `figure8_transit_lookahead_m` to confirm activation.

`flight_logs/autonomous-figure8-20260813-093700.csv` exposed a left-side
rejoin snag: a `0.1 s` stale event passed the strict fast-rejoin residual gate
and seeded `1.23 m/s`, but the scheduler immediately reprojected against the
newly advanced phase, logged a spurious `2.72 m` residual, and collapsed its
speed. A successful fast rejoin now preserves that accepted projection until a
genuinely new mocap frame arrives before returning to ordinary fresh-mocap
projection. The CSV logs
`mocap_stale_fast_rejoin_progress_hold_active` for confirmation.

The same landing reached the recorded ground plane at `2-4 mm` while descending
at `0.14-0.16 m/s`, but the prior `3 mm` / `0.10 m/s` cutoff missed contact and
allowed the flare to rebound. Normal landing now cuts at `6 mm` only while
still descending at no more than `0.18 m/s`; all return and safety-descent
behavior otherwise remains unchanged.

`flight_logs/autonomous-figure8-20260813-094238.csv` completed with no safety
descent and reduced the figure-8 to `23.53 s`. The left rejoin held correctly
at `1.16 m/s` with no recovery spike, lower-side transit improved to `4.08 s`,
and touchdown cut once at `4 mm` / `-0.176 m/s` before a rebound. The next
aggressive speed experiment uses the unused lateral authority in the live
transit-carrot sections: `1.25x` position feedback and full `1.00` target
velocity feedforward. It is active only while the fresh-mocap transit lead is
above the normal `0.30 m`; upper turns, coverage approach, stale handling,
return, landing, and all safety paths keep their existing controller gains.
The CSV records `figure8_transit_position_gain_scale` and
`figure8_transit_velocity_feedforward`.

`flight_logs/autonomous-figure8-20260813-094715.csv` reduced the figure-8
further to `22.98 s`, but the upper lobe lost form. The run again showed a
large left-side projection spike (`2.95 m`) after fast rejoin: the first fix
held only a 20 ms control tick, while mocap updates arrive more slowly, so the
same pose was still reprojected on the following tick. The hold now lasts until
`frame_count` advances. This retains the faster transit carrot/gain and only
prevents a duplicate-pose projection from changing the accepted path branch.
- The one-loop terminal path now starts its same matched-velocity cubic ease-out
  `3.0` path-seconds before the origin rather than `2.5`. It still reaches the
  origin at zero target velocity before the existing return and landing gates;
  raw-thrust descent, the flare, touchdown cut, and every safety path are
  unchanged.
- When that `F` terminal hands off to the stationary origin target, a narrow
  fresh-mocap capture keeps the established `16 deg` figure-8 combined-tilt cap
  rather than immediately falling to the general `12 deg` return-home cap. It
  is active only below `0.45 m` home error, below `1.50 m/s` horizontal speed,
  and above the normal full-authority height. This addresses the measured
  terminal residual without changing `G`, safety returns, the return-home
  arrival gate, descent, flare, or motor-cut behavior. The CSV records
  `return_home_terminal_capture_active` for comparison with return time.

The CSV records the active acceleration/braking limits, high-authority gate
state, applied high-authority speed multiplier, both wall-parallel-transit
gates and floors, high-authority angle cap, and predictive tilt. Before treating this as
a baseline, verify that those fields are inactive in the top-right turn,
positive-X dropout corridor, terminal approach, stale rows, and every safety
or return phase; then compare height, path error, and safety status to the
validated autonomous baseline.

## Run Review

After every autonomous flight, review the CSV before changing another setting:

- The controller also prints `[TIMING]` lines after the CSV closes: total
  mission time, controller-phase durations, and fixed first-loop figure-8
  path-section durations. These are measurement markers only and do not alter
  the route or flight controller.
- terminal `stop_reason` and landing phase;
- stale-mocap and safety-descent rows;
- `figure8_width_m`, `figure8_height_m`, and corridor clearance;
- path-clock scale, target error, roll/pitch cap time, and tilt compensation;
- height distribution and vertical speed; and
- return-to-origin and touchdown behavior.

The manual operating guide remains
[`MOCAP_MANUAL_FIGURE8.md`](MOCAP_MANUAL_FIGURE8.md). It is the source for the
shared low-level controller behavior; this document records only the autonomous
mission sequence and its verified expanded-route configuration.
