# Mocap orientation observer

`mocap_orientation_observer.py` records OptiTrack/VRPN position and quaternion alongside Crazyflie state-estimate attitude, stabilizer attitude, IMU, motor, and battery telemetry. It is observer-only: it does not arm, send setpoints, or change the estimator.

Before capture, remove all propellers and power-cycle the Crazyflie. Keep the craft stationary for a few seconds after connecting. Type `level` and press Enter while it is level to establish the mocap orientation baseline. Then enter descriptive tags for each pose or direction. For this cage test, `front`, `back`, `right`, and `left` are cage-relative labels; the drone can stay facing the cage front during those observations. Use `cw` and `ccw` for the intentional yaw rotations, viewed from above. Type `q` and press Enter to finish. Labels mark time windows; mocap quaternion values provide the measured orientation.

VRPN tracking is intermittent in parts of the cage. The observer does not abort when it starts during a dropout: it continues recording rows, keeps the last received pose with its increasing age, marks `mocap_fresh=0` after 0.30 seconds without a new pose, and resumes marking fresh samples when tracking returns. Exclude stale rows from calculations. If no pose arrives at all, the terminal periodically reports the rigid bodies currently visible.

The CSV keeps both raw VRPN quaternion/Euler angles and angles transformed into the flight script's local world frame. `mocap_delta_*` is relative to the first fresh sample after the `level` tag, even if tracking resumes after a gap. Crazyflie attitude and IMU fields are logged independently with packet ages and device timestamps, so stale or missing telemetry can be excluded during comparison. The state estimate is split across small log blocks to fit the Crazyflie's log packet limit. The output folder also contains a copy of the script and `run_metadata.json` with connection settings and the repository commit.

Run from the project root:

```bash
cd /home/alwin-raj/Desktop/drone/crazyflie-clients-python
.venv-cf312/bin/python mocap_orientation_observer.py
```

The output is created under `flight_runs/orientation_observer/orientation_<UTC timestamp>/`.

## 2026-10-09 Frame Calibration

The capture `orientation_20261009T143148Z/mocap-orientation.csv` held fresh
mocap and Crazyflie telemetry throughout. The labeled opposite motions give
these relative Euler relationships:

- Crazyflie roll follows the change in mocap local yaw.
- Crazyflie pitch follows the negative change in mocap local roll.
- Crazyflie yaw follows the change in mocap local pitch.

The corresponding slopes were 1.02, 0.99, and 0.99 across the six non-level
pose tags. A fixed quaternion frame conversion, with the Crazyflie pitch sign
normalized before comparing orientations, matched the steady pose samples at
0.6 degrees median and 2.0 degrees at the 95th percentile. The fitted
conversion is now used by the height validation, manual figure-8, and
autonomous figure-8 scripts. The automatic 180-degree yaw flip is disabled
because the calibrated yaw now directly matches the Crazyflie heading.

This fit was produced while the local world frame was
`local +X <- raw -Y, local +Y <- raw +X, local +Z <- raw +Z`. When physical
position checks later changed that frame to `(raw +Z, raw +X, raw +Y)`, the
world quaternion also had to change. The current flight scripts compensate the
world factor so the combined world rotation remains consistent with this Oct 9
body fit. Replacing only the position-frame quaternion makes a level drone
appear pitched about 86 degrees and makes its calculated yaw unstable.

These values describe the tested rigid-body placement and coordinate frames.
Rebuild this calibration after moving the markers or redefining the rigid body
in Motive.
