# Native IMU comparison

Build the viewer and recorder with the project's viewer and tools options enabled.
Close SteamVR and other USB clients before starting a live session.

```sh
lhviz --imu
lhviz --imu-log live.csv
```

Keep the trackers still for three seconds. Cyan shows IMU orientation in sensor
axes. Amber shows Openhouse's Lighthouse pose before smoothing or prediction.
Both use fixed origins. Moving a tracker without rotating it should leave the
models in place. This diagnostic does not publish poses to SteamVR.

The IMU estimate starts with the mean gyro bias, integrates angular velocity
at the midpoint and uses gravity to correct tilt. It works in the dark with arbitrary starting heading.
Yaw is unconstrained. Slow movement during startup can bias the estimate.
Clipping, invalid samples, backwards timestamps and gaps over 100 ms restart
calibration. Accelerometer feedback can mistake sustained acceleration for tilt.

## Automatic gyro bias

By default, each tracker refines its bias independently. Every two seconds
the filter checks accelerometer and gyro variation and the average rotation
remaining after bias subtraction. A quiet window nudges the bias toward the
measured mean with a six-second time constant. The viewer shows "Rest detected"
after an accepted window. A large movement or sample gap interrupts learning.
The correction only affects future integration. It cannot recover past yaw drift.

The filter cannot distinguish very slow, steady yaw from sensor bias.
The mean-rate limit is 0.0015 rad/s (about 0.086 degrees/s) and total adjustment
is capped at 0.003 rad/s relative to startup. Keep still during calibration.

Use `--fixed-bias` to keep the startup estimate for comparison. The CSV adds
`bias_learning` (last window accepted and no interruption since) and
`bias_x`, `bias_y`, `bias_z` in rad/s, including the startup offset.

## Lighthouse alignment

With light, the viewer waits eight seconds for the reference to settle and
averages the next two seconds of orientation offsets. It applies this fixed
rotation only to the comparison. Realign all sets a new offset on the next
matched pose without changing the IMU estimate. Losing light leaves the offset
intact. During an outage the cyan model continues alone.

## Repeatable recordings

For Lighthouse 2.0 use a new output directory. This requests optical mode 1
on the connected wireless devices. Use --imu-test for passive capture instead.

```sh
lhcapture trial --seconds 320 --imu-lh2
lhviz --imu --replay trial/input.lhraw --room roommap.json
lhviz --fast --replay trial/input.lhraw --room roommap.json --imu-log auto.csv
lhviz --fast --replay trial/input.lhraw --room roommap.json --fixed-bias --imu-log fixed.csv
```

Use a room map for the room in which the recording was made. Fast replay with
a CSV and no screenshot runs without a window. The normal Lighthouse solver
also uses inertial measurements. To check against only optical observations,
append `--optical-reference LHR-XXXXXXXX` for each relevant serial during replay.
This reference can be much noisier, particularly with partial visibility.

The CSV samples each device at about 50 Hz. Times are device seconds.
The first quaternion (w,x,y,z) is local IMU orientation at device_s. For a
usable reference, imu_* is the interpolated, aligned estimate at reference_s
and lh_* is the reference at that time. A reference must have optical support
within 50 ms of filter time and be within 250 ms of the current sample.
Blank comparison fields indicate unavailable data. Each new alignment
increments segment. Compare within a segment only.

Angle is the shortest 3D rotation between poses. Yaw is the signed twist of
the difference about world Y. Both are in degrees. Compare averages over a
few seconds at rest, check for gaps and report motion separately. The angle
includes optical noise and alignment error as well as inertial drift.
