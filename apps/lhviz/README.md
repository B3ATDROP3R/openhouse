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
Gyro clipping, invalid samples, backwards timestamps and gaps over 100 ms restart
calibration. Accelerometer clipping suspends tilt feedback and bias learning while
valid gyro samples continue to integrate. Accelerometer feedback can mistake sustained acceleration for tilt.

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

### Experimental bias correction during motion

Add `--motion-bias` to a live or replay command to try a temporary correction
alongside rest calibration. Repeat the same replay without the flag to compare.
The filter smooths acceleration in world space over 0.3 seconds and uses the
tilt relative to gravity to estimate a small gyro error in the sensor frame.
It uses no Lighthouse poses. It cannot observe heading around gravity, and
sustained linear acceleration can resemble tilt and increase drift.

The correction is capped at 0.0015 rad/s and decays faster once rest is
confirmed. Clipped acceleration and sample intervals above 25 ms suspend
updates. The extra CSV columns `motion_x`, `motion_y`, `motion_z` give the
bias subtracted after gyro calibration in rad/s. The regular bias columns
remain in raw sensor axes. This option is incompatible with `--fixed-bias`.

## Adaptive accelerometer weighting

Try `--adaptive-accel` with a live session or replay. This replaces the
low-speed tilt correction and leaves gyro bias estimation unchanged.
For an isolated comparison, replay the same capture with the same gyro
profile, toggling only this option. Leave `--motion-bias` off for both runs.

The estimator averages acceleration in a Y-up frame with a one-second time
constant. Short-term variation and departure from gravity reduce its weight.
Large disturbances suspend tilt feedback. Clipping or intervals over 25 ms
also clear the acceleration history. The gyro still drives rotation at full
sample rate. Sustained acceleration can still resemble tilt, and gravity
cannot correct heading. No optical pose enters this filter.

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

## Optional per-device gyro calibration

Use a recording with a stable optical reference and a single continuous alignment.
Start with 15 seconds at rest, rotate around all three axes for 30–60 seconds
while keeping the sensors visible, then set the device down for at least 15 seconds.
Keep a second recording for validation. Substitute your serial and room map below.

```sh
lhviz --fast --replay training/input.lhraw --room roommap.json \
  --optical-reference LHR-XXXXXXXX --imu-log training.csv
python3 tools/fit_gyro.py training.csv LHR-XXXXXXXX profile.json
lhviz --imu --gyro-profile profile.json
```

The fitter uses NumPy. Feed it an uncorrected log (omit --gyro-profile).
It compares relative orientation changes over overlapping half-second windows.
The robust least-squares fit estimates small scale and cross-axis corrections
and a timing term to reduce sensitivity to latency. Only the correction matrix
is saved. Use --diagonal on the Python command for scale only.

The JSON maps a device serial to a 3 by 3 matrix in row order. After subtracting
the gyro bias, the native viewer multiplies the body rate vector by this matrix.
A matching card shows Calibrated. Unlisted devices keep their original rates.
No calibration is written to a device, the room map or the SteamVR driver.

Compare the second recording with and without --gyro-profile, using identical
replay and reference options and separate CSV files. Check both movement
error and residual yaw after setting the device down. Discard fits that fail
to generalize. The coefficients are empirical and can include effects of
sampling and optical tracking as well as sensor errors.

## Refining clock alignment and integrated rotation

For each training run, pair **imu.csv** from lhcapture with the optical-only
lhviz log from that exact recording. Use multiple motion sequences, one
continuous alignment per run, all axes, and an initial still period long
enough to establish tracking. The fitter rejects clipped gyro data. When only acceleration clips, the
replay skips that acceleration measurement and integrates the valid gyro.
Reserve another run for validation.

```sh
cmake --build build --target lh_gyro_replay
python3 tools/refine_gyro.py build/lh_gyro_replay.so profile.json LHR-XXXXXXXX refined.json \
  --capture first/imu.csv first-optical.csv --capture second/imu.csv second-optical.csv
lhviz --imu --gyro-profile refined.json
```

Use the module path for your platform. This optional NumPy tool loads the
locally built module to run the viewer's estimator at the full sample rate.
It uses small perturbations to estimate how each coefficient and a constant
delay affect orientation throughout motion, and fits both with a robust loss.
The output maps the serial to an object containing matrix and delay_ms.
Older matrix-only profiles have zero delay.

A positive delay means a sample reports motion sensed earlier. The viewer
subtracts the delay from buffered orientation timestamps before interpolating
at a reference time. This does not change integration intervals, extrapolate
future poses, or correct accumulated yaw. The local quaternion in the CSV
is still indexed by the original sample time. The fitted offset is relative
to the particular reference pipeline and can include reference latency.

### Validating and combining device profiles

Rebuild `lh_gyro_replay` after changing the estimator or replay interface.
Use `--adaptive-accel` if you plan to use that option in the viewer.
The validation recording must be separate from every training run.
For example, to add one device to a file of existing profiles:

```sh
python3 tools/refine_gyro.py build/lh_gyro_replay.so profile.json LHR-XXXXXXXX combined.json \
  --capture training/imu.csv training-optical.csv --adaptive-accel \
  --validate check/imu.csv check-optical.csv --merge existing.json
lhviz --imu --adaptive-accel --gyro-profile combined.json
```

The optional `--merge` reads the other serials unchanged. The selected serial
gets the new fit and the output must be a new file. The optional `--validate`
reports orientation errors for the original rates, matrix alone, and matrix
with delay. Each uses the same bias and tilt settings. The report uses the
first second of aligned poses to establish a common frame, scores motion above
20 degrees/s and reports absolute yaw 10–15 seconds after the last movement.
It never adjusts the fit. Check for optical gaps and outliers before interpreting
these results. Repeat with several movements before relying on a profile.

## Accelerometer profiles and six-position wizard

Run the NumPy profile manager from the source tree. Each change writes a new
JSON file, preserving per-serial gyro matrices and delays. Omit `--profiles`
to start with identity gyro corrections. Import checks the matching device
configuration first, then the recording's Lighthouse database.

```sh
python3 tools/imu_profiles.py --profiles combined.json --output saved.json import training LHR-XXXXXXXX
python3 tools/imu_profiles.py --profiles saved.json list
python3 tools/imu_profiles.py --profiles saved.json --output measured.json wizard holds/imu.csv LHR-XXXXXXXX
lhviz --imu --gyro-profile measured.json --adaptive-accel --vibration-guard
```

Use a dedicated lhcapture recording for the wizard. Hold the device supported
for 3–4 seconds on each of six sides, including opposite directions. Add
diagonal orientations for better coverage, particularly on rounded shells.
The fit uses gravity magnitude, so the shell need not align with the IMU.
Avoid vibration, sliding, or sustained acceleration. The wizard accepts
distinct low-motion intervals of at least 0.55 seconds and checks coverage,
conditioning and residuals. With `wizard --follow` it reads a growing CSV and
stops on the first valid fit. Without that option it uses the whole file.
Multiple serials can be listed. Use `remove SERIAL` with a new output path to
drop one device from a multi-device file.

The viewer applies (raw acceleration minus acc_bias) times acc_scale per
axis before tilt, startup and rest estimation. Bias is in m/s². Gyro-only
files still work. Use a separate movement recording to compare saved and
measured profiles. A fit from only six orientations can overfit noisy holds.

The optional vibration guard detects rapid reversing acceleration changes,
suspends gravity feedback and bias learning through a short quiet period,
and rejects rest windows with a sudden shift in gravity direction. Gyro
integration continues. The CSV adds an `accel_hold` flag when the guard is
enabled. A hold can also follow clipping or a long sample interval. This flag is independent of accelerometer calibration.
Use identical replay options and toggle one change at a time. The offline
gyro fitter does not model the guard or accelerometer profiles. Fit gyro
first and validate the combined settings in the viewer.

## Independent tilt and automatic Lighthouse assistance

`--split-tilt` selects an independent six-axis experiment inspired by the
gyro and inclination separation in [Laidig and Seel's VQF paper](https://arxiv.org/abs/2203.17024).
It shares startup calibration, stationary bias estimation and rate integration
with the standard viewer. It smooths acceleration in the gyro-only frame with
two cascaded low-pass stages, then adjusts a separate inclination quaternion.
It has no magnetic input or absolute heading. This is a simplified experiment
with its own filter constants. Choose either this or `--adaptive-accel`.

`--lighthouse-assist` maintains a temporary rotation offset for each device.
The cyan model uses that offset. The original IMU estimate stays independent
and the viewer reports both errors. After initial alignment, new offsets need
150 ms of consistent reference measurements. The correction rate is limited
to 2 degrees/s. Large disagreements above 25 degrees require manual realignment.
Losing light freezes the offset while the IMU continues. Realigning or losing
IMU calibration clears it. The offset is local to this session.

The original CSV columns stay independent. The additional columns are
`assisted_angle_deg`, `assisted_yaw_deg` and `calibration_updates`. Each pose
is scored before its own update, but nearby Lighthouse poses are correlated.
Use `--assist-holdout` in replay to alternate 10 seconds of learning with
10 seconds of frozen correction from the first alignment. The `withheld`
column identifies the frozen samples. The reference keeps tracking during
these windows, so this simulates losing assistance only.

```sh
for mode in adaptive-accel split-tilt; do
  lhviz --fast --replay test/input.lhraw --room roommap.json --optical-reference LHR-XXXXXXXX \
    --gyro-profile combined.json --lighthouse-assist --"$mode" --imu-log "$mode.csv"
done
lhviz --fast --replay test/input.lhraw --room roommap.json --optical-reference LHR-XXXXXXXX \
  --gyro-profile combined.json --adaptive-accel --assist-holdout --imu-log held.csv
python3 tools/compare_fusion.py test/imu.csv LHR-XXXXXXXX adaptive-accel.csv split-tilt.csv held.csv
```

The comparison uses shared reference times, checks matching optical poses
and reports median and 95th percentile movement error above 20 degrees/s.
The holdout row scores only withheld motion. Post-motion yaw is median absolute
yaw 55–60 seconds after the last motion. Gaps and isolated optical outliers
can make results unreliable. Check against the standard reference as well.

### Automatic persistent calibration

Use optical-only logs from independent recordings with the same serial.
The tool fits a gyro matrix and delay across the training runs, applying
any accelerometer profile first. It uses adaptive acceleration weighting.
Use a separate check recording for selection and a further untouched test
recording to measure performance.

```sh
python3 tools/auto_imu.py build/lh_gyro_replay.so proposed.json LHR-XXXXXXXX \
  --profiles combined.json --train first/imu.csv first-optical.csv \
  --train second/imu.csv second-optical.csv --check check/imu.csv check-optical.csv
```

A fit needs at least 0.05 degrees improvement in median moving error or
0.1 degrees in median absolute yaw 10–15 seconds after movement. It keeps
the original if either metric or moving p95 worsens by over 0.05 degrees.
These are experimental selection thresholds. The tool creates a new file
and keeps the other serials. Load the result explicitly with `--gyro-profile`.

### Available telemetry

Doorman's `p` frame carries six signed 16-bit axes, a 32-bit device clock and
an 8-bit sequence number (see `doorman/common/doorman_codec.h`). The host
derives clipping bits from the raw axes. No temperature or magnetic field
is decoded here. Battery and charging state, radio signal, loss and optical
coverage are separate live session data (see `include/lh/telemetry.hpp`).
The raw IMU CSV does not contain them. The radio MCU's die temperature would
not be a direct measurement of the IMU. There is no thermal correction in
these experiments.
