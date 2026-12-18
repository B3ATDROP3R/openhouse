# Experimental OpenVR IMU fallback

The driver can hold the last tracked point and update orientation independently for selected controllers and trackers. It never changes the headset or estimates steps, floor height or leg motion. The original optical solver continues running and remains the source for room calibration.

On Linux, create `~/.config/lh/imu-fallback.json` before starting the runtime. For example, to restrict the experiment to WiVRn with its SteamVR Lighthouse driver enabled, replace the example serial with your own.

```json
{"host":"wivrn-server","devices":["LHR-EXAMPLE"]}
```

Omitting the host enables the list for every live OpenVR host. Remove the file and restart the runtime to disable it. Optional `imu-profiles.json` uses the viewer's per-serial gyro matrix and accelerometer calibration. The driver integrates live samples on their device clock. The viewer's delay field is for historical matching only.

Leave the devices still for at least three seconds with Lighthouse tracking before testing. After a reference is established, loss of recent optical updates selects IMU rotation. Translation stays fixed at the last tracked head point of the device, accounting for its IMU offset. Returning optical poses blend in over 250 ms. Heading can drift. A disconnect, filter reset or more than 80 ms without samples disarms fallback and restores standard driver behavior until another reference is available.

## Recording

Create an empty file named `record-next-imu` in the same configuration directory to request one local session. The next matching live driver startup consumes it and renames it to `record-imu-started`. A driver restart, even before a game opens, counts as a session. Close the runtime to finish. Check the log for recording errors.

The normal raw USB capture and compressed driver pose log cover **all** Openhouse devices, including controller inputs. Keep these files private. On Linux see `~/.local/share/openhouse/recordings`. Source transitions in the compressed JSON lines include the host timestamp, device serial and source (unarmed, optical, imu, recover or offline). They also appear in `logs/openhouse.txt`. The driver's source selection is visible as avatar motion if the game consumes that tracker. There is no in-game status overlay.

## Comparing position estimates on Linux

Position estimation is experimental and runs outside the game. The driver continues to publish the rotation fallback described above. Set `comparePositions` to true in the fallback JSON, list the three body trackers in `devices`, and use the one-session recording marker. A new `.lhraw.motion.csv` records tracker inputs on the monotonic host clock at up to approximately 110 Hz. Each row contains host seconds, serial, device seconds, IMU ready, optical reference available, world IMU position, world velocity, Lighthouse orientation, independent IMU orientation (both wxyz), calibrated acceleration and angular speed.

Build the headless reader with `g++ -std=c++17 -O2 tools/quest_pose.cpp -lopenxr_loader -o quest_pose`. The comparison process requires Python 3, NumPy, pgrep and a headless OpenXR runtime. Start `python3 tools/record_positions.py local.json` before WiVRn. The local JSON contains the following fields.

- `tundras` lists three unique tracker serials.
- `probe`, `runtime` and `directory` are absolute paths to the pose reader executable, WiVRn OpenXR manifest and Openhouse recordings directory.
- `armed` is the Unix time when recording was requested. Use a fresh value per run.

Keep the trackers still for IMU initialization. Then stand upright for two seconds with two trackers on the feet and one on the hip. The model infers roles by height, learns each foot's resting tracker height and approximates leg reach. It does not distinguish left from right. Walk upright with Lighthouse visibility so horizontal head and hip motion can establish the yaw between coordinate systems. Only actively tracked, recent headset samples are eligible. A reference-space reset or jump restarts alignment.

The `.quest.csv` rows contain monotonic seconds, reference-space epoch, local XYZ in metres and position tracking flag. The `.estimates.csv` file compares holding, velocity decay, damped acceleration integration for 450 ms, headset displacement and a constrained body estimate. The latter includes a simple low-motion foot lock, floor limit and hip-to-foot reach limit. Each tracker starts a new prediction window from an available optical reference after three seconds. Estimates continue through optical loss while samples remain usable. Reference columns stay blank during loss. Compare aligned windows separately from those without headset support. The optical reference is the Lighthouse solver output, which itself uses IMU data.

Use `python3 tools/position_report.py FILE.estimates.csv` for errors by time interval and method. To recompute from saved inputs, run `python3 tools/record_positions.py local.json --replay FILE.lhraw.motion.csv` with its matching `.quest.csv` alongside it. Replay creates a new `.replay.csv` and refuses to overwrite it. Keep recordings and local configuration private.

### Revised shadow model

The position recorder keeps the original columns and appends a second prediction to the same windows. No translation is sent to the VR host. Set the optional local JSON field `headset_tracker` to the serial of a separate tracker rigidly attached to the headset during this recording. Omit it for hip-only alignment. The headset tracker must appear in the driver's device list and motion CSV. No controller or tracker is assumed to be head-mounted automatically.

* `bridge` uses device-time trapezoidal integration with gravity removed in the inertial frame, zero velocity at rest and a 450 ms cutoff.
* `constrained` uses the bridge plus limited head displacement for the pelvis. After sustained rest, a foot can start another short integration on lift. Ground contact uses a local soft floor and hysteresis. The estimated pelvis drives two equal-length leg segments per foot with a 0–150 degree knee flexion range. The leg solver estimates `knee` and limits small reach errors. Corrections are bounded, so the reported foot need not coincide with the projected ankle. Knee direction is ambiguous without a known forward direction. Left/right identity and anatomical accuracy are unverified.
* `quality` flags missing light, settling, implausible jumps, high speed and positions well below the learned floor. These are heuristics. An untrusted anchor disables floor and reach corrections. All available optical measurements remain in the score.
* `heading` and `heading_source` describe the revised model. The original `quest` and `planted` fields still describe the baseline. `locked` describes the revised foot lock. Headset space resets clear predictions and alignment. The mounted tracker fit estimates yaw, translation and mounting offset from paired positions and tracker rotations, requiring sufficient motion and a low fit residual. `mount_error_m` is the discrepancy in metres before updating the fit. The fit can restart on sustained disagreement. Only the yaw at the start of a prediction window guides that window. Without a usable fit the recorder can learn yaw from correlated hip and headset motion. This does not change WiVRn or game playspace settings.

Run `python3 -m unittest discover -s tools -p 'test_*.py'` from the checkout. Use the same serial configuration, motion file and headset trace for repeatable replays. The original and revised positions can be compared using `tools/position_report.py`. A low replay error is not evidence of sustained accuracy during a blackout. For real outages compare the first returning reference separately, accounting for optical settling.

### Native-rate contact replay

This offline experiment needs a completed capture with three body trackers, a separately configured headset tracker, a Quest trace and the matching estimates CSV. It leaves the driver and the armed recording settings alone. Run the following from the checkout with an existing CMake build configured for USB and tools. Choose new output paths and the same IMU calibration JSON used for capture. Use a dash in place of the profiles file if the recording used no profiles.

```sh
umask 077
cmake --build build --target imu_samples
build/imu_samples "$capture" "$profiles" "$hip" "$foot_a" "$foot_b" > "$samples"
python3 tools/replay_contacts.py "$config" "$capture.motion.csv" "$capture.motion.csv.estimates.csv" "$samples" "$new_directory" --start "$start" --end "$end"
```

The configuration contains `tundras` (three serials) and `headset_tracker`. Times are elapsed seconds from the first motion row. Pick a scoring interval within a single Quest reference epoch. The earlier prefix must include standing calibration, some rotational foot motion for pivot fitting, and enough paired headset motion after the last reset for yaw calibration. If the foot contact fit is poorly conditioned, its pivot is null and the model uses a stationary lock. The capture decoder emits host and device time, readiness, independent attitude, corrected acceleration and spin per serial. The replay checks matching device timestamps, orientations and accelerations before integrating the intermediate samples.

The private output directory contains three files.

* `profile.json` records effective tracker heights, stance width, estimated leg geometry, foot mount orientations and contact offsets. These are tracker-space estimates, not anatomical measurements. A single rolling pivot per foot approximates ground contact. Heel and toe are not independently identified.
* `predictions.csv` uses the baseline window starts. The target's optical position after the anchor is reserved for scoring. The `bridge`, `body` and `contact` columns test native-rate integration, personalized geometry and foot contact with no subsequent body tracker optical fixes. The Quest is still available. The `partial` variant can additionally use trustworthy simultaneous optical observations from other body trackers. A peer correction is limited in speed. A static foot should not follow a moving hip.
* `outages.csv` reanchors at the last visible sample before a real gap, scoring only the first returning pose for outages longer than 100 ms and up to three seconds with usable IMU data. Reacquisition may still be settling. The output provides no measurement of the unseen path.

To compare methods, compute the Euclidean distance from each XYZ triplet to `lh` in metres on identical timestamps with a valid reference. Inspect moving and resting frames separately. The observed solver reference also uses IMU data. The model does not measure pressure or estimate a separate knee sensor pose.
