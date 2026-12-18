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
