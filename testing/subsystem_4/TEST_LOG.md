# Subsystem 4 — test log

**Subsystem:** IMU Terrain Monitor (MPU6050)  ·  **Student ID:** <student ID>  ·  **Code:** `app/subsystem_4/`

See `testing/README.md` for how to run tests and record results.

## Requirements under test

| Req | Requirement |
|---|---|
| R1 | Calibrate the IMU before it starts reporting readings |
| R2 | Detect tilt |
| R3 | Detect humps and report the peak hump height |
| R4 | Classify motion (stationary, accelerating, turning left/right, climbing, descending, lifted) |
| R5 | Detect lifted / overturned, signal end of run, and stop the motors |
| R6 | Report turn rate and motion events in telemetry |

**Sample ramp:** 3°, 10 cm up and 10 cm down, about 1 cm high.

## Test cases

Define a test here before running it. Test IDs never change and are never reused.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S4-U01 | IMU calibrates at start-up | R1 | manual | Place the car on flat ground and power it on. Keep it still until the self-check passes. | Serial shows `IMU calibrated (car level)`. After GO, the heartbeat `Pitch` reads about 0° on flat ground. |
| S4-U02 | Tilt is detected | R2 | manual | Drive the car over the 3° ramp. | `Pitch` rises to about 3° on the ramp and returns to about 0° after it. |
| S4-U03 | Hump and peak height are detected | R3 | manual | Drive the car straight over the 3° ramp. | The hump is detected and `MaxHump` shows about 10 mm. |
| S4-U04 | One-wheel hump is detected | R2, R3 | manual | Drive the car so only the right wheels go over the hump. | The hump is detected and `MaxHump` shows about 6–10 mm. |
| S4-U05 | Motion is classified | R4 | manual | Let the car run its course and watch the event in the telemetry. | Driving straight: accelerating. Left turn: turning left. Right turn: turning right. On the ramp: climbing, then descending. |
| S4-U06 | Lift stops the car | R5 | manual | While the car is driving, lift it quickly off the ground, then put it back down. | Motors stop at once, serial shows `[SAFETY-HALT]`, and the car stays stopped until it is power-cycled. |
| S4-U07 | Overturn stops the car | R5 | manual | Power-cycle, let the car drive again, then flip it over. | Same as S4-U06. |
| S4-U08 | Turn rate and events are reported | R6 | manual | Watch the IMU telemetry while the car drives and turns. | The turn rate goes up during turns, and the event matches what the car is doing. |

*Method:* **manual** = a person observes the result (serial monitor, motors, MQTT client).

## How to run

1. Build the normal `app` image and flash it to the car.
2. Open the USB serial monitor to see the self-check, heartbeat and `[SAFETY-HALT]` lines.
3. For S4-U05 and S4-U08, also connect an MQTT client to the broker and watch the IMU frames (id `0x04`) on topic `se17/telemetry`.
4. Save the serial output to `testing/subsystem_4/logs/YYYY-MM-DD_<what>.txt`, as described in `testing/README.md`.

## Notes

1. **Keep the car level and still at start-up.** The IMU calibrates during the self-check, from power-on until the `[SELF-CHECK 3/5] Subsystem 4 PASS` line. If the car moves or is tilted then, the calibration is rejected and the readings are less accurate.
2. **Telemetry is needed for S4-U05 and S4-U08.** The motion event and the turn rate are only sent over MQTT, not printed on the serial monitor.
3. **The 3° ramp is right at the detection limit.** The hump may not always be detected.
4. **A lift stays latched until the car is power-cycled.** Power-cycle the car between S4-U06 and S4-U07.

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|
| 2026-11-10 | S4-U01 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U02 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U03 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U04 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U05 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U06 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U07 | Zhen Jie | PASS | NIL | No video recorded |
| 2026-11-10 | S4-U08 | Zhen Jie | PASS | NIL | No video recorded |
