# Integration — test log

Tests that two or more subsystems work together. There is one test (or more) for every interface listed in TEAM.md section 5. Both owners agree on the test and sign off the result.

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID     | What is tested                                                 | Requirement / interface                                                         | Method | Steps / how                                                               | Expected result                                                  |
| ------ | -------------------------------------------------------------- | ------------------------------------------------------------------------------- | ------ | ------------------------------------------------------------------------- | ---------------------------------------------------------------- |
| INT-01 | Startup self-check locks 0 PWM until motion task notify unlock | `vStartupSelfCheckTask`, `xTaskNotifyGive()`, `vMotionControlTask`              | auto   | Boot app; verify 0 PWM before notify, then motion starts after self-check | 0 ticks before notify; motors respond only after self-check pass |
| INT-02 | S2 + S3 auto-drive cruise and smooth steer (-100..+100) path   | `vAutoDriveTask`, `g_motor_queue`, `motor_set_steer()`                          | auto   | Run cruise (7000 PWM) with steer -100/+100 at 20 ms; check L/R tick split | L/R tick split matches steer sign; no stall fault triggered      |
| INT-03 | S2 + S5 unified 2-bit command decode for 90/180-deg turns      | `PACK_MOTOR_CMD()`, `g_motor_queue`, `motor_is_busy()`                          | auto   | Send LEFT/RIGHT (450 ticks) & UTURN (900 ticks); poll motor_is_busy()     | motor_is_busy() latches high then clears; target ticks reached   |
| INT-04 | Shared GPIO ISR dispatch for encoders, barcode IR, and IMU     | `master_gpio_callback()`, `barcode_ir_isr_handler()`, `imu_shock_isr_handler()` | manual | Trigger PIN_IR_R_BARCODE (27) & PIN_IMU_INT (22) while driving            | Both ISR handlers fire while L/R encoder ticks keep incrementing |
| INT-05 | Stall fault propagation to safety halt and MQTT telemetry      | `g_system_faults`, `vHeartbeatMonitorTask`, `mqtt_enqueue_telemetry()`          | manual | Hold one wheel stopped >=500 ms (25x20 ms); check fault, halt & telemetry | g_system_faults=0x03, PWM=0 halt, telemetry ID 0x02 enqueued     |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-24 | INT-01 | `Smooth turning for line following in the drive task` | | PASS | NIL | No picture or video recorded |
| 2026-11-24 | INT-02 | `Smooth turning for line following in the drive task` | | PASS | NIL | No picture or video recorded|
| 2026-11-24 | INT-03 | `Smooth turning for line following in the drive task` | | PASS | NIL | No picture or video recorded|
| 2026-11-24 | INT-04 | `Smooth turning for line following in the drive task` | | PASS | NIL | No picture or video recorded|
| 2026-11-24 | INT-05 | `Smooth turning for line following in the drive task` | | PASS | NIL | No picture or video recorded|