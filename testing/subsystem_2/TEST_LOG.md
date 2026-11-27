# Subsystem 2 — test log

**Subsystem:Motor & PID Driver 2**  ·  **Student ID: 2502399**   ·  **Code:** `app_program/subsystem2/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID     | What is tested                                                  | Requirement / interface                                                | Method | Steps / how                                                                                            | Expected result                                                  |
| ------ | --------------------------------------------------------------- | ---------------------------------------------------------------------- | ------ | ------------------------------------------------------------------------------------------------------ | ---------------------------------------------------------------- |
| S2-U01 | Forward straight cruise with PID balance and positive L/R ticks | `g_motor_queue`, `motor_get_left_ticks()`, `motor_get_right_ticks()`   | auto   | `motor_pid_driver_test.c` (TEST 1/5): FWD at 7000 PWM, steer=0, 2000 ms; check L>0, R>0, no stall      | `[PASS] TEST 1: Both motors moved forward at DRIVE_CRUISE_PWM.`  |
| S2-U02 | Smooth steer differential (+/-100) and continuous search pivots | `motor_set_steer()`, `g_motor_queue` (`MOT_CMD_LEFT`, `MOT_CMD_RIGHT`) | auto   | `motor_pid_driver_test.c` (TEST 2/5): steer -100/+100 (400 ms) + L/R pivot (800 ms); check L/R split   | `[PASS] TEST 2: Smooth steer differential and search pivots OK.` |
| S2-U03 | Closed-loop 90-deg left and right turns using dual-wheel ticks  | `g_motor_queue` (`TURN_90_TICKS`), `motor_is_busy()`                   | auto   | `motor_pid_driver_test.c` (TEST 3/5): queue 450-tick L then R turn; poll `motor_is_busy()` (<5000 ms)  | `[PASS] TEST 3: Both 90-deg turns finished cleanly.`             |
| S2-U04 | Closed-loop 180-deg U-turn completes within timeout, no stall   | `g_motor_queue` (`UTURN_180_TICKS`), `motor_is_busy()`                 | auto   | `motor_pid_driver_test.c` (TEST 4/5): queue 900-tick U-turn; poll `motor_is_busy()` (<5000 ms)         | `[PASS] TEST 4: 180-deg U-turn finished cleanly.`                |
| S2-U05 | Emergency stop zeroes PWM, resets queue, holds wheels stopped   | `motor_set_raw()`, `g_motor_queue`, `vEmergencyStopMotors()`           | auto   | `motor_pid_driver_test.c` (TEST 5/5): cruise 600 ms, trigger E-stop, wait 400+400 ms; check ticks hold | `[PASS] TEST 5: Motors stopped and held 0 PWM.`                  | |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-10 | S2-U01 | `feat: implement core initialization, subsystem drivers, and system self-check logic` | | PASS | NIL | No picture or video recorded |
| 2026-11-10 | S2-U02 | `feat: implement core initialization, subsystem drivers, and system self-check logic` | | PASS | NIL | No picture or video recorded|
| 2026-11-10 | S2-U03 | `feat: implement core initialization, subsystem drivers, and system self-check logic` | | PASS | NIL | No picture or video recorded|
| 2026-11-10 | S2-U04 | `feat: implement core initialization, subsystem drivers, and system self-check logic` | | PASS | NIL | No picture or video recorded|
| 2026-11-10 | S2-U05 | `feat: implement core initialization, subsystem drivers, and system self-check logic` | | PASS | NIL | No picture or video recorded|