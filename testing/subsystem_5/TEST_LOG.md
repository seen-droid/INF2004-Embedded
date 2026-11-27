# Subsystem 5 — test log

**Subsystem:** Ultrasonic Obstacle Profiling (Buddy 5)  ·  **Student ID:** 2503055  ·  **Code:** `app/subsystem_5/`

See `testing/README.md` for how to run tests and record results.

All S5 unit tests are **auto** checks (`TEST_CHECK`) in `app/subsystem_5/src/obstacle_test.c`.
They exercise the subsystem's PURE logic off-device on the host (no Pico hardware):
each check prints one `[TEST] <ID> PASS|FAIL` line, and the runner ends with
`[TEST] subsystem5 host: <p> passed, <f> failed`. Build and run the host suite:

```sh
gcc -std=c11 -I app/subsystem_5 -I app/subsystem_5/host_stubs \
    -Dmain=obstacle_avoidance_demo_main -c \
    app/subsystem_5/src/obstacle_avoidance.c -o build_host/obstacle_avoidance.o
gcc -std=c11 -I app/subsystem_5 -I app/subsystem_5/host_stubs -c \
    app/subsystem_5/src/obstacle_logic.c -o build_host/obstacle_logic.o
gcc -std=c11 -I app/subsystem_5 -I app/subsystem_5/host_stubs -c \
    app/subsystem_5/src/obstacle_test.c -o build_host/obstacle_test.o
gcc build_host/*.o -o build_host/obstacle_test && ./build_host/obstacle_test
```

## Test cases

The five tests below are the most important: one per Correctness Property, covering
the conversion, the avoidance decision, sensor filtering, servo safety, and the
ranging-timing floor. (The full suite in `obstacle_test.c` has more S5-Uxx checks;
test IDs never change, so dropped ones are simply not listed here.)

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S5-U10 | Property 1 — distance is monotonic non-decreasing in echo_us (more echo time never maps nearer) | `us_echo_to_cm` (reqs 1.1, 2.1) | auto | `obstacle_test.c` → `test_us_echo_to_cm_props` (5000 random pairs) | `[TEST] S5-U10 PASS` |
| S5-U20 | Property 6 — `plan_bypass` picks the higher-clearance side (BYPASS_LEFT iff left strictly > right) | `plan_bypass` (reqs 3.1, 3.2) | auto | `obstacle_test.c` → `test_plan_bypass_props` (all 256×256 pairs) | `[TEST] S5-U20 PASS` |
| S5-U30 | Property 4 — filter returns the consistent cluster value and never a single wild outlier | `filter_samples` (reqs 1.6, 2.2) | auto | `obstacle_test.c` → `test_filter_samples_props` (2000 random cases) | `[TEST] S5-U30 PASS` |
| S5-U50 | Property 5 — clamped (effective) servo angle is always in [30,150] for any request 0..255 | `servo_clamp_angle` (reqs 2.5, 3.11) | auto | `obstacle_test.c` → `test_servo_clamp_props` (exhaustive 0..255) | `[TEST] S5-U50 PASS` |
| S5-U60 | Property 8 — every pair of consecutive HC-SR04 triggers is ≥ 60 ms apart (the cycle floor) | `aim_and_read` cycle floor (reqs 5.3, 5.4) | auto | `obstacle_test.c` → `test_cycle_floor_props` (simulated-clock seams) | `[TEST] S5-U60 PASS` |

## Results

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-27 | S5-U10 | `5ba4200`* | James | PASS | `logs/2026-11-27_unit_host.txt` | Host run via `host_stubs/`; `[TEST] S5-U10 PASS`. *Working tree had uncommitted edits (see note below). |
| 2026-11-27 | S5-U20 | `5ba4200`* | James | PASS | `logs/2026-11-27_unit_host.txt` | `[TEST] S5-U20 PASS`. |
| 2026-11-27 | S5-U30 | `5ba4200`* | James | PASS | `logs/2026-11-27_unit_host.txt` | `[TEST] S5-U30 PASS`. |
| 2026-11-27 | S5-U50 | `5ba4200`* | James | PASS | `logs/2026-11-27_unit_host.txt` | `[TEST] S5-U50 PASS`. |
| 2026-11-27 | S5-U60 | `5ba4200`* | James | PASS | `logs/2026-11-27_unit_host.txt` | `[TEST] S5-U60 PASS`. Full suite: 49 passed, 0 failed. |
