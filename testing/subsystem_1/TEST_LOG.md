# Subsystem 1 — test log

**Subsystem:** Wi-Fi and telemetry  ·  **Student ID:** 2503522  ·  **Code:** `app_program/wifi_telemetry/`

See `testing/README.md` for how to run tests and record results.

## Test cases

Define a test here before running it. Test IDs never change.

| ID | What is tested | Requirement / interface | Method | Steps / how | Expected result |
|---|---|---|---|---|---|
| S1-U01 | Wi-Fi connection can be established | `connect.h` | auto | `wifi_telemetry_test.c` | `[INFO] Connected to <SSID> with IP: <IP>` |
| S1-U02 | Connection to MQTT broker can be established | `telemetry.h` | auto | `wifi_telemetry_test.c` | `[INFO] Connected to broker <IP>:<PORT>` |
| S1-U03 | Client can subscribe to configured topic (test/topic) | `telemetry.h` | auto | `wifi_telemetry_test.c` | `[INFO] Subscribed to topic: <TOPIC>` |
| S1-U04 | Client can publish to broker | `telemetry.h` | auto | `wifi_telemetry_test.c` | `[INFO] Published to broker <IP>:<PORT>` |
| S1-U05 | Client can read published content | `telemetry.h` | auto | `wifi_telemetry_test.c` | `[INFO] Retrieved <DATA> command (topic '<TOPIC>')` |

*Method:* **auto** = `TEST_CHECK` in code, result printed on the console;
**manual** = a person observes the result (LED, scope, meter, phone app…).

## Results

Add a new row for every run. Never edit or delete old rows.

| Date | Test ID | Commit | Tester | Result | Log / evidence | Notes |
|---|---|---|---|---|---|---|
| 2026-11-25 | S1-U01 | `feat(app): implement mqtt command logic in main` | `seen-droid` | PASS | NIL | |
| 2026-11-25 | S1-U02 | `feat(app): implement mqtt command logic in main` | `seen-droid` | PASS | NIL | |
| 2026-11-25 | S1-U03 | `feat(app): implement mqtt command logic in main` | `seen-droid` | PASS | NIL | |
| 2026-11-25 | S1-U04 | `feat(app): implement mqtt command logic in main` | `seen-droid` | PASS | NIL | |
| 2026-11-25 | S1-U05 | `feat(app): implement mqtt command logic in main` | `seen-droid` | PASS | NIL | |
