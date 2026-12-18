
# Mission 10 - IMU Error Investigation

## 1. Objective

Investigate an IMU-related command refusal through offline log analysis, simulated command execution and safety-policy validation.

The mission focuses on:
- Detecting explicit IMU refusal messages in CSV logs.
- Distinguishing IMU refusals from command timeouts.
- Simulating command responses using an offline Mock SDK.
- Preventing unsafe movement commands after an IMU refusal or uncertain timeout.
- Documenting the historical incident and its limitations.

## 2. Project Structure

```text
mission_10/
├── fixtures/
│   ├── TC01_normal.csv
│   ├── TC02_imu_refusal.csv
│   ├── TC03_timeout.csv
│   ├── TC04_imu_case_insensitive.csv
│   ├── TC05_missing_column.csv
│   └── TC06_empty.csv
│
├── mission10_imu_log_student.py
├── mock_tello.py
├── mission10_safety.py
└── run_mission10_tests.py
```

## 3. Implementation

### 3.1 CSV Log Analyzer

File: `mission10_imu_log_student.py`

Implements a passive CSV investigation tool using Python's `csv` module.

Features:
- Detects "No valid imu" messages, regardless of letter case.
- Extracts timestamps and associated commands.
- Counts matching events.
- Handles missing files and missing CSV columns.
- Supports UTF-8 and CP1252 encoded files.
- Keeps the root-cause status as `UNRESOLVED`.

The analyzer does not modify source logs or attempt to determine the physical root cause.

### 3.2 Offline Mock SDK

File: `mock_tello.py`

A self-designed simulator that reproduces command-response scenarios without connecting to a real Tello drone.

It records:
- Commands sent.
- Commands blocked by the safety policy.
- Command responses.
- Execution status and reasons for blocked commands.

No network communication or real drone control is performed.

### 3.3 Safety Policy

File: `mission10_safety.py`

Implements a safety state machine with three states:

| State | Description |
|---|---|
| READY | Commands can be processed normally. |
| IMU_FAULT | An explicit IMU refusal has been detected. |
| TIMEOUT | A previous command timed out and its outcome is uncertain. |

After an IMU refusal or timeout, subsequent movement commands are blocked.

The two error states remain distinct. No automatic retry is performed.

## 4. Test Cases

### 4.1 CSV Analyzer Tests

The six synthetic fixtures cover:

| Test | Scenario | Expected result |
|---|---|---|
| TC01 | Normal CSV log | No IMU refusal detected |
| TC02 | Explicit IMU refusal | Refusal detected |
| TC03 | Command timeout | Not classified as IMU refusal |
| TC04 | Uppercase IMU refusal | Refusal detected |
| TC05 | Missing response column | Error reported |
| TC06 | Empty CSV | No events detected |

### 4.2 Safety Policy Tests

Six additional unit tests verify:

- Normal commands are accepted.
- An IMU refusal activates the safety lock.
- Blocked commands are recorded.
- A timeout remains distinct from an IMU refusal.
- Movement is blocked after a timeout.
- No automatic retry occurs after an IMU refusal.

## 5. Running the Tests

Run the following command from the repository root:

```powershell
python -m unittest discover -s .\offline_tests\mission_10 -p "run_mission10_tests.py" -v
```

### Validation Results

- CSV analyzer: 6/6 PASS
- Safety policy: 6/6 PASS
- Total: 12/12 PASS

All tests were successfully executed offline on 18 December 2026.

The six CSV fixtures are synthetic test data, not historical flight records.

## 6. Historical Incident Analysis

The Mission 10 Student Guide documents an IMU-related refusal during Test 2 on 15 October 2026.

Documented observation:

| Field | Value |
|---|---|
| Date | 15 October 2026 |
| Test | T2 |
| Time | 16:59:54 |
| Event | COMMAND FAILED |
| Command | `cw 90` |
| Response | `error No valid imu` |
| Run ID | NOT RECORDED |

The original historical CSV archive was not distributed to the team.

Consequently, the analysis is based on the information transcribed in the student guide, not on independent inspection of the original CSV files.

The physical root cause remains unresolved.

## 7. Evidence and Reports

The `evidence/mission10/` directory contains:

- `M10_validation_report.txt`: Automatically generated test results.
- `M10_mock_sdk_trace.txt`: Automatically generated offline Mock SDK demonstration trace.
- `M10_historical_analysis.txt`: Historical investigation based on the Student Guide.

These documents describe the offline validation results and the historical incident investigation.

## 8. Safety Limitations

- No real Tello connection was established.
- No physical flight was performed for Mission 10.
- No physical IMU fault was induced.
- The Mock SDK is self-designed and is not the official Tello SDK.
- Synthetic fixtures must not be presented as historical evidence.
- Offline test success does not prove a physical drone correction.
- The historical root cause cannot be confirmed with the available documentation.

## 9. Conclusion

The Mission 10 implementation provides an offline CSV analyzer, a simulated command interface and a safety policy for handling IMU refusals and uncertain command timeouts.

All 12 automated tests passed.

The implementation validates the tested software scenarios while respecting the mission's offline-only constraints.
