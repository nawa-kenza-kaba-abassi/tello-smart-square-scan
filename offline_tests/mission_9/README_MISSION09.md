# MISSION 9 – MISSION PAD POSITION VERIFICATION

## 1. Objective

Mission 9 aims to verify and analyse the position measurements provided by the Tello EDU Mission Pad detection system.

The objective is to check whether the detected Mission Pad, its position data and the associated reference information are reliable enough to be used for position analysis.

The validator is designed as an **offline, read-only verification tool**.

It does not control the drone and does not modify its flight trajectory.

## 2. Mission Pad identification

The project uses the following Mission Pad identification:

| Checkpoint | Mission Pad ID (`mid`) |
|---|---:|
| START | 1 |
| A | 2 |
| B | 3 |
| C | 4 |

Each Mission Pad has its own local coordinate reference frame.

The coordinates `x`, `y` and `z` represent the drone's position relative to the detected Mission Pad, in centimetres.

The orientation arrow on each Mission Pad defines its local positive X direction.

**Important:** Coordinates measured relative to different Mission Pads cannot be directly compared as room coordinates without verified orientation and room-reference information.

## 3. Software architecture

The Mission 9 offline validation system is organised into three main elements:

- `source/mission09_validator.py`: contains the validation rules, reference-frame checks and statistical calculations.
- `offline_tests/mission_9/mission09_config.json`: contains the validation parameters and expected Mission Pad IDs.
- `offline_tests/mission_9/fixtures/`: contains the JSON test scenarios.

The test runner is:

`offline_tests/mission_9/run_mission09_tests.py`

It loads the fixtures, executes the validation scenarios and generates the validation report.

The generated report is stored in:

`evidence/mission09/M9_offline_validation_report.txt`

## 4. Validation parameters

The current configuration is:

| Parameter | Value | Description |
|---|---:|---|
| Program version | 1.0.0 | Validator version |
| Freshness limit | 2 seconds | Maximum observation age |
| Minimum valid readings | 3 | Minimum number of accepted measurements |
| Maximum dispersion | 5 cm | Maximum permitted coordinate range |

These values are initial software validation thresholds. They are not manufacturer specifications or experimentally established flight accuracy limits.

The dispersion is calculated independently for each coordinate axis using the range between the maximum and minimum values.

## 5. Individual observation validation

Each observation contains:

- Observation ID
- Mission Pad ID (`mid`)
- X, Y and Z coordinates
- Reception timestamp
- Expected checkpoint
- Data source
- Program version

The validator checks:

1. Observation ID availability.
2. Duplicate observation IDs.
3. Checkpoint identification.
4. Consistency between the expected checkpoint and the observation checkpoint.
5. Correct Mission Pad ID.
6. Mission Pad detection (`mid = -1` is rejected).
7. Coordinate completeness and numerical validity.
8. Observation freshness.
9. Data source validity.
10. Program version consistency.

Rejected observations are preserved in the report with their rejection reason.

## 6. Group validation and statistical analysis

After individual validation, accepted observations can be analysed as a group.

The group validation checks:

- Minimum number of valid readings.
- Measurement stability.
- Maximum dispersion on each coordinate axis.

The statistical analysis calculates:

- Number of valid readings.
- Number of planned attempts.
- Recognition rate.
- Median X, Y and Z coordinates.
- X, Y and Z dispersion.

The recognition rate is calculated as:

Valid readings / Planned attempts × 100

Rejected, missing, stale and duplicate observations must remain accounted for in the planned attempts.

Low dispersion indicates measurement repeatability. It does not prove absolute position accuracy.

## 7. Reference-frame verification

The validator checks whether the information required for room-coordinate interpretation is available.

The reference information includes:

- Pad orientation.
- Room origin.
- Pad centre.
- Room positive X direction.
- Room positive Y direction.
- Measurement units.

Three scenarios are covered:

- Missing orientation or room reference: global interpretation is rejected.
- Valid reference information: reference readiness is accepted.
- Invalid room axes: global interpretation is rejected.

**Important limitation:** The current implementation verifies the structure and validity of the reference information. It does not calculate a transformation from Pad-local coordinates to room coordinates.

Unless the physical reference measurements and coordinate transformation are independently established, observations must remain labelled `PAD-LOCAL`.

## 8. Offline test scenarios

Nine test scenarios are implemented.

| Test | Scenario | Expected result |
|---|---|---|
| TC01 | Correct Pad and valid observations | ACCEPT |
| TC02 | Incorrect Mission Pad ID | REJECT |
| TC03 | No Mission Pad detected (`mid = -1`) | REJECT |
| TC04 | Stale and duplicate observations | REJECT |
| TC05 | Insufficient readings or excessive dispersion | REJECT |
| TC06 | Missing Pad orientation and room reference | REJECT GLOBAL CONVERSION |
| TC07 | Valid Pad orientation and room reference | ACCEPT GLOBAL CONVERSION |
| TC08 | Invalid room reference axes | REJECT GLOBAL CONVERSION |
| TC09 | Observation assigned to the wrong checkpoint | REJECT |

All nine scenarios passed during the latest offline execution.

**Latest result: 9/9 tests passed.**

## 9. Safety and operational limitations

The Mission 9 validator is strictly read-only.

It can:

- Read observation records.
- Validate Mission Pad identification.
- Reject invalid or inconsistent measurements.
- Calculate statistical indicators.
- Check reference-frame information.
- Generate reports.

It cannot:

- Take off or land the drone.
- Send flight or movement commands.
- Automatically correct drone movement.
- Modify the flight trajectory using Mission Pad coordinates.
- Establish real-world positioning accuracy from synthetic test data.

The offline validator does not connect to the Tello drone.

Any real flight test requires explicit teacher approval, a suitable test area, an operator, an observer and the required safety measures.

## 10. Data sources and evidence

The current test scenarios use `OFFLINE FIXTURE` data.

These records are synthetic test data. They are not real measurements collected from the drone.

Real flight observations, if authorised and performed, must be stored separately with:

- Test date and location.
- Run ID.
- Expected and detected Mission Pad IDs.
- Raw SDK logs and timestamps.
- Number of planned attempts and valid readings.
- Rejected observations and rejection reasons.
- Corresponding video evidence.
- Statistical analysis.

Offline validation results must never be presented as real flight validation.

If no authorised and documented field test is completed, the mission must be labelled:

`NOT FIELD VERIFIED`

## 11. Execution

From the project root directory, run:

```powershell
python .\offline_tests\mission_9\run_mission09_tests.py
```

The script executes the offline fixtures and generates:

`evidence/mission09/M9_offline_validation_report.txt`

## 12. Current project status

| Component | Status |
|---|---|
| Offline validator | Implemented |
| Configuration file | Created |
| Nine offline fixtures | Created |
| Automated test runner | Implemented |
| Offline validation report | Generated |
| Real Tello data validation | Not yet completed |
| Approved single-Pad flight test | Not yet verified |
| Approved four-checkpoint flight test | Not yet verified |
| Physical room-coordinate transformation | Not implemented |

**Overall status:** Offline software validation completed successfully. Physical Mission Pad verification remains subject to teacher approval and real flight evidence.