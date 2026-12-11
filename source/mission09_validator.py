
"""Mission 9 - Offline Mission Pad observation validator.

Read-only validation only.
This module must never connect to or control a Tello drone.
"""

from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Optional


PROGRAM_VERSION = "1.0.0"


@dataclass
class Observation:
    observation_id: str
    mid: int
    x: Optional[float]
    y: Optional[float]
    z: Optional[float]
    timestamp: str
    checkpoint: str
    source: str
    program_version: str


@dataclass
class ValidationResult:
    observation_id: str
    accepted: bool
    reason_code: str
    reason: str


def parse_timestamp(value):
    """Convert an ISO 8601 timestamp to a timezone-aware datetime."""
    try:
        parsed = datetime.fromisoformat(value.replace("Z", "+00:00"))

        if parsed.tzinfo is None:
            return None

        return parsed

    except (ValueError, AttributeError):
        return None


def validate_observation(
    observation,
    config,
    reference_time,
    seen_observation_ids=None,
    expected_checkpoint=None
):
    """Validate one observation without changing or deleting its raw data."""

    if seen_observation_ids is None:
        seen_observation_ids = set()

    # 1. Check required metadata
    if not observation.observation_id:
        return ValidationResult(
            observation.observation_id,
            False,
            "MISSING_ID",
            "Observation ID is missing."
        )

    if observation.observation_id in seen_observation_ids:
        return ValidationResult(
            observation.observation_id,
            False,
            "DUPLICATE",
            "Observation ID has already been processed."
        )

    if observation.checkpoint not in config["expected_pad_ids"]:
        return ValidationResult(
            observation.observation_id,
            False,
            "UNKNOWN_CHECKPOINT",
            "Checkpoint is not defined in the configuration."
        )
    # Check that the observation belongs to the expected checkpoint
    if (
        expected_checkpoint is not None
        and observation.checkpoint != expected_checkpoint
    ):
        return ValidationResult(
            observation.observation_id,
            False,
            "CHECKPOINT_MISMATCH",
            f"Expected checkpoint {expected_checkpoint}, "
            f"received {observation.checkpoint}."
        )

    # 2. Check Mission Pad identification
    if observation.mid == -1:
        return ValidationResult(
            observation.observation_id,
            False,
            "NO_PAD",
            "No Mission Pad was detected. Coordinates are not valid."
        )

    expected_mid = config["expected_pad_ids"][observation.checkpoint]

    if observation.mid != expected_mid:
        return ValidationResult(
            observation.observation_id,
            False,
            "WRONG_PAD",
            f"Expected Pad {expected_mid}, detected Pad {observation.mid}."
        )

    # 3. Check coordinates
    coordinates = (observation.x, observation.y, observation.z)

    if any(value is None for value in coordinates):
        return ValidationResult(
            observation.observation_id,
            False,
            "INCOMPLETE_DATA",
            "One or more coordinates are missing."
        )

    try:
        if not all(
            isinstance(value, (int, float)) and
            not isinstance(value, bool) and
            __import__("math").isfinite(value)
            for value in coordinates
        ):
            raise ValueError
    except (TypeError, ValueError):
        return ValidationResult(
            observation.observation_id,
            False,
            "INVALID_COORDINATES",
            "Coordinates must be finite numeric values."
        )

    # 4. Check timestamp and freshness
    timestamp = parse_timestamp(observation.timestamp)

    if timestamp is None:
        return ValidationResult(
            observation.observation_id,
            False,
            "INVALID_TIMESTAMP",
            "Timestamp is missing, invalid or has no timezone."
        )

    age = (reference_time - timestamp).total_seconds()
    freshness_limit = config["freshness_limit_seconds"]

    if age < 0:
        return ValidationResult(
            observation.observation_id,
            False,
            "FUTURE_TIMESTAMP",
            "Observation timestamp is later than the reference time."
        )

    if age > freshness_limit:
        return ValidationResult(
            observation.observation_id,
            False,
            "STALE",
            f"Observation is {age:.2f}s old."
        )

    # 5. Check source and program version
    allowed_sources = {
        "REAL LOG",
        "HISTORICAL LOG",
        "OFFLINE FIXTURE"
    }

    if observation.source not in allowed_sources:
        return ValidationResult(
            observation.observation_id,
            False,
            "INVALID_SOURCE",
            "Observation source is not recognized."
        )

    if observation.program_version != PROGRAM_VERSION:
        return ValidationResult(
            observation.observation_id,
            False,
            "VERSION_MISMATCH",
            "Observation program version does not match the validator."
        )

    return ValidationResult(
        observation.observation_id,
        True,
        "ACCEPTED",
        "Observation passed individual validation."
    )

def validate_reading_group(observations, config):
    """Check the number and stability of accepted observations."""

    minimum = config["minimum_valid_readings"]
    maximum_dispersion = config["maximum_dispersion_cm"]

    if len(observations) < minimum:
        return ValidationResult(
            "GROUP",
            False,
            "TOO_FEW_READINGS",
            f"Received {len(observations)} valid readings; "
            f"{minimum} required."
        )

    axes = {
        "x": [obs.x for obs in observations],
        "y": [obs.y for obs in observations],
        "z": [obs.z for obs in observations]
    }

    dispersions = {
        axis: max(values) - min(values)
        for axis, values in axes.items()
    }

    unstable_axes = [
        axis for axis, dispersion in dispersions.items()
        if dispersion > maximum_dispersion
    ]

    if unstable_axes:
        return ValidationResult(
            "GROUP",
            False,
            "UNSTABLE_READINGS",
            f"Dispersion exceeds {maximum_dispersion} cm "
            f"on: {', '.join(unstable_axes)}."
        )

    return ValidationResult(
        "GROUP",
        True,
        "GROUP_ACCEPTED",
        f"{len(observations)} readings accepted. "
        f"Dispersion: {dispersions}."
    )



def check_reference_frame(pad_orientation, room_reference):
    """Check whether global coordinate conversion is justified."""

    # 1. Check Pad orientation
    if pad_orientation is None:
        return ValidationResult(
            "REFERENCE",
            False,
            "MISSING_PAD_ORIENTATION",
            "Only PAD-LOCAL coordinates can be reported."
        )

    if (
        isinstance(pad_orientation, bool)
        or not isinstance(pad_orientation, (int, float))
        or not 0 <= pad_orientation < 360
    ):
        return ValidationResult(
            "REFERENCE",
            False,
            "INVALID_PAD_ORIENTATION",
            "Pad orientation must be a numeric angle between 0 and 360 degrees."
        )

    # 2. Check room reference
    if room_reference is None:
        return ValidationResult(
            "REFERENCE",
            False,
            "MISSING_ROOM_REFERENCE",
            "Only PAD-LOCAL coordinates can be reported."
        )

    if not isinstance(room_reference, dict):
        return ValidationResult(
            "REFERENCE",
            False,
            "INVALID_ROOM_REFERENCE",
            "Room reference must be a structured object."
        )

    required_fields = {
        "units",
        "origin",
        "pad_center",
        "x_axis",
        "y_axis"
    }

    if not required_fields.issubset(room_reference):
        return ValidationResult(
            "REFERENCE",
            False,
            "INCOMPLETE_ROOM_REFERENCE",
            "One or more room reference fields are missing."
        )

    if room_reference["units"] != "cm":
        return ValidationResult(
            "REFERENCE",
            False,
            "INVALID_UNITS",
            "Room reference distances must be expressed in centimetres."
        )

    # 3. Check origin and Pad centre coordinates
    for point_name in ("origin", "pad_center"):
        point = room_reference[point_name]

        if not isinstance(point, dict):
            return ValidationResult(
                "REFERENCE",
                False,
                "INVALID_ROOM_COORDINATES",
                f"{point_name} must contain numeric X and Y coordinates."
            )

        for axis in ("x", "y"):
            value = point.get(axis)

            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not __import__("math").isfinite(value)
            ):
                return ValidationResult(
                    "REFERENCE",
                    False,
                    "INVALID_ROOM_COORDINATES",
                    f"{point_name}.{axis} must be a finite number."
                )

    # 4. Check room axis directions
    if (
        room_reference["x_axis"] != "room_positive_x"
        or room_reference["y_axis"] != "room_positive_y"
    ):
        return ValidationResult(
            "REFERENCE",
            False,
            "INVALID_ROOM_AXES",
            "Room X and Y axis directions are not correctly defined."
        )

    return ValidationResult(
        "REFERENCE",
        True,
        "REFERENCE_VERIFIED",
        "Pad orientation and room reference fields are valid."
    )

def calculate_statistics(accepted_observations, planned_attempts):
    """Calculate statistics from valid observations only."""

    import statistics

    valid_count = len(accepted_observations)

    if planned_attempts <= 0:
        raise ValueError("Planned attempts must be greater than zero.")

    if valid_count == 0:
        return {
            "valid_count": 0,
            "planned_attempts": planned_attempts,
            "recognition_rate_percent": 0.0,
            "median_x": None,
            "median_y": None,
            "median_z": None,
            "dispersion_x": None,
            "dispersion_y": None,
            "dispersion_z": None,
        }

    axes = {
        "x": [obs.x for obs in accepted_observations],
        "y": [obs.y for obs in accepted_observations],
        "z": [obs.z for obs in accepted_observations],
    }

    medians = {
        axis: statistics.median(values)
        for axis, values in axes.items()
    }

    dispersions = {
        axis: max(values) - min(values)
        for axis, values in axes.items()
    }

    recognition_rate = (valid_count / planned_attempts) * 100

    return {
        "valid_count": valid_count,
        "planned_attempts": planned_attempts,
        "recognition_rate_percent": round(recognition_rate, 2),
        "median_x": medians["x"],
        "median_y": medians["y"],
        "median_z": medians["z"],
        "dispersion_x": dispersions["x"],
        "dispersion_y": dispersions["y"],
        "dispersion_z": dispersions["z"],
    }