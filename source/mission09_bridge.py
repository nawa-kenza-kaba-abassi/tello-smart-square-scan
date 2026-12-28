
"""Mission 9 - Tello telemetry to Mission Pad validator."""

import json
import uuid
import threading
from dataclasses import asdict, is_dataclass
from datetime import datetime, timezone
from pathlib import Path

from mission09_validator import (
    Observation,
    PROGRAM_VERSION,
    validate_observation,
    validate_reading_group,
    calculate_statistics,
)


class Mission09Bridge:

    def __init__(self, checkpoint="START"):
        root = Path(__file__).resolve().parent.parent

        config_path = (
            root / "offline_tests" / "mission_9"
            / "mission09_config.json"
        )

        with config_path.open(encoding="utf-8") as f:
            self.config = json.load(f)

        if checkpoint not in self.config["expected_pad_ids"]:
            raise ValueError(f"Unknown checkpoint: {checkpoint}")

        self.checkpoint = checkpoint
        self.output_dir = root / "evidence" / "mission09"

        self.lock = threading.Lock()
        self.active = False
        self.seen_ids = set()
        self.observations = []
        self.results = []
        self.accepted = []
        self.planned_attempts = 0
        self.last_received = None
        self.run_id = str(uuid.uuid4())

    def start(self):
        with self.lock:
            self.active = True

    def on_telemetry(self, data, received_time):
        with self.lock:
            if not self.active or received_time == self.last_received:
                return

            self.last_received = received_time
            self.planned_attempts += 1

            try:
                mid = int(data.get("mid", -1))
            except (TypeError, ValueError):
                mid = -1

            coordinates = {}
            for axis in ("x", "y", "z"):
                try:
                    coordinates[axis] = float(data[axis])
                except (KeyError, TypeError, ValueError):
                    coordinates[axis] = None

            observation_id = str(uuid.uuid4())

            observation = Observation(
                observation_id=observation_id,
                mid=mid,
                x=coordinates["x"],
                y=coordinates["y"],
                z=coordinates["z"],
                timestamp=datetime.now(timezone.utc).isoformat(),
                checkpoint=self.checkpoint,
                source="REAL LOG",
                program_version=PROGRAM_VERSION,
            )

            result = validate_observation(
                observation,
                self.config,
                datetime.now(timezone.utc),
                self.seen_ids,
                expected_checkpoint=self.checkpoint,
            )

            self.seen_ids.add(observation_id)
            self.observations.append(observation)
            self.results.append(result)

            if result.accepted:
                self.accepted.append(observation)

    def stop(self):
        with self.lock:
            self.active = False

            statistics = calculate_statistics(
                self.accepted,
                self.planned_attempts,
            )

            group_result = (
                validate_reading_group(self.accepted, self.config)
                if self.accepted else None
            )

            report = {
                "run_id": self.run_id,
                "checkpoint": self.checkpoint,
                "expected_mid": self.config["expected_pad_ids"][self.checkpoint],
                "planned_attempts": self.planned_attempts,
                "observations": [
                    asdict(o) for o in self.observations
                ],
                "validation_results": [
                    asdict(r) for r in self.results
                ],
                "group_validation": (
                    asdict(group_result)
                    if is_dataclass(group_result)
                    else group_result
                ),
                "statistics": (
                    asdict(statistics)
                    if is_dataclass(statistics)
                    else statistics
                ),
            }

        self.output_dir.mkdir(parents=True, exist_ok=True)

        path = self.output_dir / f"M9_{self.run_id}.json"

        with path.open("w", encoding="utf-8") as f:
            json.dump(report, f, indent=4, ensure_ascii=False)

        return path
