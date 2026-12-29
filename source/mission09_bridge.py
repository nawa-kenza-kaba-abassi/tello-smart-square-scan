"""Mission 9 - Tello state to Mission Pad validator (read-only logger).

This module never sends a command and never touches the drone object.
It only receives state packets that the GUI already decoded.
"""

import csv
import json
import threading
import time
import uuid
from collections import Counter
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

# One attempt = one distinct state packet received inside a window.
ATTEMPT_RULE = "one attempt = one state packet received inside the window"
WINDOW_RULE = "window = the stationary dwell after an acknowledged move or takeoff"
REPEAT_RULE = "repeated = same mid, x, y, z as the previous packet"


def _plain(value):
    return asdict(value) if is_dataclass(value) else value


class Mission09Bridge:

    def __init__(self, checkpoint="START"):
        root = Path(__file__).resolve().parent.parent
        config_path = root / "offline_tests" / "mission_9" / "mission09_config.json"
        with config_path.open(encoding="utf-8") as f:
            self.config = json.load(f)

        if checkpoint not in self.config["expected_pad_ids"]:
            raise ValueError(f"Unknown checkpoint: {checkpoint}")

        self.default_checkpoint = checkpoint
        self.output_dir = root / "evidence" / "mission09"
        self.lock = threading.Lock()
        self.session_no = 0
        self._reset(str(uuid.uuid4()))

    def _reset(self, run_id):
        self.active = False
        self.run_id = run_id
        self.raw = []
        self.windows = []
        self.errors = 0
        self.finalized = False

    # ---- lifecycle -------------------------------------------------

    def start(self, run_id=None):
        """Begin a new recording session (one per drone connection)."""
        with self.lock:
            self.session_no += 1
            self._reset(run_id or str(uuid.uuid4()))
            self.active = True

    def on_telemetry(self, data, received_time):
        """Store one raw state packet. Never raises."""
        try:
            with self.lock:
                if not self.active:
                    return
                if self.raw and received_time == self.raw[-1]["received"]:
                    return
                try:
                    mid = int(data.get("mid", -1))
                except (TypeError, ValueError):
                    mid = None
                row = {
                    "seq": len(self.raw) + 1,
                    "received": received_time,
                    "wall": datetime.now(timezone.utc).isoformat(),
                    "mid": mid,
                    "mid_raw": data.get("mid"),
                    "x": self._number(data.get("x")),
                    "y": self._number(data.get("y")),
                    "z": self._number(data.get("z")),
                    "h": data.get("h"),
                }
                prev = self.raw[-1] if self.raw else None
                row["repeated"] = bool(
                    prev and all(prev[k] == row[k] for k in ("mid", "x", "y", "z"))
                )
                self.raw.append(row)
        except Exception:
            self.errors += 1

    @staticmethod
    def _number(value):
        try:
            return float(value)
        except (TypeError, ValueError):
            return None

    # ---- observation windows ---------------------------------------

    def close_window(self, checkpoint, backdate_s, end=None):
        """Evaluate the packets received in [end - backdate_s, end].

        Called right after an acknowledged move: the drone is stationary for
        the built-in wait, so that wait is the observation window.
        """
        end = time.monotonic() if end is None else end
        start = end - backdate_s
        with self.lock:
            expected_ids = self.config["expected_pad_ids"]
            if checkpoint not in expected_ids:
                raise ValueError(f"Unknown checkpoint: {checkpoint}")

            samples = [r for r in self.raw if start < r["received"] <= end]
            seen, rows, accepted, distinct = set(), [], [], []
            reasons = Counter()

            for r in samples:
                obs = Observation(
                    observation_id=f"{self.run_id}-{r['seq']}",
                    mid=r["mid"] if r["mid"] is not None else -1,
                    x=r["x"], y=r["y"], z=r["z"],
                    timestamp=r["wall"],
                    checkpoint=checkpoint,
                    source="REAL LOG",
                    program_version=PROGRAM_VERSION,
                )
                # Validated at receipt time, so freshness cannot fail here.
                # The real "new update" check is the repeated flag.
                result = validate_observation(
                    obs, self.config, datetime.fromisoformat(r["wall"]),
                    seen, expected_checkpoint=checkpoint,
                )
                seen.add(obs.observation_id)
                if result.accepted:
                    accepted.append(obs)
                    if not r["repeated"]:
                        distinct.append(obs)
                else:
                    reasons[result.reason_code] += 1
                rows.append({
                    **asdict(obs),
                    "mid_raw": r["mid_raw"],
                    "repeated": r["repeated"],
                    "decision": "ACCEPT" if result.accepted else "REJECT",
                    "reason_code": result.reason_code,
                    "reason": result.reason,
                })

            attempts = len(samples)
            index = sum(1 for w in self.windows if w["checkpoint"] == checkpoint) + 1
            window = {
                "checkpoint": checkpoint,
                "window_index": index,
                "expected_mid": expected_ids[checkpoint],
                "attempts": attempts,
                "valid_samples": len(accepted),
                "distinct_valid_samples": len(distinct),
                "repeated_valid_samples": len(accepted) - len(distinct),
                "valid_rate_percent": (
                    round(100 * len(accepted) / attempts, 2) if attempts else None
                ),
                "distinct_valid_rate_percent": (
                    round(100 * len(distinct) / attempts, 2) if attempts else None
                ),
                "rejected_by_reason": dict(reasons),
                "group_validation_all_valid": _plain(
                    validate_reading_group(accepted, self.config)),
                "group_validation_distinct": _plain(
                    validate_reading_group(distinct, self.config)),
                "statistics_all_valid": (
                    calculate_statistics(accepted, attempts) if attempts else None),
                "statistics_distinct": (
                    calculate_statistics(distinct, attempts) if attempts else None),
                "samples": rows,
            }
            self.windows.append(window)
            return window

    # ---- report ----------------------------------------------------

    def stop(self):
        """Stop recording and save the report. Returns the path or None."""
        with self.lock:
            was_active = self.active
            self.active = False
            if self.finalized or (not was_active and not self.raw):
                return None
            self.finalized = True
            report = {
                "run_id": self.run_id,
                "program_version": PROGRAM_VERSION,
                "config": self.config,
                "source": "REAL LOG",
                "coordinate_frame": "PAD-LOCAL",
                "attempt_rule": ATTEMPT_RULE,
                "window_rule": WINDOW_RULE,
                "repeat_rule": REPEAT_RULE,
                "freshness_note": (
                    "Packets are validated when received, so the age check "
                    "passes by construction. Use the repeated flag instead."),
                "field_verification": (
                    "NOT ASSESSED BY SOFTWARE: needs approved flight video, "
                    "lecturer decision and matching logs."),
                "packets_recorded": len(self.raw),
                "logger_errors": self.errors,
                "windows": self.windows,
            }
            raw_rows = list(self.raw)

        stem = f"M9_{self.run_id}_s{self.session_no}"
        self.output_dir.mkdir(parents=True, exist_ok=True)
        path = self.output_dir / f"{stem}.json"
        with path.open("w", encoding="utf-8") as f:
            json.dump(report, f, indent=4, ensure_ascii=False)

        fields = ["seq", "received", "wall", "mid", "mid_raw",
                  "x", "y", "z", "h", "repeated"]
        with (self.output_dir / f"{stem}_raw.csv").open(
                "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()
            writer.writerows(raw_rows)
        return path