
"""
Mock Tello SDK - Mission 3
Simulation hors ligne : aucune communication avec le drone.
"""

import math


class MockTello:
    MIN_DISTANCE = 20
    MAX_DISTANCE = 500
    MIN_ANGLE = 1
    MAX_ANGLE = 360

    def __init__(self):
        self.commands = []
        self.abort = False
        self.flying = False

        # Position estimée : même convention que PositionTracker
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.heading = 0.0

        self.trail = [(0.0, 0.0)]
        self.events = []
        self.last_error = None

    def send(self, command, delay=0):
        """Valide et simule une commande Tello."""

        command = command.strip().lower()

        if not command:
            return self._reject("Empty command")

        self.commands.append(command)
        print(f"[MOCK SEND] {command}")

        parts = command.split()
        verb = parts[0]

        try:
            if verb in ("forward", "back", "left", "right",
                        "up", "down"):
                self._move_command(verb, parts)

            elif verb in ("cw", "ccw"):
                self._rotate_command(verb, parts)

            elif verb == "takeoff":
                if len(parts) != 1 or self.flying:
                    return self._reject("Invalid takeoff")
                self.flying = True
                self.z = 80.0

            elif verb == "land":
                if len(parts) != 1 or not self.flying:
                    return self._reject("Invalid landing")
                self.flying = False
                self.z = 0.0

            elif verb == "speed":
                if len(parts) != 2:
                    return self._reject("Invalid speed")
                speed = int(parts[1])
                if not 10 <= speed <= 100:
                    return self._reject("Speed out of range")

            else:
                return self._reject(f"Unsupported command: {verb}")

        except (ValueError, IndexError) as exc:
                 return self._reject(str(exc) or "Invalid command argument")     

        self.trail.append((self.x, self.y))

        print(
            f"[MOCK POSITION] "
            f"X={self.x:.1f} cm | Y={self.y:.1f} cm "
            f"| Heading={self.heading:.1f}°"
        )
        print("[MOCK REPLY] ok")
        return "ok"

    def _move_command(self, verb, parts):
        if len(parts) != 2:
            raise ValueError("Missing distance")

        distance = int(parts[1])

        if not self.MIN_DISTANCE <= distance <= self.MAX_DISTANCE:
            raise ValueError("Distance out of range (20-500 cm)")
        if not self.flying:
            raise ValueError("Drone is not airborne")

        h = math.radians(self.heading)

        forward = (math.sin(h), math.cos(h))
        right = (math.cos(h), -math.sin(h))

        if verb == "forward":
            self.x += forward[0] * distance
            self.y += forward[1] * distance
        elif verb == "back":
            self.x -= forward[0] * distance
            self.y -= forward[1] * distance
        elif verb == "right":
            self.x += right[0] * distance
            self.y += right[1] * distance
        elif verb == "left":
            self.x -= right[0] * distance
            self.y -= right[1] * distance
        elif verb == "up":
            self.z += distance
        elif verb == "down":
            self.z = max(0.0, self.z - distance)

    def _rotate_command(self, verb, parts):
        if len(parts) != 2:
            raise ValueError("Missing angle")

        angle = int(parts[1])

        if not self.MIN_ANGLE <= angle <= self.MAX_ANGLE:
            raise ValueError("Angle out of range")

        if not self.flying:
            raise ValueError("Drone is not airborne")

        if verb == "cw":
            self.heading += angle
        else:
            self.heading -= angle

        self.heading %= 360

    def _reject(self, reason):
        self.last_error = reason
        self.abort = True
        print(f"[MOCK REPLY] error ({reason})")
        return "error"

    def mark_event(self, label):
        """Enregistre un événement à la position courante."""
        self.events.append((self.x, self.y, label))

    def snapshot(self):
        """Retourne une copie de l'état de simulation."""
        return {
            "x": self.x,
            "y": self.y,
            "z": self.z,
            "heading": self.heading,
            "trail": list(self.trail),
            "airborne": self.flying,
            "events": list(self.events),
        }

    def check_return_to_start(self, tolerance=1.0):
        """Check whether the drone returned close enough to START."""

        distance = math.hypot(self.x, self.y)

        if distance > tolerance:
            self._reject(
                f"Return to START failed: "
                f"{distance:.1f} cm from origin"
            )
            return False

        print(
            f"[MOCK CHECK] Return to START confirmed "
            f"({distance:.1f} cm from origin)"
        )
        return True

    def show_commands(self):
        print("\n===== MOCK COMMAND LOG =====")
        for i, command in enumerate(self.commands, start=1):
            print(f"{i}. {command}")
        print("============================")

    def show_summary(self):
        print("\n===== MOCK MISSION SUMMARY =====")
        print(f"Final position : ({self.x:.1f}, {self.y:.1f}) cm")
        print(f"Final heading  : {self.heading:.1f}°")
        print(f"Altitude       : {self.z:.1f} cm")
        print(f"Airborne       : {self.flying}")
        print(f"Scan events    : {len(self.events)}")
        print(f"Aborted        : {self.abort}")
        if self.last_error:
            print(f"Last error     : {self.last_error}")
        print("================================")
