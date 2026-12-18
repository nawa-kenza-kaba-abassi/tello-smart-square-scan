
"""Mission 10 - Offline safety policy.

All decisions are simulated offline.
No real drone commands are sent.
"""


class Mission10Safety:
    MOVEMENT_COMMANDS = {
        "forward", "back", "left", "right",
        "up", "down", "cw", "ccw"
    }

    def __init__(self, mock_sdk):
        self.sdk = mock_sdk
        self.state = "READY"
        self.events = []

    def execute(self, command):
        """Apply the safety policy to one simulated command."""

        command = command.strip()

        if not command:
            raise ValueError("Command cannot be empty.")

        command_type = command.split()[0].lower()

        if (
            self.state in {"IMU_FAULT", "TIMEOUT"}
            and command_type in self.MOVEMENT_COMMANDS
        ):
            reason = (
                "IMU fault detected"
                if self.state == "IMU_FAULT"
                else "Previous command timed out; outcome uncertain"
            )

            self.sdk.record_blocked(command, reason)

            self.events.append({
                "command": command,
                "response": None,
                "state": self.state,
                "status": "BLOCKED",
                "reason": reason
            })

            return "BLOCKED"

        response = self.sdk.send_command(command)

        if response is None:
            self.state = "TIMEOUT"
            status = "TIMEOUT"

        elif "no valid imu" in response.lower():
            self.state = "IMU_FAULT"
            status = "IMU_REFUSAL"

        else:
            status = "OK" if response.lower() == "ok" else "ERROR"

        self.events.append({
            "command": command,
            "response": response,
            "state": self.state,
            "status": status
        })

        return status
