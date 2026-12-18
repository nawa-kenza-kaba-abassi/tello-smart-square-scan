
"""Mission 10 - Offline Mock SDK.

Simulates Tello command responses.
Never connects to a real drone or sends network requests.
"""


class MockTello:
    def __init__(self, responses=None):
        self.responses = list(responses or [])
        self.sent_commands = []
        self.blocked_commands = []
        self.command_trace = []
        self.imu_fault = False

    def send_command(self, command):
        """Record and simulate a command response."""

        command = command.strip()

        if not command:
            raise ValueError("Command cannot be empty.")

        self.sent_commands.append(command)

        response = self.responses.pop(0) if self.responses else "ok"

        if response is None:
            status = "TIMEOUT"
        elif "no valid imu" in response.lower():
            status = "IMU_REFUSAL"
            self.imu_fault = True
        else:
            status = "OK" if response.lower() == "ok" else "ERROR"

        self.command_trace.append({
            "command": command,
            "status": status,
            "response": response
        })

        return response

    def record_blocked(self, command, reason):
        """Record a command blocked by the safety policy."""

        self.blocked_commands.append(command)

        self.command_trace.append({
            "command": command,
            "status": "BLOCKED",
            "response": None,
            "reason": reason
        })
