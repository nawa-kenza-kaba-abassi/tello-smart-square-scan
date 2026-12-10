
from mock_tello import MockTello

drone = MockTello()

# Test valid Tello commands
assert drone.send("takeoff") == "ok"
assert drone.send("forward 60") == "ok"
assert drone.send("cw 90") == "ok"
assert drone.send("land") == "ok"

# Verify final state
assert len(drone.commands) == 4
assert drone.flying is False
assert drone.abort is False

assert abs(drone.x) < 0.01
assert abs(drone.y - 60) < 0.01
assert abs(drone.heading - 90) < 0.01

drone.show_commands()

print("\nPASS: Mock SDK accepts valid commands and updates its state correctly.")
