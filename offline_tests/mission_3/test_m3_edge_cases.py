
from mock_tello import MockTello
import math


def test_distance_too_small():
    drone = MockTello()

    assert drone.send("takeoff") == "ok"
    assert drone.send("forward 10") == "error"

    assert drone.x == 0
    assert drone.y == 0
    assert drone.abort is True
    assert "Distance out of range" in drone.last_error


def test_distance_too_large():
    drone = MockTello()

    assert drone.send("takeoff") == "ok"
    assert drone.send("forward 501") == "error"

    assert drone.x == 0
    assert drone.y == 0
    assert drone.abort is True
    assert "Distance out of range" in drone.last_error


def test_unsupported_command():
    drone = MockTello()

    assert drone.send("takeoff") == "ok"
    assert drone.send("fly 60") == "error"

    assert drone.x == 0
    assert drone.y == 0
    assert drone.abort is True
    assert "Unsupported command" in drone.last_error


def test_incorrect_return_to_start():
    drone = MockTello()

    assert drone.send("takeoff") == "ok"
    assert drone.send("forward 60") == "ok"
    assert drone.send("right 60") == "ok"
    assert drone.send("back 60") == "ok"
    assert drone.send("land") == "ok"

    assert drone.check_return_to_start() is False
    assert math.hypot(drone.x, drone.y) == 60
    assert drone.abort is True


def test_valid_return_to_start():
    drone = MockTello()

    assert drone.send("takeoff") == "ok"
    assert drone.send("forward 60") == "ok"
    assert drone.send("right 60") == "ok"
    assert drone.send("back 60") == "ok"
    assert drone.send("left 60") == "ok"
    assert drone.send("land") == "ok"

    assert drone.check_return_to_start() is True
    assert abs(drone.x) < 0.01
    assert abs(drone.y) < 0.01
    assert drone.abort is False


def test_repeated_scans():
    drone = MockTello()

    assert drone.send("takeoff") == "ok"
    assert drone.send("forward 60") == "ok"

    drone.mark_event("POINT A - scan 1")
    trail_length = len(drone.trail)

    drone.mark_event("POINT A - scan 2")

    assert len(drone.events) == 2
    assert drone.events[0][:2] == drone.events[1][:2]
    assert len(drone.trail) == trail_length


TESTS = [
    test_distance_too_small,
    test_distance_too_large,
    test_unsupported_command,
    test_incorrect_return_to_start,
    test_valid_return_to_start,
    test_repeated_scans,
]


if __name__ == "__main__":
    passed = 0

    print("\n========== MISSION 3 EDGE CASES ==========\n")

    for test in TESTS:
        try:
            test()
            print(f"PASS | {test.__name__}")
            passed += 1
        except Exception as error:
            print(f"FAIL | {test.__name__}: {error}")

    print("\n========== EDGE CASE REPORT ==========")
    print(f"EDGE CASES: {passed}/{len(TESTS)} passed")

    if passed == len(TESTS):
        print("EDGE CASE VALIDATION: SUCCESS")
    else:
        print("EDGE CASE VALIDATION: FAILURE")

    raise SystemExit(0 if passed == len(TESTS) else 1)
