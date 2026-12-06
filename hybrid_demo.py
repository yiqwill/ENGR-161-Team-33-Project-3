import time
from threading import Thread

from basehat import LineFinder
from buildhat import ColorSensor, Motor

LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
LEFT_FORWARD_POWER = 0.30
RIGHT_FORWARD_POWER = 0.30
TURN_SPEED = 20
WHEEL_ADJUSTMENT_FACTOR = 1.931
MIN_TURN = 5
MAX_TURN = 15
BLACK_REFLECTANCE = 15
WHITE_REFLECTANCE = 85
REFLECTANCE_THRESHOLD = 35
STOP_SETTLING_TIME = 0.15
TURN_SETTLING_TIME = 0.10
GAP_TIME = 0.8
SENSOR_POLL_INTERVAL = 0.01


def drive_forward():
    left_motor.pwm(LEFT_FORWARD_POWER * LEFT_DIRECTION)
    right_motor.pwm(RIGHT_FORWARD_POWER * RIGHT_DIRECTION)
    print("Driving forward.")


def stop_drive():
    try:
        if left_motor is not None:
            left_motor.stop()
    finally:
        if right_motor is not None:
            right_motor.stop()


def turn(rover_degrees):
    wheel_rotation = round(abs(rover_degrees) * WHEEL_ADJUSTMENT_FACTOR)
    direction = 1 if rover_degrees > 0 else -1
    left_turn = Thread(
        target=left_motor.run_for_degrees,
        args=(wheel_rotation, direction * TURN_SPEED * LEFT_DIRECTION),
        daemon=True,
    )
    right_turn = Thread(
        target=right_motor.run_for_degrees,
        args=(wheel_rotation, -direction * TURN_SPEED * RIGHT_DIRECTION),
        daemon=True,
    )
    left_turn.start()
    right_turn.start()
    left_turn.join()
    right_turn.join()


def read_sensors():
    reflectance = color_sensor.get_reflected_light()
    center_black = reflectance < REFLECTANCE_THRESHOLD
    return left_sensor.value == 1, center_black, right_sensor.value == 1, reflectance


def navigate():
    driving = False
    gap_deadline = None

    while True:
        left, center, right, reflectance = read_sensors()
        if left != right:
            stop_drive()
            driving = False
            gap_deadline = None
            time.sleep(STOP_SETTLING_TIME)
            left, center, right, reflectance = read_sensors()

        if left and right:
            print("Both side sensors see black. Stopping.")
            return

        if left or right:
            reflectance_range = WHITE_REFLECTANCE - BLACK_REFLECTANCE
            fraction = (reflectance - BLACK_REFLECTANCE) / reflectance_range
            angle = MIN_TURN + max(0, min(1, fraction)) * (MAX_TURN - MIN_TURN)
            direction = "left" if left else "right"
            print(f"Turning {direction} {angle:.1f} degrees.")
            turn(-angle if left else angle)
            time.sleep(TURN_SETTLING_TIME)
            continue

        if center:
            gap_deadline = None
        else:
            now = time.monotonic()
            if gap_deadline is None:
                gap_deadline = now + GAP_TIME
            if now >= gap_deadline:
                print("Guideline lost. Stopping.")
                return

        if not driving:
            drive_forward()
            driving = True
        time.sleep(SENSOR_POLL_INTERVAL)


if __name__ == "__main__":
    left_motor = right_motor = None
    try:
        left_motor = Motor("B")
        right_motor = Motor("A")
        color_sensor = ColorSensor("C")
        left_sensor = LineFinder(5)
        right_sensor = LineFinder(24)
        navigate()
    except KeyboardInterrupt:
        print("Ctrl+C received. Stopping.")
    finally:
        stop_drive()
