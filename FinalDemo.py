import time
from basehat import HallSensor, LineFinder, UltrasonicSensor
from buildhat import ColorSensor, Motor, MotorPair

# Testing settings
RUN_COLOR_TEST = 0
RUN_TURN_TEST = 0
RUN_LINE_FINDING = 0
RUN_ARM_TEST = 0
RUN_HALL_TEST = 0
RUN_DRIVE_TEST = 1

# Motor offset
LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1

# Drive speeds
LEFT_FORWARD_SPEED = 20
RIGHT_FORWARD_SPEED = 20

# Turning
TURN_SPEED = 20
WHEEL_ADJUSTMENT_FACTOR = 1.931
SMALL_TURN = 5
MEDIUM_TURN = 10
LARGE_TURN = 20

# Turn test angles in rover degrees. Positive turns right.
TURN_TEST_SEQUENCE = (5, -5, 10, -10, 20, -20, 90, -90)
TURN_TEST_PAUSE = 3.0

# Experimental starting points for physical testing.
SETTLING_TIME = 0.3
SENSOR_POLL_INTERVAL = 0.02
REFLECTANCE_THRESHOLD = 50
GAP_TIME = 0.8
SAMPLE_INTERVAL = 0.1
TEST_DURATION = 30

ARM_SPEED = -10
ARM_LIFT_TIME = 2  # Duration of each leg of the cargo sequence.
DROP_OFF_LOCATION = 2
DRIVE_TEST_TIME = 20
HALL_TEST_POLL_INTERVAL = 0.1

def drive(left_speed, right_speed):
    drive_motors.start(left_speed * LEFT_DIRECTION, right_speed * RIGHT_DIRECTION)

def stop_drive():
    drive_motors.stop()

def stop_motors():
    try:
        if drive_motors is not None:
            stop_drive()
    finally:
        if arm is not None:
            arm.stop()

def turn(rover_degrees):
    wheel_rotation = round(abs(rover_degrees) * WHEEL_ADJUSTMENT_FACTOR)
    if wheel_rotation == 0:
        return
    if rover_degrees > 0:
        direction = 1
    else:
        direction = -1
    drive_motors.run_for_degrees(
        wheel_rotation,
        speedl=direction * TURN_SPEED * LEFT_DIRECTION,
        speedr=-direction * TURN_SPEED * RIGHT_DIRECTION,
    )
    time.sleep(SETTLING_TIME)

def read_sensors():
    center_black = color_sensor.get_reflected_light() < REFLECTANCE_THRESHOLD
    return left_sensor.value == 1, center_black, right_sensor.value == 1

def eject_cargo():
    stop_motors()
    print("Ejecting cargo.")
    arm.start(ARM_SPEED)
    time.sleep(ARM_LIFT_TIME)
    arm.start(-ARM_SPEED)
    time.sleep(ARM_LIFT_TIME)
    arm.stop()


def check_hall(last_reading, site_location):
    reading = hall_sensor.value == 1
    if reading != last_reading:
        site_location += 1
        edge = "rising" if reading else "falling"
        print(f"Hall transition {site_location} ({edge}).")
    return reading, site_location


def navigate():
    last_hall = hall_sensor.value == 1
    site_location = 0
    cargo_ejected = False
    driving = False
    white_since = None

    while True:
        last_hall, site_location = check_hall(last_hall, site_location)
        # Keep the original ejection target of one transition past the location.
        if not cargo_ejected and site_location == DROP_OFF_LOCATION + 1:
            eject_cargo()
            cargo_ejected = True
            driving = False
            white_since = None

        left, center, right = read_sensors()
        centered = center and not (left or right)
        all_white = not (left or center or right)

        # Use the same straight-driving window for startup and gaps.
        if all_white:
            now = time.monotonic()
            if white_since is None:
                white_since = now
            if now - white_since >= GAP_TIME:
                print("Guideline lost. Stopping.")
                break
        else:
            white_since = None

        if centered or all_white:
            if not driving:
                drive(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED)
                driving = True
            time.sleep(SENSOR_POLL_INTERVAL)
            continue

        if driving:
            stop_drive()
            driving = False
            time.sleep(SETTLING_TIME)
            continue 

        if left and right:
            print("Both side sensors see black. Stopping.")
            break

        # Follow a branch under one side sensor even if the center sees black.
        step = -SMALL_TURN if left else SMALL_TURN
        print(f"Correcting {step:+g} degrees.")
        turn(step)


class TurnTestMotorPair(MotorPair):
    def run_for_degrees(self, degrees, speedl=None, speedr=None):
        print(f"  Wheel rotation {degrees}° | Motor speeds L {speedl:+g}, R {speedr:+g}")
        start = time.perf_counter()
        super().run_for_degrees(degrees, speedl=speedl, speedr=speedr)
        print(f"  Turn execution {time.perf_counter() - start:.3f} s")


def run_turn_test():
    # MotorPair has no public encoder accessor. Reuse its motors when available.
    left_motor = getattr(drive_motors, "_leftmotor", None)
    right_motor = getattr(drive_motors, "_rightmotor", None)
    left_position = getattr(left_motor, "get_position", None)
    right_position = getattr(right_motor, "get_position", None)
    read_encoders = callable(left_position) and callable(right_position)
    if not read_encoders:
        print("Encoder readings unavailable through this MotorPair version.")

    for number, angle in enumerate(TURN_TEST_SEQUENCE, start=1):
        if round(abs(angle) * WHEEL_ADJUSTMENT_FACTOR) == 0:
            print(f"\nTest {number} | {angle:+g}° rounds to zero wheel rotation.")
            continue
        direction = "right" if angle > 0 else "left"
        print(f"\nTest {number} | Rover {abs(angle):g}° {direction}")
        if read_encoders:
            left_before = left_position()
            right_before = right_position()
        turn(angle)
        if read_encoders:
            left_delta = left_position() - left_before
            right_delta = right_position() - right_before
            print(f"  Encoder displacement L {left_delta:+g}°, R {right_delta:+g}°")
        if number < len(TURN_TEST_SEQUENCE):
            time.sleep(TURN_TEST_PAUSE)


def run_color_test():
    start = time.monotonic()
    deadline = start + TEST_DURATION
    while time.monotonic() < deadline:
        reflectance = color_sensor.get_reflected_light()
        elapsed = time.monotonic() - start
        surface = "black" if reflectance < REFLECTANCE_THRESHOLD else "white"
        print(f"{elapsed:5.2f} s | Reflectance {reflectance:3d} | {surface}")
        time.sleep(max(0, min(SAMPLE_INTERVAL, deadline - time.monotonic())))


drive_motors = arm = None
try:
    # define our motors and sensors
    motor_pair_type = TurnTestMotorPair if RUN_TURN_TEST else MotorPair
    drive_motors = motor_pair_type('B', 'A') #left motor on B, right motor on A
    color_sensor = ColorSensor('C')
    arm = Motor('D')
    left_sensor = LineFinder(5)
    right_sensor = LineFinder(24)
    hall_sensor = HallSensor(26)
    ultra_sensor = UltrasonicSensor(23)

    if RUN_COLOR_TEST:
        run_color_test()
    elif RUN_TURN_TEST:
        run_turn_test()
    else:
        if RUN_ARM_TEST:
            arm.start(ARM_SPEED)
            time.sleep(ARM_LIFT_TIME)
            arm.stop()

        if RUN_HALL_TEST:
            last_hall = hall_sensor.value == 1
            site_location = 0
            print(f"Initial Hall reading: {int(last_hall)}")
            while True:
                last_hall, site_location = check_hall(last_hall, site_location)
                time.sleep(HALL_TEST_POLL_INTERVAL)

        if RUN_DRIVE_TEST:
            drive(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED)
            time.sleep(DRIVE_TEST_TIME)

        if RUN_LINE_FINDING and not (RUN_ARM_TEST or RUN_HALL_TEST or RUN_DRIVE_TEST):
            navigate()
except KeyboardInterrupt:
    print("Ctrl+C received. Stopping.")
finally:
    stop_motors()
