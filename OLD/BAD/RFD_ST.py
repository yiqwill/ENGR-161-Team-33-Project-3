import time
from threading import Thread
from basehat import HallSensor, LineFinder, UltrasonicSensor
from buildhat import ColorSensor, Motor

# Testing settings
RUN_COLOR_TEST = 0
RUN_TURN_TEST = 0
RUN_LINE_FINDING = 1
RUN_ARM_TEST = 0
RUN_HALL_TEST = 0
RUN_DRIVE_TEST = 0

# Motor offset
LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1

# Drive speeds
LEFT_FORWARD_SPEED = 20
RIGHT_FORWARD_SPEED = 20

# Turning
TURN_SPEED = 20
WHEEL_ADJUSTMENT_FACTOR = 1.931
CONSTANT_TURN = 15

# Experimental variable-turn settings.
USE_VARIABLE_TURNS = True
BLACK_REFLECTANCE = 15
WHITE_REFLECTANCE = 85
MIN_TURN = 10
MAX_TURN = 30

# Turn test angles in rover degrees. Positive turns right.
TURN_TEST_SEQUENCE = (10, -10, 20, -20, 45, -45, 90, -90)
TURN_TEST_PAUSE = 3.0

# Experimental starting points for physical testing.
SETTLING_TIME = 0.05
SENSOR_POLL_INTERVAL = 0.02
REFLECTANCE_THRESHOLD = 40
GAP_TIME = 0.8
SAMPLE_INTERVAL = 0.1
TEST_DURATION = 30

ARM_SPEED = -10
ARM_LIFT_TIME = 2  # Duration of each leg of the cargo sequence.
DROP_OFF_LOCATION = 2
DRIVE_TEST_TIME = 20
HALL_TEST_POLL_INTERVAL = 0.1

def drive(left_speed, right_speed):
    left_motor.start(left_speed * LEFT_DIRECTION)
    right_motor.start(right_speed * RIGHT_DIRECTION)

def stop_drive():
    try:
        if left_motor is not None:
            left_motor.stop()
    finally:
        if right_motor is not None:
            right_motor.stop()

def stop_motors():
    try:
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
    # Run both blocking motor commands together and wait before settling.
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
    time.sleep(SETTLING_TIME)

def read_sensors():
    reflectance = color_sensor.get_reflected_light()
    center_black = reflectance < REFLECTANCE_THRESHOLD
    return left_sensor.value == 1, center_black, right_sensor.value == 1, reflectance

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

        left, center, right, reflectance = read_sensors()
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
            print("Stopping before correction.")
            time.sleep(SETTLING_TIME)
            continue 

        if left and right:
            print("Both side sensors see black. Stopping.")
            break

        # Follow a branch under one side sensor even if the center sees black.
        angle = CONSTANT_TURN
        if USE_VARIABLE_TURNS:
            fraction = (reflectance - BLACK_REFLECTANCE) / (WHITE_REFLECTANCE - BLACK_REFLECTANCE)
            fraction = max(0, min(1, fraction))
            angle = MIN_TURN + fraction * (MAX_TURN - MIN_TURN)
        step = -angle if left else angle
        print(f"Reflectance {reflectance} | Correcting {step:+.1f} degrees.")
        turn(step)


def run_turn_test():
    for number, angle in enumerate(TURN_TEST_SEQUENCE, start=1):
        print(f"Commanded turn {angle:+g}°")
        turn(angle)
        if number < len(TURN_TEST_SEQUENCE):
            time.sleep(TURN_TEST_PAUSE)


def run_color_test():
    start = time.monotonic()
    while time.monotonic() - start < TEST_DURATION:
        reflectance = color_sensor.get_reflected_light()
        surface = "black" if reflectance < REFLECTANCE_THRESHOLD else "white"
        print(f"Reflectance {reflectance} | {surface}")
        time.sleep(SAMPLE_INTERVAL)


left_motor = right_motor = arm = None
try:
    # define our motors and sensors
    left_motor = Motor('B')
    right_motor = Motor('A')
    color_sensor = ColorSensor('C')
    arm = Motor('D')
    left_sensor = LineFinder(5)
    right_sensor = LineFinder(24)
    hall_sensor = HallSensor(26)
    ultra_sensor = UltrasonicSensor(23)

    if RUN_COLOR_TEST:
        run_color_test()

    if RUN_TURN_TEST:
        run_turn_test()

    if RUN_ARM_TEST:
        arm.start(ARM_SPEED)
        time.sleep(ARM_LIFT_TIME)
        arm.stop()

    if RUN_DRIVE_TEST:
        drive(LEFT_FORWARD_SPEED, RIGHT_FORWARD_SPEED)
        time.sleep(DRIVE_TEST_TIME)
        stop_drive()

    # Run continuous Hall monitoring after the finite tests.
    if RUN_HALL_TEST:
        last_hall = hall_sensor.value == 1
        site_location = 0
        print(f"Initial Hall reading: {int(last_hall)}")
        while True:
            last_hall, site_location = check_hall(last_hall, site_location)
            time.sleep(HALL_TEST_POLL_INTERVAL)

    if RUN_LINE_FINDING and not (
        RUN_COLOR_TEST or RUN_TURN_TEST or RUN_ARM_TEST or RUN_HALL_TEST or RUN_DRIVE_TEST
    ):
        navigate()
except KeyboardInterrupt:
    print("Ctrl+C received. Stopping.")
finally:
    stop_motors()
