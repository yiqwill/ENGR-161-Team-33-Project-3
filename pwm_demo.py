import time

from basehat import HallSensor, LineFinder, UltrasonicSensor
from buildhat import ColorSensor, DeviceError, Motor

# SO FAR THIS HAS BEEN WORKING THE BEST - BUT STALLING IS A CONCERN
# Testing settings
RUN_COLOR_TEST = 0
RUN_TURN_TEST = 0
RUN_LINE_FINDING = 1
RUN_ARM_TEST = 0
RUN_HALL_TEST = 0
RUN_DRIVE_TEST = 0

# Motor directions and experimental navigation settings.
LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
LEFT_FORWARD_POWER = 0.30
RIGHT_FORWARD_POWER = 0.30
INNER_TURN_POWER = -.175
OUTER_TURN_POWER = 0.175
SENSOR_POLL_INTERVAL = 0.01
REFLECTANCE_THRESHOLD = 40
GAP_TIME = 0.8

ARM_SPEED = -10
ARM_LIFT_TIME = 2  # Duration of each leg of the cargo sequence.
DROP_OFF_LOCATION = 2
DRIVE_TEST_TIME = 1.0
TURN_TEST_STEP_TIME = 0.35
SAMPLE_INTERVAL = 0.1
TEST_DURATION = 30
HALL_TEST_POLL_INTERVAL = 0.1


def drive_powers(left_black=False, right_black=False):
    if left_black:
        return INNER_TURN_POWER, OUTER_TURN_POWER
    elif right_black:
        return OUTER_TURN_POWER, INNER_TURN_POWER
    return LEFT_FORWARD_POWER, RIGHT_FORWARD_POWER


def drive(left_power, right_power):
    left_motor.pwm(max(-1.0, min(1.0, left_power * LEFT_DIRECTION)))
    right_motor.pwm(max(-1.0, min(1.0, right_power * RIGHT_DIRECTION)))


def stop_drive():
    try:
        if left_motor is not None:
            left_motor.pwm(0.0)
    finally:
        if right_motor is not None:
            right_motor.pwm(0.0)


def stop_motors():
    try:
        stop_drive()
    finally:
        if arm is not None:
            arm.stop()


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
    last_command = None
    gap_deadline = None

    while True:
        last_hall, site_location = check_hall(last_hall, site_location)
        # Keep the original ejection target of one transition past the location.
        if arm is not None and not cargo_ejected and site_location == DROP_OFF_LOCATION + 1:
            eject_cargo()
            cargo_ejected = True
            last_command = None
            gap_deadline = None

        left, center, right = read_sensors()
        if left and right:
            print("Both side sensors see black. Stopping.")
            break

        if not (left or center or right):
            now = time.monotonic()
            if gap_deadline is None:
                gap_deadline = now + GAP_TIME
            if now >= gap_deadline:
                print("Guideline lost. Stopping.")
                break
        else:
            gap_deadline = None

        command = drive_powers(left, right)
        if command != last_command:
            drive(*command)
            last_command = command
            if left:
                print("Correcting left.")
            elif right:
                print("Correcting right.")
            else:
                print("Driving straight.")

        time.sleep(SENSOR_POLL_INTERVAL)


def run_differential_test():
    straight = drive_powers()
    left = drive_powers(left_black=True)
    right = drive_powers(right_black=True)

    for command in (straight, left, straight, right,
                    straight, left, straight, right):
        drive(*command)
        time.sleep(TURN_TEST_STEP_TIME)

    stop_drive()

def run_color_test():
    start = time.monotonic()
    while time.monotonic() - start < TEST_DURATION:
        reflectance = color_sensor.get_reflected_light()
        surface = "black" if reflectance < REFLECTANCE_THRESHOLD else "white"
        print(f"Reflectance {reflectance} | {surface}")
        time.sleep(SAMPLE_INTERVAL)


left_motor = right_motor = arm = None
try:
    left_motor = Motor('B')
    right_motor = Motor('A')
    color_sensor = ColorSensor('C')
    try:
        time.sleep(0.1)
        #arm = Motor('D')
    except DeviceError:
        if RUN_ARM_TEST:
            raise
    left_sensor = LineFinder(5)
    right_sensor = LineFinder(24)
    hall_sensor = HallSensor(26)
    ultra_sensor = UltrasonicSensor(23)

    if RUN_COLOR_TEST:
        run_color_test()

    if RUN_TURN_TEST:
        run_differential_test()

    if RUN_ARM_TEST:
        arm.start(ARM_SPEED)
        time.sleep(ARM_LIFT_TIME)
        arm.stop()

    if RUN_DRIVE_TEST:
        drive(*drive_powers())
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
