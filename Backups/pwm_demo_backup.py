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
#.45 min speed for cylinder
LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
LEFT_FORWARD_POWER = 0.25
RIGHT_FORWARD_POWER = 0.25
INNER_TURN_POWER = -0.30
OUTER_TURN_POWER = 0.80
MIN_TURN_TIME = 0.12
SENSOR_POLL_INTERVAL = 0.02
REFLECTANCE_THRESHOLD = 40
GAP_TIME = 1.5
HEARTBEAT_INTERVAL = 0.5

ARM_SPEED = -10
ARM_LIFT_TIME = 2  # Duration of each leg of the cargo sequence.
DROP_OFF_LOCATION = 2
DRIVE_TEST_TIME = 15
TURN_TEST_STEP_TIME = 0.5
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
    global last_left_pwm, last_right_pwm
    left_pwm = max(-1.0, min(1.0, left_power * LEFT_DIRECTION))
    right_pwm = max(-1.0, min(1.0, right_power * RIGHT_DIRECTION))

    if left_pwm != last_left_pwm:
        left_motor.pwm(left_pwm)
        last_left_pwm = left_pwm
    if right_pwm != last_right_pwm:
        right_motor.pwm(right_pwm)
        last_right_pwm = right_pwm


def stop_drive():
    global last_left_pwm, last_right_pwm
    last_left_pwm = last_right_pwm = None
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
    direction = "straight"
    turn_deadline = None
    gap_deadline = None
    next_heartbeat = time.monotonic()

    while True:
        left_black = left_sensor.value == 1
        right_black = right_sensor.value == 1
        on_line = (
            left_black or right_black
            or color_sensor.get_reflected_light() < REFLECTANCE_THRESHOLD
        )
        now = time.monotonic()

        if on_line:
            gap_deadline = None
        else:
            if gap_deadline is None:
                gap_deadline = now + GAP_TIME
            if now >= gap_deadline:
                stop_drive()
                print("Guideline lost. Stopping.", flush=True)
                return

        holding_correction = (
            not left_black and not right_black
            and turn_deadline is not None and now < turn_deadline
        )
        if left_black != right_black:
            next_direction = "left" if left_black else "right"
        elif holding_correction:
            next_direction = direction
        else:
            next_direction = "straight"

        drive(*drive_powers(next_direction == "left", next_direction == "right"))
        if next_direction != direction:
            direction = next_direction
            turn_deadline = now + MIN_TURN_TIME if direction != "straight" else None
            print(f"Steering: {direction}", flush=True)

        if now >= next_heartbeat:
            print(
                f"Left={'black' if left_black else 'white'} "
                f"Right={'black' if right_black else 'white'} "
                f"Steering={direction} Holding={holding_correction} "
                f"PWM left={last_left_pwm:+.2f} right={last_right_pwm:+.2f}",
                flush=True,
            )
            next_heartbeat = now + HEARTBEAT_INTERVAL

        time.sleep(SENSOR_POLL_INTERVAL)


def run_differential_test():
    straight = drive_powers()
    left = drive_powers(left_black=True)
    right = drive_powers(right_black=True)

    for command in (straight, left, straight, right,
                    straight, left, right, left, right):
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
last_left_pwm = last_right_pwm = None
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
