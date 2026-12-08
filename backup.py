import time
from math import isfinite
from threading import Event, Thread

from buildhat import Motor, ColorSensor
from basehat import LineFinder, HallSensor, UltrasonicSensor

LOADED_FORWARD_POWER = 0.20
LOADED_INNER_TURN_POWER = -0.30
LOADED_OUTER_TURN_POWER = 0.60

UNLOADED_FORWARD_POWER = 0.25
UNLOADED_INNER_TURN_POWER = -0.20
UNLOADED_OUTER_TURN_POWER = 0.60

MIN_TURN_TIME = 0.12
SENSOR_POLL_INTERVAL = 0.02

USE_STALL_BOOST = True
BUMP_BOOST_POWER = 0.80
BUMP_BOOST_DURATION = 0.60

HILL_BOOST_POWER = 0.80
HILL_BOOST_DURATION = 2

STALL_THRESHOLD = 8  # Encoder degrees per sample
STALL_DETECTION_TIME = 0.20
ENCODER_SAMPLE_INTERVAL = 0.10

boost_count = 0
boost_until = None
waiting_for_movement = False
encoder_sample = None
previous_sample = None
stalled_since = None
stop_sampling = Event()

RUN_DRIVE_TEST = False
DRIVE_TEST_TIME = 10

TARGET_SITE = 2
EJECT_MAGNET = min(TARGET_SITE + 1, 3)
magnets_detected = 0
previous_magnet = False

RUN_EJECT_TEST = False
REPOSITION_TIME = 1
ARM_SPEED = -10
ARM_TIME = 2
SHAKE_COUNT = 3
SHAKE_POWER = 0.50
SHAKE_TIME = 0.20

BRANCH_APPROACH_TIME = 1.0
BRANCH_TURN_TIME = 1.0
BRANCH_SKIP_TIME = 1.0

OBSTACLE_DISTANCE = 15  # cm

DROP_OFF_LOCATION = 2 # 1, 2, or 3

left_sensor = LineFinder(5)
right_sensor = LineFinder(24)
ultrasonic_sensor = UltrasonicSensor(22)
hall_sensor = HallSensor(26)


left_motor = Motor("B")
right_motor = Motor("A")
arm = Motor("D")


cargo_deposited = False
last_pwm = None


def drive(left_power, right_power):
    global last_pwm
    # Discard stop samples, including those from cargo ejection.
    if left_power == 0 and right_power == 0:
        reset_stall_detection()
    pwm = -left_power, right_power
    if pwm != last_pwm:
        left_motor.pwm(pwm[0])
        right_motor.pwm(pwm[1])
        last_pwm = pwm


def sample_encoders():
    global encoder_sample
    # Encoder reads can block, so keep them out of the steering loop.
    while not stop_sampling.is_set():
        now = time.monotonic()
        try:
            left = left_motor.get_position()
            right = right_motor.get_position()
        except Exception as error:
            encoder_sample = error
            return
        elapsed = time.monotonic() - now
        positions = None
        if left is not None and right is not None and isfinite(left) and isfinite(right):
            if elapsed < ENCODER_SAMPLE_INTERVAL:
                positions = left, right
        encoder_sample = now, positions
        stop_sampling.wait(max(0, ENCODER_SAMPLE_INTERVAL - elapsed))


def reset_stall_detection():
    global previous_sample, stalled_since
    previous_sample = None
    stalled_since = None


def forward_power(now):
    global boost_count, boost_until, waiting_for_movement
    global previous_sample, stalled_since

    if cargo_deposited:
        power = UNLOADED_FORWARD_POWER
    else:
        power = LOADED_FORWARD_POWER

    if not USE_STALL_BOOST:
        return power

    if boost_until is not None and now >= boost_until:
        boost_until = None
        reset_stall_detection()
        print("Boost ended.")

    if boost_until is not None:
        if boost_count == 1:
            power = BUMP_BOOST_POWER
        else:
            return HILL_BOOST_POWER
    elif boost_count >= 2:
        return power

    sample = encoder_sample
    if isinstance(sample, Exception):
        raise sample

    # Start fresh after an intentional stop or an expired boost.
    if previous_sample is None:
        previous_sample = now, None
        return power

    if sample is None:
        return power

    sampled_at, positions = sample
    earlier_time, earlier_positions = previous_sample
    if sampled_at <= earlier_time:
        return power

    previous_sample = sample
    if (
        earlier_positions is None
        or positions is None
        or sampled_at - earlier_time >= 2 * ENCODER_SAMPLE_INTERVAL
    ):
        stalled_since = None
        return power

    left_movement = abs(positions[0] - earlier_positions[0])
    right_movement = abs(positions[1] - earlier_positions[1])
    if left_movement > STALL_THRESHOLD or right_movement > STALL_THRESHOLD:
        # Movement during or after the bump can rearm stall detection.
        waiting_for_movement = False
        stalled_since = None
        return power

    if boost_until is not None or waiting_for_movement:
        return power

    if stalled_since is None:
        stalled_since = earlier_time
    if sampled_at - stalled_since < STALL_DETECTION_TIME:
        return power

    boost_count += 1
    waiting_for_movement = True
    if boost_count == 1:
        boost_until = now + BUMP_BOOST_DURATION
        print("Stall detected. Bump boost started.")
        return BUMP_BOOST_POWER

    boost_until = now + HILL_BOOST_DURATION
    print("Stall detected. Hill boost started.")
    return HILL_BOOST_POWER


def navigate():
    direction, turn_until = "straight", 0.0
    while True:
        check_ultrasonic()
        check_hall()
        power = forward_power(time.monotonic())
        if boost_until is not None:
            # Drive straight from the first boost command until it expires.
            direction, turn_until = "straight", 0.0
            drive(power, power)
            time.sleep(SENSOR_POLL_INTERVAL)
            continue

        left_black, right_black = left_sensor.value == 1, right_sensor.value == 1
        now = time.monotonic()
        if left_black and not right_black:
            steering = "left"
        elif right_black and not left_black:
            steering = "right"
        elif not left_black and now < turn_until:
            steering = direction
        else:
            steering = "straight"
        if steering != direction:
            direction = steering
            if direction != "straight":
                turn_until = now + MIN_TURN_TIME

        if cargo_deposited:
            inner_power = UNLOADED_INNER_TURN_POWER
            outer_power = UNLOADED_OUTER_TURN_POWER
        else:
            inner_power = LOADED_INNER_TURN_POWER
            outer_power = LOADED_OUTER_TURN_POWER
        if direction == "left":
            drive(inner_power, outer_power)
        elif direction == "right":
            drive(outer_power, inner_power)
        else:
            drive(power, power)
        time.sleep(SENSOR_POLL_INTERVAL)


def run_drive_test():
    deadline = time.monotonic() + DRIVE_TEST_TIME
    while time.monotonic() < deadline:
        check_ultrasonic(deadline)
        now = time.monotonic()
        if now >= deadline:
            return
        power = forward_power(now)
        drive(power, power)
        time.sleep(min(SENSOR_POLL_INTERVAL, max(0, deadline - time.monotonic())))


def check_hall():
    global magnets_detected, previous_magnet
    magnet_detected = hall_sensor.value == 1
    new_magnet = magnet_detected and not previous_magnet
    previous_magnet = magnet_detected
    
    #print(f"{magnet_detected}, {magnets_detected}")
    
    if TARGET_SITE == 1:
        if new_magnet and not cargo_deposited:
            magnets_detected += 1
            print("Magnet count:", magnets_detected)
            if magnets_detected == 1:
                take_branch()
            elif magnets_detected == 2:
                eject_cargo()

    if TARGET_SITE == 2:
        if new_magnet and not cargo_deposited:
            magnets_detected += 1
            print("Magnet count:", magnets_detected)
            if magnets_detected == 1:
                skip_branch()
            if magnets_detected == 2:
                take_branch()
            elif magnets_detected == 3:
                eject_cargo()
        
    if TARGET_SITE == 3:
        if new_magnet and not cargo_deposited:
            magnets_detected += 1
            print("Magnet count:", magnets_detected)
            if magnets_detected == 1:
                skip_branch()
            elif magnets_detected == 2:
                skip_branch()
            elif magnets_detected == 3:
                eject_cargo()


    

def eject_cargo():
    global cargo_deposited
    power = LOADED_FORWARD_POWER
    drive(power, power)
    time.sleep(REPOSITION_TIME)
    drive(0, 0)

    arm.start(ARM_SPEED)
    time.sleep(ARM_TIME)
    arm.start(-ARM_SPEED)
    time.sleep(ARM_TIME)
    arm.stop()
    
    # Shake to release stuck cargo
    for i in range(SHAKE_COUNT):
        drive(SHAKE_POWER, SHAKE_POWER)
        time.sleep(SHAKE_TIME)
        drive(-SHAKE_POWER, -SHAKE_POWER)
        time.sleep(SHAKE_TIME)
    drive(0, 0)
    cargo_deposited = True
    
def take_branch():
    drive(LOADED_FORWARD_POWER, LOADED_FORWARD_POWER)
    time.sleep(BRANCH_APPROACH_TIME)

    drive(LOADED_OUTER_TURN_POWER, LOADED_INNER_TURN_POWER)
    time.sleep(BRANCH_TURN_TIME)


def skip_branch():
    drive(LOADED_FORWARD_POWER, LOADED_FORWARD_POWER)
    time.sleep(BRANCH_SKIP_TIME)
    

def check_ultrasonic(deadline=None):
    distance = ultrasonic_sensor.getDist
    print(f"Ultradist: {distance}")
    if distance is not None and 0 < distance < OBSTACLE_DISTANCE:
        drive(0, 0)
        print("Obstacle detected. Stopping.")

        while True:
            wait_time = 0.1
            if deadline is not None:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return True
                wait_time = min(wait_time, remaining)
            time.sleep(wait_time)
            distance = ultrasonic_sensor.getDist

            if distance is not None and distance >= OBSTACLE_DISTANCE:
                break

        print("Path cleared. Resuming.")
        return True
    return False


if __name__ == "__main__":
    try:
        limit = max(
            BUMP_BOOST_POWER,
            HILL_BOOST_POWER,
            LOADED_FORWARD_POWER,
            abs(LOADED_INNER_TURN_POWER),
            abs(LOADED_OUTER_TURN_POWER),
            UNLOADED_FORWARD_POWER,
            abs(UNLOADED_INNER_TURN_POWER),
            abs(UNLOADED_OUTER_TURN_POWER),
        )
        left_motor.plimit(limit)
        right_motor.plimit(limit)
        if USE_STALL_BOOST:
            Thread(target=sample_encoders, daemon=True).start()

        if RUN_DRIVE_TEST:
            run_drive_test()
        elif RUN_EJECT_TEST:
            eject_cargo()
            navigate()
        else:
            navigate()
    except KeyboardInterrupt:
        pass
    finally:
        stop_sampling.set()
        try:
            if left_motor is not None:
                left_motor.pwm(0.0)
        finally:
            if right_motor is not None:
                right_motor.pwm(0.0)
