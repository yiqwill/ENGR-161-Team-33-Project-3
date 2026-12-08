import time
from math import isfinite
from threading import Event, Thread

from buildhat import Motor

LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
INNER_TURN_POWER = -0.30
OUTER_TURN_POWER = 0.80
MIN_TURN_TIME = 0.12
SENSOR_POLL_INTERVAL = 0.02

FORWARD_POWER = 0.25
BOOST_POWER = 0.80
BOOST_DURATION = 0.40
STALL_DETECTION_TIME = 0.20
ENCODER_SAMPLE_INTERVAL = 0.10
USE_STALL_BOOST = True

RUN_DRIVE_TEST = 0
DRIVE_TEST_TIME = 10

left_motor = right_motor = last_pwm = None
encoder_sample = previous_sample = None
stop_sampling = Event()
last_turn_at = float("-inf")
stalled_since = boost_until = None
boosted_this_stall = False


def drive(left_power, right_power):
    global last_pwm
    left_pwm = left_power * LEFT_DIRECTION
    right_pwm = right_power * RIGHT_DIRECTION
    pwm = left_pwm, right_pwm
    if pwm != last_pwm:
        left_motor.pwm(left_pwm)
        right_motor.pwm(right_pwm)
        last_pwm = pwm


def sample_encoders():
    global encoder_sample
    # Build HAT encoder reads can block, so run them outside the steering loop.
    while not stop_sampling.is_set():
        now = time.monotonic()
        try:
            left = left_motor.get_position()
            right = right_motor.get_position()
            valid = left is not None and right is not None and isfinite(left) and isfinite(right)
        except Exception as error:
            encoder_sample = error
            return
        elapsed = time.monotonic() - now
        if valid and elapsed < ENCODER_SAMPLE_INTERVAL:
            encoder_sample = now, (left, right)
        else:
            encoder_sample = now, None
        stop_sampling.wait(max(0.0, ENCODER_SAMPLE_INTERVAL - elapsed))


def forward_power(now, driving_forward=True):
    global last_turn_at, previous_sample, stalled_since
    global boost_until, boosted_this_stall
    if not driving_forward:
        last_turn_at = now
        stalled_since = None

    sample = encoder_sample
    if isinstance(sample, Exception):
        raise sample
    if sample is not None and sample != previous_sample:
        before = previous_sample
        previous_sample = sample
        if before is not None:
            sampled_at, positions = sample
            before_at, before_positions = before
            if positions is None or before_positions is None:
                stalled_since = None
            elif positions != before_positions:
                stalled_since = None
                boosted_this_stall = False
            elif sampled_at - before_at >= 2 * ENCODER_SAMPLE_INTERVAL:
                stalled_since = None
            elif driving_forward and before_at > last_turn_at and boost_until is None:
                if boosted_this_stall:
                    print("Stall persisted after the boost. Stopping.", flush=True)
                    return None
                if stalled_since is None:
                    stalled_since = before_at
                if sampled_at >= stalled_since + STALL_DETECTION_TIME:
                    if not USE_STALL_BOOST:
                        print("Stall detected. Boost disabled. Stopping.", flush=True)
                        return None
                    boost_until = now + BOOST_DURATION
                    boosted_this_stall = True
                    stalled_since = None
                    print("Stall detected. Boost started.", flush=True)

    if boost_until is not None:
        if now < boost_until:
            return BOOST_POWER
        boost_until = None
        print("Boost ended.", flush=True)
    return FORWARD_POWER


def navigate(left_sensor, right_sensor):
    direction, turn_until = "straight", 0.0
    while True:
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

        power = forward_power(now, direction == "straight")
        if direction == "left":
            drive(INNER_TURN_POWER, OUTER_TURN_POWER)
        elif direction == "right":
            drive(OUTER_TURN_POWER, INNER_TURN_POWER)
        elif power is None:
            return
        else:
            drive(power, power)
        time.sleep(SENSOR_POLL_INTERVAL)


def run_drive_test():
    deadline = time.monotonic() + DRIVE_TEST_TIME
    while time.monotonic() < deadline:
        power = forward_power(time.monotonic())
        if power is None or time.monotonic() >= deadline:
            return
        drive(power, power)
        time.sleep(min(SENSOR_POLL_INTERVAL, max(0.0, deadline - time.monotonic())))


if __name__ == "__main__":
    try:
        left_motor = Motor("B")
        right_motor = Motor("A")
        # The Build HAT's port limit also applies to direct PWM.
        limit = max(FORWARD_POWER, BOOST_POWER, abs(INNER_TURN_POWER), abs(OUTER_TURN_POWER))
        left_motor.plimit(limit)
        right_motor.plimit(limit)
        Thread(target=sample_encoders, daemon=True).start()
        if RUN_DRIVE_TEST:
            run_drive_test()
        else:
            from basehat import LineFinder

            navigate(LineFinder(5), LineFinder(24))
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
        if boost_until is not None:
            print("Boost ended when the drive stopped.", flush=True)
