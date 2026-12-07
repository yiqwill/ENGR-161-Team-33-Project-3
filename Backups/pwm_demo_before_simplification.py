import time
from concurrent.futures import Future
from math import isfinite
from threading import Thread

from basehat import LineFinder
from buildhat import Motor, Hat

LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
FORWARD_POWER = 0.25
INNER_TURN_POWER = -0.30
OUTER_TURN_POWER = 0.80
MIN_TURN_TIME = 0.12
SENSOR_POLL_INTERVAL = 0.02
HEARTBEAT_INTERVAL = 0.5

STALL_DETECTION_TIME = 0.20
BOOST_POWER = 0.80
BOOST_HOLD_TIME = 0.20
SPEED_UPDATE_INTERVAL = 0.10
STALL_TIMEOUT = 1.0
ENCODER_READ_TIMEOUT = 0.25
ENCODER_LOSS_TIMEOUT = 2.0

left_motor = right_motor = None
last_pwm = [None, None]

Hat = Hat()
voltage = Hat.get_vin()
voltage_adjustment = 9.1 / voltage

def drive(left_power, right_power):
    for index, (motor, power, direction) in enumerate(zip(
        (left_motor, right_motor), (left_power, right_power), (LEFT_DIRECTION, RIGHT_DIRECTION)
    )):
        pwm = max(-1.0, min(1.0, power * direction))
        if pwm != last_pwm[index]:
            motor.pwm(pwm)
            last_pwm[index] = pwm


def stop_drive():
    last_pwm[:] = [None, None]
    try:
        if left_motor is not None:
            left_motor.pwm(0.0)
    finally:
        if right_motor is not None:
            right_motor.pwm(0.0)


def request_encoder_sample():
    result = Future()

    def read():
        try:
            sample = tuple((motor.get_position(), time.monotonic()) for motor in (left_motor, right_motor))
            if not all(isfinite(position) for position, _ in sample):
                sample = None
        except Exception:
            sample = None
        result.set_result(sample)

    Thread(target=read, daemon=True).start()
    return result


def wheel_rpms(before, after):
    # Signed multi-turn degrees divided by six degrees per second per RPM.
    rpms = []
    for (start_pos, start_time), (end_pos, end_time), direction in zip(
        before, after, (LEFT_DIRECTION, RIGHT_DIRECTION)
    ):
        elapsed = end_time - start_time
        if elapsed <= 0:
            return None
        rpms.append(direction * (end_pos - start_pos) / (6 * elapsed))
    return tuple(rpms) if all(map(isfinite, rpms)) else None


def navigate(left_sensor, right_sensor):
    direction = "straight"
    steering_since = turn_until = next_heartbeat = time.monotonic()
    last_feedback = steering_since
    pending = previous = rpm = None
    stalled_since = boost_until = None
    boosted_this_stall = False
    requested_at = float("-inf")

    while True:
        left_black, right_black = left_sensor.value == 1, right_sensor.value == 1
        now = time.monotonic()
        if left_black != right_black:
            steering = "left" if left_black else "right"
        elif not left_black and now < turn_until:
            steering = direction
        else:
            steering = "straight"
        if steering != direction:
            direction = steering
            steering_since = now
            turn_until = now if direction == "straight" else now + MIN_TURN_TIME
            previous = rpm = None
            stalled_since = boost_until = None
            boosted_this_stall = False

        measured_rpm = None
        if pending is not None and (pending.done() or now - requested_at >= ENCODER_READ_TIMEOUT):
            sample = None
            if pending.done():
                sample, pending = pending.result(), None
            if sample is not None and sample[-1][1] - requested_at >= ENCODER_READ_TIMEOUT:
                sample = None
            if sample is not None and previous is not None:
                measured_rpm = wheel_rpms(previous, sample)
                if measured_rpm is None:
                    sample = None
            if sample is not None:
                last_feedback = now
                # Discard reads that started before the latest steering change.
                if requested_at >= steering_since:
                    previous, rpm = sample, measured_rpm
            else:
                previous = rpm = None
                stalled_since = boost_until = None
                boosted_this_stall = False

        if now - last_feedback >= ENCODER_LOSS_TIMEOUT:
            return "Encoder feedback did not recover. Stopping."

        boosting = boost_until is not None and now < boost_until
        if direction == "straight" and measured_rpm is not None:
            if measured_rpm != (0.0, 0.0):
                stalled_since = None
                boosted_this_stall = False
            else:
                if stalled_since is None:
                    stalled_since = now
                stalled_for = now - stalled_since
                if stalled_for >= STALL_DETECTION_TIME + STALL_TIMEOUT:
                    return "Drive remained stalled. Stopping."
                if stalled_for >= STALL_DETECTION_TIME and not boosted_this_stall and not boosting:
                    boost_until = now + BOOST_HOLD_TIME
                    boosting = boosted_this_stall = True

        if direction == "left":
            powers = INNER_TURN_POWER, OUTER_TURN_POWER
        elif direction == "right":
            powers = OUTER_TURN_POWER, INNER_TURN_POWER
        else:
            forward_power = BOOST_POWER if boosting else FORWARD_POWER
            powers = forward_power, forward_power
        drive(*powers)

        if pending is None and now >= requested_at + SPEED_UPDATE_INTERVAL:
            requested_at = now
            pending = request_encoder_sample()
        if now >= next_heartbeat:
            rpm_text = "N/A/N/A" if rpm is None else f"{rpm[0]:+.1f}/{rpm[1]:+.1f}"
            print(f"L={'black' if left_black else 'white'} R={'black' if right_black else 'white'} "
                  f"{direction} RPM={rpm_text} PWM={powers[0]:+.2f}/{powers[1]:+.2f}", flush=True)
            next_heartbeat = now + HEARTBEAT_INTERVAL
        time.sleep(SENSOR_POLL_INTERVAL)


if __name__ == "__main__":
    stop_reason = None
    try:
        left_motor = Motor("B")
        right_motor = Motor("A")
        # Build HAT's port limit also caps direct PWM.
        limit = min(1.0, max(BOOST_POWER, FORWARD_POWER, abs(INNER_TURN_POWER), abs(OUTER_TURN_POWER)))
        left_motor.plimit(limit)
        right_motor.plimit(limit)
        stop_reason = navigate(LineFinder(5), LineFinder(24))
    except KeyboardInterrupt:
        pass
    finally:
        stop_drive()
    if stop_reason:
        print(stop_reason, flush=True)
