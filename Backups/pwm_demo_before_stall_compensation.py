import time
from concurrent.futures import Future
from threading import Thread
from types import SimpleNamespace

from basehat import LineFinder
from buildhat import Motor

RUN_RPM_TEST = False

USE_ADAPTIVE_POWER = True
LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
LEFT_FORWARD_POWER = 0.25
RIGHT_FORWARD_POWER = 0.25
INNER_TURN_POWER = -0.30
OUTER_TURN_POWER = 0.80
MIN_TURN_TIME = 0.12
SENSOR_POLL_INTERVAL = 0.02
HEARTBEAT_INTERVAL = 0.5

TARGET_RPM = 22
SPEED_KP = 0.020
MIN_FORWARD_POWER = 0.0
MAX_FORWARD_POWER = 0.80
SPEED_UPDATE_INTERVAL = 0.10
STALL_TIMEOUT = 1.0
STALL_RPM = 2.0
STALL_STARTUP_GRACE = 0.30
ENCODER_READ_TIMEOUT = 0.25
ENCODER_LOSS_TIMEOUT = 2.0

left_motor = right_motor = None
last_pwm = [None, None]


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
    # Each position read can wait for Build HAT telemetry.
    result = Future()

    def read():
        try:
            left = left_motor.get_position(), time.monotonic()
            right = right_motor.get_position(), time.monotonic()
            result.set_result((left, right))
        except Exception as error:
            result.set_exception(error)

    worker = Thread(target=read, daemon=True)
    worker.start()
    return worker, result


def wheel_rpms(before, after):
    # get_position() gives signed multi-turn degrees. Six degrees per second is one RPM.
    return tuple(
        direction * (end_pos - start_pos) / (6 * (end_time - start_time))
        for (start_pos, start_time), (end_pos, end_time), direction in
        zip(before, after, (LEFT_DIRECTION, RIGHT_DIRECTION))
    )


def forward_powers(measured_rpm):
    baseline = LEFT_FORWARD_POWER, RIGHT_FORWARD_POWER
    if measured_rpm is None:
        return baseline
    adjustment = SPEED_KP * (TARGET_RPM - measured_rpm)
    return tuple(max(MIN_FORWARD_POWER, min(MAX_FORWARD_POWER, power + adjustment))
                 for power in baseline)


def update_speed(speed, now, straight_since):
    sample = None
    if speed.pending is not None:
        worker, result = speed.pending
        if not worker.is_alive():
            speed.pending = None
            if result.done() and result.exception() is None:
                sample = result.result()
                if sample[1][1] - speed.requested_at >= ENCODER_READ_TIMEOUT:
                    sample = None
        if sample is not None:
            speed.lost_since = None
        elif speed.lost_since is None and (
            speed.pending is None or now - speed.requested_at >= ENCODER_READ_TIMEOUT
        ):
            speed.lost_since = speed.requested_at
            speed.previous = speed.rpm = speed.stalled_since = None
            print("Encoder feedback unavailable. Using baseline forward PWM.", flush=True)

    if speed.lost_since is not None and now - speed.lost_since >= ENCODER_LOSS_TIMEOUT:
        stop_drive()
        print("Encoder feedback did not recover. Stopping.", flush=True)
        return False

    # An in-flight read may finish during or after a correction. Skip it for RPM.
    if sample is None or straight_since is None or speed.requested_at < straight_since:
        return True
    previous, speed.previous = speed.previous, sample
    if previous is None:
        return True

    left_rpm, right_rpm = wheel_rpms(previous, sample)
    speed.rpm = (left_rpm + right_rpm) / 2
    near_stall = max(abs(left_rpm), abs(right_rpm)) <= STALL_RPM
    # The proportional controller may request less than the configured maximum.
    stall_power = max(forward_powers(STALL_RPM))
    at_stall_power = max(abs(last_pwm[0]), abs(last_pwm[1])) >= stall_power
    if near_stall and at_stall_power and now - straight_since >= STALL_STARTUP_GRACE:
        if speed.stalled_since is None:
            speed.stalled_since = now
        elif now - speed.stalled_since >= STALL_TIMEOUT:
            stop_drive()
            print("Drive stall. Stopping.", flush=True)
            return False
    else:
        speed.stalled_since = None
    return True


def navigate(left_sensor, right_sensor):
    direction = "straight"
    straight_since = turn_until = next_heartbeat = time.monotonic()
    speed = SimpleNamespace(pending=None, requested_at=float("-inf"), previous=None,
                            rpm=None, stalled_since=None, lost_since=None)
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
            turn_until = now if direction == "straight" else now + MIN_TURN_TIME
            straight_since = now if direction == "straight" else None
            speed.previous = speed.rpm = speed.stalled_since = None

        if USE_ADAPTIVE_POWER and not update_speed(speed, now, straight_since):
            return
        if direction == "left":
            drive(INNER_TURN_POWER, OUTER_TURN_POWER)
        elif direction == "right":
            drive(OUTER_TURN_POWER, INNER_TURN_POWER)
        else:
            drive(*forward_powers(speed.rpm))
            if USE_ADAPTIVE_POWER and speed.pending is None and (
                speed.requested_at < straight_since or now >= speed.requested_at + SPEED_UPDATE_INTERVAL
            ):
                speed.requested_at = now
                speed.pending = request_encoder_sample()

        if now >= next_heartbeat:
            rpm = ""
            if direction == "straight":
                rpm = " RPM=N/A" if speed.rpm is None else f" RPM={speed.rpm:.1f}"
            print(f"L={'black' if left_black else 'white'} R={'black' if right_black else 'white'} "
                  f"{direction}{rpm} PWM={last_pwm[0] * LEFT_DIRECTION:+.2f}/{last_pwm[1] * RIGHT_DIRECTION:+.2f}",
                  flush=True)
            next_heartbeat = now + HEARTBEAT_INTERVAL
        time.sleep(SENSOR_POLL_INTERVAL)


def run_rpm_test():
    samples = []
    try:
        drive(*forward_powers(None))
        start = time.monotonic()
        for elapsed in (1.0, 3.0):
            time.sleep(max(0.0, start + elapsed - time.monotonic()))
            worker, result = request_encoder_sample()
            worker.join(ENCODER_READ_TIMEOUT)
            if worker.is_alive():
                raise TimeoutError("Wheel encoder read timed out.")
            samples.append(result.result(timeout=0))
    except Exception as error:
        print(f"RPM test failed. {error}", flush=True)
        return
    finally:
        stop_drive()

    left_rpm, right_rpm = wheel_rpms(*samples)
    combined = (left_rpm + right_rpm) / 2
    print(f"Left={left_rpm:.1f} RPM, right={right_rpm:.1f} RPM, combined={combined:.1f} RPM")
    print(f"Suggested TARGET_RPM = {combined:.1f}")


if __name__ == "__main__":
    try:
        left_motor = Motor("B")
        right_motor = Motor("A")
        # Build HAT's port limit also caps direct PWM. Set it once for both drive modes.
        limit = min(1.0, max(MAX_FORWARD_POWER, LEFT_FORWARD_POWER, RIGHT_FORWARD_POWER,
                             abs(INNER_TURN_POWER), abs(OUTER_TURN_POWER)))
        left_motor.plimit(limit)
        right_motor.plimit(limit)
        if RUN_RPM_TEST:
            run_rpm_test()
        else:
            navigate(LineFinder(5), LineFinder(24))
    except KeyboardInterrupt:
        pass
    finally:
        stop_drive()
