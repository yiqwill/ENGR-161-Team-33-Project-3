"""Measure the ENGR 161 rover's response to changes in drive speed."""

import csv
import sys
from collections import deque
from contextlib import ExitStack
from statistics import mean, median, stdev
from time import perf_counter
from typing import NamedTuple, Optional


MOTOR_NAMES = ("left", "right")
MOTOR_PORTS = ("B", "A")
MOTOR_DIRECTIONS = (-1, 1)

# Each case is ((initial left, initial right), (target left, target right)).
NORMALIZED_CASES = {
    "acceleration": ((20, 20), (40, 40)),
    "deceleration": ((40, 40), (20, 20)),
    "original": ((0, 20), (20, 0)),
    "moderate": ((20, 20), (15, 25)),
    "small": ((20, 20), (18, 22)),
}
# These are independent example RPM targets. Use observed RPM to match speeds.
RPM_CASES = {
    "acceleration": ((40, 40), (80, 80)),
    "deceleration": ((80, 80), (40, 40)),
    "original": ((0, 40), (40, 0)),
    "moderate": ((40, 40), (30, 50)),
    "small": ((40, 40), (35, 45)),
}
SELECTED_CASES = tuple(NORMALIZED_CASES)  # Use tuple(NORMALIZED_CASES) to run all five.
SPEED_MODES = ("normalized",)  # Use ("normalized", "rpm") to run both.
TRIALS_PER_CASE = 3

INITIAL_TIMEOUT_SECONDS = 2.5
INITIAL_HOLD_SECONDS = 0.25
RESPONSE_WINDOW_SECONDS = 2.0
SETTLE_SECONDS = 0.25
RPM_WINDOW_SECONDS = 0.15  # Trailing encoder window used to estimate RPM.
ONSET_SAMPLES = 2  # Confirm a change with consecutive readings.
PRINT_SAMPLES = True
CSV_PATH = None  # Set to "motor_delay.csv" to export. Existing files are kept.


class SpeedMode(NamedTuple):
    unit: str
    cases: dict
    initial_tolerance: float
    target_tolerance: float
    onset_change: float


MODES = {
    "normalized": SpeedMode("normalized points", NORMALIZED_CASES, 0.5, 1, 1),
    "rpm": SpeedMode("RPM", RPM_CASES, 2, 2, 2),
}


class Reading(NamedTuple):
    time: float
    speed: Optional[float]
    rpm: Optional[float]


class Command(NamedTuple):
    motor: int
    event: str
    target: Optional[float]
    time: float
    duration: float


class Response(NamedTuple):
    onset: Optional[float]
    reach: Optional[float]
    settle: Optional[float]
    overshoot: Optional[float]
    undershoot: Optional[float]


def validate_settings():
    if not SPEED_MODES or not SELECTED_CASES or TRIALS_PER_CASE < 1:
        raise ValueError("Select at least one mode, case, and trial.")
    if not 0 < INITIAL_HOLD_SECONDS < INITIAL_TIMEOUT_SECONDS:
        raise ValueError("The initial timeout must exceed the initial hold time.")
    if not 0 < SETTLE_SECONDS < RESPONSE_WINDOW_SECONDS:
        raise ValueError("The response window must exceed the settling hold time.")
    if RPM_WINDOW_SECONDS <= 0 or ONSET_SAMPLES < 1:
        raise ValueError("Use a positive RPM window and at least one onset sample.")
    for mode_name in SPEED_MODES:
        mode = MODES[mode_name]
        for case in SELECTED_CASES:
            initial, target = mode.cases[case]
            if len(initial) != 2 or len(target) != 2 or initial == target:
                raise ValueError(f"{case} needs two speeds per command and at least one change.")
            for start, end in zip(initial, target):
                if not (-100 <= start <= 100 and -100 <= end <= 100):
                    raise ValueError(f"{case} commands must be between -100 and 100.")
                if start != end and abs(end - start) <= (
                    mode.initial_tolerance + mode.target_tolerance
                ):
                    raise ValueError(f"{case} has overlapping speed bands in {mode_name} mode.")


def send_command(motors, motor, event, target, origin, commands):
    started = perf_counter()
    if target is None:
        motors[motor].stop()
    else:
        motors[motor].start(target * MOTOR_DIRECTIONS[motor])
    finished = perf_counter()
    commands.append(Command(motor, event, target, started - origin, finished - started))


def read_samples(motors, order, positions, deadline, origin, use_rpm):
    while perf_counter() < deadline:
        for motor in order:
            if perf_counter() >= deadline:
                return
            # Motor.get() waits for a report with normalized speed and position.
            speed, position = motors[motor].get()[:2]
            received = perf_counter()
            if received > deadline:
                return

            elapsed = received - origin
            direction = MOTOR_DIRECTIONS[motor]
            position *= direction
            history = positions[motor]
            history.append((elapsed, position))
            while len(history) > 1 and history[1][0] <= elapsed - RPM_WINDOW_SECONDS:
                history.popleft()
            earlier_time, earlier_position = history[0]
            span = elapsed - earlier_time
            rpm = None
            if span >= RPM_WINDOW_SECONDS:
                rpm = (position - earlier_position) / (6 * span)
            yield motor, Reading(elapsed, rpm if use_rpm else speed * direction, rpm)


def run_trial(motors, initial, target, mode, use_rpm, trial_number):
    # Alternate which motor is commanded and sampled first on successive trials.
    order = (0, 1) if trial_number % 2 else (1, 0)
    positions = [deque(), deque()]
    commands = []
    baseline = [[], []]
    response = [[], []]
    stable_since = [None, None]
    origin = perf_counter()
    status = "initial timeout"

    try:
        try:
            for motor in order:
                send_command(motors, motor, "initial_command", initial[motor], origin, commands)

            deadline = origin + INITIAL_TIMEOUT_SECONDS
            for motor, reading in read_samples(motors, order, positions, deadline, origin, use_rpm):
                baseline[motor].append(reading)
                if reading.speed is None or abs(reading.speed - initial[motor]) > mode.initial_tolerance:
                    stable_since[motor] = None
                elif stable_since[motor] is None:
                    stable_since[motor] = reading.time

                if motor == order[-1] and all(
                    stable_since[index] is not None
                    and baseline[index][-1].time - stable_since[index] >= INITIAL_HOLD_SECONDS
                    for index in order
                ):
                    break
            else:
                return status, commands, baseline, response

            for motor in order:
                if target[motor] != initial[motor]:
                    send_command(motors, motor, "step_command", target[motor], origin, commands)

            deadline = perf_counter() + RESPONSE_WINDOW_SECONDS
            for motor, reading in read_samples(motors, order, positions, deadline, origin, use_rpm):
                response[motor].append(reading)
            status = "observed"
        finally:
            # Deadlines are checked between calls. A blocked call can delay shutdown.
            try:
                send_command(motors, 0, "stop_command", None, origin, commands)
            finally:
                send_command(motors, 1, "stop_command", None, origin, commands)
    except KeyboardInterrupt:
        status = "interrupted"
    return status, commands, baseline, response


def recent_values(readings, seconds, field):
    if not readings:
        return []
    cutoff = readings[-1].time - seconds
    return [
        getattr(reading, field)
        for reading in readings
        if reading.time >= cutoff and getattr(reading, field) is not None
    ]


def measure_response(readings, baseline_speed, initial, command, mode):
    target = command.target
    direction = 1 if target > initial else -1
    onset = reach = settle = overshoot = undershoot = None
    onset_candidate = band_start = None
    onset_count = 0
    approached_target = False

    for reading in readings:
        if reading.speed is None:
            onset_candidate = band_start = None
            onset_count = 0
            continue

        elapsed = reading.time - command.time
        if onset is None:
            if direction * (reading.speed - baseline_speed) >= mode.onset_change:
                if onset_count == 0:
                    onset_candidate = elapsed
                onset_count += 1
                if onset_count == ONSET_SAMPLES:
                    onset = onset_candidate
            else:
                onset_count = 0

        error = direction * (reading.speed - target)
        in_band = abs(error) <= mode.target_tolerance
        overshoot = max(overshoot or 0, error, 0)
        # Exclude the initial gap to target when measuring undershoot.
        if in_band or error >= 0:
            approached_target = True
        if approached_target:
            undershoot = max(undershoot or 0, -error, 0)

        if in_band:
            if reach is None:
                reach = elapsed
            if band_start is None:
                band_start = elapsed
        else:
            band_start = None

    # Use the final uninterrupted in-band run, confirmed through the last sample.
    if band_start is not None and elapsed - band_start >= SETTLE_SECONDS:
        settle = band_start
    return Response(onset, reach, settle, overshoot, undershoot)


def number(value, digits=3):
    return "n/a" if value is None else f"{value:.{digits}f}"


def sample_frequency(readings):
    if len(readings) < 2:
        return None
    span = readings[-1].time - readings[0].time
    return (len(readings) - 1) / span if span > 0 else None


def report_trial(status, commands, baseline, response, initial, target, mode):
    messages = {
        "initial timeout": "Initial speed failed to stabilize before the timeout.",
        "observed": "Response observation complete.",
        "interrupted": "Interrupted. Reporting the data collected so far.",
    }
    print(messages[status])
    for command in commands:
        print(f"  {MOTOR_NAMES[command.motor]} {command.event} {command.duration * 1000:.3f} ms")

    step_commands = {command.motor: command for command in commands if command.event == "step_command"}
    results = [None, None]
    for motor, name in enumerate(MOTOR_NAMES):
        before = recent_values(baseline[motor], INITIAL_HOLD_SECONDS, "speed")
        before_rpm = recent_values(baseline[motor], INITIAL_HOLD_SECONDS, "rpm")
        after_rpm = recent_values(response[motor], SETTLE_SECONDS, "rpm")
        print(
            f"  {name} encoder RPM {number(mean(before_rpm) if before_rpm else None, 1)}"
            f" to {number(mean(after_rpm) if after_rpm else None, 1)}"
            f" | initial rate {number(sample_frequency(baseline[motor]), 1)} Hz"
            f" | response rate {number(sample_frequency(response[motor]), 1)} Hz"
        )
        if initial[motor] == target[motor] and response[motor]:
            print(f"    Hold command at {target[motor]} {mode.unit}.")
        elif motor in step_commands and before:
            result = measure_response(
                response[motor], median(before), initial[motor], step_commands[motor], mode
            )
            results[motor] = result
            print(
                f"    Onset {number(result.onset)} s | first in band {number(result.reach)} s"
                f" | settled {number(result.settle)} s"
            )
            print(
                f"    Overshoot {number(result.overshoot, 2)} |"
                f" undershoot after nearing target {number(result.undershoot, 2)} {mode.unit}"
            )
            if result.settle is None and status == "observed":
                print(f"    Settling timed out after the {RESPONSE_WINDOW_SECONDS:g} s observation.")

    if len(step_commands) == 2:
        skew = step_commands[1].time - step_commands[0].time
        print(f"  Right minus left command issue time {skew * 1000:+.3f} ms")
    if all(result is not None for result in results):
        differences = []
        for metric in ("onset", "reach", "settle"):
            left = getattr(results[0], metric)
            right = getattr(results[1], metric)
            differences.append(number(right - left if left is not None and right is not None else None))
        print(f"  Right minus left response in seconds | onset {differences[0]} |"
              f" first in band {differences[1]} | settled {differences[2]}")
    return results


LOG_HEADER = (
    "mode", "unit", "case", "trial", "status", "motor", "event", "time_s",
    "target_speed", "measured_speed", "estimated_rpm", "command_ms",
)


def log_trial(writers, metadata, commands, baseline, response, initial, target):
    if not writers:
        return
    rows = [
        (command.time, command.motor, command.event, command.target, None, None, command.duration * 1000)
        for command in commands
    ]
    for event, samples, targets in (
        ("initial_sample", baseline, initial), ("response_sample", response, target)
    ):
        for motor, readings in enumerate(samples):
            rows.extend(
                (reading.time, motor, event, targets[motor], reading.speed, reading.rpm, None)
                for reading in readings
            )
    rows.sort(key=lambda row: row[0])
    for elapsed, motor, event, target_speed, speed, rpm, command_ms in rows:
        row = (
            *metadata, MOTOR_NAMES[motor], event, round(elapsed, 6), target_speed,
            speed, None if rpm is None else round(rpm, 3),
            None if command_ms is None else round(command_ms, 6),
        )
        for writer in writers:
            writer.writerow(row)


def report_repeatability(results, trial_count):
    print("Response times in seconds (measurements recorded / trials attempted)")
    for motor, name in enumerate(MOTOR_NAMES):
        for label, metric in (("onset", "onset"), ("first in band", "reach"), ("settled", "settle")):
            values = [
                getattr(trial[motor], metric)
                for trial in results
                if trial[motor] is not None and getattr(trial[motor], metric) is not None
            ]
            if values:
                spread = stdev(values) if len(values) > 1 else None
                print(
                    f"  {name} {label} ({len(values)}/{trial_count})"
                    f" | mean {mean(values):.3f} | min {min(values):.3f}"
                    f" | max {max(values):.3f} | sample SD {number(spread)}"
                )
            else:
                print(f"  {name} {label} (0/{trial_count}) | n/a")


def main():
    from buildhat import Motor

    validate_settings()
    with ExitStack() as cleanup:
        writers = []
        if PRINT_SAMPLES:
            writers.append(csv.writer(sys.stdout, lineterminator="\n"))
        if CSV_PATH:
            output_file = cleanup.enter_context(open(CSV_PATH, "x", newline="", encoding="utf-8"))
            writers.append(csv.writer(output_file))
        for writer in writers:
            writer.writerow(LOG_HEADER)

        motors = []
        for port in MOTOR_PORTS:
            motor = Motor(port)
            # Stop each initialized motor when the whole test exits.
            cleanup.callback(motor.stop)
            motors.append(motor)
        rpm_supported = all(callable(getattr(motor, "set_speed_unit_rpm", None)) for motor in motors)
        print("Command times measure the Python calls. Samples are read sequentially and timestamped on receipt.")
        print("Software deadlines and cleanup can be delayed by a blocked Build HAT call.")
        for mode_name in SPEED_MODES:
            mode = MODES[mode_name]
            use_rpm = mode_name == "rpm"
            if use_rpm and not rpm_supported:
                print("Skipping RPM mode. This Build HAT library lacks set_speed_unit_rpm().")
                continue
            if rpm_supported:
                for motor in motors:
                    motor.set_speed_unit_rpm(use_rpm)
            print(f"\n{mode_name} mode | speed and commands in {mode.unit}")
            print(f"Initial band +/-{mode.initial_tolerance} for {INITIAL_HOLD_SECONDS:g} s"
                  f" | target band +/-{mode.target_tolerance}")
            print(f"Onset threshold {mode.onset_change} for {ONSET_SAMPLES} consecutive samples")
            print(f"Settled means the final in-band run lasted at least {SETTLE_SECONDS:.2f} s."
                  f" Encoder RPM uses a trailing window of at least {RPM_WINDOW_SECONDS:.2f} s.")

            for case in SELECTED_CASES:
                initial, target = mode.cases[case]
                completed = []
                print(f"\n{case} | {initial} to {target} {mode.unit}")
                for trial in range(1, TRIALS_PER_CASE + 1):
                    print(f"Trial {trial} of {TRIALS_PER_CASE}", flush=True)
                    status, commands, baseline, response = run_trial(
                        motors, initial, target, mode, use_rpm, trial
                    )
                    metadata = (mode_name, mode.unit, case, trial, status)
                    log_trial(writers, metadata, commands, baseline, response, initial, target)
                    results = report_trial(status, commands, baseline, response, initial, target, mode)
                    if status == "observed":
                        completed.append(results)
                    if status == "interrupted":
                        report_repeatability(completed, trial - 1)
                        return
                report_repeatability(completed, TRIALS_PER_CASE)
        if CSV_PATH:
            print(f"\nSaved raw data to {CSV_PATH}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrupted.")

