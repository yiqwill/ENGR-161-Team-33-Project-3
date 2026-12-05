"""Measure how the ENGR 161 rover's drive motors respond to speed changes."""

#RESULTS - 
# Approximate time for motor to physical respond to software command ~ 160ms
# Approximate time for motor to change speed ~ 1 second
# Speed fluctuations +- 13-14 differential

import csv
import inspect
import math
import signal
import sys
from collections import deque
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field
from datetime import datetime
from importlib.metadata import PackageNotFoundError, version
from itertools import cycle
from pathlib import Path
from statistics import mean, median, stdev
from threading import Event, Lock, Thread, current_thread, main_thread
from time import perf_counter, sleep
from typing import NamedTuple, Optional


MOTOR_NAMES = ("left", "right")
MOTOR_PORTS = ("B", "A")
MOTOR_DIRECTIONS = (-1, 1)

# Each case is ((initial left, initial right), (target left, target right)).
NORMALIZED_CASES = {
    "acceleration": ((20, 20), (40, 40)),
    "deceleration": ((40, 40), (20, 20)),
    "poc2_steer": ((20, 20), (-5, 20)),
    "left_to_zero": ((20, 20), (0, 20)),
    "large_correction": ((20, 20), (10, 30)),
    "moderate": ((20, 20), (15, 25)),
    "small": ((20, 20), (18, 22)),
    "original": ((0, 20), (20, 0)),
}
# Starting estimates. Edit these after measuring the rover's physical speeds.
RPM_CASES = {
    "acceleration": ((40, 40), (80, 80)),
    "deceleration": ((80, 80), (40, 40)),
    "poc2_steer": ((40, 40), (-10, 40)),
    "left_to_zero": ((40, 40), (0, 40)),
    "large_correction": ((40, 40), (20, 60)),
    "moderate": ((40, 40), (30, 50)),
    "small": ((40, 40), (36, 44)),
    "original": ((0, 40), (40, 0)),
}
SELECTED_CASES = tuple(NORMALIZED_CASES)  # Use ("small",) to repeat only the first experiment.
SPEED_MODES = ("normalized",)  # Use ("normalized", "rpm") for a matched comparison.
TRIALS_PER_CASE = 3
MATCH_RPM_TO_NORMALIZED = True
START_COUNTDOWN_SECONDS = 5

BASELINE_WARMUP_SECONDS = 0.4  # Starts when both initial start() calls return.
BASELINE_SECONDS = 2.5
RESPONSE_WINDOW_SECONDS = 2.0  # Counted from the last speed-change call's return.
LATE_WINDOW_SECONDS = 0.6
SETTLE_SECONDS = 0.25
RPM_WINDOW_SECONDS = 0.15
BASELINE_IN_BAND_FRACTION = 0.9  # Diagnostic only. A trial proceeds at any measured speed.
NOISE_SD_MULTIPLIER = 2.0
CONFIRM_SAMPLES = 3
MIN_ANALYSIS_SAMPLES = 8
MAX_TIMING_GAP_SECONDS = 0.08

TELEMETRY_TIMEOUT_SECONDS = 0.75
TELEMETRY_POLL_SECONDS = 0.02
TELEMETRY_JOIN_SECONDS = 0.2
INIT_TIMEOUT_SECONDS = 40.0
COMMAND_TIMEOUT_SECONDS = 1.5
LOG_DIR = Path("motor_delay_logs")
PRINT_SAMPLES = False


class SpeedMode(NamedTuple):
    unit: str
    cases: dict
    initial_tolerance: float
    target_tolerance: float
    minimum_change: float


MODES = {
    "normalized": SpeedMode("normalized points", NORMALIZED_CASES, 0.5, 1.0, 1.0),
    "rpm": SpeedMode("RPM", RPM_CASES, 2.0, 2.0, 2.0),
}


class HardwareError(Exception):
    """Build HAT setup, motor command, or telemetry failure."""


class Reading(NamedTuple):
    time: float
    request_time: float
    speed: float
    position: float
    rpm: Optional[float]
    rpm_start: Optional[float]


class Command(NamedTuple):
    motor: int
    event: str
    target: Optional[int]
    time: float
    duration: float
    completed: bool

    @property
    def end(self):
        return self.time + self.duration


class Stats(NamedTuple):
    count: int
    mean: float
    median: float
    sd: Optional[float]
    minimum: float
    maximum: float


@dataclass
class Trial:
    commands: list = field(default_factory=list)
    readings: tuple = field(default_factory=lambda: ([], []))
    baseline_start: Optional[float] = None
    baseline_end: Optional[float] = None
    observation_end: Optional[float] = None
    status: str = "complete"
    problems: list = field(default_factory=list)


@dataclass
class MotorResult:
    baseline: Optional[Stats] = None
    late: Optional[Stats] = None
    baseline_rpm: Optional[Stats] = None
    late_rpm: Optional[Stats] = None
    settled: Optional[Stats] = None
    baseline_in_band: Optional[float] = None
    sample_hz: Optional[float] = None
    cutoff: Optional[float] = None
    onset_lower: Optional[float] = None
    onset: Optional[float] = None
    onset_rpm_window: Optional[float] = None
    reach: Optional[float] = None
    settle: Optional[float] = None
    outcome: str = "Incomplete observation"

    @property
    def delta(self):
        return self.late.mean - self.baseline.mean if self.baseline and self.late else None

    @property
    def delta_rpm(self):
        return self.late_rpm.mean - self.baseline_rpm.mean if self.baseline_rpm and self.late_rpm else None


def validate_settings():
    if not SPEED_MODES or not SELECTED_CASES or TRIALS_PER_CASE < 1:
        raise ValueError("Select at least one mode and case, and at least one trial.")
    if not isinstance(START_COUNTDOWN_SECONDS, int) or START_COUNTDOWN_SECONDS < 0:
        raise ValueError("Set the startup countdown to a nonnegative whole number of seconds.")
    if len(set(SPEED_MODES)) != len(SPEED_MODES) or any(name not in MODES for name in SPEED_MODES):
        raise ValueError("Choose normalized, rpm, or both without duplicates.")
    if not 0 < RPM_WINDOW_SECONDS < min(BASELINE_SECONDS, LATE_WINDOW_SECONDS):
        raise ValueError("The RPM window must be shorter than the baseline and late windows.")
    if not 0 < SETTLE_SECONDS <= LATE_WINDOW_SECONDS < RESPONSE_WINDOW_SECONDS:
        raise ValueError("Use a positive settling hold within the late and response windows.")
    if not 0 < TELEMETRY_POLL_SECONDS < MAX_TIMING_GAP_SECONDS < TELEMETRY_TIMEOUT_SECONDS:
        raise ValueError("Use increasing positive poll, timing-gap, and telemetry timeout settings.")
    if (not 0 < BASELINE_IN_BAND_FRACTION <= 1 or CONFIRM_SAMPLES < 2
            or MIN_ANALYSIS_SAMPLES < CONFIRM_SAMPLES or NOISE_SD_MULTIPLIER <= 0
            or min(INIT_TIMEOUT_SECONDS, COMMAND_TIMEOUT_SECONDS, TELEMETRY_JOIN_SECONDS) <= 0
            or BASELINE_WARMUP_SECONDS < 0):
        raise ValueError("Check the observation, noise, and timeout settings.")
    for name in SPEED_MODES:
        for case in SELECTED_CASES:
            if case not in MODES[name].cases:
                raise ValueError(f"No {name} commands for {case}.")
            initial, target = MODES[name].cases[case]
            if len(initial) != 2 or len(target) != 2 or initial == target:
                raise ValueError(f"{case} needs two motors and at least one speed change.")
            if any(not -100 <= speed <= 100 for speed in (*initial, *target)):
                raise ValueError(f"{case} commands must be between -100 and 100.")


def alarm_available():
    return hasattr(signal, "setitimer") and current_thread() is main_thread()


def raise_timeout(signum, frame):
    raise TimeoutError("Build HAT call exceeded its time limit")


def interrupt_session(signum, frame):
    raise KeyboardInterrupt(f"received {signal.Signals(signum).name}")


@contextmanager
def session_signals():
    # A normal hangup or termination can take the same cleanup path as Ctrl+C.
    with ExitStack() as restore:
        if alarm_available():
            for signum in (signal.SIGHUP, signal.SIGTERM):
                previous = signal.signal(signum, interrupt_session)
                restore.callback(signal.signal, signum, previous)
        yield


@contextmanager
def hardware_operation(action, timeout):
    try:
        if not alarm_available():
            yield
            return
        if any(signal.getitimer(signal.ITIMER_REAL)):
            raise HardwareError("An existing process timer is active. Use a fresh Python session.")
        previous = signal.signal(signal.SIGALRM, raise_timeout)
        try:
            signal.setitimer(signal.ITIMER_REAL, timeout)
            yield
        finally:
            signal.setitimer(signal.ITIMER_REAL, 0)
            signal.signal(signal.SIGALRM, previous)
    except Exception as exc:
        raise HardwareError(f"{action} failed ({type(exc).__name__}) {exc}") from exc


def send_command(motors, index, event, target, origin, commands):
    action = f"{MOTOR_NAMES[index]} motor {event.replace('_', ' ')}"
    with hardware_operation(action, COMMAND_TIMEOUT_SECONDS):
        completed = False
        started = perf_counter()
        try:
            if target is None:
                motors[index].stop()
            else:
                motors[index].start(target * MOTOR_DIRECTIONS[index])
            completed = True
        finally:
            commands.append(Command(index, event, target, started - origin,
                                    perf_counter() - started, completed))


class Telemetry:
    """Read both ports continuously, including during main-thread speed commands."""

    def __init__(self, motors, order, origin):
        self.motors = motors
        self.order = order
        self.origin = origin
        self.readings = ([], [])
        self.halt = Event()
        self.lock = Lock()
        self.error = None
        self.last_seen = None
        self.thread = Thread(target=self.collect, name="motor-telemetry", daemon=True)

    def start(self):
        self.last_seen = [perf_counter()] * len(self.motors)
        self.thread.start()

    def collect(self):
        positions = (deque(), deque())
        for index in cycle(self.order):
            if self.halt.is_set():
                return
            try:
                requested = perf_counter() - self.origin
                # Build HAT get() can wait indefinitely for a missing serial report.
                measured_speed, measured_position = self.motors[index].get()[:2]
                received = perf_counter()
                elapsed = received - self.origin
                direction = MOTOR_DIRECTIONS[index]
                speed, position = measured_speed * direction, measured_position * direction
                if not math.isfinite(speed) or not math.isfinite(position):
                    raise ValueError("received invalid speed or encoder data")
                history = positions[index]
                history.append((elapsed, position))
                while len(history) > 1 and history[1][0] <= elapsed - RPM_WINDOW_SECONDS:
                    history.popleft()
                rpm_start, earlier_position = history[0]
                span = elapsed - rpm_start
                rpm = (position - earlier_position) / (6 * span) if span >= RPM_WINDOW_SECONDS else None
                reading = Reading(elapsed, requested, speed, position, rpm,
                                  rpm_start if rpm is not None else None)
            except Exception as exc:
                with self.lock:
                    self.error = f"{MOTOR_NAMES[index]} motor telemetry failed ({type(exc).__name__}) {exc}"
                return
            with self.lock:
                if self.halt.is_set():
                    return
                self.readings[index].append(reading)
                self.last_seen[index] = received

    def check(self):
        with self.lock:
            if self.error:
                raise HardwareError(self.error)
            now = perf_counter()
            for index, last in enumerate(self.last_seen):
                if now - last >= TELEMETRY_TIMEOUT_SECONDS:
                    raise HardwareError(f"No {MOTOR_NAMES[index]} motor telemetry for "
                                        f"{TELEMETRY_TIMEOUT_SECONDS:g} s.")

    def wait_until(self, deadline):
        while True:
            self.check()
            remaining = deadline - perf_counter()
            if remaining <= 0:
                return
            self.halt.wait(min(remaining, TELEMETRY_POLL_SECONDS))


def run_trial(motors, initial, target, trial_number):
    order = (0, 1) if trial_number % 2 else (1, 0)
    origin = perf_counter()
    trial = Trial()
    telemetry = Telemetry(motors, order, origin)
    observation_deadline = None
    try:
        for index in order:
            send_command(motors, index, "initial_start", initial[index], origin, trial.commands)
        telemetry.start()
        trial.baseline_start = perf_counter() - origin + BASELINE_WARMUP_SECONDS
        trial.baseline_end = trial.baseline_start + BASELINE_SECONDS
        telemetry.wait_until(origin + trial.baseline_end)

        for index in order:
            if initial[index] != target[index]:
                telemetry.check()
                send_command(motors, index, "speed_change", target[index], origin, trial.commands)
        observation_deadline = trial.commands[-1].end + RESPONSE_WINDOW_SECONDS
        telemetry.wait_until(origin + observation_deadline)
    except KeyboardInterrupt as exc:
        trial.status = "interrupted"
        trial.problems.append(str(exc) or "Keyboard interrupt")
    except HardwareError as exc:
        trial.status = "hardware failure"
        trial.problems.append(str(exc))
    finally:
        elapsed = perf_counter() - origin
        trial.observation_end = min(elapsed, observation_deadline) if observation_deadline else elapsed
        telemetry.halt.set()
        with ExitStack() as stop_motors:
            for index in reversed(range(len(motors))):
                stop_motors.callback(stop_trial_motor, motors, index, origin, trial)
        if telemetry.thread.ident is not None:
            telemetry.thread.join(TELEMETRY_JOIN_SECONDS)
            if telemetry.thread.is_alive():
                trial.status = "hardware failure"
                trial.problems.append("A Build HAT telemetry read is still blocked. Ending the run.")
        with telemetry.lock:
            # Save a snapshot even if the daemon is still waiting in Build HAT get().
            trial.readings = tuple(samples.copy() for samples in telemetry.readings)
            if telemetry.error and telemetry.error not in trial.problems:
                trial.status = "hardware failure"
                trial.problems.append(telemetry.error)
    return trial


def stop_trial_motor(motors, index, origin, trial):
    try:
        send_command(motors, index, "stop", None, origin, trial.commands)
    except (HardwareError, KeyboardInterrupt) as exc:
        trial.status = "hardware failure"
        trial.problems.append(str(exc) or f"Stop interrupted for the {MOTOR_NAMES[index]} motor.")


def summarize(values):
    if not values:
        return None
    return Stats(len(values), mean(values), median(values), stdev(values) if len(values) > 1 else None,
                 min(values), max(values))


def sample_frequency(readings):
    if len(readings) < 2:
        return None
    span = readings[-1].time - readings[0].time
    return (len(readings) - 1) / span if span > 0 else None


def find_onset(response, command_time, cutoff, direction):
    run = []
    last_inside = command_time
    for reading, speed in response:
        if direction * (speed - cutoff) <= 0:
            run.clear()
            last_inside = reading.time
            continue
        if run and reading.time - run[-1].time > MAX_TIMING_GAP_SECONDS:
            run.clear()
        run.append(reading)
        if len(run) == CONFIRM_SAMPLES:
            return last_inside, run[0]
    return None, None


def measure_target(response, command, onset, result, direction, tolerance, observation_end):
    run_start = previous = None
    run_count = 0
    for reading, speed in response:
        if reading.time < onset:
            continue
        in_band = abs(speed - command.target) <= tolerance and direction * (speed - result.cutoff) > 0
        if not in_band or (previous is not None and reading.time - previous > MAX_TIMING_GAP_SECONDS):
            run_start = None
            run_count = 0
        previous = reading.time
        if in_band:
            if run_start is None:
                run_start = reading.time
            run_count += 1
            if run_count == CONFIRM_SAMPLES and result.reach is None:
                result.reach = run_start - command.time
    if (run_start is not None and run_count >= CONFIRM_SAMPLES
            and previous - run_start >= SETTLE_SECONDS
            and observation_end - previous <= MAX_TIMING_GAP_SECONDS):
        result.settle = run_start - command.time


def analyze_motor(trial, index, initial, target, mode, use_rpm):
    result = MotorResult()
    if trial.baseline_start is None:
        return result
    readings = [r for r in trial.readings[index] if r.time <= trial.observation_end]
    baseline = [r for r in readings if trial.baseline_start <= r.request_time and r.time <= trial.baseline_end]
    step_commands = [c for c in trial.commands if c.event == "speed_change" and c.completed]
    command = next((c for c in step_commands if c.motor == index), None)
    latest_step_end = max((c.end for c in step_commands), default=None)
    late = []
    if latest_step_end is not None:
        late_start = max(latest_step_end, trial.observation_end - LATE_WINDOW_SECONDS)
        late = [r for r in readings if r.request_time >= late_start]
    baseline_rpm = [r.rpm for r in baseline if r.rpm_start is not None and r.rpm_start >= trial.baseline_start]
    late_rpm = [r.rpm for r in late if r.rpm_start is not None and r.rpm_start >= latest_step_end]
    before = baseline_rpm if use_rpm else [r.speed for r in baseline]
    after = late_rpm if use_rpm else [r.speed for r in late]
    result.baseline = summarize(before)
    result.late = summarize(after)
    result.baseline_rpm = summarize(baseline_rpm)
    result.late_rpm = summarize(late_rpm)
    result.sample_hz = sample_frequency(readings)
    if before:
        result.baseline_in_band = sum(abs(speed - initial) <= mode.initial_tolerance for speed in before) / len(before)

    if trial.status != "complete":
        return result
    if initial == target:
        result.outcome = "Held command"
        return result
    if command is None or min(len(before), len(after)) < MIN_ANALYSIS_SAMPLES:
        result.outcome = "Inconclusive: too few baseline or late samples"
        return result

    direction = 1 if target > initial else -1
    spread = max(mode.minimum_change, NOISE_SD_MULTIPLIER * result.baseline.sd)
    extreme = result.baseline.maximum if direction > 0 else result.baseline.minimum
    result.cutoff = direction * max(direction * extreme, direction * result.baseline.median + spread)
    if direction * (result.late.median - result.cutoff) <= 0:
        result.outcome = "Inconclusive: late median did not clear the directional baseline threshold"
        return result

    # Keep near-command RPM estimates even when their trailing windows straddle the command.
    # Their receipt times and window lengths describe a filtered observation, not rotor onset.
    response = [(r, r.rpm if use_rpm else r.speed) for r in readings
                if r.request_time >= command.time and (not use_rpm or r.rpm is not None)]
    lower, first = find_onset(response, command.time, result.cutoff, direction)
    if first is None:
        result.outcome = "Inconclusive: directional departure was not confirmed in consecutive samples"
        return result

    result.outcome = "Distinguishable from baseline"
    result.onset_lower = lower - command.time
    result.onset = first.time - command.time
    if use_rpm:
        result.onset_rpm_window = first.time - first.rpm_start
    measure_target(response, command, first.time, result, direction, mode.target_tolerance, trial.observation_end)
    if result.settle is not None:
        settled_start = max(command.time + result.settle, trial.observation_end - LATE_WINDOW_SECONDS)
        result.settled = summarize([speed for reading, speed in response if reading.time >= settled_start
                                    and (not use_rpm or reading.rpm_start >= command.time)])
    return result


def number(value, fmt=".2f"):
    return "n/a" if value is None else format(value, fmt)


def command_duration(command):
    return command.duration * 1000 if command else None


def report_trial(trial, results, initial, target, mode):
    for index, (name, result) in enumerate(zip(MOTOR_NAMES, results)):
        commands = {c.event: c for c in trial.commands if c.motor == index}
        times = [f"{label} {number(command_duration(commands.get(event)), '.3f')}"
                 + (" (failed)" if event in commands and not commands[event].completed else "")
                 for event, label in (("initial_start", "initial start"), ("speed_change", "speed change"),
                                      ("stop", "stop"))]
        print(f"  {name.title()} (port {MOTOR_PORTS[index]})   {initial[index]} → {target[index]} {mode.unit}")
        print(f"    API calls in ms  {' | '.join(times)}")
        if result.baseline:
            baseline = result.baseline
            span = baseline.maximum - baseline.minimum
            baseline_note = ""
            if result.baseline_in_band < BASELINE_IN_BAND_FRACTION:
                baseline_note = (" (varies beyond the command band)" if span > 2 * mode.initial_tolerance
                                 else " (offset from the command)")
            print(f"    Baseline mean {baseline.mean:.2f}, median {baseline.median:.2f}, SD {number(baseline.sd)}, "
                  f"range {baseline.minimum:.2f} to {baseline.maximum:.2f} (span {span:.2f}).")
            print(f"    Within ±{mode.initial_tolerance:g} of the initial command for {result.baseline_in_band:.0%} "
                  f"of readings{baseline_note}.")
        if result.late:
            error = result.late.mean - target[index]
            print(f"    Late mean {result.late.mean:.2f}, SD {number(result.late.sd)}, "
                  f"error {error:+.2f}, measured change {number(result.delta, '+.2f')} {mode.unit}.")
        if result.settled:
            error = result.settled.mean - target[index]
            print(f"    Settled error {error:+.2f}, SD {number(result.settled.sd)} {mode.unit} "
                  f"({result.settled.count} readings).")
        before_rpm = result.baseline_rpm.mean if result.baseline_rpm else None
        after_rpm = result.late_rpm.mean if result.late_rpm else None
        print(f"    Encoder RPM {number(before_rpm)} → {number(after_rpm)} "
              f"(change {number(result.delta_rpm, '+.2f')}) | telemetry {number(result.sample_hz, '.1f')} Hz")
        if initial[index] != target[index]:
            onset = (f"{result.onset_lower:.3f}–{result.onset:.3f}"
                     if result.onset is not None else "n/a")
            print(f"    Observed seconds from change call entry  onset {onset} | "
                  f"target {number(result.reach, '.3f')} | settle {number(result.settle, '.3f')}")
            if result.onset_rpm_window is not None:
                print(f"    Onset uses a {result.onset_rpm_window * 1000:.0f} ms trailing encoder window.")
        threshold = f" (directional threshold {result.cutoff:.2f} {mode.unit})" if result.cutoff is not None else ""
        print(f"    {result.outcome}{threshold}.")
        if result.onset is not None and result.reach is None:
            print("    The response cleared baseline variation without a confirmed entry into the target band.")
        elif result.reach is not None and result.settle is None:
            print("    The target band was reached without a sustained final hold.")
    differences = []
    for field_name in ("baseline_rpm", "late_rpm"):
        left, right = (getattr(result, field_name) for result in results)
        differences.append(right.mean - left.mean if left and right else None)
    print(f"  Motor speed difference (right minus left)  {number(differences[0], '+.2f')} → "
          f"{number(differences[1], '+.2f')} RPM")
    steps = {c.motor: c for c in trial.commands if c.event == "speed_change" and c.completed}
    if len(steps) == 2:
        print(f"  Change call issue skew (right minus left)  {(steps[1].time - steps[0].time) * 1000:+.3f} ms")
    for problem in trial.problems:
        print(f"  {problem}")


def report_repeatability(results, trial_count):
    if trial_count < 2:
        return
    print("  Across trials (confirmed results / attempted, mean seconds)")
    for index, name in enumerate(MOTOR_NAMES):
        fields = []
        for metric, label in (("onset", "onset upper"), ("reach", "target"), ("settle", "settle")):
            observed = [getattr(pair[index], metric) for pair in results]
            values = [value for value in observed if value is not None]
            detail = number(mean(values) if values else None, '.3f')
            if len(values) > 1:
                detail += f" ± {stdev(values):.3f} SD"
            fields.append(f"{label} {len(values)}/{trial_count} {detail}")
        print(f"    {name}  {' | '.join(fields)}")


def physical_reference(results):
    values = []
    for name in ("baseline_rpm", "late_rpm"):
        phase = []
        for index in range(len(MOTOR_NAMES)):
            stats = [getattr(pair[index], name) for pair in results]
            means = [entry.mean for entry in stats if entry and entry.count >= MIN_ANALYSIS_SAMPLES]
            phase.append(median(means) if means else None)
        values.append(tuple(phase))
    return tuple(values)


def match_rpm_commands(case, reference):
    defaults = RPM_CASES[case]
    if reference is None:
        return defaults
    normalized_initial, normalized_target = NORMALIZED_CASES[case]
    matched_initial, matched_target = [], []
    for index, (initial, target) in enumerate(zip(normalized_initial, normalized_target)):
        start, end = (round(phase[index]) if phase[index] is not None else None for phase in reference)
        # Preserve intentional zeros, held motors, the requested direction, and the API range.
        start = 0 if initial == 0 else start
        end = start if initial == target else 0 if target == 0 else end
        valid = (start is not None and end is not None and abs(start) <= 100 and abs(end) <= 100
                 and (initial == 0 or start * initial > 0) and (target == 0 or end * target > 0)
                 and (initial == target or (end - start) * (target - initial) > 0))
        matched_initial.append(start if valid else defaults[0][index])
        matched_target.append(end if valid else defaults[1][index])
    return tuple(matched_initial), tuple(matched_target)


def report_mode_comparison(case, references, commands):
    normal, rpm = references["normalized", case], references["rpm", case]
    rpm_commands = commands["rpm", case]
    print(f"\n{case} | Measured physical speeds (median of trial mean RPM)")
    for index, name in enumerate(MOTOR_NAMES):
        normal_values = normal[0][index], normal[1][index]
        rpm_values = rpm[0][index], rpm[1][index]
        difference = [measured - reference if measured is not None and reference is not None else None
                      for measured, reference in zip(rpm_values, normal_values)]
        print(f"  {name}  normalized {number(normal_values[0])} → {number(normal_values[1])} | "
              f"RPM mode {number(rpm_values[0])} → {number(rpm_values[1])} "
              f"(commands {rpm_commands[0][index]} → {rpm_commands[1][index]}) | "
              f"RPM mode minus normalized {number(difference[0], '+.2f')} → {number(difference[1], '+.2f')}")


METADATA_COLUMNS = ("buildhat_version", "mode", "unit", "case", "trial", "status")
LOG_HEADER = (*METADATA_COLUMNS, "motor", "port", "event", "time_s", "request_s", "target_speed",
              "normalized_speed", "encoder_position_deg", "encoder_rpm", "rpm_window_start_s",
              "api_ms", "command_completed")
STATS_COLUMNS = tuple(f"{phase}_{metric}" for phase in ("baseline", "late", "baseline_rpm", "late_rpm", "settled")
                      for metric in Stats._fields)
SUMMARY_HEADER = (*METADATA_COLUMNS, "motor", "port", "initial_command", "target_command",
                  *STATS_COLUMNS, "baseline_in_band_fraction", "telemetry_hz", "late_error", "settled_error", "speed_change",
                  "rpm_change", "initial_start_ms", "speed_change_ms", "stop_ms", "onset_threshold",
                  "onset_lower_s", "onset_upper_s", "onset_rpm_window_s", "target_s", "settle_s",
                  "outcome", "problems")


def log_trial(writers, summary, metadata, trial, results, initial, target):
    rows = [
        (c.time, c.motor, c.event, None, c.target, None, None, None, None, command_duration(c), c.completed)
        for c in trial.commands
    ]
    for index, readings in enumerate(trial.readings):
        step = next((c for c in trial.commands if c.motor == index and c.event == "speed_change"), None)
        for r in readings:
            if r.time > trial.observation_end:
                continue
            if trial.baseline_start is None or r.request_time < trial.baseline_start:
                phase = "warmup"
            elif r.time <= trial.baseline_end:
                phase = "baseline"
            elif step is None or r.time < step.time:
                phase = "hold" if initial[index] == target[index] else "before_change"
            elif r.request_time < step.time:
                phase = "spans_change"
            else:
                phase = "response"
            commanded = target[index] if phase == "response" else initial[index]
            if phase == "spans_change" or (phase == "response" and not step.completed):
                commanded = None
            rows.append((r.time, index, phase, r.request_time, commanded, r.speed, r.position,
                         r.rpm, r.rpm_start, None, None))
    for elapsed, index, *values in sorted(rows, key=lambda row: row[0]):
        row = (*metadata, MOTOR_NAMES[index], MOTOR_PORTS[index], values[0], elapsed, *values[1:])
        for writer in writers:
            writer.writerow(row)
    for index, result in enumerate(results):
        commands = {c.event: c for c in trial.commands if c.motor == index}
        stats_fields = [value for stats in (result.baseline, result.late, result.baseline_rpm, result.late_rpm, result.settled)
                        for value in (stats if stats is not None else (None,) * len(Stats._fields))]
        summary.writerow((*metadata, MOTOR_NAMES[index], MOTOR_PORTS[index], initial[index], target[index],
                          *stats_fields, result.baseline_in_band, result.sample_hz,
                          result.late.mean - target[index] if result.late else None,
                          result.settled.mean - target[index] if result.settled else None,
                          result.delta, result.delta_rpm, command_duration(commands.get("initial_start")),
                          command_duration(commands.get("speed_change")), command_duration(commands.get("stop")),
                          result.cutoff, result.onset_lower, result.onset, result.onset_rpm_window, result.reach,
                          result.settle, result.outcome, " | ".join(trial.problems)))


def describe_buildhat(motor_type):
    try:
        installed = version("buildhat")
    except PackageNotFoundError:
        installed = "unknown"
    print(f"Build HAT {installed} | Python {sys.executable}", flush=True)
    try:
        source = inspect.getsource(motor_type.start)
        path = inspect.getsourcefile(motor_type.start)
    except (AttributeError, OSError, TypeError):
        print("The installed Motor.start() source is unavailable for inspection.")
    else:
        print(f"Motor implementation  {path}")
        if "MotorRunmode.NONE" in source and "selrate" in source and "pid " in source:
            print("Installed start() configures telemetry and PID on entry to free running. "
                  "A subsequent speed change updates the setpoint.")
        else:
            print("The installed start() differs from the inspected upstream PID setup. "
                  "Use the measured API timings for this installation.")
    return installed


def final_stop(motor, port):
    try:
        with hardware_operation(f"final stop on port {port}", COMMAND_TIMEOUT_SECONDS):
            motor.stop()
    except (HardwareError, KeyboardInterrupt) as exc:
        print(f"Build HAT did not confirm the stop call on port {port}. Check the rover. {exc}", file=sys.stderr)


def troubleshooting():
    print("Check the HAT seating and 8 V power supply, the motor plugs on B and A, and that no other program "
          "is using the HAT. Verify that the Pi serial port is enabled and its serial console is disabled. "
          "For recurring SSH drops, run in Thonny on the Pi or in its local terminal.")


def run_experiment(motors, installed):
    rpm_supported = all(callable(getattr(motor, "set_speed_unit_rpm", None)) for motor in motors)
    if not rpm_supported and "rpm" in SPEED_MODES:
        print("RPM mode skipped. The installed Build HAT lacks set_speed_unit_rpm().")
    selected_modes = [name for name in SPEED_MODES if name != "rpm" or rpm_supported]
    if not selected_modes:
        return

    print("Secure the rover or clear its path. The test starts automatically. Press Ctrl+C to cancel.", flush=True)
    for seconds_left in range(START_COUNTDOWN_SECONDS, 0, -1):
        print(f"  Starting in {seconds_left}…", flush=True)
        sleep(1)

    directory = LOG_DIR.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
    raw_path = directory / f"{stamp}_motor_delay_readings.csv"
    summary_path = directory / f"{stamp}_motor_delay_summary.csv"
    references = {}
    mode_commands = {}
    with raw_path.open("x", newline="", encoding="utf-8") as raw_file, \
            summary_path.open("x", newline="", encoding="utf-8") as summary_file:
        writers = [csv.writer(raw_file)]
        if PRINT_SAMPLES:
            writers.append(csv.writer(sys.stdout, lineterminator="\n"))
        summary = csv.writer(summary_file)
        for writer in writers:
            writer.writerow(LOG_HEADER)
        summary.writerow(SUMMARY_HEADER)
        print(f"Readings  {raw_path}\nSummary   {summary_path}", flush=True)

        for mode_name in selected_modes:
            mode = MODES[mode_name]
            use_rpm = mode_name == "rpm"
            if rpm_supported:
                for motor, port in zip(motors, MOTOR_PORTS):
                    with hardware_operation(f"set {mode_name} mode on port {port}", COMMAND_TIMEOUT_SECONDS):
                        motor.set_speed_unit_rpm(use_rpm)
            print(f"\n{mode_name.title()} control | target band ±{mode.target_tolerance:g} {mode.unit}")
            for case in SELECTED_CASES:
                initial, target = mode.cases[case]
                if use_rpm and MATCH_RPM_TO_NORMALIZED:
                    reference = references.get(("normalized", case))
                    initial, target = match_rpm_commands(case, reference)
                mode_commands[mode_name, case] = initial, target
                print(f"\n{case} | {initial} → {target} {mode.unit}")
                completed = []
                for trial_number in range(1, TRIALS_PER_CASE + 1):
                    print(f"  Trial {trial_number}/{TRIALS_PER_CASE} • baseline then speed change", flush=True)
                    trial = run_trial(motors, initial, target, trial_number)
                    results = [analyze_motor(trial, index, before, after, mode, use_rpm)
                               for index, (before, after) in enumerate(zip(initial, target))]
                    metadata = (installed, mode_name, mode.unit, case, trial_number, trial.status)
                    log_trial(writers, summary, metadata, trial, results, initial, target)
                    raw_file.flush()
                    summary_file.flush()
                    report_trial(trial, results, initial, target, mode)
                    if trial.status != "complete":
                        print(f"Test ended ({trial.status}). Measurements so far were saved.")
                        if trial.status == "hardware failure":
                            troubleshooting()
                        return
                    completed.append(results)
                report_repeatability(completed, TRIALS_PER_CASE)
                references[mode_name, case] = physical_reference(completed)

        for case in SELECTED_CASES:
            if ("normalized", case) in references and ("rpm", case) in references:
                report_mode_comparison(case, references, mode_commands)
        print("\nMotor delay test complete. Readings and summaries saved.")


def main():
    print("ENGR 161 MACRO rover motor delay diagnostic", flush=True)
    try:
        validate_settings()
    except ValueError as exc:
        print(f"Configuration error. {exc}")
        return
    try:
        from buildhat import Motor
    except ImportError as exc:
        print(f"Build HAT import failed. {exc}\nSelect the Pi's Python interpreter with Build HAT installed.")
        return
    installed = describe_buildhat(Motor)

    with session_signals(), ExitStack() as cleanup:
        motors = []
        try:
            for name, port in zip(MOTOR_NAMES, MOTOR_PORTS):
                print(f"Initializing {name} motor on port {port}…", flush=True)
                with hardware_operation(f"initialize {name} motor on port {port}", INIT_TIMEOUT_SECONDS):
                    motor = Motor(port)
                cleanup.callback(final_stop, motor, port)
                motors.append(motor)
                print(f"  Port {port} ready.", flush=True)
        except HardwareError as exc:
            print(exc)
            troubleshooting()
            return
        print(f"Selected modes  {', '.join(SPEED_MODES)} | {TRIALS_PER_CASE} trial(s) per case")
        print(f"Selected cases  {', '.join(SELECTED_CASES)}")
        print(f"Each trial observes a {BASELINE_SECONDS:g} s baseline and a {RESPONSE_WINDOW_SECONDS:g} s response.")
        print(f"Observed onset brackets the first of {CONFIRM_SAMPLES} consecutive samples beyond baseline noise. "
              f"Encoder RPM averages over about {RPM_WINDOW_SECONDS * 1000:g} ms, so RPM response timing includes "
              "smoothing delay. API times measure the Python calls separately.")
        if not alarm_available():
            print("Synchronous call deadlines are unavailable in this interpreter. The telemetry watchdog is active.")
        try:
            run_experiment(motors, installed)
        except HardwareError as exc:
            print(exc)
            troubleshooting()
        except OSError as exc:
            print(f"Motor test ended with a file or terminal error. {exc}")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nMotor test interrupted.")
