#!/usr/bin/env python3
"""Calibrate the ENGR 161 Project 3 MACRO rover's SPIKE color sensor.

On the Raspberry Pi, install dependencies with:
    sudo apt install python3-build-hat python3-matplotlib
Run with: python3 color_sensor_calibration.py [--port C] [--output-dir PATH]
"""

import argparse
import csv
import math
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
from itertools import count
from pathlib import Path
from statistics import mean, stdev
from time import perf_counter, sleep
from typing import NamedTuple, Optional


SENSOR_PORT = "C"
OUTPUT_DIR = Path("color_sensor_calibration_data")
SAMPLES_PER_POSITION = 30
SETTLE_SECONDS = 0.35
WARMUP_READS = 4
TIMING_READS = 120
LIVE_DISPLAY_SECONDS = 0.15
SWEEP_HALF_WIDTH_MM = 10.0
SWEEP_STEP_MM = 1.0
HEIGHT_EDGE_OFFSET_MM = 1.0

# Screen for changes visible in single API readings at fixed positions.
# The one-count floor accounts for the integer API. This is a heuristic.
MIN_CHANGE_COUNTS = 1.0
NOISE_MULTIPLIER = 2.0

RAW_COLUMNS = (
    "port", "api_avg_reads", "measurement", "trial", "height_mm", "offset_mm",
    "reading", "elapsed_s", "reflectance", "api_call_ms", "return_interval_ms",
)
MENU = """
1  Black and white calibration
2  Line-edge calibration
3  Lateral sensitivity sweep
4  Sampling rate and live monitoring
5  Mounting-height comparison
6  Working-mount results
Q  Quit
"""


class BackToMenu(Exception):
    """The user ended an experiment from a prompt."""


class SensorError(Exception):
    """The sensor could not be initialized or read."""


class Reading(NamedTuple):
    number: int
    elapsed: float
    reflectance: int
    call_ms: float
    interval_ms: Optional[float]


@dataclass(frozen=True)
class Stats:
    n: int
    mean: float
    minimum: float
    maximum: float
    sd: float

    @classmethod
    def from_values(cls, values):
        return cls(len(values), mean(values), min(values), max(values), stdev(values))

    @property
    def span(self):
        return self.maximum - self.minimum

    def fields(self):
        return dict(n=self.n, mean=self.mean, minimum=self.minimum, maximum=self.maximum,
                    sd=self.sd, observed_range=self.span)


@dataclass(frozen=True)
class Step:
    start: float
    end: float
    change: float
    threshold: float

    @property
    def slope(self):
        return self.change / (self.end - self.start)

    @property
    def resolved(self):
        return abs(self.change) >= self.threshold


@dataclass(frozen=True)
class SweepResult:
    low: float
    high: float
    slope: float
    near_edge_slope: Optional[float]
    noise_mm: Optional[float]
    reflectance_min: float
    reflectance_max: float

    @property
    def straddles_edge(self):
        return self.low < 0 < self.high


def ask(prompt):
    answer = input(prompt).strip().lower()
    if answer == "m":
        raise BackToMenu
    return answer


def ready(instruction):
    print(instruction)
    while True:
        choice = ask("  Enter = start, S = skip, M = menu: ")
        if choice in ("", "s"):
            return choice == ""


def read_mm(prompt, default=None, allow_zero=False):
    while True:
        answer = ask(prompt)
        if not answer:
            return default
        try:
            value = float(answer)
        except ValueError:
            value = math.nan
        if math.isfinite(value) and (value > 0 or (allow_zero and value == 0)):
            return value
        print(f"  Enter a {'nonnegative' if allow_zero else 'positive'} number in mm.")


def format_number(value, fmt=".2f"):
    return "--" if value is None else format(value, fmt)


def print_stats(rows):
    print(f"{'Measurement':<22} {'N':>5} {'Mean':>8} {'Min':>8} {'Max':>8} {'SD':>8} {'Range':>8}")
    for label, stats in rows:
        print(f"{label:<22} {stats.n:5} {stats.mean:8.2f} {stats.minimum:8.2f} "
              f"{stats.maximum:8.2f} {stats.sd:8.2f} {stats.span:8.2f}")


def change_threshold(before, after):
    return max(MIN_CHANGE_COUNTS, NOISE_MULTIPLIER * math.hypot(before.sd, after.sd))


def make_step(start, end, before, after):
    return Step(start, end, after.mean - before.mean, change_threshold(before, after))


def find_tracking_region(offsets, positions, steps):
    """Join successive resolved steps of the same sign, stopping at skipped positions."""
    regions = []
    current = []
    for end in offsets[1:]:
        step = steps.get(end)
        if step is None or not step.resolved:
            current = []
            continue
        if not current or step.change * current[-1].change < 0:
            current = []
            regions.append(current)
        current.append(step)

    if not regions:
        return None

    def rank(region):
        low, high = region[0].start, region[-1].end
        distance = max(low, -high, 0)
        return distance, not low < 0 < high, -(high - low)

    region = min(regions, key=rank)
    low, high = region[0].start, region[-1].end
    edge_slope = noise_mm = None
    if low < 0 < high:
        left = steps[0.0].start
        right = next(step.end for step in region if step.start == 0)
        # The bracketing secant summarizes the two measured steps closest to zero.
        edge_slope = (positions[right].mean - positions[left].mean) / (right - left)
        noise_mm = positions[0.0].sd / abs(edge_slope)
    ends = positions[low].mean, positions[high].mean
    return SweepResult(low, high, (ends[1] - ends[0]) / (high - low), edge_slope,
                       noise_mm, min(ends), max(ends))


def save_rows(stem, suffix, rows):
    if not rows:
        return
    columns = list(dict.fromkeys(key for row in rows for key in row))
    path = stem.with_name(f"{stem.name}_{suffix}.csv")
    with path.open("x", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, columns)
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved {path}")


def new_figure(width, height, rows=1):
    try:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure
    except ImportError:
        print("Plot unavailable. Install python3-matplotlib on the Pi to save PNG plots.")
        return None, None
    figure = Figure(figsize=(width, height), constrained_layout=True)
    FigureCanvasAgg(figure)
    return figure, figure.subplots(rows, 1, sharex=True)


def save_plot(stem, figure):
    path = stem.with_suffix(".png")
    figure.savefig(path, dpi=150)
    print(f"Saved {path}")


class Recording:
    def __init__(self, stem, stream, port, avg_reads):
        self.stem = stem
        self.stream = stream
        self.writer = csv.writer(stream)
        self.writer.writerow(RAW_COLUMNS)
        self.port = port
        self.avg_reads = avg_reads

    def write(self, sample, measurement, trial=1, height=None, offset=None):
        self.writer.writerow((self.port, self.avg_reads, measurement, trial, height, offset,
                              *sample))


class Calibration:
    def __init__(self, port, output_dir):
        self.port = port
        self.output_dir = output_dir
        self.sensor = None
        self.black = self.white = self.edge = self.sweep_edge = None
        self.sweep = self.frequency = self.call_latency = None
        self.sweep_done = False

    def read_reflectance(self):
        try:
            # Public SPIKE ColorSensor API. Keep the library's averaging setting.
            return self.sensor.get_reflected_light()
        except Exception as exc:
            raise SensorError(f"Read failed on port {self.port}: {exc}") from exc

    def connect(self):
        if self.sensor is not None:
            return
        try:
            from buildhat import ColorSensor
        except ImportError as exc:
            raise SensorError("Install python3-build-hat on the Raspberry Pi.") from exc
        try:
            self.sensor = ColorSensor(self.port)
        except Exception as exc:
            raise SensorError(f"Could not open the SPIKE color sensor on port {self.port}: {exc}") from exc
        # Select reflected-light mode before the first positioning prompt.
        self.read_reflectance()
        print(f"Connected to the SPIKE color sensor on port {self.port}.")

    @contextmanager
    def recording(self, experiment):
        self.connect()
        self.output_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
        stem = self.output_dir / f"{stamp}_{experiment}"
        path = stem.with_name(f"{stem.name}_readings.csv")
        try:
            with path.open("x", newline="", encoding="utf-8") as stream:
                yield Recording(stem, stream, self.port, getattr(self.sensor, "avg_reads", None))
        finally:
            if path.exists():
                print(f"Saved {path}")

    def readings(self, total=None):
        start = perf_counter()
        previous = None
        numbers = count(1) if total is None else range(1, total + 1)
        for number in numbers:
            call_start = perf_counter()
            reflected = self.read_reflectance()
            end = perf_counter()
            interval = None if previous is None else (end - previous) * 1000
            yield Reading(number, end - start, reflected, (end - call_start) * 1000, interval)
            previous = end

    def capture(self, run, measurement, total, **position):
        samples = []
        try:
            for sample in self.readings(total):
                samples.append(sample)
        finally:
            # Write after a burst so terminal and disk I/O stay out of the timing test.
            for sample in samples:
                run.write(sample, measurement, **position)
            run.stream.flush()
        return samples

    def stationary(self, run, label, instruction, **position):
        if not ready(instruction):
            return None
        sleep(SETTLE_SECONDS)
        samples = self.capture(run, label, SAMPLES_PER_POSITION, **position)
        stats = Stats.from_values([sample.reflectance for sample in samples])
        print(f"  Mean {stats.mean:.2f} counts, SD {stats.sd:.2f}, n={stats.n}")
        return stats

    def target(self):
        edge = self.edge if self.edge is not None else self.sweep_edge
        source = "measured edge mean" if self.edge is not None else "mean at 0 mm in the sweep"
        if self.black is None or self.white is None:
            return (edge.mean, source) if edge is not None else (None, "")
        low, high = sorted((self.black.mean, self.white.mean))
        if high - low < change_threshold(self.black, self.white):
            return None, "the black-to-white change is below the noise and resolution threshold"
        if edge is not None and low < edge.mean < high:
            return edge.mean, source
        reason = "edge mean outside the interior of the black-to-white span" if edge else "edge pending"
        return (low + high) / 2, f"black/white midpoint, provisional ({reason})"

    def report_target(self):
        target, source = self.target()
        if target is None:
            print(f"Initial target pending{f' ({source})' if source else ''}.")
        else:
            print(f"Initial proportional-control target: {target:.2f} counts ({source}).")

    def black_white(self, run):
        measured = {}
        try:
            for color in ("black", "white"):
                stats = self.stationary(run, color, f"Center the sensor over solid {color} on the course.")
                if stats is not None:
                    measured[color] = stats
        finally:
            if measured:
                print_stats(measured.items())
            rows = [dict(measurement=color, **stats.fields()) for color, stats in measured.items()]
            if len(measured) == 2:
                self.black, self.white = measured["black"], measured["white"]
                delta = self.white.mean - self.black.mean
                midpoint = (self.black.mean + self.white.mean) / 2
                print(f"Black-to-white mean range: {abs(delta):.2f} counts (white minus black {delta:+.2f}).")
                print(f"Midpoint: {midpoint:.2f} counts.")
                self.report_target()
                rows.append(dict(measurement="calibration", black_white_range=abs(delta),
                                 white_minus_black=delta, midpoint=midpoint, initial_target=self.target()[0]))
            elif measured:
                print("Measure both surfaces in one run to update the working-mount midpoint.")
            save_rows(run.stem, "summary", rows)

    def edge_test(self, run):
        edge = self.stationary(run, "edge", "Center the sensor's optical window directly over the intended edge.",
                               offset=0)
        if edge is None:
            return
        self.edge = edge
        print_stats([("Edge", edge)])
        midpoint = difference = None
        if self.black is not None and self.white is not None:
            midpoint = (self.black.mean + self.white.mean) / 2
            difference = edge.mean - midpoint
            print(f"Black/white midpoint: {midpoint:.2f} counts. Edge minus midpoint: {difference:+.2f} counts.")
        else:
            print("Run black and white calibration at this mount to compare with the midpoint.")
        self.report_target()
        save_rows(run.stem, "summary", [dict(measurement="edge", **edge.fields(), midpoint=midpoint,
                                            edge_minus_midpoint=difference, initial_target=self.target()[0])])

    def sweep_test(self, run):
        while True:
            width = read_mm(f"Sweep half-width in mm [{SWEEP_HALF_WIDTH_MM:g}]: ", SWEEP_HALF_WIDTH_MM)
            step = read_mm(f"Step size in mm [{SWEEP_STEP_MM:g}]: ", SWEEP_STEP_MM)
            if step <= width and width / step <= 200:
                break
            print("Use a step no larger than the half-width, with at most 200 steps per side.")
        steps_per_side = math.floor(width / step)
        offsets = [i * step for i in range(-steps_per_side, steps_per_side + 1)]
        if math.isclose(offsets[-1], width, rel_tol=1e-12):
            offsets[0], offsets[-1] = -width, width
        else:
            offsets = [-width, *offsets, width]
        print("Use a ruler or marked jig to move perpendicular to one straight edge.")
        print("Zero centers the optical window on the edge. Negative is toward black, positive toward white.")
        print("Keep height and angle fixed, and keep the other edge of the line out of the sweep.")
        positions = {}
        completed = False
        try:
            for index, offset in enumerate(offsets, 1):
                stats = self.stationary(run, "sweep", f"[{index}/{len(offsets)}] Set offset to {offset:+g} mm.",
                                        offset=offset)
                if stats is not None:
                    positions[offset] = stats
            completed = True
        finally:
            if positions:
                self.finish_sweep(run, offsets, positions, completed)

    def finish_sweep(self, run, offsets, positions, completed):
        steps = {end: make_step(start, end, positions[start], positions[end])
                 for start, end in zip(offsets, offsets[1:]) if start in positions and end in positions}
        result = find_tracking_region(offsets, positions, steps)
        if steps and (completed or not self.sweep_done):
            self.sweep_done = True
            self.sweep = result
        if 0 in positions:
            self.sweep_edge = positions[0]
        rows = []
        print(f"\n{'mm':>8} {'N':>4} {'Mean':>8} {'SD':>7} {'Delta':>8} {'Counts/mm':>10} {'Resolved':>9}")
        for offset in offsets:
            stats = positions.get(offset)
            step = steps.get(offset)
            fields = stats.fields() if stats else dict(n=0, mean=None, minimum=None, maximum=None,
                                                       sd=None, observed_range=None)
            row = dict(offset_mm=offset, **fields, previous_offset_mm=None, change_counts=None,
                       slope_counts_per_mm=None, threshold_counts=None, resolved=None)
            if stats is not None:
                delta = format_number(step.change, "+.2f") if step else "--"
                slope = format_number(step.slope, "+.2f") if step else "--"
                resolved = ("yes" if step.resolved else "no") if step else "--"
                print(f"{offset:+8g} {stats.n:4} {stats.mean:8.2f} {stats.sd:7.2f} "
                      f"{delta:>8} {slope:>10} {resolved:>9}")
            if step is not None:
                row.update(previous_offset_mm=step.start, change_counts=step.change,
                           slope_counts_per_mm=step.slope, threshold_counts=step.threshold,
                           resolved=step.resolved)
            rows.append(row)
        print("Delta and gradient use the previous scheduled position when both positions were measured.")
        print(f"Resolved means |delta| >= max({MIN_CHANGE_COUNTS:g} count, "
              f"{NOISE_MULTIPLIER:g} x combined stationary SD).")
        self.report_sweep(result, bool(steps))
        self.report_target()
        save_rows(run.stem, "positions", rows)
        if result is not None:
            save_rows(run.stem, "tracking_region", [dict(
                low_mm=result.low, high_mm=result.high, width_mm=result.high - result.low,
                straddles_edge=result.straddles_edge, slope_counts_per_mm=result.slope,
                near_edge_slope_counts_per_mm=result.near_edge_slope, edge_noise_mm=result.noise_mm,
                reflectance_min=result.reflectance_min, reflectance_max=result.reflectance_max,
                starts_at_sweep_limit=result.low == offsets[0], ends_at_sweep_limit=result.high == offsets[-1],
            )])
            if result.low == offsets[0] or result.high == offsets[-1]:
                print("The resolved span reaches a sweep limit and may extend beyond it.")
        figure, axis = new_figure(8, 4.5)
        if figure is not None:
            x = sorted(positions)
            axis.plot(offsets, [positions[p].mean if p in positions else math.nan for p in offsets], color="C0")
            axis.errorbar(x, [positions[p].mean for p in x], yerr=[positions[p].sd for p in x],
                          fmt="o", color="C0", capsize=3, label="Mean ± 1 SD")
            axis.axvline(0, color="0.45", linestyle=":", label="Intended edge")
            if result is not None:
                axis.axvspan(result.low, result.high, color="C2", alpha=0.18, label="Resolved span")
            target, _ = self.target()
            if target is not None:
                axis.axhline(target, color="C3", linestyle="--", label="Initial target")
            axis.set(xlabel="Offset from edge (mm, positive toward white)", ylabel="Reflectance (counts)")
            axis.grid(alpha=0.2)
            axis.legend()
            save_plot(run.stem, figure)

    def report_sweep(self, result, has_steps):
        if result is None:
            if has_steps:
                print("No adjacent measured positions passed the noise and resolution threshold.")
            else:
                print("Tracking region needs a sweep with adjacent measured positions.")
            return
        print(f"Resolved span: {result.low:+g} to {result.high:+g} mm "
              f"({result.high - result.low:g} mm wide), mean gradient {result.slope:+.2f} counts/mm.")
        if result.straddles_edge:
            direction = "rises" if result.slope > 0 else "falls"
            print(f"Reflectance {direction} toward the positive side near the edge. "
                  f"Use this measured direction when choosing the steering sign.")
            print(f"Near-edge gradient: {result.near_edge_slope:+.2f} counts/mm. "
                  f"Stationary noise equivalent: {result.noise_mm:.2f} mm (1 SD, local estimate).")
            print(f"One API count corresponds to about {1 / abs(result.near_edge_slope):.2f} mm "
                  "at that gradient.")
        else:
            print("The resolved span lacks coverage on both sides of 0 mm. "
                  "The sweep gives limited evidence for corrections in both directions at the intended edge.")
        target, _ = self.target()
        if target is not None and not result.reflectance_min < target < result.reflectance_max:
            print("The initial target is at or outside the ends of the resolved reflectance span.")

    def responsiveness(self, run):
        if ready("Hold the sensor still near the edge for a burst of back-to-back readings."):
            sleep(SETTLE_SECONDS)
            for _ in range(WARMUP_READS):
                self.read_reflectance()
            samples = self.capture(run, "timing", TIMING_READS)
            latency = Stats.from_values([sample.call_ms for sample in samples])
            intervals = Stats.from_values([sample.interval_ms for sample in samples[1:]])
            self.frequency = (len(samples) - 1) / (samples[-1].elapsed - samples[0].elapsed)
            self.call_latency = latency.mean
            print("\nTiming statistics (ms)")
            print_stats([("API call latency", latency), ("Return-to-return", intervals)])
            print(f"Effective sampling frequency: {self.frequency:.1f} readings/s (Hz).")
            if run.avg_reads is not None:
                print(f"Build HAT reports {run.avg_reads} underlying reads per returned value.")
            print("This is the reading rate on this Pi before steering and other control-loop work.")
            save_rows(run.stem, "timing", [dict(measurement="api_call_ms", **latency.fields()),
                                           dict(measurement="return_interval_ms", **intervals.fields(),
                                                effective_hz=self.frequency, api_avg_reads=run.avg_reads)])
        print("API latency measures the wait for get_reflected_light(). Physical response timing "
              "requires an independently timed change at the sensor.")
        if not ready("Live monitoring: move the sensor across the edge by hand. Ctrl+C stops monitoring."):
            return
        print(f"Printing every {LIVE_DISPLAY_SECONDS:g} s and logging each returned reading.")
        next_display = 0.0
        try:
            for sample in self.readings():
                run.write(sample, "live")
                if sample.elapsed >= next_display:
                    print(f"{sample.elapsed:8.2f} s  reflectance {sample.reflectance:3d}", flush=True)
                    run.stream.flush()
                    next_display = sample.elapsed + LIVE_DISPLAY_SECONDS
        except KeyboardInterrupt:
            print("\nLive monitoring stopped.")

    def height_test(self, run):
        print("Measure the gap from the bottom of the sensor to the course in mm.")
        print("Change only height. Keep the sensor angle and lighting fixed and use the same edge.")
        offset = HEIGHT_EDGE_OFFSET_MM
        placements = [
            ("black", "Center the sensor over solid black.", None),
            ("white", "Center the sensor over solid white.", None),
            ("edge", "Center the sensor directly over the edge (0 mm).", 0),
            ("minus", f"Move {offset:g} mm perpendicular to the edge toward black.", -offset),
            ("plus", f"Move {offset:g} mm perpendicular to the edge toward white.", offset),
        ]
        trials = []
        try:
            while True:
                height = read_mm("Height in mm (Enter = finish comparing, M = menu): ", allow_zero=True)
                if height is None:
                    break
                positions = {}
                trials.append((height, positions))
                for label, instruction, lateral in placements:
                    stats = self.stationary(run, label, instruction, trial=len(trials), height=height, offset=lateral)
                    if stats is not None:
                        positions[label] = stats
        finally:
            if any(positions for _, positions in trials):
                self.finish_heights(run, trials)
            print("Restore the working mount before running experiments 1–4 again.")

    def finish_heights(self, run, trials):
        readings = []
        comparisons = []
        print(f"\n{'Trial':>5} {'Height':>7} {'Black':>7} {'White':>7} {'Edge':>7} {'BW span':>8} "
              f"{'Black SD':>8} {'White SD':>8} {'Edge SD':>8} {'Slope':>8} {'Both sides':>10}")
        for trial, (height, positions) in enumerate(trials, 1):
            if not positions:
                continue
            for label, stats in positions.items():
                readings.append(dict(trial=trial, height_mm=height, measurement=label, **stats.fields()))
            black, white, edge, minus, plus = (positions.get(label) for label in ("black", "white", "edge", "minus", "plus"))
            contrast = abs(white.mean - black.mean) if black and white else None
            slope = (plus.mean - minus.mean) / (2 * HEIGHT_EDGE_OFFSET_MM) if minus and plus else None
            resolved = None
            if minus and edge and plus:
                left = make_step(-HEIGHT_EDGE_OFFSET_MM, 0, minus, edge)
                right = make_step(0, HEIGHT_EDGE_OFFSET_MM, edge, plus)
                resolved = left.resolved and right.resolved and left.change * right.change > 0
            display = [stats.mean if stats else None for stats in (black, white, edge)]
            noise = [stats.sd if stats else None for stats in (black, white, edge)]
            means = " ".join(f"{format_number(value):>7}" for value in display)
            sds = " ".join(f"{format_number(value):>8}" for value in noise)
            status = "--" if resolved is None else "yes" if resolved else "no"
            print(f"{trial:5} {height:7g} {means} {format_number(contrast):>8} "
                  f"{sds} {format_number(slope, '+.2f'):>8} {status:>10}")
            comparisons.append(dict(trial=trial, height_mm=height, black_mean=display[0],
                                    white_mean=display[1], edge_mean=display[2], black_white_range=contrast,
                                    black_sd=noise[0], white_sd=noise[1], edge_sd=noise[2],
                                    flank_offset_mm=HEIGHT_EDGE_OFFSET_MM, slope_counts_per_mm=slope,
                                    resolved_both_sides=resolved))
        print(f"Height in mm, reflectance in counts, and slope in counts/mm across ±{HEIGHT_EDGE_OFFSET_MM:g} mm.")
        print("Both sides pass when each step clears the sweep's noise threshold in the same direction.")
        resolved_heights = sorted({row["height_mm"] for row in comparisons if row["resolved_both_sides"]})
        if resolved_heights:
            heights = ", ".join(f"{height:g}" for height in resolved_heights)
            print(f"Resolved lateral feedback on both sides at measured heights (mm): {heights}.")
        elif any(row["resolved_both_sides"] is not None for row in comparisons):
            print("No complete height trial resolved both steps at the tested displacement.")
        save_rows(run.stem, "positions", readings)
        save_rows(run.stem, "comparison", comparisons)

        with_slopes = [row for row in comparisons if row["slope_counts_per_mm"] is not None]
        figure, axes = new_figure(8, 6.5 if with_slopes else 4.5, rows=2 if with_slopes else 1)
        if figure is None:
            return
        axis = axes[0] if with_slopes else axes
        series = [("black", "0.2", "Black"), ("white", "C1", "White"), ("edge", "C0", "Edge")]
        if not any(row["measurement"] in ("black", "white", "edge") for row in readings):
            series = [("minus", "C0", f"−{HEIGHT_EDGE_OFFSET_MM:g} mm"),
                      ("plus", "C1", f"+{HEIGHT_EDGE_OFFSET_MM:g} mm")]
        for label, color, legend in series:
            points = [row for row in readings if row["measurement"] == label]
            if points:
                axis.errorbar([p["height_mm"] for p in points], [p["mean"] for p in points],
                              yerr=[p["sd"] for p in points], fmt="o", color=color, capsize=3, label=legend)
        axis.set_ylabel("Reflectance (counts), mean ± 1 SD")
        axis.grid(alpha=0.2)
        if axis.has_data():
            axis.legend()
        if with_slopes:
            axis = axes[1]
            axis.scatter([row["height_mm"] for row in with_slopes],
                         [row["slope_counts_per_mm"] for row in with_slopes], color="C2")
            axis.axhline(0, color="0.45", linestyle=":")
            axis.set_ylabel("Near-edge slope (counts/mm)")
            axis.grid(alpha=0.2)
        axis.set_xlabel("Mounting height (mm)")
        save_plot(run.stem, figure)

    def report_session(self):
        print("\nLatest results for the working mount")
        self.report_target()
        edge = self.edge if self.edge is not None else self.sweep_edge
        rows = [(label, stats) for label, stats in (("Black", self.black), ("White", self.white),
                                                   ("Edge", edge)) if stats is not None]
        if rows:
            print("Stationary reflectance and noise (counts)")
            print_stats(rows)
        self.report_sweep(self.sweep, self.sweep_done)
        if self.frequency is None:
            print("Effective sampling frequency pending. Run the responsiveness test.")
        else:
            print(f"Effective sampling frequency: {self.frequency:.1f} Hz. "
                  f"Mean API call latency: {self.call_latency:.2f} ms.")


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", type=str.upper, choices=("A", "B", "C", "D"), default=SENSOR_PORT,
                        help=f"Build HAT sensor port (default {SENSOR_PORT})")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR,
                        help=f"Directory for CSV and PNG files (default {OUTPUT_DIR})")
    args = parser.parse_args()
    calibration = Calibration(args.port, args.output_dir.resolve())
    experiments = {
        "1": ("black_white", calibration.black_white),
        "2": ("edge", calibration.edge_test),
        "3": ("lateral", calibration.sweep_test),
        "4": ("responsiveness", calibration.responsiveness),
        "5": ("height", calibration.height_test),
    }
    print(f"MACRO rover color sensor calibration, port {args.port}")
    print(f"Output directory: {calibration.output_dir}")
    print("Use the same course surface, working mount, and lighting for experiments 1–4.")
    print("Keep the rover still for each stationary capture. Stop other rover programs before testing.")
    while True:
        print(MENU)
        try:
            choice = input("Select an experiment: ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if choice == "q":
            break
        if choice == "6":
            calibration.report_session()
        elif choice in experiments:
            name, experiment = experiments[choice]
            try:
                with calibration.recording(name) as run:
                    experiment(run)
            except BackToMenu:
                pass
            except KeyboardInterrupt:
                print("\nExperiment stopped. Returning to the menu.")
            except EOFError:
                print()
                break
            except (OSError, SensorError) as exc:
                print(f"Experiment could not finish. {exc}")
        else:
            print("Choose 1–6 or Q.")
    print("Calibration ended.")


if __name__ == "__main__":
    main()
