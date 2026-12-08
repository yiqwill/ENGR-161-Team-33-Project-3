from buildhat import Motor
from math import pi
from time import monotonic, sleep

# Editable settings
TARGET_SPEED = 12.8     # cm/s (15 to 30)
WHEEL_DIAMETER = 2.6 * 2.54  # cm
ACCEL_END = 35.0          # cm: reach full speed before 50 cm
DECEL_START = 250.0       # cm: end of timed section
STOP_DISTANCE = 280.0     # cm: leave room for coasting / rover length
MIN_SPEED = 5.0           # cm/s: minimum moving command
LEFT_TRIM = 1.0           # adjust if rover drifts
RIGHT_TRIM = 1.05
TIMEOUT = 40.0            # seconds
LOOP_DELAY = 0.05         # seconds

if not 10 <= TARGET_SPEED <= 30:
    raise ValueError('Target speed must be 15 to 30 cm/s')

circumference = pi * WHEEL_DIAMETER
right_drive = Motor('A')
left_drive = Motor('B')

def drive(speed):
    # Convert linear speed (cm/s) into motor RPM.a
    rpm = 60 * speed / circumference
    right_drive.start(min(100, rpm * RIGHT_TRIM))
    left_drive.start(-min(100, rpm * LEFT_TRIM))


try:
    '''right_drive.set_speed_unit_rpm(True)
    left_drive.set_speed_unit_rpm(True)'''

    right_start = right_drive.get_position()
    left_start = left_drive.get_position()
    start_time = monotonic()
    distance = 0.0
    timed_start = None
    timed_end = None
    drive(MIN_SPEED)

    while distance < STOP_DISTANCE:
        if monotonic() - start_time > TIMEOUT:
            raise TimeoutError('Speed test exceeded time limit')

        # Average forward wheel rotation, correcting for motor directions.
        right_deg = right_drive.get_position() - right_start
        left_deg = left_start - left_drive.get_position()
        distance = (right_deg + left_deg) / 2 / 360 * circumference
        now = monotonic()

        if timed_start is None and distance >= 50:
            timed_start = now
        if timed_end is None and distance >= 250:
            timed_end = now

        if distance >= STOP_DISTANCE:
            break
        elif distance < ACCEL_END:
            # Gradually increase the commanded speed.
            fraction = max(0, distance / ACCEL_END)
            speed = MIN_SPEED + (TARGET_SPEED - MIN_SPEED) * fraction
        elif distance < DECEL_START:
            speed = TARGET_SPEED
        else:
            # Gradually decrease the commanded speed.
            fraction = (STOP_DISTANCE - distance) / (STOP_DISTANCE - DECEL_START)
            speed = MIN_SPEED + (TARGET_SPEED - MIN_SPEED) * fraction

        drive(speed)
        sleep(LOOP_DELAY)

finally:
    # Attempt to stop both motors even if one stop command raises an error.
    try:
        right_drive.stop()
    finally:
        left_drive.stop()

if timed_start is not None and timed_end is not None:
    elapsed = timed_end - timed_start
    print(f'Estimated 200 cm time: {elapsed:.2f} s')
    print(f'Estimated average speed: {200 / elapsed:.2f} cm/s')
    print(f'Target time: {200 / TARGET_SPEED:.2f} s')
