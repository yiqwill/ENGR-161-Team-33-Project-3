from buildhat import Motor
from basehat import LineFinder
from basehat import HallSensor
from buildhat import ColorSensor
from basehat import UltrasonicSensor
import time

#CONFIRMED
right_drive = Motor('A')
left_drive = Motor('B')
color_sensor = ColorSensor('C')
arm = Motor('D')

left_sensor = LineFinder(5)
right_sensor = LineFinder(24)
hall_sensor = HallSensor(26)
ultra_sensor = UltrasonicSensor(23)

LEFT_DIRECTION = -1
RIGHT_DIRECTION = 1
WHEEL_ADJUSTMENT_FACTOR = 1.931 #wheel rotation = rover rotation * 1.931

#Desired degrees of rover rotation
SMALL_TURN = 5    
MEDIUM_TURN = 10    
LARGE_TURN = 20  

RUN_LINE_FINDING = 0
RUN_ARM_TEST = 0
RUN_HALL_TEST = 0
RUN_DRIVE_TEST = 1

left_straight = 40
right_straight = 40
turn_drop = 10
arm_speed = -10
gap_time = 5
eject_time = 2
arm_lift_time = 1

site_location = 0
drop_off_location = 2

# positive values - go forward
def drive(left_speed, right_speed):
    left_drive.start(left_speed * LEFT_DIRECTION)
    right_drive.start(right_speed * RIGHT_DIRECTION)
    
def stop_motors():
    left_drive.stop()
    right_drive.stop()
    arm.stop()
    
try:
    start_time = time.monotonic()
    last_command = None
    cargo_ejected = False
    turning_left = False
    turning_right = False
    last_hall_reading = False

    #Testing
    if RUN_ARM_TEST:
        arm.start(arm_speed)
        time.sleep(eject_time)
        arm.stop()

    if RUN_HALL_TEST:
        while True:
            hall_reading = hall_sensor.value
            print(f"Hall Sensor Reading: {hall_reading}")
            if hall_reading != last_hall_reading:
                site_location += 1
                last_hall_reading = hall_reading
                
            time.sleep(0.1)
        
    if RUN_DRIVE_TEST:
        drive(left_straight, right_straight)
        time.sleep(20)
        stop_motors()
    
    while RUN_LINE_FINDING:
        
        left_black = (left_sensor.value == 1)
        right_black = (right_sensor.value == 1)
        center_black = (color.get_color == "black")
        drop_off_detected = (hall_sensor.value == 1)
        

        if drop_off_detected != last_hall_reading and True:
            site_location += 1
            last_hall_reading = drop_off_detected
        
        now = time.monotonic()


        if site_location == 0:
            if not center_black and not left_black and not right_black:
                time_last_white = time.monotonic
                command = (left_straight, right_straight)

            if left_black and not right_black and not center_black:
                command = (left_straight - turn_drop, right_straight)
                turning_left = True

            elif right_black and not left_black and not center_black:
                command = (left_straight, right_straight - turn_drop)
                turning_right = True

            elif center_black:
                command = (left_straight, right_straight)

            elif not center_black and not left_black and not right_black and (time_last_white - now) == 2:
                stop_motors()
                print("Nothing seen in 2 seconds...Stopping")

        else:
            if site_location == drop_off_location:
                if not center_black and not left_black and not right_black:
                                time_last_white = time.monotonic
                                command = (left_straight, right_straight)
                
                if left_black and not right_black:
                                command = (left_straight - turn_drop, right_straight)
                                turning_left = True
                
                elif right_black and not left_black:
                                command = (left_straight, right_straight - turn_drop)
                                turning_right = True
                
                elif center_black and not (right_black or left_black) :
                                command = (left_straight, right_straight)
                
                elif not center_black and not left_black and not right_black and (time_last_white - now) == 2:
                                
                                stop_motors()
                                print("Nothing seen in 2 seconds...Stopping")

                if not cargo_ejected and (site_location == (drop_off_location + 1) ):
                            print(f"Ejecting cargo... Hall Sensor? {drop_off_detected}")
                            stop_motors()
                
                            arm.start(arm_speed)
                            time.sleep(arm_lift_time)
                            arm.start(-arm_speed)
                            time.sleep(arm_lift_time)
                            arm.stop()
                
                            cargo_ejected = True
                            last_command = None
    
        if command != last_command:
            drive(*command)
            if turning_left:
                print("Turning Left")
                time.sleep(0.5)
                '''while left_black:
                    time.sleep(0.01)
                    left_black = (left_sensor.value == 1)'''
                turning_left = False
            elif turning_right:
                print("Turning Right")
                while right_black:
                    time.sleep(0.01)
                    right_black = (right_sensor.value == 1)
                turning_right = False
            else:
                time.sleep(0.1)
            last_command = command
            print(f"Left black: {left_black}, Right black: {right_black}, "f"Command: {command}", f"Time {(now - start_time):.2f}")
            
        
    
except KeyboardInterrupt:
    print("You pressed ctrl+C. Program terminating.")
finally:
    # Always stop both motors
    stop_motors()



