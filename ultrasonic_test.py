from time import sleep

from basehat import UltrasonicSensor


if __name__ == "__main__":
    sensor = UltrasonicSensor(16)
    try:
        while True:
            print(f"{sensor.getDist} cm")
            sleep(0.2)
    except KeyboardInterrupt:
        pass
