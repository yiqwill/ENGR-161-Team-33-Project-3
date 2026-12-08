from time import sleep

from basehat import HallSensor

if __name__ == "__main__":
    sensor = HallSensor(26)
    try:
        while True:
            if sensor.value == 1:
                print("Magnet detected")
            else:
                print("No magnet detected")
            sleep(0.2)
    except KeyboardInterrupt:
        pass
