from servo_class import Servo
from time import sleep
import os

os.environ["GPIOZERO_PIN_FACTORY"] = "pigpio"

servo = Servo(pin=23, min_angle=0, max_angle=180, up_angle=180, down_angle=0)

try:
    while True:
        print("Up")
        servo.up()
        sleep(1)

        print("Down")
        servo.down()
        sleep(1)

except KeyboardInterrupt:
    servo.up()
    sleep(1)
