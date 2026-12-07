
from bipolar_lgpio_class import Motor
from servo_class import Servo
import time
import mech_math as mm
import numpy as np
import os

os.environ["GPIOZERO_PIN_FACTORY"] = "pigpio"

HIGH = 1
LOW = 0

class Arm:
    # bounds = distances from starting position that robot is allowed to move
    # bounds = (left, right, up, down)
    # position in cm
    # degrees in radians
    def __init__(self, lengtha1, lengtha2, m1, m2, servo, bounds=(0, 0, 10, 10)):
        self.a1 = lengtha1
        self.a2 = lengtha2
        self.m1 = m1
        self.m2 = m2
        self.servo = servo
        self.boundx = bounds[:2]
        self.boundy = bounds[2:]
        self.x = self.a1;
        self.y = self.a2;
        self.t1 = 0;
        self.t2 = np.pi/2;

        self.servo.up()
        self.m1.init()
        self.m1.setStepSize(Motor.EIGHTH)
        self.m1.setPositionAngle(self.t1)
        self.m2.init()
        self.m2.setStepSize(Motor.EIGHTH)
        self.m2.setPositionAngle(self.t2)
        # self.start = self.getIk(self.x , self.y)
        return

    def penUp(self):
        self.servo.up()
        time.sleep(1.5)
        return

    def penDown(self):
        self.servo.down()
        time.sleep(1.5)
        return

    def clamp(value, min_val, max_val):
        return max(min_val, min(value, max_val))

    """
    start pos:
    [ 0.   -1.    0.   25.4 ]
    [ 1.    0.    0.   20.32]
    [ 0.    0.    1.    0.  ]
    [ 0.    0.    0.    1.  ]
    """
    def getFk(self):
        return mm.dhTransform(self.a1, 0, 0, self.t1) @ mm.dhTransform(self.a2, 0, 0, self.t2)

    def getIk(self, x, y):
        t2a = 2 * np.arctan(np.sqrt(
            ((self.a1 + self.a2)**2 - (x**2 + y**2)) /
            ((x**2 + y**2) - (self.a1 - self.a2)**2)
        ))
        t2b = -t2a

        t1a = np.arctan2(y, x) - \
            np.arctan2(self.a2 * np.sin(t2a), self.a1 + self.a2 * np.cos(t2a))
        t1b = np.arctan2(y, x) - \
            np.arctan2(self.a2 * np.sin(t2b), self.a1 + self.a2 * np.cos(t2b))

        tself = np.array([self.t1, self.t2])
        ta = np.array([t1a, t2a])
        tb = np.array([t1b, t2b])
        diffa = np.sqrt(np.sum( (tself - ta)**2 ))
        diffb = np.sqrt(np.sum( (tself - tb)**2 ))

        if diffa < diffb:
            return ta
        return tb

    def dualGoto(self, step1, step2):
        newpos1 = step1
        newpos2 = step2
        while newpos1 > m1.oneRevolution:
            newpos1 -= m1.oneRevolution
        while newpos2 > m2.oneRevolution:
            newpos2 -= m2.oneRevolution

        # larger diff travels at max speed, and smaller diff travels slower
        delta1 = np.abs(newpos1 - self.m1.position)
        delta2 = np.abs(newpos2 - self.m2.position)

        pulse=0.0007
        if delta1 > delta2:
            m1interval = pulse
            m2interval = (delta1 / delta2)*2*pulse - pulse if delta2 != 0 else float('inf')
        else:
            m2interval = pulse
            m1interval = (delta2 / delta1)*2*pulse - pulse if delta1 != 0 else float('inf')

        # Figure which direction to turn
        if delta1 > self.m1.oneRevolution/2:
            delta1 = self.m1.oneRevolution/2 - delta1
        elif delta1 < (0-self.m1.oneRevolution/2):
            delta1 = self.m1.oneRevolution + delta1

        if delta2 > self.m2.oneRevolution/2:
            delta2 = self.m2.oneRevolution/2 - delta1
        elif delta2 < (0-self.m2.oneRevolution/2):
            delta2 = self.m2.oneRevolution + delta1

        if delta1 > 0:
            self.m1.setDir(self.m1.CLOCKWISE)
        elif delta1 < 0:
            delta1 = 0 - delta1
            self.m1.setDir(self.m1.ANTICLOCKWISE)

        if delta2 > 0:
            self.m2.setDir(self.m2.CLOCKWISE)
        elif delta2 < 0:
            delta2 = 0 - delta2
            self.m2.setDir(self.m1.ANTICLOCKWISE)

        print(f"d1: {delta1}, delay: {m1interval}")
        print(f"d2: {delta2}, delay: {m2interval}")

        next_step_m1 = time.perf_counter() + m1interval
        next_step_m2 = time.perf_counter() + m2interval
        m1state = LOW
        m2state = LOW

        try:
            while delta1 > 0 or delta2 > 0:
                current_time = time.perf_counter()
                # print(f"d1: {delta1}, d2: {delta2}")
                # print(f"current: {current_time}, m2: {next_step_m2}")

                # Check if it's time to toggle Motor 1
                if current_time >= next_step_m1 and delta1 > 0:
                    if m1state == LOW:
                        m1state = HIGH
                        self.m1.setHigh()
                        next_step_m1 = current_time + pulse
                    else:
                        m1state = LOW
                        self.m1.setLow()
                        next_step_m1 = current_time + m1interval
                        delta1 -= 1

                # Check if it's time to toggle Motor 2
                if current_time >= next_step_m2 and delta2 > 0:
                    if m2state == LOW:
                        m2state = HIGH
                        self.m2.setHigh()
                        next_step_m2 = current_time + pulse
                    else:
                        m2state = LOW
                        self.m2.setLow()
                        next_step_m2 = current_time + m2interval
                        delta2 -= 1


                # time.sleep(0.00001)

        except KeyboardInterrupt:
            print("\nStopping motors.")
            self.stop()

    def move(self, x, y):
        thetas = self.getIk(x, y)
        t1 = thetas[0]
        t2 = thetas[1]

        print(f"t1: {t1}")
        print(f"t2: {t2}")

        step1 = int((t1 / (2 * np.pi)) * self.m1.oneRevolution)
        step2 = int((t2 / (2 * np.pi)) * self.m2.oneRevolution)

        print(f"pos1: {self.m1.position}")
        print(f"pos2: {self.m2.position}")

        print(f"step1: {step1}")
        print(f"step2: {step2}")

        self.m1.goto(step1)
        self.t1 = t1
        self.m2.goto(step2)
        self.t2 = t2

        self.m1.stop()
        self.m2.stop()
        return

    def testTurn(self, theta):
        step1 = int((theta / (2 * np.pi)) * self.m1.oneRevolution)
        step2 = int((theta / (2 * np.pi)) * self.m2.oneRevolution)

        print(f"pos1: {self.m1.position}")
        print(f"pos2: {self.m2.position}")
        
        print(f"step1: {step1}")
        print(f"step2: {step2}")

        # self.m1.goto(step1)
        self.m2.goto(step2)
        # self.m1.goto(0)
        # self.m2.goto(np.pi)
        self.m1.stop()
        self.m2.stop()

    def stop(self):
        self.m1.stop()
        self.m2.stop()

# Test routine
if __name__ == '__main__':
    def signal_handler(sig, frame):
        print(f"\nStopping!");
        m1.stop()
        m2.stop()
        print(f"Stopped");
        exit()

    m1 = Motor(step=19,direction=13,enable=12,ms1=16,ms2=17,ms3=20)
    m2 = Motor(step=18,direction=24,enable=4,ms1=21,ms2=22,ms3=27)
    servo = Servo(pin=23, min_angle=0, max_angle=180, up_angle=120, down_angle=0)

    arm = Arm(20.32, 25.4, m1, m2, servo)
    # arm.penUp()
    # arm.penDown()
    # arm.penUp()

    np.set_printoptions(precision=3, suppress=True)
    print(f"fk: \n{arm.getFk()}")

    print(f"ik: \n{arm.getIk(20.32, 25.4)}")
    print(f"pos: {m1.position}, {m2.position}")
    arm.dualGoto(1000, 7920)
    arm.stop()
    # arm.move(20.32, 25.4)
    # arm.move(10.32, 25.4)


    # arm.move(26.4, 10)
    # arm.testTurn(np.pi/2 + np.pi/4)

