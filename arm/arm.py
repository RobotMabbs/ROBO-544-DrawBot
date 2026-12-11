
from bipolar_lgpio_class import Motor
from servo_class import Servo
import time
import mech_math as mm
import numpy as np
import os
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

os.environ["GPIOZERO_PIN_FACTORY"] = "pigpio"

HIGH = 1
LOW = 0

class Command:
    def run(self):
        raise NotImplementedError("Subclasses must implement run()")

class DualMotorCommand(Command):
    def __init__(self, arm, angle1, angle2):
        self.arm = arm
        self.angle1 = angle1
        self.angle2 = angle2

    def run(self):
        self.arm.dualGoto(
            self.angle1,
            self.angle1 + self.angle2
        )

        self.arm.t1 = self.angle1
        self.arm.t2 = self.angle2

    def print(self):
        print(f"Motor command: ({self.angle1}, {self.angle2})")

class ServoCommand(Command):
    def __init__(self, arm, state):
        self.arm = arm
        self.state = state

    def run(self):
        if self.state == 0:
            self.arm.penDown()
        else:
            self.arm.penUp()

    def print(self):
        print(f"Servo command: {self.state}")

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
        time.sleep(0.75)
        return

    def penDown(self):
        self.servo.down()
        time.sleep(0.75)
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

    def getFk(self, t1, t2):
        return mm.dhTransform(self.a1, 0, 0, t1) @ mm.dhTransform(self.a2, 0, 0, t2)

    def getIk(self, x, y):
        a1 = self.a1
        a2 = self.a2
        t2a = 2 * np.arctan(np.sqrt(
            ((a1 + a2)**2 - (x**2 + y**2)) /
            ((x**2 + y**2) - (a1 - a2)**2)
        ))
        t2b = -t2a

        t1a = np.arctan2(y, x) - np.arctan2(a2*np.sin(t2a), a1 + a2*np.cos(t2a))
        t1b = np.arctan2(y, x) - np.arctan2(a2*np.sin(t2b), a1 + a2*np.cos(t2b))

        tself = np.array([self.t1, self.t2])
        ta = np.array([t1a, t2a])
        tb = np.array([t1b, t2b])
        # print(ta)
        # print(tb)
        diffa = np.linalg.norm(np.arctan2(
            np.sin(tself - ta),
            np.cos(tself - ta)
        ))

        diffb = np.linalg.norm(np.arctan2(
            np.sin(tself - tb),
            np.cos(tself - tb)
        ))

        if diffa < diffb:
            return ta
        return tb

    def dualGoto(self, theta1, theta2):
        step1 = int(theta1*(self.m1.oneRevolution / (2 * np.pi)))
        step2 = int(theta2*(self.m2.oneRevolution / (2 * np.pi)))

        newpos1 = step1
        newpos2 = step2

        # while newpos1 > self.m1.oneRevolution:
        #     newpos1 -= self.m1.oneRevolution
        # while newpos2 > self.m2.oneRevolution:
        #     newpos2 -= self.m2.oneRevolution

        # larger diff travels at max speed, and smaller diff travels slower
        delta1 = newpos1 - self.m1.position
        delta2 = newpos2 - self.m2.position

        # Figure which direction to turn
        # if delta1 > self.m1.oneRevolution/2:
        #     delta1 -= self.m1.oneRevolution
        # elif delta1 < -self.m1.oneRevolution/2:
        #     delta1 += self.m1.oneRevolution

        # if delta2 > self.m2.oneRevolution/2:
        #     delta2 -= self.m2.oneRevolution
        # elif delta2 < -self.m2.oneRevolution/2:
        #     delta2 += self.m2.oneRevolution

        if delta1 > 0:
            self.m1.setDir(self.m1.CLOCKWISE)
        elif delta1 < 0:
            delta1 = 0 - delta1
            self.m1.setDir(self.m1.ANTICLOCKWISE)

        if delta2 > 0:
            self.m2.setDir(self.m2.CLOCKWISE)
        elif delta2 < 0:
            delta2 = 0 - delta2
            self.m2.setDir(self.m2.ANTICLOCKWISE)

        diff1 = np.abs(delta1)
        diff2 = np.abs(delta2)

        pulse = 0.001
        if diff1 > diff2:
            m1interval = pulse
            m2interval = pulse * (2*diff1/diff2 - 1) if diff2 != 0 else float('inf')
        else:
            m2interval = pulse
            m1interval = pulse * (2*diff2/diff1 - 1) if diff1 != 0 else float('inf')

        # print(f"d1: {delta1}, delay: {m1interval}")
        # print(f"d2: {delta2}, delay: {m2interval}")

        next_step_m1 = time.perf_counter() + m1interval
        next_step_m2 = time.perf_counter() + m2interval
        m1state = LOW
        m2state = LOW

        try:
            while diff1 > 0 or diff2 > 0:
                # print(f"d1: {delta1}, d2: {delta2}")
                # print(f"current: {current_time}, m2: {next_step_m2}")

                # Check if it's time to toggle Motor 1
                if time.perf_counter() >= next_step_m1 and diff1 > 0:
                    if m1state == LOW:
                        m1state = HIGH
                        self.m1.setHigh()
                        next_step_m1 = time.perf_counter() + pulse
                    else:
                        m1state = LOW
                        self.m1.setLow()
                        next_step_m1 = time.perf_counter() + m1interval
                        diff1 -= 1

                # Check if it's time to toggle Motor 2
                if time.perf_counter() >= next_step_m2 and diff2 > 0:
                    if m2state == LOW:
                        m2state = HIGH
                        self.m2.setHigh()
                        next_step_m2 = time.perf_counter() + pulse
                    else:
                        m2state = LOW
                        self.m2.setLow()
                        next_step_m2 = time.perf_counter() + m2interval
                        diff2 -= 1
            self.m1.position = step1
            self.m2.position = step2

            # time.sleep(0.0001)

        except KeyboardInterrupt:
            print("\nStopping motors.")
            self.stop()

    def move(self, x, y):
        # if x > self.boundx
        thetas = self.getIk(x, y)
        t1 = thetas[0]
        t2 = thetas[1] + t1

        self.dualGoto(theta1=t1, theta2=t2)

        self.t1 = t1
        self.t2 = thetas[1]
        self.x = x;
        self.y = y;

    def scaleToRobot(self, paths, imshape, drawsize, offset):
        newpaths = []
        for path in paths:
            newpath = []
            for pt in path:
                x = pt[1]
                y = pt[0]
                newpath.append([x, y])
            newpath = newpath * (drawsize / imshape) + offset
            newpaths.append(newpath)
        return newpaths

    def generateCommands(self, paths):
        commands = []
        for path in paths:

            for i, point in enumerate(path):
                thetas = self.getIk(point[0], point[1])
                commands.append(DualMotorCommand(self, thetas[0], thetas[1]))
                if i == 0:
                    commands.append(ServoCommand(self, 0)) # Pen down

            # repeat start
            repeat = int(len(path) * 0.05)
            for i, point in enumerate(path[:repeat]):
                thetas = self.getIk(point[0], point[1])
                commands.append(DualMotorCommand(self, thetas[0], thetas[1]))

            commands.append(ServoCommand(self, 1)) # Pen down
        return commands

    def previewCommands(self, commands):
        for command in commands:

            if isinstance(command, DualMotorCommand):
                t1 = command.angle1
                t2 = command.angle2
                T = self.getFk(t1, t2)
                pos = T[0:2, 3]
                plt.plot(pos[1], pos[0], "ro")

        plt.plot(0, 0, "bo")
        plt.gca().invert_yaxis()
        plt.gca().invert_xaxis()
        plt.show()

    def executeCommands(self, commands):
        try:
            for command in commands:
                command.run()

        except KeyboardInterrupt:
            print("\nStopping arm.")
            self.stop()

    def testTurn(self, theta1, theta2):
        step1 = int(theta1*(self.m1.oneRevolution / (2 * np.pi)))
        step2 = int(theta2*(self.m2.oneRevolution / (2 * np.pi)))

        # print(f"pos1: {self.m1.position}")
        # print(f"pos2: {self.m2.position}")

        # print(f"step1: {step1}")
        # print(f"step2: {step2}")

        self.dualGoto(theta1, theta2)

    def stop(self):
        self.m1.stop()
        self.m2.stop()

    # def moveOne(self, x, y):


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
    servo = Servo(pin=23, min_angle=0, max_angle=180, up_angle=180, down_angle=0)

    arm = Arm(25.4, 20.32, m1, m2, servo)
    # arm.penUp()
    # arm.penDown()
    # arm.penUp()
    # print(f"ik: \n{arm.getIk(20.32, 25.4)}")
    # print(f"one rev: {arm.m1.oneRevolution}")

    np.set_printoptions(precision=3, suppress=True)
    # print(f"fk: \n{arm.getFk()}")

    print(f"ik: \n{arm.getIk(15.32, 30.4)}")
    # print(f"pos: {m1.position}, {m2.position}")

    # arm.testTurn(0, np.pi/2 + np.pi/8)
    # arm.testTurn(0, np.pi/2)

    # m1.turn(1000, m1.CLOCKWISE)
    # m1.turn(1000, m1.ANTICLOCKWISE)

    # m2.turn(1000, m2.CLOCKWISE)
    # m2.turn(1000, m2.ANTICLOCKWISE)

    # arm.testTurn(0.1, 1.795)
    # Cross
    # for i in range(1, 5):
    #     arm.move(25.4, 20.32)
    #     arm.move(30.4, 20.32) # left
    #     arm.move(25.4, 20.32)
    #     arm.move(25.4, 25.32) # up
    #     arm.move(25.4, 20.32)
    #     arm.move(20.4, 20.32) # right
    #     arm.move(25.4, 20.32)
    #     arm.move(25.4, 15.32) # down

    # for i in range(1, 5):
    #     p1 = arm.m1.position
    #     p2 = arm.m2.position

    #     # Move motor 1 forward and back
    #     arm.dualGoto(p1 + 1000, p2)
    #     arm.dualGoto(p1, p2)

    #     # Move motor 2 forward and back
    #     arm.dualGoto(p1, p2 + 1000)
    #     arm.dualGoto(p1, p2)

    # Square
    # arm.penDown()
    # arm.move(25.4, 20.32)
    # arm.move(30.4, 25.32) # (top left)
    # arm.move(20.4, 25.32) # (top right)
    # arm.move(20.4, 15.32) # (bottom right)
    # arm.move(30.4, 15.32) # (bottom left)
    # arm.move(30.4, 25.32) # (top left)
    # arm.move(25.4, 20.32)
    # arm.penUp()

    # for i in range(1, 5):
    #     arm.testTurn(0, np.pi/2 + np.pi/8)
    #     arm.testTurn(0, np.pi/2 - np.pi/8)
    #     arm.testTurn(np.pi/8, np.pi/2)
    #     arm.testTurn(-np.pi/8, np.pi/2)

    # arm.penDown()
    # rev1 = m1.getRevolution()
    # rev2 = m2.getRevolution()
    # start2 = m2.position
    # for i in range(1, 5):
    #     m1.goto(int(rev1*0.05))
    #     m1.goto(0)
    #     m2.goto(start2 +int(rev2*0.05))
    #     m2.goto(start2);
    # arm.penUp()
    # arm.move(35, -10)
    arm.stop()

