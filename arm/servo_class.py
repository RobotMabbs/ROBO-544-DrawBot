from gpiozero import AngularServo

UP = 1
DOWN = 0

class Servo:
    def __init__(self, pin, min_angle, max_angle, up_angle, down_angle):
        self.min_angle = min_angle
        self.max_angle = max_angle
        self.pin = pin
        self.up_angle = up_angle
        self.down_angle = down_angle
        self.servo = AngularServo(self.pin,
                                min_angle=self.min_angle,
                                max_angle=self.max_angle,
                                min_pulse_width=0.5/1000,
                                max_pulse_width=2.5/1000)

        return

    def setState(self, state):
        if state == UP:
            self.up()
        else:
            self.down()

    def up(self):
        self.servo.angle = self.up_angle

    def down(self):
        self.servo.angle = self.down_angle

    def setAngle(self, angle):
        self.servo.angle = angle
