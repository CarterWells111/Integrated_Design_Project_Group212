from machine import Pin, PWM
from utime import sleep

class Motor:
    def __init__(self, dirPin, PWMPin):
        self.mDir = Pin(dirPin, Pin.OUT)  # set motor direction pin
        self.pwm = PWM(Pin(PWMPin))  # set motor pwm pin
        self.pwm.freq(1000)  # set PWM frequency
        self.pwm.duty_u16(0)  # set duty cycle - 0=off
        
    def off(self):
        self.pwm.duty_u16(0)
        
    def Forward(self, speed=100):
        self.mDir.value(0)                     # forward = 0 reverse = 1 motor
        self.pwm.duty_u16(int(65535 * speed / 100))  # speed range 0-100 motor

    def Reverse(self, speed=30):
        self.mDir.value(1)
        self.pwm.duty_u16(int(65535 * speed / 100))


def test_motor3():
    motor3 = Motor(dirPin=4, PWMPin=5)  # Motor 3 is controlled from Motor Driv2 #1, which is on GP4/5

    while True:
        print("Forward")
        motor3.Forward()
        sleep(1)
        print("Reverse")
        motor3.Reverse()
        sleep(1)


def test_motor4():
    # Motor 4 is on Motor Driv2 #2: PWM on GP6, DIR on GP7 (reverse order of motor 3).
    # Source: PicoBot - Getting Started, p.4 pinout.
    motor4 = Motor(dirPin=7, PWMPin=6)

    try:
        while True:
            print("Forward")
            motor4.Forward()
            sleep(1)
            print("Reverse")
            motor4.Reverse()
            sleep(1)
    finally:
        motor4.off()  # stop the motor when the test is interrupted (Ctrl-C / Stop)
        print("Motor 4 off")


def test_both_motors(speed=50):
    # Drive motor 3 and motor 4 together. Each test function above loops forever,
    # so calling them one after another never reaches the second one.
    motor3 = Motor(dirPin=4, PWMPin=5)
    motor4 = Motor(dirPin=7, PWMPin=6)

    try:
        while True:
            print("Both forward")
            motor3.Forward(speed)
            motor4.Forward(speed)
            sleep(2)

            print("Both reverse")
            motor3.Reverse(speed)
            motor4.Reverse(speed)
            sleep(2)

            print("Opposite directions (spin on the spot)")
            motor3.Forward(speed)
            motor4.Reverse(speed)
            sleep(2)

            print("Pause")
            motor3.off()
            motor4.off()
            sleep(1)
    finally:
        # Stop both motors when the test is interrupted (Ctrl-C / Stop)
        motor3.off()
        motor4.off()
        print("Both motors off")


# Wheel layout measured on the bench: motor 3 = right wheel, motor 4 = left wheel.
# The motors are mirrored, so the same command turns the wheels opposite ways.
# Forward sign per wheel: +1 means Forward() drives the vehicle forward, -1 means Reverse() does.
# If test_drive_straight() moves the vehicle backwards, flip BOTH signs.
RIGHT_FORWARD_SIGN = 1   # motor 3
LEFT_FORWARD_SIGN = -1   # motor 4


def drive_wheel(motor, forward_sign, speed):
    # speed > 0 drives the vehicle forward, speed < 0 backward, 0 stops.
    if speed == 0:
        motor.off()
    elif speed * forward_sign > 0:
        motor.Forward(abs(speed))
    else:
        motor.Reverse(abs(speed))


def test_drive_straight(speed=50, seconds=2):
    # Runs once (no loop) so the vehicle does not drive off the bench:
    # forward, stop, backward, stop.
    right = Motor(dirPin=4, PWMPin=5)  # motor 3
    left = Motor(dirPin=7, PWMPin=6)   # motor 4

    try:
        print("Vehicle forward")
        drive_wheel(right, RIGHT_FORWARD_SIGN, speed)
        drive_wheel(left, LEFT_FORWARD_SIGN, speed)
        sleep(seconds)

        print("Stop")
        right.off()
        left.off()
        sleep(1)

        print("Vehicle backward")
        drive_wheel(right, RIGHT_FORWARD_SIGN, -speed)
        drive_wheel(left, LEFT_FORWARD_SIGN, -speed)
        sleep(seconds)
    finally:
        # Always stop both wheels, including on Ctrl-C / Stop
        right.off()
        left.off()
        print("Both motors off")


if __name__ == "__main__":
    # Pick exactly one test. The single-motor and both-motor tests loop until Ctrl-C.
    # test_motor3()
    # test_motor4()
    # test_both_motors()
    test_drive_straight()
