#!/usr/bin/env python3
#
# Raspberry Pi Unipolar Stepper Motor test bipolar_class.py
# Author : Bob Rathbone
# $Id: test_26_nema17.py,v 1.4 2025/08/09 11:13:04 bob Exp $
# Site   : http://www.bobrathbone.com
#
# NEMA-17 unipolar stepper motor test
# Uses the A4988 H-bridge circuit driver board.

import os
import time
import atexit
import signal

from bipolar_lgpio_class import Motor   # Uses LGPIO library
# This program can also be used with RPi GPIO. Comment out previous lie and uncomment next
#from bipolar_class import Motor    # Usses RPi.GPIO library

# NEMA-17 Unipolar Motor BCM GPIO definitions
# Comment out the incorrect definition and un-comment the correct one

# Motor1 = DRV8825(dir_pin=13, step_pin=19, enable_pin=12, mode_pins=(16, 17, 20))
# Motor2 = DRV8825(dir_pin=24, step_pin=18, enable_pin=4, mode_pins=(21, 22, 27))

def signal_handler(sig, frame):
    print(f"\nStopping!");
    motora.stop()
    print(f"Stopped");
    exit()

signal.signal(signal.SIGINT, signal_handler)

motora = Motor(step=19,direction=13,enable=12,ms1=16,ms2=17,ms3=20)
motorb = Motor(step=18,direction=24,enable=4,ms1=21,ms2=22,ms3=27)

motora.setDebug(True)
motora.init()

motorb.setDebug(True)
motorb.init()

revolution = motora.setStepSize(Motor.SIXTEENTH)
revolution = motora.getRevolution()
print("revolution = " + str(revolution))
print("Goto",int(revolution*0.05))
motora.goto(int(revolution*0.05))
print("Goto",int(revolution*0))
motora.goto(int(revolution*0))
motora.stop()

revolution = motorb.setStepSize(Motor.SIXTEENTH)
revolution = motorb.getRevolution()
print("revolution = " + str(revolution))
print("Goto",int(revolution*0.05))
motorb.goto(int(revolution*0.05))
# time.sleep(1)
print("Goto",int(revolution*0))
motorb.goto(int(revolution*0))
motorb.stop()
exit()

# print ("Motor A Clockwise Full step")
# revolution = motora.setStepSize(Motor.EIGHTH)
# motora.turn(0.1*revolution, Motor.CLOCKWISE)
# time.sleep(1)
# exit()

print ("Motor A Anticlockwise Full step")
revolution = motora.setStepSize(Motor.EIGHTH)
motora.turn(0.1*revolution, Motor.ANTICLOCKWISE)
time.sleep(1)
exit()

print ("Motor A Clockwise Sixteenth step")
revolution = motora.setStepSize(Motor.SIXTEENTH)
motora.turn(revolution/2, Motor.CLOCKWISE)
time.sleep(1)

revolution = motora.setStepSize(Motor.QUARTER)
revolution = motora.getRevolution()
print ("revolution = " + str(revolution))
print("Goto",int(revolution/4))
motora.goto(int(revolution/4))
time.sleep(1)
print("Goto",int(revolution*3/4))
motora.goto(int(revolution*3/4))
time.sleep(1)
print("Goto",int(revolution/2))
motora.goto(int(revolution/2))
time.sleep(1)

print ("Motor A go CLOCKWISE in 16 x 12 steps")
revolution = motora.setStepSize(Motor.FULL)
step = 12
count = 1
x = range(12, 200, step)
for pos in x:
    print("  %d Goto position %d" % (count,pos))
    motora.goto(pos)
    count += 1
    time.sleep(0.5)

print("Unlock motora")
motora.unlock()
time.sleep(4)
print("Lock motora")
motora.lock()
time.sleep(4)

# Reset motor otherwise it will become hot
motora.reset()
# Close the motor
motora.close()

# End of program

# set tabstop=4 shiftwidth=4 expandtab
# retab
