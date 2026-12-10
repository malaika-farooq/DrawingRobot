#!/usr/bin/env pybricks-micropython
"""
Distance check: draws an "L" with KNOWN lengths so you can measure with a ruler.

   Y line : 60 mm straight up   (from the corner point)
   X line : 100 mm straight across

Run it, measure both lines on the paper (mm), then fix the numbers in main.py:

   new X_GEAR_TEETH = X_GEAR_TEETH * (measured X length / 100)
   new Y_GEAR_TEETH = Y_GEAR_TEETH * (measured Y length / 60)

Example: the X line measures 92 mm  ->  24 * 92/100 = 22.1  (X_GEAR_TEETH = 22.1).
(The number does not have to be a whole tooth count: it is just a scale factor.)
If a line is LONGER than commanded, the number goes UP. If SHORTER, DOWN.
Run again after changing; both lines should now measure 100 and 60.
"""

import main as robot
from pybricks.tools import wait

X_LEN = 100
Y_LEN = 60
X0 = 10
Y0 = 10
SPEED = 12

robot.ev3.screen.clear()
robot.ev3.screen.draw_text(0, 0, "Distance check")
robot.ev3.screen.draw_text(0, 20, "X %d mm  Y %d mm" % (X_LEN, Y_LEN))

robot.home()
robot.move_to(X0, Y0)
wait(300)
robot.pen_down()
wait(300)

print("Y line: %d mm" % Y_LEN)
robot.line_to(X0, Y0 + Y_LEN, SPEED)
wait(300)
print("angles after Y line: X=%d Y=%d" % (robot.mx.angle(), robot.my.angle()))
robot.pen_up()

robot.move_to(X0, Y0)
wait(300)
robot.pen_down()
wait(300)

print("X line: %d mm" % X_LEN)
robot.line_to(X0 + X_LEN, Y0, SPEED)
wait(300)
print("angles after X line: X=%d Y=%d" % (robot.mx.angle(), robot.my.angle()))
robot.pen_up()
robot.move_to(0, 0)

print("DONE. Measure the lines. X should be %d mm, Y should be %d mm." % (X_LEN, Y_LEN))
robot.ev3.screen.clear()
robot.ev3.screen.draw_text(0, 0, "Measure the lines")
robot.ev3.speaker.beep()
wait(10000)