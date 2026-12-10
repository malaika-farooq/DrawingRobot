#!/usr/bin/env pybricks-micropython
"""
RULER CALIBRATION - the robot does not guess millimetres, you measure them.

Put paper under the pen, then run. The robot homes, then makes 3 dots:

   dot 0 : at the home/origin position
   dot X : after moving X axis exactly X_CAL_DEG motor degrees from dot 0
   dot Y : after moving Y axis exactly Y_CAL_DEG motor degrees from dot 0

With a ruler measure (in mm):
   dot 0 -> dot X   =>  type it as X_CAL_MM in main.py
   dot 0 -> dot Y   =>  type it as Y_CAL_MM in main.py
(Keep X_CAL_DEG / Y_CAL_DEG in main.py equal to the values below.)

Run it again after changing main.py: the distances should then be
exactly what is printed on the screen (about 100 mm / 50 mm).
"""

import main as robot
from pybricks.parameters import Stop
from pybricks.tools import wait

X_CAL_DEG = robot.X_CAL_DEG     # degrees to move X
Y_CAL_DEG = robot.Y_CAL_DEG     # degrees to move Y
SPEED = 120                     # deg/s
DOT_HOLD_S = 8                  # pen rests on the paper this long at each dot

ev3 = robot.ev3
ev3.screen.clear()
ev3.screen.draw_text(0, 0, "Calibration")
ev3.screen.draw_text(0, 20, "X %d deg" % X_CAL_DEG)
ev3.screen.draw_text(0, 40, "Y %d deg" % Y_CAL_DEG)

robot.home()                    # angle 0 on both axes = origin


def dot(name):
    """Lower the pen and hold it for DOT_HOLD_S seconds so you can mark the
    spot under the pen tip with a marker. Beeps when it lifts."""
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, "MARK NOW: " + name)
    ev3.screen.draw_text(0, 20, "pen down %d s" % DOT_HOLD_S)
    robot.pen_down()
    ev3.speaker.beep()
    wait(DOT_HOLD_S * 1000)
    robot.pen_up()
    ev3.speaker.beep()


dot("0")                                                 # dot 0
print("dot 0 at origin")

# X: move away from the sensor by exactly X_CAL_DEG
robot.mx.run_target(SPEED, -robot.X_HOME_SIGN * X_CAL_DEG, Stop.HOLD, True)
dot("X")
print("dot X after %d deg (X angle=%d)" % (X_CAL_DEG, robot.mx.angle()))
robot.mx.run_target(SPEED, 0, Stop.HOLD, True)           # back to origin

# Y: move away from the sensor by exactly Y_CAL_DEG
robot.my.run_target(SPEED, -robot.Y_HOME_SIGN * Y_CAL_DEG, Stop.HOLD, True)
dot("Y")
print("dot Y after %d deg (Y angle=%d)" % (Y_CAL_DEG, robot.my.angle()))
robot.my.run_target(SPEED, 0, Stop.HOLD, True)

print("DONE. Ruler: dot0->dotX = X_CAL_MM, dot0->dotY = Y_CAL_MM")
ev3.screen.clear()
ev3.screen.draw_text(0, 0, "Measure dots:")
ev3.screen.draw_text(0, 20, "0->X = X_CAL_MM")
ev3.screen.draw_text(0, 40, "0->Y = Y_CAL_MM")
ev3.speaker.beep()
wait(15000)
