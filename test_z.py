#!/usr/bin/env pybricks-micropython
"""
Z (pen) test: lift and lower the pen 5 times using the settings in main.py.

START with the pen resting on the paper. Expect:
  - pen lifts clear of the paper (PEN_UP_ANGLE)
  - pen comes back down and just touches (PEN_DOWN_ANGLE)
The log shows the target and the angle the motor actually reached each time.
If the 'reached' value drifts from the target, the pen is slipping or sticking.
"""

import main as robot
from pybricks.tools import wait

print("Z TEST: up=%d down=%d speed=%d" %
      (robot.PEN_UP_ANGLE, robot.PEN_DOWN_ANGLE, robot.PEN_SPEED))
robot.ev3.screen.clear()
robot.ev3.screen.draw_text(0, 0, "Z test")

robot.mz.reset_angle(robot.PEN_DOWN_ANGLE)      # assume pen on the paper
robot.mz.hold()
robot.pen_is_down = True

for i in range(5):
    robot.pen_up()
    wait(800)
    up = robot.mz.angle()
    print("cycle %d  UP    target=%d reached=%d" % (i + 1, robot.PEN_UP_ANGLE, up))
    robot.pen_down()
    wait(800)
    dn = robot.mz.angle()
    print("cycle %d  DOWN  target=%d reached=%d" % (i + 1, robot.PEN_DOWN_ANGLE, dn))

robot.pen_up()
print("Z TEST: done (pen up)")
robot.ev3.screen.clear()
robot.ev3.screen.draw_text(0, 0, "Z test done")
robot.ev3.speaker.beep()
wait(3000)
