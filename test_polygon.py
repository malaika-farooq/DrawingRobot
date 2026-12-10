#!/usr/bin/env pybricks-micropython
"""
Polygon test: edit POINTS below (corners in mm, in order), then run.
X must be 0..150, Y must be 0..100 (the 15 cm x 10 cm drawing area).
The pen goes to the first corner without drawing, traces the shape and
closes it back to the first corner.
"""

import main as robot
from pybricks.tools import wait

# Example: a pentagon. Replace with your own corners.
POINTS = [(20, 8), (130, 14), (105, 52), (45, 48), (15, 30)]

robot.ev3.screen.clear()
robot.ev3.screen.draw_text(0, 0, "Polygon test")
robot.ev3.screen.draw_text(0, 20, "%d corners" % len(POINTS))

robot.home()
for i, (x, y) in enumerate(POINTS):
    print("corner %d: (%s, %s)" % (i, x, y))

robot.draw_polygon(POINTS)
robot.move_to(0, 0)

print("DONE. angles: X=%d Y=%d" % (robot.mx.angle(), robot.my.angle()))
robot.ev3.speaker.beep()
wait(3000)
