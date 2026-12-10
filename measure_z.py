#!/usr/bin/env pybricks-micropython
"""
Find / adjust the pen angles (Z axis, medium motor).

START with the pen resting on the paper (this is angle 0).
POSITIVE angles lift the pen.  Buttons:
  UP     = lift the pen (continuous, slow)
  DOWN   = lower the pen (continuous, slow)
  RIGHT  = +1 degree (fine, lift)       LEFT = -1 degree (fine, lower)
  CENTER = print the current angle and finish (press CENTER, NOT Back!)

Use it to check:  PEN_DOWN_ANGLE (touching, 0) and PEN_UP_ANGLE (clear of the
paper, e.g. 30).  The angle is printed continuously, so the last 'pos' line
survives even if you end with the Back button.
Safety: stays between -10 and +LIMIT degrees.
"""

from pybricks.parameters import Button, Stop
from pybricks.tools import wait
import main as robot

JOG_SPEED = 60      # deg/s, slow
LIMIT = 90          # max degrees up
LOW = -10           # max degrees below touching (do not crush the pen)

ev3 = robot.ev3
mz = robot.mz

ev3.screen.clear()
ev3.screen.draw_text(0, 0, "Pen on paper = 0")
ev3.screen.draw_text(0, 20, "UP/DOWN jog")
ev3.screen.draw_text(0, 40, "CENTER = done")
wait(1500)

mz.reset_angle(0)
mz.hold()
tick = 0
while True:
    wait(20)
    tick += 1
    a = mz.angle()
    btn = ev3.buttons.pressed()
    if Button.CENTER in btn:
        break
    if Button.RIGHT in btn and a < LIMIT:
        mz.run_target(JOG_SPEED, a + 1, Stop.HOLD, True)
        wait(250)
    elif Button.LEFT in btn and a > LOW:
        mz.run_target(JOG_SPEED, a - 1, Stop.HOLD, True)
        wait(250)
    elif Button.UP in btn and a < LIMIT:
        mz.run(JOG_SPEED)
    elif Button.DOWN in btn and a > LOW:
        mz.run(-JOG_SPEED)
    else:
        mz.hold()
    if tick % 10 == 0:
        print("pos %d deg" % a)
        ev3.screen.clear()
        ev3.screen.draw_text(0, 0, "Pen angle:")
        ev3.screen.draw_text(0, 20, "%d deg" % a)

mz.hold()
a = mz.angle()
print("MEASURE Z: angle = %d" % a)
ev3.screen.clear()
ev3.screen.draw_text(0, 0, "Pen angle")
ev3.screen.draw_text(0, 20, "%d" % a)
ev3.speaker.beep()
wait(10000)
