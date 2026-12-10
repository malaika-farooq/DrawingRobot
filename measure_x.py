#!/usr/bin/env pybricks-micropython
"""
Measure the real X travel:  touch sensor -> far end -> back to touch sensor.

1. Start with the plate on (or anywhere near) the touch sensor. If it is not
   pressed, the plate first moves toward the sensor until it is.
2. It then creeps AWAY from the sensor, slowly.
3. When the plate reaches the far end, press the EV3 CENTER button
   (UP = reverse direction if it goes the wrong way).
4. It turns around and returns to the touch sensor by itself and stops there.
5. The screen and log show: out distance (deg, mm) and return distance.

The last printed 'pos' line survives even if you end with the Back button.
Safety: it stops by itself after MAX_MM in any direction.
"""

from pybricks.parameters import Button
from pybricks.tools import wait
import main as robot

SPEED = 100        # deg/s, slow
MAX_MM = 400       # absolute safety stop while looking for the sensor
OUT_MM = 324     # the out trip stops BY ITSELF here (lower it if the plate grinds the wall)

ev3 = robot.ev3
mx = robot.mx
dpm = robot.X_DEG_PER_MM
touch = robot.touch_x
toward = robot.X_HOME_SIGN        # direction toward the touch sensor
away = -toward

if touch is None:
    raise SystemExit              # needs the touch sensor


def msg(l1, l2="", l3=""):
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, l1)
    ev3.screen.draw_text(0, 20, l2)
    ev3.screen.draw_text(0, 40, l3)


msg("X test", "CENTER = far end", "UP = reverse")
wait(1000)

# --- 1. get onto the touch sensor ---------------------------------------
if not touch.pressed():
    print("MEASURE X: moving to the touch sensor first")
    mx.reset_angle(0)
    mx.run(toward * SPEED)
    while not touch.pressed():
        wait(10)
        if abs(mx.angle()) > MAX_MM * dpm:
            mx.stop()
            print("MEASURE X: never found the touch sensor")
            raise SystemExit
    mx.hold()
    wait(300)

# --- 2. out to the far end ----------------------------------------------
mx.reset_angle(0)
mx.run(away * SPEED)
print("MEASURE X: going away from the sensor, direction=%d" % away)
tick = 0
while True:
    wait(20)
    tick += 1
    a = abs(mx.angle())
    if tick % 10 == 0:
        print("out %d deg = %.1f mm touch=%s" % (a, a / dpm, touch.pressed()))
    btn = ev3.buttons.pressed()
    if Button.CENTER in btn:
        break
    if Button.UP in btn:
        away = -away
        mx.run(away * SPEED)
        mx.reset_angle(0)
        print("MEASURE X: reversed, direction=%d" % away)
        wait(500)
    if a >= OUT_MM * dpm:
        print("MEASURE X: reached %d mm, turning around" % OUT_MM)
        break
mx.hold()
out_deg = abs(mx.angle())
print("MEASURE X: OUT  %d deg = %.1f mm" % (out_deg, out_deg / dpm))
msg("Far end:", "%d deg" % out_deg, "%.1f mm" % (out_deg / dpm))
ev3.speaker.beep()
wait(1500)

# --- 3. back to the touch sensor ----------------------------------------
mx.reset_angle(0)
mx.run(-away * SPEED)
tick = 0
while not touch.pressed():
    wait(10)
    tick += 1
    b = abs(mx.angle())
    if tick % 20 == 0:
        print("back %d deg = %.1f mm" % (b, b / dpm))
    if b > (out_deg + 20 * dpm) * 1.2:
        mx.stop()
        print("MEASURE X: return limit reached, sensor not found")
        raise SystemExit
mx.hold()
back_deg = abs(mx.angle())
print("MEASURE X: BACK %d deg = %.1f mm (out was %d deg)" %
      (back_deg, back_deg / dpm, out_deg))
msg("out %d deg" % out_deg, "back %d deg" % back_deg,
    "%.1f mm" % (out_deg / dpm))
ev3.speaker.beep()
wait(10000)
