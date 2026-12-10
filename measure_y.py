#!/usr/bin/env pybricks-micropython
"""
Measure the real Y travel:  touch sensor -> out to a fixed limit -> back.

1. If the Y touch sensor (TOUCH_Y_PORT in main.py) is not pressed, the carriage
   first moves toward it until it is (gives up after SEARCH_MM).
2. It then creeps AWAY from the sensor and stops BY ITSELF at OUT_MM
   (press CENTER earlier if it reaches the wall sooner; UP = reverse).
3. It returns by the same path until the touch sensor is pressed.
4. The log/screen show: out deg/mm and back deg/mm (they should match).

Raise OUT_MM only if the carriage stops short of the far end.
The last printed line survives even if you end with the Back button.
"""

from pybricks.parameters import Button
from pybricks.tools import wait
import main as robot

SPEED = 60         # deg/s, slower (was 100; Y felt too quick)
OUT_MM = 87       # out trip stops by itself here (far end, then back to the sensor)
SEARCH_MM = 130    # give up looking for the touch sensor after this

ev3 = robot.ev3
my = robot.my
touch = robot.touch_y
dpm = robot.Y_DEG_PER_MM
toward = robot.Y_HOME_SIGN        # direction toward the touch sensor
away = -toward

if touch is None:
    print("MEASURE Y: no touch sensor configured (TOUCH_Y_PORT)")
    raise SystemExit


def msg(l1, l2="", l3=""):
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, l1)
    ev3.screen.draw_text(0, 20, l2)
    ev3.screen.draw_text(0, 40, l3)


msg("Y test", "CENTER = stop out", "UP = reverse")
wait(1000)

# --- 1. get onto the touch sensor ---------------------------------------
if not touch.pressed():
    print("MEASURE Y: moving to the touch sensor first")
    my.reset_angle(0)
    my.run(toward * SPEED)
    while not touch.pressed():
        wait(10)
        if abs(my.angle()) > SEARCH_MM * dpm:
            my.stop()
            print("MEASURE Y: touch sensor not found (flip Y_DIR in main.py?)")
            msg("Y sensor not found", "flip Y_DIR?")
            wait(3000)
            raise SystemExit
    my.hold()
    wait(300)

# --- 2. out ---------------------------------------------------------------
my.reset_angle(0)
my.run(away * SPEED)
print("MEASURE Y: going away from the sensor, direction=%d" % away)
tick = 0
while True:
    wait(20)
    tick += 1
    a = abs(my.angle())
    if tick % 10 == 0:
        print("out %d deg = %.1f mm touch=%s" % (a, a / dpm, touch.pressed()))
    btn = ev3.buttons.pressed()
    if Button.CENTER in btn:
        break
    if Button.UP in btn:
        away = -away
        my.run(away * SPEED)
        my.reset_angle(0)
        print("MEASURE Y: reversed, direction=%d" % away)
        wait(500)
    if a >= OUT_MM * dpm:
        print("MEASURE Y: reached %d mm, turning around" % OUT_MM)
        break
my.hold()
out_deg = abs(my.angle())
print("MEASURE Y: OUT  %d deg = %.1f mm" % (out_deg, out_deg / dpm))
msg("Out:", "%d deg" % out_deg, "%.1f mm" % (out_deg / dpm))
ev3.speaker.beep()
wait(1500)

# --- 3. back to the touch sensor ----------------------------------------
my.reset_angle(0)
my.run(-away * SPEED)
tick = 0
while not touch.pressed():
    wait(10)
    tick += 1
    b = abs(my.angle())
    if tick % 20 == 0:
        print("back %d deg = %.1f mm" % (b, b / dpm))
    if b > (out_deg + 20 * dpm) * 1.2:
        my.stop()
        print("MEASURE Y: return limit reached, sensor not found")
        raise SystemExit
my.hold()
back_deg = abs(my.angle())
print("MEASURE Y: BACK %d deg = %.1f mm (out was %d deg)" %
      (back_deg, back_deg / dpm, out_deg))
msg("out %d deg" % out_deg, "back %d deg" % back_deg,
    "%.1f mm" % (out_deg / dpm))
ev3.speaker.beep()
wait(10000)
