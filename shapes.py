#!/usr/bin/env pybricks-micropython
"""
EV3 3-axis Drawing Robot - SHAPES + MENU version (extra demos).
The project-requirement program (polygon only) is main.py.

Machine layout:
  X axis : motor in the base slides the paper plate on racks
  Y axis : motor on the bridge drives the carriage along the rack
  Z axis : motor on the carriage lifts / lowers the pen holder

Coordinates are in millimetres. (0,0) is the corner of the 150 x 100 mm drawing
area, set by homing against the two touch sensors.
EV3 buttons: UP/DOWN choose a drawing, CENTER starts it.
Every run is logged to the screen output and to drawing_log.txt on the brick.
"""

from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, TouchSensor
from pybricks.parameters import Port, Stop, Direction, Button
from pybricks.tools import wait, StopWatch
from math import pi, sin, cos, sqrt

# =====================================================================
#  SETTINGS - change these to match YOUR robot
# =====================================================================
X_PORT = Port.B          # large motor - base track (paper plate)
Y_PORT = Port.A          # large motor - bridge carriage
Z_PORT = Port.C          # medium motor - pen up/down
TOUCH_X_PORT = Port.S3   # touch sensor at the X home end (None = no sensor)
TOUCH_Y_PORT = Port.S4   # touch sensor at the Y home end (None = no sensor)

# If an axis moves the wrong way, swap CLOCKWISE <-> COUNTERCLOCKWISE
X_DIR = Direction.COUNTERCLOCKWISE
Y_DIR = Direction.CLOCKWISE
Z_DIR = Direction.CLOCKWISE

# Ruler calibration: the axis was moved CAL_DEG motor degrees and the pen
# moved CAL_MM millimetres (measured with a ruler).
X_CAL_DEG = 720
X_CAL_MM = 75.0
Y_CAL_DEG = 300
Y_CAL_MM = 75.0
X_DEG_PER_MM = X_CAL_DEG / X_CAL_MM
Y_DEG_PER_MM = Y_CAL_DEG / Y_CAL_MM

# PROJECT REQUIREMENT: drawing area is 15 cm (X) x 10 cm (Y).
# Polygon corners are in mm from the area's corner (0,0): 3 cm = 30.
X_MAX_MM = 150
Y_MAX_MM = 100            # Y travel is only ~104 mm, so little spare room at the far wall

# Pen (Z) angles in degrees. Start the program with the pen resting on the paper:
# that angle is PEN_TOUCH_ANGLE. Positive angles lift the pen.
PEN_TOUCH_ANGLE = 0       # pen just touching the paper
PEN_PRESS_DEG = 5         # drawing presses this many degrees BELOW touch
PEN_DOWN_ANGLE = PEN_TOUCH_ANGLE - PEN_PRESS_DEG
PEN_UP_ANGLE = 30         # lifted clear of the paper
PEN_SPEED = 300           # deg/s

# Speeds in mm/s
DRAW_SPEED = 15
TRAVEL_SPEED = 30
SEGMENT_MM = 3            # long lines are cut into small steps -> straight lines

# Homing: each axis drives toward its touch sensor and stops when it is pressed
X_HOME_SIGN = -1          # direction toward the sensor (-1 or +1)
Y_HOME_SIGN = -1
HOME_SPEED = 150          # deg/s (X)
Y_HOME_SPEED = 60         # deg/s (Y is slower)
HOME_BACKOFF_MM = 3       # move off the switch after homing
X_ORIGIN_MM = 0           # extra distance from the X sensor to where X=0 starts
Y_ORIGIN_MM = 0           # extra distance from the Y sensor to where Y=0 starts
X_TRAVEL_MM = 161         # real X track length (safety limit while homing)
Y_TRAVEL_MM = 104         # real Y track length (safety limit while homing)
HOME_TRAVEL_MARGIN_MM = 15  # abort homing if an axis runs this far past its track

# =====================================================================
#  LOG 
LOG_FILE = "drawing_log.txt"
_sw = StopWatch()
try:
    open(LOG_FILE, "w").close()          # fresh log each run
except Exception:
    pass


def log(msg):
    line = "%6d ms  %s" % (_sw.time(), msg)
    print(line)
    try:
        f = open(LOG_FILE, "a")
        f.write(line + "\n")
        f.close()
    except Exception:
        pass


#  HARDWARE
# =====================================================================
ev3 = EV3Brick()
mx = Motor(X_PORT, X_DIR)
my = Motor(Y_PORT, Y_DIR)
mz = Motor(Z_PORT, Z_DIR)
touch_x = TouchSensor(TOUCH_X_PORT) if TOUCH_X_PORT is not None else None
touch_y = TouchSensor(TOUCH_Y_PORT) if TOUCH_Y_PORT is not None else None

pos_x = 0.0
pos_y = 0.0
pen_is_down = False


def clamp(v, lo, hi):
    if v < lo:
        return lo
    if v > hi:
        return hi
    return v


def motor_done(m, target):
    """True when motor m has finished its run_target."""
    try:
        return m.control.done()
    except AttributeError:
        return abs(m.angle() - target) <= 2


def wait_both(tx, ty, timeout_ms=20000):
    t = 0
    while not (motor_done(mx, tx) and motor_done(my, ty)):
        wait(5)
        t += 5
        if t > timeout_ms:
            break

#  PEN (Z axis)
# =====================================================================
def pen_up():
    global pen_is_down
    if pen_is_down:
        mz.run_target(PEN_SPEED, PEN_UP_ANGLE, Stop.HOLD, True)
        wait(100)
        pen_is_down = False


def pen_down():
    global pen_is_down
    if not pen_is_down:
        mz.run_target(PEN_SPEED, PEN_DOWN_ANGLE, Stop.HOLD, True)
        wait(150)
        pen_is_down = True


#  X / Y MOTION
# =====================================================================
def _step_to(x, y, speed_mm_s):
    """Move both axes together so they start and finish at the same time."""
    global pos_x, pos_y
    dx = x - pos_x
    dy = y - pos_y
    dist = sqrt(dx * dx + dy * dy)
    if dist < 0.05:
        return
    t = dist / speed_mm_s                     # seconds for this step
    tx = x * X_DEG_PER_MM
    ty = y * Y_DEG_PER_MM
    vx = max(abs(dx) * X_DEG_PER_MM / t, 10)  # deg/s
    vy = max(abs(dy) * Y_DEG_PER_MM / t, 10)
    if abs(dx) > 0.01:
        mx.run_target(vx, tx, Stop.HOLD, False)
    if abs(dy) > 0.01:
        my.run_target(vy, ty, Stop.HOLD, False)
    wait_both(tx, ty)
    pos_x = x
    pos_y = y


def line_to(x, y, speed_mm_s=None):
    """Straight line from the current position to (x, y) in small segments."""
    if speed_mm_s is None:
        speed_mm_s = DRAW_SPEED if pen_is_down else TRAVEL_SPEED
    x = clamp(x, 0, X_MAX_MM)
    y = clamp(y, 0, Y_MAX_MM)
    sx, sy = pos_x, pos_y
    log("LINE (%.1f,%.1f) -> (%.1f,%.1f) pen_down=%s" % (sx, sy, x, y, pen_is_down))
    dist = sqrt((x - sx) ** 2 + (y - sy) ** 2)
    steps = max(1, int(dist / SEGMENT_MM))
    for i in range(1, steps + 1):
        f = i / steps
        _step_to(sx + (x - sx) * f, sy + (y - sy) * f, speed_mm_s)


def move_to(x, y):
    """Travel without drawing."""
    pen_up()
    line_to(x, y, TRAVEL_SPEED)


def draw_polyline(points, close=False):
    """points = [(x, y), ...] in mm. Lifts the pen, travels, then draws."""
    if not points:
        return
    move_to(points[0][0], points[0][1])
    pen_down()
    for p in points[1:]:
        line_to(p[0], p[1])
    if close:
        line_to(points[0][0], points[0][1])
    pen_up()


#  HOMING
# =====================================================================
def home_failed():
    mx.stop()
    my.stop()
    log("HOME ABORT: no sensor found, x=%d y=%d deg" % (mx.angle(), my.angle()))
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, "Home failed:")
    ev3.screen.draw_text(0, 20, "no stop found")
    ev3.speaker.beep(frequency=300, duration=800)
    wait(2000)
    raise SystemExit


def home_xy():
    """Home X and Y together. Each axis drives toward its own touch sensor and
    brakes the instant that sensor is pressed (no move if already pressed).
    If a sensor is never found within the track length, both motors stop."""
    # each axis: [name, motor, direction, sensor, speed, limit in degrees, finished]
    axes = []
    if touch_x is not None:
        axes.append(["X", mx, X_HOME_SIGN, touch_x, HOME_SPEED,
                     (X_TRAVEL_MM + HOME_TRAVEL_MARGIN_MM) * X_DEG_PER_MM, False])
    if touch_y is not None:
        axes.append(["Y", my, Y_HOME_SIGN, touch_y, Y_HOME_SPEED,
                     (Y_TRAVEL_MM + HOME_TRAVEL_MARGIN_MM) * Y_DEG_PER_MM, False])
    for a in axes:
        a[1].reset_angle(0)
        if a[3].pressed():
            a[6] = True                      # already on its sensor: stay put
            log("HOME %s: already on its sensor" % a[0])
        else:
            a[1].run(a[2] * a[4])
    while True:
        running = False
        for a in axes:
            if a[6]:
                continue
            if a[3].pressed():
                a[1].brake()                 # sensor hit: this axis stops NOW
                a[6] = True
                log("HOME %s: sensor hit at %d deg" % (a[0], a[1].angle()))
            elif abs(a[1].angle()) > a[5]:
                home_failed()
            else:
                running = True
        if not running:
            break
        wait(10)


def home():
    global pos_x, pos_y, pen_is_down
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, "Homing...")
    # Pen: assume it is RESTING ON THE PAPER when the program starts,
    # then lift it before any X/Y movement.
    mz.reset_angle(PEN_TOUCH_ANGLE)
    mz.hold()
    pen_is_down = True
    pen_up()

    home_xy()
    mx.reset_angle(0)
    my.reset_angle(0)
    pos_x, pos_y = 0, 0
    # release both switches and move to the start of the drawing area (together)
    tx = 0
    ty = 0
    if touch_x is not None:
        tx = -X_HOME_SIGN * (HOME_BACKOFF_MM + X_ORIGIN_MM) * X_DEG_PER_MM
    if touch_y is not None:
        ty = -Y_HOME_SIGN * (HOME_BACKOFF_MM + Y_ORIGIN_MM) * Y_DEG_PER_MM
    mx.run_target(HOME_SPEED, tx, Stop.HOLD, False)
    my.run_target(Y_HOME_SPEED, ty, Stop.HOLD, False)
    wait_both(tx, ty)
    mx.reset_angle(0)
    my.reset_angle(0)
    log("HOME done: (0,0) set")
    ev3.speaker.beep()


# =====================================================================
#  SHAPES  (all sizes in mm)
# =====================================================================
def draw_square(cx, cy, size):
    h = size / 2
    draw_polyline([(cx - h, cy - h), (cx + h, cy - h),
                   (cx + h, cy + h), (cx - h, cy + h)], close=True)


def draw_rectangle(x, y, w, h):
    draw_polyline([(x, y), (x + w, y), (x + w, y + h), (x, y + h)], close=True)


def draw_triangle(cx, cy, size):
    h = size * sqrt(3) / 2
    draw_polyline([(cx - size / 2, cy - h / 3), (cx + size / 2, cy - h / 3),
                   (cx, cy + 2 * h / 3)], close=True)


def draw_circle(cx, cy, r):
    n = max(24, int(2 * pi * r / SEGMENT_MM))
    pts = []
    for i in range(n):
        a = 2 * pi * i / n
        pts.append((cx + r * cos(a), cy + r * sin(a)))
    draw_polyline(pts, close=True)


def draw_star(cx, cy, r_out, points=5):
    r_in = r_out * 0.4
    pts = []
    for i in range(points * 2):
        r = r_out if i % 2 == 0 else r_in
        a = pi / 2 + i * pi / points
        pts.append((cx + r * cos(a), cy + r * sin(a)))
    draw_polyline(pts, close=True)


def draw_spiral(cx, cy, r_max, turns=4):
    n = int(turns * 36)
    pts = []
    for i in range(n + 1):
        a = 2 * pi * turns * i / n
        r = r_max * i / n
        pts.append((cx + r * cos(a), cy + r * sin(a)))
    draw_polyline(pts)


def draw_house(x, y, w):
    h = w
    draw_rectangle(x, y, w, h)                                  # walls
    draw_polyline([(x, y + h), (x + w / 2, y + h * 1.6), (x + w, y + h)])  # roof
    draw_rectangle(x + w * 0.4, y, w * 0.2, h * 0.45)           # door


# ---------------------------------------------------------------------
#  Simple stroke font: letters on a 4 (wide) x 6 (tall) grid
# ---------------------------------------------------------------------
FONT = {
    "A": [[(0, 0), (2, 6), (4, 0)], [(1, 3), (3, 3)]],
    "B": [[(0, 0), (0, 6), (3, 6), (4, 5), (4, 4), (3, 3), (0, 3)],
          [(3, 3), (4, 2), (4, 1), (3, 0), (0, 0)]],
    "C": [[(4, 6), (0, 6), (0, 0), (4, 0)]],
    "D": [[(0, 0), (0, 6), (2, 6), (4, 4), (4, 2), (2, 0), (0, 0)]],
    "E": [[(4, 6), (0, 6), (0, 0), (4, 0)], [(0, 3), (3, 3)]],
    "F": [[(4, 6), (0, 6), (0, 0)], [(0, 3), (3, 3)]],
    "G": [[(4, 6), (0, 6), (0, 0), (4, 0), (4, 3), (2, 3)]],
    "H": [[(0, 0), (0, 6)], [(4, 0), (4, 6)], [(0, 3), (4, 3)]],
    "I": [[(0, 6), (4, 6)], [(2, 6), (2, 0)], [(0, 0), (4, 0)]],
    "J": [[(0, 6), (4, 6)], [(3, 6), (3, 0), (0, 0), (0, 2)]],
    "K": [[(0, 0), (0, 6)], [(4, 6), (0, 3), (4, 0)]],
    "L": [[(0, 6), (0, 0), (4, 0)]],
    "M": [[(0, 0), (0, 6), (2, 3), (4, 6), (4, 0)]],
    "N": [[(0, 0), (0, 6), (4, 0), (4, 6)]],
    "O": [[(0, 0), (0, 6), (4, 6), (4, 0), (0, 0)]],
    "P": [[(0, 0), (0, 6), (4, 6), (4, 3), (0, 3)]],
    "Q": [[(0, 0), (0, 6), (4, 6), (4, 0), (0, 0)], [(2, 2), (4, 0)]],
    "R": [[(0, 0), (0, 6), (4, 6), (4, 3), (0, 3), (4, 0)]],
    "S": [[(4, 6), (0, 6), (0, 3), (4, 3), (4, 0), (0, 0)]],
    "T": [[(0, 6), (4, 6)], [(2, 6), (2, 0)]],
    "U": [[(0, 6), (0, 0), (4, 0), (4, 6)]],
    "V": [[(0, 6), (2, 0), (4, 6)]],
    "W": [[(0, 6), (1, 0), (2, 3), (3, 0), (4, 6)]],
    "X": [[(0, 0), (4, 6)], [(0, 6), (4, 0)]],
    "Y": [[(0, 6), (2, 3), (4, 6)], [(2, 3), (2, 0)]],
    "Z": [[(0, 6), (4, 6), (0, 0), (4, 0)]],
}


def draw_text(text, x, y, height=12):
    """Write capital letters starting at (x, y) = bottom-left of first letter."""
    s = height / 6.0
    for ch in text.upper():
        if ch in FONT:
            for stroke in FONT[ch]:
                draw_polyline([(x + px * s, y + py * s) for (px, py) in stroke])
        x += 5.5 * s           # letter width (4) + gap (1.5)


#  MENU
# =====================================================================
CX = X_MAX_MM / 2
CY = Y_MAX_MM / 2
SIZE = min(X_MAX_MM, Y_MAX_MM) * 0.6

# ---------------------------------------------------------------------
#  PROJECT REQUIREMENT: draw an arbitrary polygon given at compile time.
#  Edit POLYGON (corners in mm, in order; X 0..X_MAX_MM, Y 0..Y_MAX_MM).
#  The pen goes to the first corner WITHOUT drawing, then traces the shape
#  and closes it back to the first corner.
# ---------------------------------------------------------------------
POLYGON = [(20, 8), (130, 14), (105, 52), (45, 48), (15, 30)]


def draw_polygon(points):
    for (x, y) in points:
        if x < 0 or x > X_MAX_MM or y < 0 or y > Y_MAX_MM:
            print("WARNING: corner (%s, %s) is outside the %dx%d mm area; it will be clamped"
                  % (x, y, X_MAX_MM, Y_MAX_MM))
    draw_polyline(points, close=True)


PROGRAMS = [
    ("Polygon",   lambda: draw_polygon(POLYGON)),
    ("Square",    lambda: draw_square(CX, CY, SIZE)),
    ("Circle",    lambda: draw_circle(CX, CY, SIZE / 2)),
    ("Triangle",  lambda: draw_triangle(CX, CY, SIZE)),
    ("Star",      lambda: draw_star(CX, CY, SIZE / 2)),
    ("Spiral",    lambda: draw_spiral(CX, CY, SIZE / 2)),
    ("House",     lambda: draw_house(CX - SIZE / 3, 10, SIZE * 0.66)),
    ("Text HI",   lambda: draw_text("HI", CX - 12, CY - 8, 16)),
]


def show_menu(sel):
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, "DRAWING ROBOT")
    for i, item in enumerate(PROGRAMS):
        mark = ">" if i == sel else " "
        ev3.screen.draw_text(0, 14 + i * 12, mark + " " + item[0])


def run_program(sel):
    PROGRAMS[sel][1]()
    move_to(0, 0)                 # park the pen


def wait_release():
    while ev3.buttons.pressed():
        wait(20)


def main():
    home()
    sel = 0
    show_menu(sel)
    while True:
        b = ev3.buttons.pressed()
        if Button.UP in b:
            sel = (sel - 1) % len(PROGRAMS)
            show_menu(sel)
            wait_release()
        elif Button.DOWN in b:
            sel = (sel + 1) % len(PROGRAMS)
            show_menu(sel)
            wait_release()
        elif Button.CENTER in b:
            wait_release()
            ev3.screen.clear()
            ev3.screen.draw_text(0, 0, "Drawing:")
            ev3.screen.draw_text(0, 20, PROGRAMS[sel][0])
            run_program(sel)
            ev3.speaker.beep()
            show_menu(sel)
        wait(20)


# Start the menu only when this file is run directly
if __name__ == "__main__":
    main()
