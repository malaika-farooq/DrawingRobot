#!/usr/bin/env pybricks-micropython
"""
EV3 3-axis Drawing Robot  (LEGO EV3 MicroPython v2.0, pybricks only)

Machine layout (from the photos):
  Layer 1  X axis : motor in the base slides the YELLOW paper plate on racks
  Layer 2  Y axis : motor on the black bridge drives the carriage along the gray rack
  Layer 3  Z axis : motor on the carriage lifts / lowers the pen holder

Coordinates are in millimetres, origin (0,0) = home corner after homing.
Use the EV3 buttons: UP/DOWN choose a drawing, CENTER starts it.
"""

from pybricks.hubs import EV3Brick
from pybricks.ev3devices import Motor, TouchSensor
from pybricks.parameters import Port, Stop, Direction, Button
from pybricks.tools import wait, StopWatch
from math import pi, sin, cos, sqrt

# ---- LOG: every line is printed AND saved to drawing_log.txt on the brick ----
LOG_FILE = "drawing_log.txt"
_sw = StopWatch()
try:
    open(LOG_FILE, "w").close()          # start a fresh log each run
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

# =====================================================================
#  SETTINGS - change these to match YOUR robot
# =====================================================================
X_PORT = Port.B          # large motor - base track (yellow plate)
Y_PORT = Port.A          # large motor - bridge carriage
Z_PORT = Port.C          # medium motor - pen up/down

# If an axis moves the wrong way, swap CLOCKWISE <-> COUNTERCLOCKWISE
X_DIR = Direction.COUNTERCLOCKWISE   # flipped: homing must run toward the touch sensor
Y_DIR = Direction.CLOCKWISE
Z_DIR = Direction.CLOCKWISE

# RULER CALIBRATION (do not trust the gear maths - measure it).
# calibrate.py moves each axis a known number of motor DEGREES and marks a dot
# before and after. Measure the dot-to-dot distance with a ruler and type it
# here as *_CAL_MM. The robot then knows: degrees per real mm = CAL_DEG / CAL_MM.
# (The defaults below are a gear-24 guess: 720 deg = 150.8 mm, 300 deg = 62.8 mm.
#  Replace them with your ruler readings.)
X_CAL_DEG = 720
X_CAL_MM = 75.0      # ruler: 720 deg of X moved the pen 75 mm
Y_CAL_DEG = 300
Y_CAL_MM = 75.0      # ruler: 300 deg of Y moved the pen 75 mm
X_DEG_PER_MM = X_CAL_DEG / X_CAL_MM
Y_DEG_PER_MM = Y_CAL_DEG / Y_CAL_MM

# Usable drawing area (mm) measured from the home corner
# PROJECT REQUIREMENT: the drawing area is 15 cm (X) x 10 cm (Y).
# Polygon corners are given in mm from the area's corner (0,0): 3 cm = 30.
X_MAX_MM = 150    # 15 cm
Y_MAX_MM = 100    # 10 cm. Estimated Y travel is ~104 mm, so only ~1 mm spare after the
                  # 3 mm sensor back-off: if the carriage hits the far wall, tell me.

# Pen motor angles (degrees). Start the program with the pen UP.
# Measured with measure_z.py: with the pen just touching the paper the angle is 0,
# and POSITIVE angles lift the pen (Z_DIR as set above).  Start the program with
# the pen resting on the paper (angle 0); home() lifts it first.
PEN_DOWN_ANGLE = 0        # pen touching the paper (try -1 if lines skip)
PEN_UP_ANGLE = 30         # lifted clear of the paper (>= 20 is enough, 43 tested)
PEN_SPEED = 300           # deg/s

# Speeds in mm/s
DRAW_SPEED = 15
TRAVEL_SPEED = 30
SEGMENT_MM = 3            # long lines are cut into small steps -> straight lines

# Homing: drive each axis slowly into its end stop until it stalls
HOME_XY_BY_STALL = False   # False = NO automatic homing: place the plate/carriage by hand
                           # at the home corner (X at the touch-sensor end, Y at its start end)
                           # before starting. That position becomes (0,0) and the robot then
                           # never moves outside X_MAX_MM x Y_MAX_MM.
HOME_SPEED = 150          # deg/s
HOME_DUTY = 35            # % power limit while homing (keeps gears from skipping)
X_HOME_SIGN = -1          # -1 = home toward negative side, +1 = positive side
Y_HOME_SIGN = -1
HOME_BACKOFF_MM = 3       # move off the end stop after homing
HOME_TRAVEL_MARGIN_MM = 15  # abort homing if the axis travels this far past its full range
X_TRAVEL_MM = 161        # safety limit when searching for the X sensor (real mm, estimated
                          # from the old 324 "mm" trip = 1547 deg; confirm with a ruler)
X_ORIGIN_MM = 0           # how far from the touch sensor the drawing area (X=0) starts.
                          # 0 = pen is at the paper's start edge when the plate sits on the sensor
                          # (seen in the photo). Raise it to move the whole drawing area further out.
                          # X_ORIGIN_MM + X_MAX_MM + 5 must stay below X_TRAVEL_MM.
Y_ORIGIN_MM = 0           # same as X_ORIGIN_MM, for Y: ruler distance from the Y touch
                          # sensor to the paper's bottom edge (where Y=0 starts)
Y_TRAVEL_MM = 104       # Y safety limit while searching for its sensor (real mm, estimated
                          # from the old 87 "mm" trip = 415 deg; confirm with a ruler)
Y_HOME_SPEED = 60         # deg/s, slower than X (Y felt too quick)
HOME_FAR_MARGIN_MM = 2  # extra mm past the track length when going to the far end
HOME_STALL_SPEED = 20    # deg/s: below this for 0.3 s counts as stalled
TOUCH_Y_PORT = Port.S4    # touch sensor at the Y home end (None = no sensor)
TOUCH_X_PORT = Port.S3    # touch sensor at the X home end (None = no sensor)

# =====================================================================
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


# =====================================================================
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


# =====================================================================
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


# =====================================================================
#  HOMING
# =====================================================================
def home_axis(m, sign, deg_per_mm, max_mm, touch, speed=None):
    """Drive toward the home end until the touch sensor is pressed, the motor
    stalls (measured speed ~0), or the travel limit is exceeded (safety)."""
    limit_deg = (max_mm + HOME_TRAVEL_MARGIN_MM) * deg_per_mm
    m.reset_angle(0)
    if touch is not None and touch.pressed():
        return          # already sitting on the touch sensor = home, don't move
    m.run(sign * (speed or HOME_SPEED))
    elapsed = 0
    still = 0
    reason = "limit"
    while True:
        wait(10)
        elapsed += 10
        if touch is not None and touch.pressed():
            reason = "touch"
            break
        if abs(m.angle()) > limit_deg:
            break
        if touch is None and elapsed > 500:
            if abs(m.speed()) < HOME_STALL_SPEED:
                still += 10
                if still >= 300:
                    reason = "stall"
                    break
            else:
                still = 0
    m.hold()
    if reason == "limit":
        # Never found the home end: stop and tell the user instead of running on
        m.stop()
        print("HOME ABORT: no stop found, angle=%d limit=%d touch=%s" %
              (m.angle(), limit_deg, touch.pressed() if touch else None))
        ev3.screen.clear()
        ev3.screen.draw_text(0, 0, "Home failed:")
        ev3.screen.draw_text(0, 20, "no stop found")
        ev3.speaker.beep(frequency=300, duration=800)
        wait(2000)
        raise SystemExit


def home_xy():
    """Home X and Y TOGETHER. Each axis drives toward its own touch sensor and
    stops the instant that sensor is pressed (no move if already pressed).
    The travel limits are only a safety stop: if a sensor is never found,
    both motors stop and the program ends."""
    # [motor, direction, touch sensor, speed, limit in degrees, finished]
    axes = []
    if touch_x is not None:
        axes.append([mx, X_HOME_SIGN, touch_x, HOME_SPEED,
                     (X_TRAVEL_MM + HOME_TRAVEL_MARGIN_MM) * X_DEG_PER_MM, False])
    if touch_y is not None:
        axes.append([my, Y_HOME_SIGN, touch_y, Y_HOME_SPEED,
                     (Y_TRAVEL_MM + HOME_TRAVEL_MARGIN_MM) * Y_DEG_PER_MM, False])
    log("HOME start: touch_x=%s touch_y=%s X_HOME_SIGN=%d Y_HOME_SIGN=%d" %
        (touch_x.pressed() if touch_x else None,
         touch_y.pressed() if touch_y else None, X_HOME_SIGN, Y_HOME_SIGN))
    for a in axes:
        a[0].reset_angle(0)
        name = "X" if a[0] is mx else "Y"
        if a[2].pressed():
            a[5] = True                      # already on its sensor: stay put
            log("HOME %s: sensor already pressed, not moving" % name)
        else:
            a[0].run(a[1] * a[3])
            log("HOME %s: running dir=%d speed=%d limit=%d deg" %
                (name, a[1], a[3], a[4]))
    tick = 0
    while True:
        remaining = False
        tick += 1
        if tick % 20 == 0:                   # about every 0.2 s
            log("HOME wait: X=%d deg tx=%s | Y=%d deg ty=%s" %
                (mx.angle(), touch_x.pressed() if touch_x else None,
                 my.angle(), touch_y.pressed() if touch_y else None))
        for a in axes:
            if a[5]:
                continue
            name = "X" if a[0] is mx else "Y"
            if a[2].pressed():
                a[0].brake()                 # sensor hit: this axis stops NOW (no pushing)
                a[5] = True
                log("HOME %s: SENSOR HIT, braked at %d deg" % (name, a[0].angle()))
            elif abs(a[0].angle()) > a[4]:
                mx.stop()
                my.stop()
                log("HOME ABORT: no sensor found, x=%d y=%d" % (mx.angle(), my.angle()))
                ev3.screen.clear()
                ev3.screen.draw_text(0, 0, "Home failed:")
                ev3.screen.draw_text(0, 20, "no stop found")
                ev3.speaker.beep(frequency=300, duration=800)
                wait(2000)
                raise SystemExit
            else:
                remaining = True
        if not remaining:
            break
        wait(10)
    # did anything keep moving after its sensor was hit?
    hit_angles = [(a[0], a[0].angle()) for a in axes]
    wait(300)
    for (m, ang) in hit_angles:
        name = "X" if m is mx else "Y"
        log("HOME %s settle check: at hit %d deg, 300 ms later %d deg (moved %d deg)" %
            (name, ang, m.angle(), m.angle() - ang))


def home():
    global pos_x, pos_y, pen_is_down
    ev3.screen.clear()
    ev3.screen.draw_text(0, 0, "Homing...")
    # Pen: assume it is RESTING ON THE PAPER (angle 0) when the program starts,
    # then lift it before any X/Y movement.
    mz.reset_angle(PEN_DOWN_ANGLE)
    mz.hold()
    pen_is_down = True
    pen_up()

    # X and Y each home against their own touch sensor, at the same time.
    # An axis without a touch sensor is NOT driven into a wall: put it at its
    # home end by hand before starting; that position becomes 0.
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
    log("HOME backoff: tx=%.0f ty=%.0f deg (X_ORIGIN=%s Y_ORIGIN=%s)" %
        (tx, ty, X_ORIGIN_MM, Y_ORIGIN_MM))
    mx.run_target(HOME_SPEED, tx, Stop.HOLD, False)
    my.run_target(Y_HOME_SPEED, ty, Stop.HOLD, False)
    wait_both(tx, ty)
    log("HOME done: X=%d Y=%d deg, touch_x=%s touch_y=%s" %
        (mx.angle(), my.angle(),
         touch_x.pressed() if touch_x else None,
         touch_y.pressed() if touch_y else None))
    mx.reset_angle(0)
    my.reset_angle(0)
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


# =====================================================================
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


# Only start the menu when main.py itself is run
# (test_robot.py imports this file without starting the menu).
if __name__ == "__main__":
    main()
