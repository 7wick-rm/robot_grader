"""Step 3a: left-wall following + periodic camera scan for the red tunnel + approach."""
import math
import numpy as np
from controller import Robot

MAX_SPEED = 6.28
R = 0.0205   # wheel radius [m]
D = 0.0520   # distance between wheels [m]
GYRO_SCALE = 8192.0     # raw gyro units per rad/s

# ---- wall-following parameters ----
U_FIND = 0.06
U_FOLLOW = 0.06
LEFT_TARGET = 130.0
KP_WALL = 0.006
W_MAX = 1.0
FRONT_TH = 130.0
LEFT_LOST_TH = 80.0
LEFT_FOUND_TH = 100.0
LOST_STEPS = 20
W_TURN = 1.0
U_CURVE, W_CURVE = 0.05, 1.0
CURVE_ANGLE = 3.5       # rad (200 deg): enough to wrap around a wall tip
ADVANCE_STEPS = 35
TURN_MIN, TURN_MAX = 25, 120
CURVE_MIN, CURVE_MAX = ADVANCE_STEPS + 10, ADVANCE_STEPS + 120
STUCK_STEPS = 15
BACK_STEPS = 25
U_BACK = -0.05

# ---- smooth wall following: PD control on the estimated gap to the wall ----
GAP_TARGET = 2.0        # cm
KP_GAP = 0.6            # [rad/s per cm of gap error]
KD_GAP = 0.55           # [rad/s per cm/s of gap rate]
W_TOWARD_MAX = 0.5      # limit on turning toward the wall [rad/s]
GAP_ALPHA = 0.35        # low-pass filter on the gap estimate
GAP_FAR = 3.6           # cm: value used when the wall is out of sensor range
D_WINDOW = 5            # steps used to estimate the gap rate
# (gap in cm, ps reading) from the calibration run
GAP_TABLE = [(0.0, 1127.0), (0.6, 346.0), (1.4, 181.0), (2.1, 128.0), (2.9, 100.0), (3.3, 80.0)]

# ---- tunnel search parameters ----
RED_RATIO = 0.45            # green and blue must be below this fraction of red
RED_MIN_PX = 25             # red pixels needed to say "tunnel seen"
SCAN_PERIOD_S = 30.0        # follow the wall this long between scans
W_SCAN = 1.5
SCAN_MAX_STEPS = 600
U_APPROACH = 0.08
K_STEER = 2.5               # [rad/s per unit of normalized image offset]
OPEN_MIN_PX = 40            # dark-red pixels needed to say 'the tunnel opening is in view'
OPEN_MAX_R = 130            # the tunnel interior is dark red (r about 67); the shell is bright (r about 225)
APPROACH_LOST_STEPS = 30    # steps without red before giving up

robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0
SCAN_PERIOD_STEPS = int(SCAN_PERIOD_S / dt)

ps = [robot.getDevice(f'ps{i}') for i in range(8)]
for s in ps:
    s.enable(timestep)
encoder = [robot.getDevice('left wheel sensor'),
           robot.getDevice('right wheel sensor')]
for e in encoder:
    e.enable(timestep)
gyro = robot.getDevice('gyro')
gyro.enable(timestep)
camera = robot.getDevice('camera')
# the camera is enabled only while scanning/approaching (rendering it every step is slow)
CAM_W, CAM_H = camera.getWidth(), camera.getHeight()
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
for m in (left_motor, right_motor):
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

x, y, phi = -1.5, 0.0, 0.0   # initial pose from the world file


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def get_wheels_speed(enc, old_enc, dt):
    d = [enc[i] - old_enc[i] for i in range(2)]
    if any(math.isnan(v) for v in d):
        return 0.0, 0.0
    return d[0] / dt, d[1] / dt


def get_robot_speeds(wl, wr, R, D):
    return R * (wl + wr) / 2.0, R * (wr - wl) / D


def wheel_speed_commands(u_d, w_d, D, R):
    wr_d = (u_d + w_d * D / 2.0) / R
    wl_d = (u_d - w_d * D / 2.0) / R
    return clamp(wl_d, -MAX_SPEED, MAX_SPEED), clamp(wr_d, -MAX_SPEED, MAX_SPEED)


def update_odometry(x, y, phi, u, w, dt):
    x += u * math.cos(phi) * dt
    y += u * math.sin(phi) * dt
    phi = math.atan2(math.sin(phi + w * dt), math.cos(phi + w * dt))
    return x, y, phi


def gap_cm(reading):
    """Distance to the wall in cm from a proximity reading (interpolated table)."""
    if reading >= GAP_TABLE[0][1]:
        return 0.0
    if reading <= GAP_TABLE[-1][1]:
        return GAP_FAR
    for (g0, r0), (g1, r1) in zip(GAP_TABLE, GAP_TABLE[1:]):
        if r1 <= reading <= r0:
            return g0 + (g1 - g0) * (r0 - reading) / (r0 - r1)
    return GAP_FAR


def dark_stats():
    """Dark-red pixels = the tunnel's interior (its opening): count and mean column."""
    img = camera.getImage()
    if img is None:
        return 0, None
    a = np.frombuffer(img, dtype=np.uint8).reshape(CAM_H, CAM_W, 4).astype(np.int16)
    b, g, r = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    mask = (r > 50) & (r <= OPEN_MAX_R) & (g < RED_RATIO * r) & (b < RED_RATIO * r)
    n = int(mask.sum())
    return n, (float(np.nonzero(mask)[1].mean()) if n else None)


def red_stats():
    """Count 'red' pixels (dark or bright) and their mean column (numpy, BGRA image)."""
    img = camera.getImage()
    if img is None:
        return 0, None
    a = np.frombuffer(img, dtype=np.uint8).reshape(CAM_H, CAM_W, 4).astype(np.int16)
    b, g, r = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    mask = (r > 50) & (g < RED_RATIO * r) & (b < RED_RATIO * r)
    n = int(mask.sum())
    return n, (float(np.nonzero(mask)[1].mean()) if n else None)


state = 'find_wall'
state_steps = 0
gap_f = GAP_FAR
gap_hist = []
lost_steps = 0
stuck_steps = 0
lost_red_steps = 0
since_scan = 0
scan_angle = 0.0
curve_angle = 0.0
prev_w_d = 0.0
old_enc = None
step = 0
red_n, red_cx = 0, None

while robot.step(timestep) != -1:
    # ---- see ----
    p = [s.getValue() for s in ps]
    enc = [e.getValue() for e in encoder]
    if old_enc is None:
        old_enc = enc
    wl, wr = get_wheels_speed(enc, old_enc, dt)
    u, w = get_robot_speeds(wl, wr, R, D)      # encoder-based speeds
    w_gyro = gyro.getValues()[2] / GYRO_SCALE  # yaw rate from the gyro [rad/s]
    x, y, phi = update_odometry(x, y, phi, u, w_gyro, dt)
    old_enc = enc

    front = max(p[0], p[7])
    left = p[5]
    front_blocked = front > FRONT_TH
    lost_steps = lost_steps + 1 if left < LEFT_LOST_TH else 0
    gap_f += GAP_ALPHA * (gap_cm(left) - gap_f)
    gap_hist.append(gap_f)
    if len(gap_hist) > D_WINDOW:
        gap_hist.pop(0)
    gap_rate = ((gap_hist[-1] - gap_hist[0]) / ((len(gap_hist) - 1) * dt)
                if len(gap_hist) > 1 else 0.0)
    since_scan += 1
    if state == 'scan':
        scan_angle += w_gyro * dt
    if state == 'curve_+90' and state_steps > ADVANCE_STEPS:
        curve_angle += w_gyro * dt
    if state in ('scan', 'approach_tunnel'):
        red_n, red_cx = red_stats()
    else:
        red_n, red_cx = 0, None
    open_n, open_cx = dark_stats() if state == 'approach_tunnel' else (0, None)
    lost_red_steps = lost_red_steps + 1 if (state == 'approach_tunnel' and red_n < RED_MIN_PX) else 0

    turning_state = state in ('turn_-90', 'curve_+90', 'scan')
    if turning_state and abs(prev_w_d) >= 0.5 and abs(w_gyro) < 0.15:
        stuck_steps += 1
    else:
        stuck_steps = 0

    # ---- think: state transitions ----
    new_state = state
    if state == 'back_off':
        if state_steps >= BACK_STEPS:
            new_state = 'follow_wall'
    elif stuck_steps >= STUCK_STEPS:
        new_state = 'back_off'
    elif state == 'scan':
        if red_n >= RED_MIN_PX:
            new_state = 'approach_tunnel'
        elif scan_angle >= 2 * math.pi or state_steps >= SCAN_MAX_STEPS:
            new_state = 'follow_wall'
    elif state == 'approach_tunnel':
        if front_blocked:
            new_state = 'turn_-90'
        elif lost_red_steps >= APPROACH_LOST_STEPS:
            new_state = 'follow_wall'
    elif state == 'find_wall':
        if front_blocked:
            new_state = 'turn_-90'
    elif state == 'follow_wall':
        if front_blocked:
            new_state = 'turn_-90'
        elif lost_steps >= LOST_STEPS:
            new_state = 'curve_+90'
        elif since_scan >= SCAN_PERIOD_STEPS:
            new_state = 'scan'
    elif state == 'turn_-90':
        if (state_steps >= TURN_MIN and not front_blocked and left > LEFT_FOUND_TH) \
                or state_steps >= TURN_MAX:
            new_state = 'follow_wall'
    elif state == 'curve_+90':
        if front_blocked:
            new_state = 'turn_-90'
        elif (state_steps >= CURVE_MIN and left > LEFT_FOUND_TH) \
                or state_steps >= CURVE_MAX:
            new_state = 'follow_wall'
    if new_state != state:
        print(f'state change: {state} -> {new_state}')
        if new_state == 'scan':
            since_scan, scan_angle = 0, 0.0
        if new_state == 'curve_+90':
            curve_angle = 0.0
        cam_states = ('scan', 'approach_tunnel')
        if new_state in cam_states and state not in cam_states:
            camera.enable(timestep)
        elif state in cam_states and new_state not in cam_states:
            camera.disable()
        state, state_steps, lost_steps, stuck_steps = new_state, 0, 0, 0
        lost_red_steps = 0
    state_steps += 1

    # ---- think: behavior for the active state ----
    if state == 'find_wall':
        u_d, w_d = U_FIND, 0.0
    elif state == 'follow_wall':
        u_d = U_FOLLOW
        w_d = clamp(KP_GAP * (gap_f - GAP_TARGET) + KD_GAP * gap_rate, -W_MAX, W_TOWARD_MAX)
    elif state == 'turn_-90':
        u_d, w_d = 0.0, -W_TURN
    elif state == 'curve_+90':
        u_d = U_CURVE
        if state_steps <= ADVANCE_STEPS or curve_angle >= CURVE_ANGLE:
            w_d = 0.0
        else:
            w_d = W_CURVE
    elif state == 'scan':
        u_d, w_d = 0.0, W_SCAN
    elif state == 'approach_tunnel':
        if red_cx is None:
            u_d, w_d = 0.04, 0.0
        else:
            aim = open_cx if (open_n >= OPEN_MIN_PX and open_cx is not None) else red_cx
            err = (aim - (CAM_W - 1) / 2.0) / ((CAM_W - 1) / 2.0)   # -1 left .. +1 right
            w_d = clamp(-K_STEER * err, -W_MAX, W_MAX)
            u_d = U_APPROACH if abs(err) < 0.5 else 0.03
    else:  # back_off
        u_d, w_d = U_BACK, 0.0
    prev_w_d = w_d

    # ---- act ----
    wl_d, wr_d = wheel_speed_commands(u_d, w_d, D, R)
    left_motor.setVelocity(wl_d)
    right_motor.setVelocity(wr_d)

    step += 1
    if step % 10 == 0:
        print(f'state: {state} t={robot.getTime():.2f} pose: x={x:.3f} y={y:.3f} phi={phi:.3f} '
              f'left={left:.0f} gap={gap_f:.2f} front={front:.0f} red={red_n} open={open_n}')
