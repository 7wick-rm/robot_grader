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
APPROACH_LOST_STEPS = 30

# ---- tunnel docking ----
CONTACT_RED_PX = 500        # red pixels that mean "the shell is right in front of the camera"
APPROACH_FRONT_TH = 95      # front reading (baseline ~67) that counts as touching in the approach
STAG_STEPS = 25             # steps with an unchanged red count while driving = pressed against it
STAG_FRONT_TH = 85          # ...but only if the front sensors also feel something (a free mouth looks the same)
FLAG_STEPS = 2800           # ~90 s: after seeing the tunnel, the next wall end is probably its rim
DOCK_ADV = 0.05             # m: drive on past the point where the shell was lost
TUNNEL_HALF_WIDTH = 0.20    # m: tunnel size from the lab world (0.4 m wide, 0.5 m long)
TUNNEL_LENGTH = 0.50        # m
BODY_R = 0.037              # m: e-puck radius
U_DOCK = 0.05
U_DOCK_IN = 0.06
W_DOCK_TURN = 1.2
K_DOCK_TURN = 3.0
K_DOCK_HOLD = 3.0
DOCK_FRONT_TH = 250
DOCK_DARK_MIN = 300         # dark-red pixels (tunnel interior) needed to confirm we face the mouth
DOCK_BRIGHT_MAX = 200       # bright-red pixels (outside of the shell) allowed: more means we face the shell
HUG_STEPS = 25              # steps of steady wall following needed before the rim
HUG_STEADY_TOL = 0.2        # rad: allowed heading spread during that time
BRIGHT_R = 150
DARK_R = 130
DOCK_TIMEOUT_STEPS = 400
UNJAM_COUNT = 3             # back_offs within UNJAM_WINDOW_S seconds -> long recovery
UNJAM_WINDOW_S = 25.0
UNJAM_BACK = 0.12           # m
UNJAM_TURN = 2.0            # rad
UNJAM_MAX_STEPS = 300       # whatever happens, unjam ends after this many steps (~10 s)
BLOCKED_STEPS = 45          # commanded motion but nothing moves for this long (~1.4 s) = wedged
K_LIGHT = 1.5               # steering gain on the far opening
LIGHT_MIN_PX = 12           # pixels needed to trust it
DOCK_STATES = ('dock_adv', 'dock_turn1', 'dock_side', 'dock_turn2', 'dock_in')    # steps without red before giving up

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


def light_stats():
    """The tunnel's far opening: non-red pixels on the horizon rows, between the red side walls.
    Returns (pixel count, mean column) -- its direction is the tunnel axis."""
    img = camera.getImage()
    if img is None:
        return 0, None
    a = np.frombuffer(img, dtype=np.uint8).reshape(CAM_H, CAM_W, 4).astype(np.int16)
    band = a[CAM_H // 2 - 3: CAM_H // 2 + 4]
    b, g, r = band[:, :, 0], band[:, :, 1], band[:, :, 2]
    red = (r > 50) & (g < RED_RATIO * r) & (b < RED_RATIO * r)
    n = int((~red).sum())
    return n, (float(np.nonzero(~red)[1].mean()) if n else None)


def red_split():
    """(bright red pixels = outside of the shell, dark red pixels = tunnel interior)"""
    img = camera.getImage()
    if img is None:
        return 0, 0
    a = np.frombuffer(img, dtype=np.uint8).reshape(CAM_H, CAM_W, 4).astype(np.int16)
    b, g, r = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    red = (r > 50) & (g < RED_RATIO * r) & (b < RED_RATIO * r)
    return int((red & (r > BRIGHT_R)).sum()), int((red & (r <= DARK_R)).sum())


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
tunnel_flag = 0
stag_steps, red_ref = 0, 0
dock_dist, dock_ang = 0.0, 0.0
dock_phi0 = 0.0
phi_hist = []
lost_dist, gap_good = 0.0, 2.0
dock_v, dock_rim = 0.0, 0.0
bright_n, dark_n = 0, 0
curve_phi0, curve_steady, curve_rim = 0.0, False, 0.0
curve_fwd, curve_lat = 0.0, 0.0
backoff_log = []
unjam_side = -1
blocked_steps = 0
prev_u_d = 0.0
light_n, light_cx = 0, None
yaw = 0.0                   # heading from the gyro, NOT wrapped (phi wraps at +-pi; docking needs a continuous angle)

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
    if state in ('scan', 'approach_tunnel', 'curve_+90', 'dock_turn2', 'dock_in'):
        red_n, red_cx = red_stats()
    else:
        red_n, red_cx = 0, None
    lost_red_steps = lost_red_steps + 1 if (state == 'approach_tunnel' and red_n < RED_MIN_PX) else 0
    # distance driven since the wall on the left started to disappear = how far past the rim's edge we are
    if state == 'follow_wall' and lost_steps > 0:
        lost_dist += abs(u) * dt
    else:
        lost_dist = 0.0
        gap_good = gap_f                    # last gap while the wall was still there
    bright_n, dark_n = red_split() if state in ('dock_turn2', 'dock_in') else (0, 0)
    light_n, light_cx = light_stats() if state == 'dock_in' else (0, None)
    yaw += w_gyro * dt
    phi_hist.append(yaw)
    if len(phi_hist) > LOST_STEPS + HUG_STEPS:
        phi_hist.pop(0)                    # the oldest HUG_STEPS samples are from before the wall was lost
    if state == 'curve_+90':                # where we are relative to the line we were hugging along (odometry, short range)
        curve_fwd += u * dt * math.cos(yaw - curve_phi0)
        curve_lat += u * dt * math.sin(yaw - curve_phi0)    # + = toward the wall
    if state in DOCK_STATES or state == 'unjam':
        dock_dist += abs(u) * dt            # distance driven in this state (encoders)
        dock_ang += w_gyro * dt             # angle turned in this state (gyro), + = left
    if (state == 'approach_tunnel' and red_n >= CONTACT_RED_PX and front > STAG_FRONT_TH
            and abs(red_n - red_ref) <= max(4, 0.01 * red_n)):
        stag_steps += 1                     # the view is not changing although we are driving
    else:
        stag_steps = 0
        red_ref = red_n
    if state == 'approach_tunnel' and red_n >= RED_MIN_PX:
        tunnel_flag = FLAG_STEPS
    elif tunnel_flag > 0:
        tunnel_flag -= 1

    turning_state = state in ('turn_-90', 'curve_+90', 'scan')
    if turning_state and abs(prev_w_d) >= 0.5 and abs(w_gyro) < 0.15:
        stuck_steps += 1
    else:
        stuck_steps = 0

    if (abs(u) < 0.003 and abs(w_gyro) < 0.03 and (abs(prev_u_d) > 0.02 or abs(prev_w_d) > 0.3)
            and state not in ('docked', 'unjam')):
        blocked_steps += 1
    else:
        blocked_steps = 0

    # ---- think: state transitions ----
    new_state = state
    if state in DOCK_STATES:
        if state_steps >= DOCK_TIMEOUT_STEPS:
            new_state = 'follow_wall'
        elif state in ('dock_adv', 'dock_side', 'dock_in') and front > DOCK_FRONT_TH:
            new_state = 'follow_wall'                       # something is in the way: give up
        elif state == 'dock_adv' and dock_dist >= DOCK_ADV:
            new_state = 'dock_turn1'
            dock_rim += dock_dist
        elif state == 'dock_turn1' and yaw >= dock_phi0 + math.pi / 2 - 0.03:
            new_state = 'dock_side'
        elif state == 'dock_side' and dock_dist >= dock_v:
            new_state = 'dock_turn2'
        elif state == 'dock_turn2' and yaw >= dock_phi0 + math.pi - 0.03:
            new_state = ('dock_in' if (dark_n >= DOCK_DARK_MIN and bright_n <= DOCK_BRIGHT_MAX)
                         else 'follow_wall')   # not facing the mouth: give up
        elif state == 'dock_in' and dock_dist >= dock_rim + TUNNEL_LENGTH / 2.0:
            new_state = 'docked'
    elif state == 'docked':
        pass
    elif state == 'unjam':
        rear = max(p[3], p[4])
        if abs(dock_ang) >= UNJAM_TURN or state_steps >= UNJAM_MAX_STEPS:
            new_state = 'follow_wall'
    elif state == 'back_off':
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
        if front_blocked or stag_steps >= STAG_STEPS \
                or (front > APPROACH_FRONT_TH and red_n >= CONTACT_RED_PX):
            new_state = 'turn_-90'                          # touching the shell: hug it to its rim
            if red_n >= CONTACT_RED_PX:
                tunnel_flag = FLAG_STEPS
        elif lost_red_steps >= APPROACH_LOST_STEPS:
            new_state = 'follow_wall'
    elif state == 'find_wall':
        if front_blocked:
            new_state = 'turn_-90'
    elif state == 'follow_wall':
        if front_blocked:
            new_state = 'turn_-90'
        elif lost_steps >= LOST_STEPS:
            hug = phi_hist[:HUG_STEPS]              # heading while we were still hugging the wall
            curve_steady = len(phi_hist) >= LOST_STEPS + HUG_STEPS and max(hug) - min(hug) < HUG_STEADY_TOL
            curve_phi0 = sum(hug) / len(hug)
            curve_rim = lost_dist                   # how far past the wall's end we already are
            curve_fwd, curve_lat = 0.0, 0.0
            new_state = 'curve_+90'
        elif since_scan >= SCAN_PERIOD_STEPS:
            new_state = 'scan'
    elif state == 'turn_-90':
        if (state_steps >= TURN_MIN and not front_blocked and left > LEFT_FOUND_TH) \
                or state_steps >= TURN_MAX:
            new_state = 'follow_wall'
    elif state == 'curve_+90':
        if curve_steady and state_steps > ADVANCE_STEPS + 3 and red_n >= CONTACT_RED_PX:
            new_state = 'dock_turn1'                        # the tunnel shell is right beside us: dock from its rim
            dock_phi0 = curve_phi0                          # = the tunnel axis direction
            dock_v = TUNNEL_HALF_WIDTH + BODY_R + gap_good / 100.0 - curve_lat   # what is left to the axis
            dock_rim = curve_rim + curve_fwd                # how far past the rim we are, along the axis
        elif front_blocked:
            new_state = 'turn_-90'
        elif (state_steps >= CURVE_MIN and left > LEFT_FOUND_TH) \
                or state_steps >= CURVE_MAX:
            new_state = 'follow_wall'
    if blocked_steps >= BLOCKED_STEPS and state not in ('docked', 'unjam'):
        new_state, blocked_steps = 'unjam', 0               # nothing moves although we drive: get out
        unjam_side = -unjam_side
    elif new_state == 'back_off' and state != 'back_off':
        now = robot.getTime()
        backoff_log = [t0 for t0 in backoff_log if now - t0 < UNJAM_WINDOW_S] + [now]
        if len(backoff_log) >= UNJAM_COUNT:
            new_state, backoff_log = 'unjam', []
            unjam_side = -unjam_side
    if new_state != state:
        print(f'state change: {state} -> {new_state}')
        if new_state in ('dock_adv', 'dock_turn1') and state not in DOCK_STATES:
            print(f'dock plan: sideways {dock_v:.3f} m, then {dock_rim + (DOCK_ADV if new_state == "dock_adv" else 0.0) + TUNNEL_LENGTH / 2.0:.3f} m into the tunnel')
        if new_state == 'turn_-90' and state != 'approach_tunnel':
            tunnel_flag = 0                                 # a wall corner: we are not hugging the tunnel
        if new_state in ('follow_wall', 'docked'):
            tunnel_flag = 0 if state in DOCK_STATES else tunnel_flag
        if new_state == 'scan':
            since_scan, scan_angle = 0, 0.0
        if new_state == 'curve_+90':
            curve_angle = 0.0
        cam_states = ('scan', 'approach_tunnel', 'curve_+90', 'dock_turn2', 'dock_in')
        if new_state in cam_states and state not in cam_states:
            camera.enable(timestep)
        elif state in cam_states and new_state not in cam_states:
            camera.disable()
        state, state_steps, lost_steps, stuck_steps = new_state, 0, 0, 0
        lost_red_steps = 0
        dock_dist, dock_ang = 0.0, 0.0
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
            err = (red_cx - (CAM_W - 1) / 2.0) / ((CAM_W - 1) / 2.0)   # -1 left .. +1 right
            w_d = clamp(-K_STEER * err, -W_MAX, W_MAX)
            u_d = U_APPROACH if abs(err) < 0.5 else 0.03
    elif state in ('dock_adv', 'dock_side', 'dock_in'):
        u_d = U_DOCK_IN if state == 'dock_in' else U_DOCK
        hold = dock_phi0 + {'dock_adv': 0.0, 'dock_side': math.pi / 2, 'dock_in': math.pi}[state]
        w_d = clamp(K_DOCK_HOLD * (hold - yaw), -0.8, 0.8)  # hold the leg's heading (relative to the shell)
        if state == 'dock_in' and light_n >= LIGHT_MIN_PX:  # ...but while driving in, aim at the light at the end of the tunnel
            w_d = clamp(-K_LIGHT * (light_cx - (CAM_W - 1) / 2.0) / ((CAM_W - 1) / 2.0), -0.6, 0.6)
    elif state in ('dock_turn1', 'dock_turn2'):
        goal = dock_phi0 + (math.pi / 2 if state == 'dock_turn1' else math.pi)
        u_d, w_d = 0.0, clamp(K_DOCK_TURN * (goal - yaw), 0.3, W_DOCK_TURN)
    elif state == 'docked':
        u_d, w_d = 0.0, 0.0
    elif state == 'unjam':
        k = state_steps
        if k <= 60 and dock_dist < UNJAM_BACK and max(p[3], p[4]) < 300:
            u_d, w_d = U_BACK, 0.0                          # 1) reverse (at most 2 s)
        elif k <= 150:
            u_d, w_d = 0.0, unjam_side * 1.0                # 2) turn away
        elif k <= 210:
            u_d, w_d = (0.04 if front < FRONT_TH else 0.0), 0.0   # 3) nudge forward
        else:
            u_d, w_d = 0.0, -unjam_side * 1.0               # 4) turn the other way
    else:  # back_off
        u_d, w_d = U_BACK, 0.0
    prev_w_d = w_d
    prev_u_d = u_d

    # ---- act ----
    wl_d, wr_d = wheel_speed_commands(u_d, w_d, D, R)
    left_motor.setVelocity(wl_d)
    right_motor.setVelocity(wr_d)

    step += 1
    if step % 10 == 0:
        print(f'state: {state} t={robot.getTime():.2f} pose: x={x:.3f} y={y:.3f} phi={phi:.3f} '
              f'left={left:.0f} gap={gap_f:.2f} front={front:.0f} red={red_n} flag={int(tunnel_flag > 0)}')
