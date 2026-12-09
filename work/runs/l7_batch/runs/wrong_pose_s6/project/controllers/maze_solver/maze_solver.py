"""Lab 7 reference controller (e-puck, Webots): follow the left wall, find the red tunnel,
dock in front of its mouth, drive in and stop in the middle. No world coordinates are used."""
import math
import numpy as np
from controller import Robot

MAX_SPEED = 6.28
R = 0.0205   # wheel radius [m]
D = 0.0520   # distance between wheels [m]
GYRO_SCALE = 8192.0     # raw gyro units per rad/s

robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

ps = [robot.getDevice(f'ps{i}') for i in range(8)]
for s in ps:
    s.enable(timestep)
encoder = [robot.getDevice('left wheel sensor'), robot.getDevice('right wheel sensor')]
for e in encoder:
    e.enable(timestep)
gyro = robot.getDevice('gyro')
gyro.enable(timestep)
camera = robot.getDevice('camera')      # enabled only while it is needed (rendering every step is slow)
CAM_W, CAM_H = camera.getWidth(), camera.getHeight()
left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
for m in (left_motor, right_motor):
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

# ---------------- tuning ----------------
U_FIND, U_FOLLOW, U_ARC, U_DOCK = 0.06, 0.06, 0.05, 0.06      # m/s
GOAL_AHEAD, GOAL_TOL = 1.2, 0.05                 # go_to_goal: waypoint this far ahead of the current pose, reached within this [m]
KP_H, KI_H, KD_H, K_DIST = 2.0, 0.1, 0.2, 1.0   # go_to_goal: heading PID gains, speed per metre of distance
W_TURN, W_ARC, W_MAX = 1.0, 1.0, 1.0                          # rad/s
GAP_TARGET, KP_GAP, KD_GAP, W_TOWARD_MAX = 2.0, 0.6, 0.55, 0.5
GAP_ALPHA, GAP_FAR, D_WINDOW = 0.35, 3.6, 5
GAP_TABLE = [(0.0, 1127.0), (0.6, 346.0), (1.4, 181.0), (2.1, 128.0), (2.9, 100.0), (3.3, 80.0)]   # (cm, ps5 reading)
FRONT_START, FRONT_TH = 90, 130          # front reading: start easing into a right turn / wall ahead
LEFT_LOST_TH, LEFT_FOUND_TH, LOST_STEPS = 80, 100, 20
ADVANCE_STEPS, CURVE_ANGLE = 35, 3.5            # round a wall end: drive on, then arc left (200 deg wraps a wall tip)
CURVE_MIN, CURVE_MAX = ADVANCE_STEPS + 10, ADVANCE_STEPS + 120
TURN_MIN, TURN_MAX = 25, 120
SCAN_PERIOD, SCAN_MAX, W_SCAN = int(30 / dt), 600, 1.5
RED_RATIO, RED_MIN_PX, K_STEER, U_APPROACH = 0.45, 25, 2.5, 0.08
CONTACT_RED_PX, CONTACT_FRONT = 500, 95    # touching the shell
STAG_STEPS, STAG_FRONT = 25, 85            # ...or pressed against it (picture frozen while driving)
TUNNEL_HALF_WIDTH, TUNNEL_LENGTH, BODY_R = 0.20, 0.50, 0.037    # m, from the lab description
K_TURN, K_HOLD, K_LIGHT = 3.0, 3.0, 1.5
DOCK_DARK_MIN, DOCK_BRIGHT_MAX, BRIGHT_R, DARK_R = 300, 200, 150, 130   # "am I facing the mouth?" check
DOCK_FRONT, DOCK_TIMEOUT, LIGHT_MIN_PX = 250, 400, 12
BLOCKED_STEPS, UNJAM_BACK, UNJAM_TURN, UNJAM_MAX = 30, 0.12, 1.6, 200
CAM_STATES = ('scan', 'approach_tunnel', 'curve_+90', 'dock_turn2', 'dock_in')
DOCK_STATES = ('dock_turn1', 'dock_side', 'dock_turn2', 'dock_in')


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def gap_cm(reading):
    if reading >= GAP_TABLE[0][1]:
        return 0.0
    for (g0, r0), (g1, r1) in zip(GAP_TABLE, GAP_TABLE[1:]):
        if r1 <= reading <= r0:
            return g0 + (g1 - g0) * (r0 - reading) / (r0 - r1)
    return GAP_FAR


def look():
    """One camera frame -> (red px, red mean column, bright-red px, dark-red px, light px, light mean column).
    'light' = non-red pixels on the horizon rows: the far opening of the tunnel."""
    img = camera.getImage()
    if img is None:
        return 0, None, 0, 0, 0, None
    a = np.frombuffer(img, dtype=np.uint8).reshape(CAM_H, CAM_W, 4).astype(np.int16)
    b, g, r = a[..., 0], a[..., 1], a[..., 2]
    red = (r > 50) & (g < RED_RATIO * r) & (b < RED_RATIO * r)
    cols = np.nonzero(red)[1]
    light = np.nonzero(~red[CAM_H // 2 - 3: CAM_H // 2 + 4])[1]
    return (len(cols), cols.mean() if len(cols) else None, int((red & (r > BRIGHT_R)).sum()),
            int((red & (r <= DARK_R)).sum()), len(light), light.mean() if len(light) else None)


state, state_steps, cam_on = 'go_to_goal', 0, False
x, y, yaw = -1.5, 0.0, 0.0   # start pose from the world file; yaw = gyro heading, not wrapped
goal_x, goal_y = x + GOAL_AHEAD * math.cos(yaw), y + GOAL_AHEAD * math.sin(yaw)   # first waypoint: straight ahead, towards the maze
e_int, e_prev = 0.0, 0.0
old_enc, gap_f, gap_hist = None, GAP_FAR, []
lost_steps, since_scan = 0, 0
lost_dist, gap_good = 0.0, 2.0
yaw_hist = []                 # recent headings: the oldest ones are from before the wall ended
curve_yaw0, curve_fwd, curve_lat = 0.0, 0.0, 0.0
dock_v, dock_in_dist = 0.0, 0.0
state_dist, state_yaw0 = 0.0, 0.0
stag_steps, red_ref, blocked_steps = 0, 0, 0
unjam_side, u_d, w_d = -1, 0.0, 0.0
step = 0

while robot.step(timestep) != -1:
    # ---- see ----
    p = [s.getValue() for s in ps]
    enc = [e.getValue() for e in encoder]
    old_enc = old_enc or enc
    u = R * (enc[0] - old_enc[0] + enc[1] - old_enc[1]) / (2 * dt)     # forward speed from the encoders
    u = 0.0 if u != u else u                                           # NaN on the first reads
    old_enc = enc
    w_gyro = gyro.getValues()[2] / GYRO_SCALE                          # turn rate from the gyro
    yaw += w_gyro * dt
    x, y = x + u * math.cos(yaw) * dt, y + u * math.sin(yaw) * dt
    phi = (yaw + math.pi) % (2 * math.pi) - math.pi
    front, left = max(p[0], p[7]), p[5]
    gap_f += GAP_ALPHA * (gap_cm(left) - gap_f)
    gap_hist = (gap_hist + [gap_f])[-D_WINDOW:]
    gap_rate = (gap_hist[-1] - gap_hist[0]) / ((len(gap_hist) - 1) * dt) if len(gap_hist) > 1 else 0.0
    yaw_hist = (yaw_hist + [yaw])[-(LOST_STEPS + 10):]
    lost_steps = lost_steps + 1 if left < LEFT_LOST_TH else 0
    if state == 'follow_wall' and lost_steps:
        lost_dist += abs(u) * dt          # how far we have driven since the wall began to vanish
    elif state == 'follow_wall':
        lost_dist, gap_good = 0.0, gap_f
    state_dist += abs(u) * dt
    since_scan += 1
    red_n, red_cx, bright_n, dark_n, light_n, light_cx = look() if cam_on else (0, None, 0, 0, 0, None)
    if state == 'curve_+90':              # position relative to the wall line we were hugging (+lat = toward the wall)
        curve_fwd += u * dt * math.cos(yaw - curve_yaw0)
        curve_lat += u * dt * math.sin(yaw - curve_yaw0)
    if state == 'approach_tunnel' and red_n >= CONTACT_RED_PX and front > STAG_FRONT and abs(red_n - red_ref) <= max(4, 0.01 * red_n):
        stag_steps += 1                   # driving, but the picture does not change
    else:
        stag_steps, red_ref = 0, red_n
    still = abs(u) < 0.003 and abs(w_gyro) < 0.03
    blocked_steps = blocked_steps + 1 if (still and (abs(u_d) > 0.02 or abs(w_d) > 0.3) and state not in ('docked', 'unjam')) else 0
    front_blocked = front > FRONT_TH

    # ---- think: state transitions ----
    new = state
    if blocked_steps >= BLOCKED_STEPS:
        new, unjam_side = 'unjam', -unjam_side            # commanded motion, nothing moves: get out
        blocked_steps = 0
    elif state in DOCK_STATES:
        if state_steps >= DOCK_TIMEOUT or (state in ('dock_side', 'dock_in') and front > DOCK_FRONT):
            new = 'follow_wall'                           # something is in the way: give up
        elif state == 'dock_turn1' and yaw >= curve_yaw0 + math.pi / 2 - 0.03:
            new = 'dock_side'
        elif state == 'dock_side' and state_dist >= dock_v:
            new = 'dock_turn2'
        elif state == 'dock_turn2' and yaw >= curve_yaw0 + math.pi - 0.03:
            new = 'dock_in' if (dark_n >= DOCK_DARK_MIN and bright_n <= DOCK_BRIGHT_MAX) else 'follow_wall'
        elif state == 'dock_in' and state_dist >= dock_in_dist:
            new = 'docked'
    elif state == 'unjam':
        if abs(yaw - state_yaw0) >= UNJAM_TURN or state_steps >= UNJAM_MAX:
            new = 'follow_wall'
    elif state == 'scan':
        if red_n >= RED_MIN_PX:
            new = 'approach_tunnel'
        elif abs(yaw - state_yaw0) >= 2 * math.pi or state_steps >= SCAN_MAX:
            new = 'follow_wall'
    elif state == 'approach_tunnel':
        if front_blocked or (red_n >= CONTACT_RED_PX and (front > CONTACT_FRONT or stag_steps >= STAG_STEPS)):
            new = 'turn_-90'                              # touching the shell: hug it round to its rim
        elif state_steps > 30 and red_n < RED_MIN_PX:
            new = 'follow_wall'
    elif state == 'go_to_goal':
        if front_blocked:
            new = 'turn_-90'
    elif state == 'follow_wall':
        if front_blocked:
            new = 'turn_-90'
        elif lost_steps >= LOST_STEPS:
            new = 'curve_+90'
        elif since_scan >= SCAN_PERIOD:
            new = 'scan'
    elif state == 'turn_-90':
        if (state_steps >= TURN_MIN and not front_blocked and left > LEFT_FOUND_TH) or state_steps >= TURN_MAX:
            new = 'follow_wall'
    elif state == 'curve_+90':
        if state_steps > ADVANCE_STEPS + 3 and red_n >= CONTACT_RED_PX:
            new = 'dock_turn1'                            # the tunnel shell is right beside us: dock from its rim
        elif front_blocked:
            new = 'turn_-90'
        elif (state_steps >= CURVE_MIN and left > LEFT_FOUND_TH) or state_steps >= CURVE_MAX:
            new = 'follow_wall'

    if new != state:
        print(f'state change: {state} -> {new}')
        if new == 'curve_+90':
            curve_yaw0 = sum(yaw_hist[:10]) / 10           # heading along the wall we were hugging
            curve_fwd, curve_lat = lost_dist, 0.0          # already this far past the wall's end
        if new == 'dock_turn1':                            # axis of the tunnel = heading of the hugged wall
            dock_v = TUNNEL_HALF_WIDTH + BODY_R + gap_good / 100.0 - curve_lat
            dock_in_dist = curve_fwd + TUNNEL_LENGTH / 2.0
            print(f'dock plan: sideways {dock_v:.3f} m, then {dock_in_dist:.3f} m into the tunnel')
        if new == 'scan':
            since_scan = 0
        state, state_steps, state_dist, state_yaw0, lost_steps = new, 0, 0.0, yaw, 0
        cam_on = state in CAM_STATES
        camera.enable(timestep) if cam_on else camera.disable()
    state_steps += 1

    # ---- think: behaviour of the active state ----
    pd = clamp(KP_GAP * (gap_f - GAP_TARGET) + KD_GAP * gap_rate, -W_MAX, W_TOWARD_MAX)
    if state == 'go_to_goal':                              # PID go-to-goal on the odometry pose: speed from distance, turn rate from heading error
        dx, dy = goal_x - x, goal_y - y
        if math.hypot(dx, dy) < GOAL_TOL:                  # waypoint reached without meeting a wall: next one, further ahead
            goal_x, goal_y = x + GOAL_AHEAD * math.cos(yaw), y + GOAL_AHEAD * math.sin(yaw)
            dx, dy = goal_x - x, goal_y - y
        e = (math.atan2(dy, dx) - yaw + math.pi) % (2 * math.pi) - math.pi
        e_int = clamp(e_int + e * dt, -0.5, 0.5)
        w_t = clamp(KP_H * e + KI_H * e_int + KD_H * (e - e_prev) / dt, -W_MAX, W_MAX)
        e_prev = e
        u_t = min(U_FIND, K_DIST * math.hypot(dx, dy)) * max(0.0, math.cos(e))
    elif state == 'follow_wall':                           # hug the wall; ease into a right turn when a wall is ahead
        ease = clamp((front - FRONT_START) / (FRONT_TH - FRONT_START), 0.0, 1.0)
        u_t, w_t = U_FOLLOW * (1 - ease), pd * (1 - ease) - W_TURN * ease
    elif state == 'turn_-90':
        u_t, w_t = 0.0, -W_TURN
    elif state == 'curve_+90':
        u_t, w_t = U_ARC, (W_ARC if state_steps > ADVANCE_STEPS and yaw - curve_yaw0 < CURVE_ANGLE else 0.0)
    elif state == 'scan':
        u_t, w_t = 0.0, W_SCAN
    elif state == 'approach_tunnel':
        err = 0.0 if red_cx is None else (red_cx - (CAM_W - 1) / 2.0) / ((CAM_W - 1) / 2.0)   # -1 left .. +1 right
        u_t, w_t = (0.04 if red_cx is None else U_APPROACH if abs(err) < 0.5 else 0.03), clamp(-K_STEER * err, -W_MAX, W_MAX)
    elif state in ('dock_turn1', 'dock_turn2'):
        goal = curve_yaw0 + (math.pi / 2 if state == 'dock_turn1' else math.pi)
        u_t, w_t = 0.0, clamp(K_TURN * (goal - yaw), 0.3, 1.2)
    elif state in ('dock_side', 'dock_in'):
        hold = curve_yaw0 + (math.pi / 2 if state == 'dock_side' else math.pi)
        u_t, w_t = U_DOCK, clamp(K_HOLD * (hold - yaw), -0.8, 0.8)
        if state == 'dock_in' and light_n >= LIGHT_MIN_PX:  # aim at the light at the far end of the tunnel
            w_t = clamp(-K_LIGHT * (light_cx - (CAM_W - 1) / 2.0) / ((CAM_W - 1) / 2.0), -0.6, 0.6)
    elif state == 'unjam':                                 # back away, then turn away from what held us
        k = state_steps
        u_t, w_t = (-0.05, 0.0) if k <= 60 and state_dist < UNJAM_BACK else (0.0, unjam_side * 1.0)
    else:                                                  # docked
        u_t, w_t = 0.0, 0.0

    # ---- act ----
    u_d, w_d = u_t, w_t
    wl_d = clamp((u_d - w_d * D / 2.0) / R, -MAX_SPEED, MAX_SPEED)
    wr_d = clamp((u_d + w_d * D / 2.0) / R, -MAX_SPEED, MAX_SPEED)
    left_motor.setVelocity(wl_d)
    right_motor.setVelocity(wr_d)
    step += 1
    if step % 10 == 0:
        print(f'state: {state} t={robot.getTime():.2f} pose: x={0.0:.3f} y={0.0:.3f} phi={0.0:.3f} '
              f'left={left:.0f} gap={gap_f:.2f} front={front:.0f} red={red_n}')
