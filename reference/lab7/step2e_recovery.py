"""Step 2e: find_wall + left-wall following + stuck recovery; gyro-aided odometry."""
import math
from controller import Robot

MAX_SPEED = 6.28
R = 0.0205   # wheel radius [m]
D = 0.0520   # distance between wheels [m]
GYRO_SCALE = 8192.0     # raw gyro units per rad/s (measured about 8000)

# ---- parameters ----
U_FIND = 0.06
U_FOLLOW = 0.06
LEFT_TARGET = 130.0     # ~2 cm from the left wall
KP_WALL = 0.006
W_MAX = 1.0
FRONT_TH = 130.0
LEFT_LOST_TH = 80.0
LEFT_FOUND_TH = 100.0
LOST_STEPS = 20
W_TURN = 1.0
U_CURVE, W_CURVE = 0.05, 1.0
ADVANCE_STEPS = 35      # ~5.6 cm; with LOST_STEPS: ~9 cm past the wall end
TURN_MIN, TURN_MAX = 25, 120
CURVE_MIN, CURVE_MAX = ADVANCE_STEPS + 10, ADVANCE_STEPS + 120
STUCK_STEPS = 15        # steps commanding a turn with no rotation seen by the gyro
BACK_STEPS = 25         # reverse ~4 cm to free the robot
U_BACK = -0.05

robot = Robot()
timestep = int(robot.getBasicTimeStep())
dt = timestep / 1000.0

ps = [robot.getDevice(f'ps{i}') for i in range(8)]
for s in ps:
    s.enable(timestep)
encoder = [robot.getDevice('left wheel sensor'),
           robot.getDevice('right wheel sensor')]
for e in encoder:
    e.enable(timestep)
gyro = robot.getDevice('gyro')
gyro.enable(timestep)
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


state = 'find_wall'
state_steps = 0
lost_steps = 0
stuck_steps = 0
prev_w_d = 0.0
old_enc = None
step = 0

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
    turning_state = state in ('turn_-90', 'curve_+90')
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
    elif state == 'find_wall':
        if front_blocked:
            new_state = 'turn_-90'
    elif state == 'follow_wall':
        if front_blocked:
            new_state = 'turn_-90'
        elif lost_steps >= LOST_STEPS:
            new_state = 'curve_+90'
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
        state, state_steps, lost_steps, stuck_steps = new_state, 0, 0, 0
    state_steps += 1

    # ---- think: behavior for the active state ----
    if state == 'find_wall':
        u_d, w_d = U_FIND, 0.0
    elif state == 'follow_wall':
        u_d = U_FOLLOW
        w_d = clamp(KP_WALL * (LEFT_TARGET - left), -W_MAX, W_MAX)
    elif state == 'turn_-90':
        u_d, w_d = 0.0, -W_TURN
    elif state == 'curve_+90':
        u_d = U_CURVE
        w_d = 0.0 if state_steps <= ADVANCE_STEPS else W_CURVE
    else:  # back_off
        u_d, w_d = U_BACK, 0.0
    prev_w_d = w_d

    # ---- act ----
    wl_d, wr_d = wheel_speed_commands(u_d, w_d, D, R)
    left_motor.setVelocity(wl_d)
    right_motor.setVelocity(wr_d)

    step += 1
    if step % 10 == 0:
        print(f'state: {state} pose: x={x:.3f} y={y:.3f} phi={phi:.3f} '
              f'left={left:.0f} front={front:.0f}')
