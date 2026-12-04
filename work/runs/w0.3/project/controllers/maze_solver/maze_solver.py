"""Step 1: wheel speeds, odometry and pose printing (test scenario)."""
import math, os
from controller import Robot

MAX_SPEED = 6.28
R = 0.0205   # wheel radius [m]
D = 0.0520   # distance between wheels [m]

TEST_U = float(os.environ.get("TEST_U", "0.08"))
TEST_W = float(os.environ.get("TEST_W", "1.0"))

robot = Robot()
timestep = int(robot.getBasicTimeStep())
delta_t = timestep / 1000.0

encoder = [robot.getDevice('left wheel sensor'),
           robot.getDevice('right wheel sensor')]
for e in encoder:
    e.enable(timestep)

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

# initial pose = where the world places the robot (x, y, heading)
x, y, phi = -1.5, 0.0, 0.0


def get_wheels_speed(enc, old_enc, dt):
    """Wheel angular speeds [rad/s] from encoder increments."""
    d = [enc[i] - old_enc[i] for i in range(2)]
    if any(math.isnan(v) for v in d):
        return 0.0, 0.0
    return d[0] / dt, d[1] / dt


def get_robot_speeds(wl, wr, R, D):
    """Robot linear [m/s] and angular [rad/s] speeds."""
    return R * (wl + wr) / 2.0, R * (wr - wl) / D


def wheel_speed_commands(u_d, w_d, D, R):
    """Desired robot speeds -> wheel speed commands (clamped)."""
    wr_d = (u_d + w_d * D / 2.0) / R
    wl_d = (u_d - w_d * D / 2.0) / R
    clamp = lambda v: max(-MAX_SPEED, min(MAX_SPEED, v))
    return clamp(wl_d), clamp(wr_d)


def update_odometry(x, y, phi, u, w, dt):
    x += u * math.cos(phi) * dt
    y += u * math.sin(phi) * dt
    phi = math.atan2(math.sin(phi + w * dt), math.cos(phi + w * dt))
    return x, y, phi


old_enc = None
step = 0
while robot.step(timestep) != -1:
    enc = [e.getValue() for e in encoder]
    if old_enc is None:
        old_enc = enc

    wl, wr = get_wheels_speed(enc, old_enc, delta_t)
    u, w = get_robot_speeds(wl, wr, R, D)
    x, y, phi = update_odometry(x, y, phi, u, w, delta_t)
    old_enc = enc

    # test scenario: straight 3 s, turn left ~90 deg (1.57 s), stop
    t = robot.getTime()
    T_TURN = (math.pi / 2) / TEST_W
    if t < 3.0:
        u_d, w_d = TEST_U, 0.0
    elif t < 3.0 + T_TURN:
        u_d, w_d = 0.0, TEST_W
    else:
        u_d, w_d = 0.0, 0.0

    wl_d, wr_d = wheel_speed_commands(u_d, w_d, D, R)
    left_motor.setVelocity(wl_d)
    right_motor.setVelocity(wr_d)

    step += 1
    if step % 10 == 0:
        print(f'pose: x={x:.3f} y={y:.3f} phi={phi:.3f}')
