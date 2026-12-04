import math, os
from controller import Robot

TEST_W = float(os.environ.get("TEST_W", "1.0"))
R, D = 0.0205, 0.0520

robot = Robot()
ts = int(robot.getBasicTimeStep())
dt = ts / 1000.0
gyro = robot.getDevice('gyro')
gyro.enable(ts)
lm = robot.getDevice('left wheel motor')
rm = robot.getDevice('right wheel motor')
for m in (lm, rm):
    m.setPosition(float('inf'))
    m.setVelocity(0.0)

integ = [0.0, 0.0, 0.0]
step = 0
while robot.step(ts) != -1:
    g = gyro.getValues()
    for i in range(3):
        integ[i] += g[i] * dt
    t = robot.getTime()
    T_TURN = (math.pi / 2) / TEST_W
    if t < 3.0:
        u_d, w_d = 0.08, 0.0
    elif t < 3.0 + T_TURN:
        u_d, w_d = 0.0, TEST_W
    else:
        u_d, w_d = 0.0, 0.0
    lm.setVelocity((u_d - w_d * D / 2) / R)
    rm.setVelocity((u_d + w_d * D / 2) / R)
    step += 1
    if step % 10 == 0:
        print(f'gyro_int: x={integ[0]:.3f} y={integ[1]:.3f} z={integ[2]:.3f}')
