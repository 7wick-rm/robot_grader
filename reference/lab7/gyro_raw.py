from controller import Robot
R, D = 0.0205, 0.0520
robot = Robot()
ts = int(robot.getBasicTimeStep())
gyro = robot.getDevice('gyro')
gyro.enable(ts)
lm = robot.getDevice('left wheel motor')
rm = robot.getDevice('right wheel motor')
for m in (lm, rm):
    m.setPosition(float('inf'))
    m.setVelocity(0.0)
step = 0
while robot.step(ts) != -1:
    t = robot.getTime()
    if t < 1.0:
        w = 0.0
    elif t < 3.0:
        w = 1.0
    elif t < 5.0:
        w = -1.0
    else:
        w = 0.0
    lm.setVelocity(-w * D / 2 / R)
    rm.setVelocity(w * D / 2 / R)
    step += 1
    if step % 8 == 0:
        g = gyro.getValues()
        print(f'raw t={t:.2f} w_cmd={w:+.1f} gx={g[0]:.1f} gy={g[1]:.1f} gz={g[2]:.1f}')
