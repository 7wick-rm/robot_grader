from controller import Robot
r = Robot()
ts = int(r.getBasicTimeStep())
ps = [r.getDevice(f'ps{i}') for i in range(8)]
for s in ps:
    s.enable(ts)
l = r.getDevice('left wheel motor')
rt = r.getDevice('right wheel motor')
l.setPosition(float('inf')); rt.setPosition(float('inf'))
v = 0.03 / 0.0205          # wheel speed for 0.03 m/s
l.setVelocity(v); rt.setVelocity(v)
n = 0
while r.step(ts) != -1:
    n += 1
    p = [s.getValue() for s in ps]
    if n % 3 == 0:
        print(f'cal t={r.getTime():.3f} ps0={p[0]:.0f} ps7={p[7]:.0f} ps5={p[5]:.0f}')
    if max(p[0], p[7]) > 2500:
        l.setVelocity(0); rt.setVelocity(0)
