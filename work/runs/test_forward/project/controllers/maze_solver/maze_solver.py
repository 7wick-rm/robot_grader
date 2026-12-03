from controller import Robot
r = Robot()
ts = int(r.getBasicTimeStep())
l = r.getDevice('left wheel motor')
rt = r.getDevice('right wheel motor')
l.setPosition(float('inf')); rt.setPosition(float('inf'))
l.setVelocity(3.0); rt.setVelocity(3.0)
while r.step(ts) != -1:
    pass
