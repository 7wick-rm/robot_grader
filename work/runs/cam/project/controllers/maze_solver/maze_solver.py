import numpy as np
from controller import Robot
robot = Robot()
ts = int(robot.getBasicTimeStep())
cam = robot.getDevice('camera')
cam.enable(ts)
W, H = cam.getWidth(), cam.getHeight()
n = 0
while robot.step(ts) != -1:
    n += 1
    if n == 10:
        img = cam.getImage()
        cnt = sx = 0
        for j in range(H):
            for i in range(W):
                r = cam.imageGetRed(img, W, i, j)
                if r > 50:
                    g = cam.imageGetGreen(img, W, i, j)
                    b = cam.imageGetBlue(img, W, i, j)
                    if g < 0.45 * r and b < 0.45 * r:
                        cnt += 1
                        sx += i
        a = np.frombuffer(img, dtype=np.uint8).reshape(H, W, 4).astype(np.int16)
        bb, gg, rr = a[:, :, 0], a[:, :, 1], a[:, :, 2]
        m = (rr > 50) & (gg < 0.45 * rr) & (bb < 0.45 * rr)
        cx_loop = (sx / cnt) if cnt else -1
        cx_np = float(np.nonzero(m)[1].mean()) if m.any() else -1
        print(f'cam loop={cnt} cx={cx_loop:.2f} | numpy={int(m.sum())} cx={cx_np:.2f}')
