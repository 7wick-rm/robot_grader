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
        red, ratios = [], []
        for j in range(H):
            for i in range(W):
                r = cam.imageGetRed(img, W, i, j)
                g = cam.imageGetGreen(img, W, i, j)
                b = cam.imageGetBlue(img, W, i, j)
                if r > 50 and g < 0.45 * r and b < 0.45 * r:
                    red.append((i, j, r, g, b))
                elif r > 50:
                    ratios.append(max(g, b) / r)
        if red:
            k = len(red)
            print(f'cam red_px={k} cx={sum(p[0] for p in red)/k:.1f} cy={sum(p[1] for p in red)/k:.1f} '
                  f'meanRGB=({sum(p[2] for p in red)/k:.0f},{sum(p[3] for p in red)/k:.0f},{sum(p[4] for p in red)/k:.0f})')
        else:
            print('cam red_px=0')
        print(f'cam nonred: closest-to-red ratio max(g,b)/r = {min(ratios) if ratios else -1:.2f}')
