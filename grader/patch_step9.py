import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("def red_split():", '''def light_stats():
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


def red_split():''')
sub("DOCK_STATES = (", "K_LIGHT = 1.5               # steering gain on the far opening\nLIGHT_MIN_PX = 12           # pixels needed to trust it\nDOCK_STATES = (")
sub("yaw = 0.0 ", "light_n, light_cx = 0, None\nyaw = 0.0 ")
sub("    bright_n, dark_n = red_split() if state in ('dock_turn2', 'dock_in') else (0, 0)\n",
    "    bright_n, dark_n = red_split() if state in ('dock_turn2', 'dock_in') else (0, 0)\n    light_n, light_cx = light_stats() if state == 'dock_in' else (0, None)\n")
sub("        w_d = clamp(K_DOCK_HOLD * (hold - yaw), -0.8, 0.8)  # hold the leg's heading (relative to the shell)\n",
    """        w_d = clamp(K_DOCK_HOLD * (hold - yaw), -0.8, 0.8)  # hold the leg's heading (relative to the shell)
        if state == 'dock_in' and light_n >= LIGHT_MIN_PX:  # ...but while driving in, aim at the light at the end of the tunnel
            w_d = clamp(-K_LIGHT * (light_cx - (CAM_W - 1) / 2.0) / ((CAM_W - 1) / 2.0), -0.6, 0.6)
""")
open(sys.argv[2], 'w').write(src)
print('written', sys.argv[2])
