import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("APPROACH_LOST_STEPS = 30",
    '''APPROACH_LOST_STEPS = 30

# ---- tunnel docking ----
CONTACT_RED_PX = 500        # red pixels that mean "the shell is right in front of the camera"
APPROACH_FRONT_TH = 95      # front reading (baseline ~67) that counts as touching in the approach
STAG_STEPS = 25             # steps with an unchanged red count while driving = pressed against it
STAG_FRONT_TH = 85          # ...but only if the front sensors also feel something (a free mouth looks the same)
FLAG_STEPS = 2800           # ~90 s: after seeing the tunnel, the next wall end is probably its rim
DOCK_ADV = 0.05             # m: drive on past the point where the shell was lost
TUNNEL_HALF_WIDTH = 0.20    # m: tunnel size from the lab world (0.4 m wide, 0.5 m long)
TUNNEL_LENGTH = 0.50        # m
BODY_R = 0.037              # m: e-puck radius
U_DOCK = 0.05
U_DOCK_IN = 0.06
W_DOCK_TURN = 1.2
K_DOCK_TURN = 3.0
K_DOCK_HOLD = 3.0
DOCK_FRONT_TH = 250
DOCK_DARK_MIN = 300         # dark-red pixels (tunnel interior) needed to confirm we face the mouth
DOCK_BRIGHT_MAX = 200       # bright-red pixels (outside of the shell) allowed: more means we face the shell
HUG_STEPS = 25              # steps of steady wall following needed before the rim
HUG_STEADY_TOL = 0.2        # rad: allowed heading spread during that time
BRIGHT_R = 150
DARK_R = 130
DOCK_TIMEOUT_STEPS = 400
UNJAM_COUNT = 3             # back_offs within UNJAM_WINDOW_S seconds -> long recovery
UNJAM_WINDOW_S = 25.0
UNJAM_BACK = 0.12           # m
UNJAM_TURN = 2.0            # rad
DOCK_STATES = ('dock_adv', 'dock_turn1', 'dock_side', 'dock_turn2', 'dock_in')''')

sub("def red_stats():", '''def red_split():
    """(bright red pixels = outside of the shell, dark red pixels = tunnel interior)"""
    img = camera.getImage()
    if img is None:
        return 0, 0
    a = np.frombuffer(img, dtype=np.uint8).reshape(CAM_H, CAM_W, 4).astype(np.int16)
    b, g, r = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    red = (r > 50) & (g < RED_RATIO * r) & (b < RED_RATIO * r)
    return int((red & (r > BRIGHT_R)).sum()), int((red & (r <= DARK_R)).sum())


def red_stats():''')

sub("red_n, red_cx = 0, None\n\nwhile robot.step(timestep) != -1:",
    '''red_n, red_cx = 0, None
tunnel_flag = 0
stag_steps, red_ref = 0, 0
dock_dist, dock_ang = 0.0, 0.0
dock_phi0 = 0.0
phi_hist = []
lost_dist, gap_good = 0.0, 2.0
dock_v, dock_rim = 0.0, 0.0
bright_n, dark_n = 0, 0
backoff_log = []
unjam_side = -1

while robot.step(timestep) != -1:''')

sub("    if state in ('scan', 'approach_tunnel'):\n        red_n, red_cx = red_stats()",
    "    if state in ('scan', 'approach_tunnel', 'dock_turn2', 'dock_in'):\n        red_n, red_cx = red_stats()")
sub("    lost_red_steps = lost_red_steps + 1 if (state == 'approach_tunnel' and red_n < RED_MIN_PX) else 0\n",
    '''    lost_red_steps = lost_red_steps + 1 if (state == 'approach_tunnel' and red_n < RED_MIN_PX) else 0
    # distance driven since the wall on the left started to disappear = how far past the rim's edge we are
    if state == 'follow_wall' and lost_steps > 0:
        lost_dist += abs(u) * dt
    else:
        lost_dist = 0.0
        gap_good = gap_f                    # last gap while the wall was still there
    bright_n, dark_n = red_split() if state in ('dock_turn2', 'dock_in') else (0, 0)
    phi_hist.append(phi)
    if len(phi_hist) > LOST_STEPS + HUG_STEPS:
        phi_hist.pop(0)                    # the oldest HUG_STEPS samples are from before the wall was lost
    if state in DOCK_STATES or state == 'unjam':
        dock_dist += abs(u) * dt            # distance driven in this state (encoders)
        dock_ang += w_gyro * dt             # angle turned in this state (gyro), + = left
    if (state == 'approach_tunnel' and red_n >= CONTACT_RED_PX and front > STAG_FRONT_TH
            and abs(red_n - red_ref) <= max(4, 0.01 * red_n)):
        stag_steps += 1                     # the view is not changing although we are driving
    else:
        stag_steps = 0
        red_ref = red_n
    if state == 'approach_tunnel' and red_n >= RED_MIN_PX:
        tunnel_flag = FLAG_STEPS
    elif tunnel_flag > 0:
        tunnel_flag -= 1
''')

sub("    new_state = state\n    if state == 'back_off':\n        if state_steps >= BACK_STEPS:\n            new_state = 'follow_wall'\n",
    '''    new_state = state
    if state in DOCK_STATES:
        if state_steps >= DOCK_TIMEOUT_STEPS:
            new_state = 'follow_wall'
        elif state in ('dock_adv', 'dock_side', 'dock_in') and front > DOCK_FRONT_TH:
            new_state = 'follow_wall'                       # something is in the way: give up
        elif state == 'dock_adv' and dock_dist >= DOCK_ADV:
            new_state = 'dock_turn1'
            dock_rim += dock_dist
        elif state == 'dock_turn1' and phi >= dock_phi0 + math.pi / 2 - 0.03:
            new_state = 'dock_side'
        elif state == 'dock_side' and dock_dist >= dock_v:
            new_state = 'dock_turn2'
        elif state == 'dock_turn2' and phi >= dock_phi0 + math.pi - 0.03:
            new_state = ('dock_in' if (dark_n >= DOCK_DARK_MIN and bright_n <= DOCK_BRIGHT_MAX)
                         else 'follow_wall')   # not facing the mouth: give up
        elif state == 'dock_in' and dock_dist >= dock_rim + TUNNEL_LENGTH / 2.0:
            new_state = 'docked'
    elif state == 'docked':
        pass
    elif state == 'unjam':
        rear = max(p[3], p[4])
        if dock_dist < UNJAM_BACK and rear < 300:
            pass                                            # still reversing
        elif abs(dock_ang) >= UNJAM_TURN:
            new_state = 'follow_wall'
    elif state == 'back_off':
        if state_steps >= BACK_STEPS:
            new_state = 'follow_wall'
''')
sub("    elif state == 'approach_tunnel':\n        if front_blocked:\n            new_state = 'turn_-90'\n        elif lost_red_steps",
    '''    elif state == 'approach_tunnel':
        if front_blocked or stag_steps >= STAG_STEPS \\
                or (front > APPROACH_FRONT_TH and red_n >= CONTACT_RED_PX):
            new_state = 'turn_-90'                          # touching the shell: hug it to its rim
            if red_n >= CONTACT_RED_PX:
                tunnel_flag = FLAG_STEPS
        elif lost_red_steps''')
sub("        elif lost_steps >= LOST_STEPS:\n            new_state = 'curve_+90'\n",
    """        elif lost_steps >= LOST_STEPS:
            hug = phi_hist[:HUG_STEPS]
            steady = len(phi_hist) >= LOST_STEPS + HUG_STEPS and max(hug) - min(hug) < HUG_STEADY_TOL
            if tunnel_flag > 0 and steady:
                new_state = 'dock_adv'              # the shell ended: this is the tunnel's rim
                dock_phi0 = sum(hug) / len(hug)     # heading while parallel to the shell (= tunnel axis)
                dock_v = TUNNEL_HALF_WIDTH + BODY_R + gap_good / 100.0   # hugging line -> axis, from the measured gap
                dock_rim = lost_dist                # how far we already are past the rim
            else:
                new_state = 'curve_+90'
""")

sub("    if new_state != state:\n        print(f'state change: {state} -> {new_state}')\n",
    '''    if new_state == 'back_off' and state != 'back_off':
        now = robot.getTime()
        backoff_log = [t0 for t0 in backoff_log if now - t0 < UNJAM_WINDOW_S] + [now]
        if len(backoff_log) >= UNJAM_COUNT:
            new_state, backoff_log = 'unjam', []
            unjam_side = -unjam_side
    if new_state != state:
        print(f'state change: {state} -> {new_state}')
        if new_state == 'dock_adv':
            print(f'dock plan: sideways {dock_v:.3f} m, then {dock_rim + DOCK_ADV + TUNNEL_LENGTH / 2.0:.3f} m into the tunnel')
        if new_state == 'turn_-90' and state != 'approach_tunnel':
            tunnel_flag = 0                                 # a wall corner: we are not hugging the tunnel
        if new_state in ('follow_wall', 'docked'):
            tunnel_flag = 0 if state in DOCK_STATES else tunnel_flag
''')
sub("        cam_states = ('scan', 'approach_tunnel')\n",
    "        cam_states = ('scan', 'approach_tunnel', 'dock_turn2', 'dock_in')\n")
sub("        lost_red_steps = 0\n    state_steps += 1\n",
    "        lost_red_steps = 0\n        dock_dist, dock_ang = 0.0, 0.0\n    state_steps += 1\n")

sub("    else:  # back_off\n        u_d, w_d = U_BACK, 0.0\n",
    '''    elif state in ('dock_adv', 'dock_side', 'dock_in'):
        u_d = U_DOCK_IN if state == 'dock_in' else U_DOCK
        hold = dock_phi0 + {'dock_adv': 0.0, 'dock_side': math.pi / 2, 'dock_in': math.pi}[state]
        w_d = clamp(K_DOCK_HOLD * (hold - phi), -0.8, 0.8)  # hold the leg's heading (relative to the shell)
    elif state in ('dock_turn1', 'dock_turn2'):
        goal = dock_phi0 + (math.pi / 2 if state == 'dock_turn1' else math.pi)
        u_d, w_d = 0.0, clamp(K_DOCK_TURN * (goal - phi), 0.3, W_DOCK_TURN)
    elif state == 'docked':
        u_d, w_d = 0.0, 0.0
    elif state == 'unjam':
        if dock_dist < UNJAM_BACK and max(p[3], p[4]) < 300:
            u_d, w_d = U_BACK, 0.0
        else:
            u_d, w_d = 0.0, unjam_side * 1.0
    else:  # back_off
        u_d, w_d = U_BACK, 0.0
''')
sub("f'left={left:.0f} gap={gap_f:.2f} front={front:.0f} red={red_n}')",
    "f'left={left:.0f} gap={gap_f:.2f} front={front:.0f} red={red_n} flag={int(tunnel_flag > 0)}')")
open(sys.argv[2], 'w').write(src)
print('written', sys.argv[2])
