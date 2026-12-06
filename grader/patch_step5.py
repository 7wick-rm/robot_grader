import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("APPROACH_LOST_STEPS = 30",
    '''APPROACH_LOST_STEPS = 30

# ---- tunnel docking (tunnel frame: axis = y 0, rim of the shell at |y| 0.20, hugging path at |y| ~0.26) ----
CONTACT_RED_PX = 500        # red pixels that mean "the shell is right in front of the camera"
APPROACH_FRONT_TH = 95      # front reading (baseline ~67) that counts as touching in the approach
STAG_STEPS = 25             # steps with an unchanged red count while driving = pressed against it
STAG_FRONT_TH = 85          # ...but only if the front sensors also feel something (a free mouth looks the same)
FLAG_STEPS = 2800           # ~90 s: after seeing the tunnel, the next wall end is probably its rim
DOCK_ADV = 0.05             # m: drive on past the point where the shell was lost
DOCK_V = 0.26               # m: sideways leg, from the hugging line to the tunnel axis
DOCK_IN = 0.35              # m: from the staging point (about 9 cm before the mouth) to the tunnel centre
U_DOCK = 0.05
U_DOCK_IN = 0.06
W_DOCK_TURN = 1.2
K_DOCK_TURN = 3.0
K_DOCK_HOLD = 3.0
DOCK_FRONT_TH = 250
DOCK_RED_MIN = 300          # red pixels needed to confirm we face the tunnel mouth
DOCK_TIMEOUT_STEPS = 400
UNJAM_COUNT = 3             # back_offs within UNJAM_WINDOW_S seconds -> long recovery
UNJAM_WINDOW_S = 25.0
UNJAM_BACK = 0.12           # m
UNJAM_TURN = 2.0            # rad
SNAP_STEPS = 40            # steps of straight wall following before the heading is snapped to the wall direction
DOCK_AXIS_TOL = 0.5         # rad: the shell must have been followed roughly along the tunnel axis (x) to dock
DOCK_STATES = ('dock_adv', 'dock_turn1', 'dock_side', 'dock_turn2', 'dock_in')''')

sub("red_n, red_cx = 0, None\n\nwhile robot.step(timestep) != -1:",
    '''red_n, red_cx = 0, None
tunnel_flag = 0
stag_steps, red_ref = 0, 0
dock_dist, dock_ang = 0.0, 0.0
dock_phi0 = 0.0
phi_hist = []
straight_steps = 0
backoff_log = []
unjam_side = -1

while robot.step(timestep) != -1:''')

sub("    if state in ('scan', 'approach_tunnel'):\n        red_n, red_cx = red_stats()",
    "    if state in ('scan', 'approach_tunnel', 'dock_turn2', 'dock_in'):\n        red_n, red_cx = red_stats()")
sub("    lost_red_steps = lost_red_steps + 1 if (state == 'approach_tunnel' and red_n < RED_MIN_PX) else 0\n",
    '''    lost_red_steps = lost_red_steps + 1 if (state == 'approach_tunnel' and red_n < RED_MIN_PX) else 0
    # the maze walls are axis-aligned: while following a wall in a straight line, pull the gyro heading to the nearest multiple of 90 deg
    if state == 'follow_wall' and abs(w_gyro) < 0.05 and abs(gap_rate) < 0.6:
        straight_steps += 1
    else:
        straight_steps = 0
    if straight_steps >= SNAP_STEPS:
        snap_err = phi - round(phi / (math.pi / 2)) * (math.pi / 2)
        if abs(snap_err) < 0.5:
            phi -= 0.08 * snap_err
            phi_hist = [v - 0.08 * snap_err for v in phi_hist]
    phi_hist.append(phi)
    if len(phi_hist) > LOST_STEPS + 5:
        phi_hist.pop(0)                    # heading a little before the wall was lost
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
        elif state == 'dock_turn1' and phi >= dock_phi0 + math.pi / 2 - 0.03:
            new_state = 'dock_side'
        elif state == 'dock_side' and dock_dist >= DOCK_V:
            new_state = 'dock_turn2'
        elif state == 'dock_turn2' and phi >= dock_phi0 + math.pi - 0.03:
            new_state = 'dock_in' if red_n >= DOCK_RED_MIN else 'follow_wall'   # not the tunnel: give up
        elif state == 'dock_in' and dock_dist >= DOCK_IN:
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
            hug_phi = phi_hist[0]                   # heading while we were still hugging the wall
            hug_k = round(hug_phi / math.pi)
            if tunnel_flag > 0 and abs(hug_phi - hug_k * math.pi) < DOCK_AXIS_TOL:
                new_state = 'dock_adv'              # we ran along the tunnel's axis: this is its rim
                dock_phi0 = hug_k * math.pi         # heading along the axis (0 = east, pi = west)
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
