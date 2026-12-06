import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("UNJAM_TURN = 2.0            # rad\n",
    "UNJAM_TURN = 2.0            # rad\nUNJAM_MAX_STEPS = 300       # whatever happens, unjam ends after this many steps (~10 s)\n"
    "BLOCKED_STEPS = 45          # commanded motion but nothing moves for this long (~1.4 s) = wedged\n")
sub("backoff_log = []\nunjam_side = -1\n", "backoff_log = []\nunjam_side = -1\nblocked_steps = 0\nprev_u_d = 0.0\n")
sub("    # ---- think: state transitions ----\n",
    """    if (abs(u) < 0.003 and abs(w_gyro) < 0.03 and (abs(prev_u_d) > 0.02 or abs(prev_w_d) > 0.3)
            and state not in ('docked', 'unjam')):
        blocked_steps += 1
    else:
        blocked_steps = 0

    # ---- think: state transitions ----
""")
sub("    if new_state == 'back_off' and state != 'back_off':\n        now = robot.getTime()",
    """    if blocked_steps >= BLOCKED_STEPS and state not in ('docked', 'unjam'):
        new_state, blocked_steps = 'unjam', 0               # nothing moves although we drive: get out
        unjam_side = -unjam_side
    elif new_state == 'back_off' and state != 'back_off':
        now = robot.getTime()""")
sub("        if dock_dist < UNJAM_BACK and rear < 300:\n            pass                                            # still reversing\n        elif abs(dock_ang) >= UNJAM_TURN:\n            new_state = 'follow_wall'\n",
    "        if abs(dock_ang) >= UNJAM_TURN or state_steps >= UNJAM_MAX_STEPS:\n            new_state = 'follow_wall'\n")
sub("""    elif state == 'unjam':
        if dock_dist < UNJAM_BACK and max(p[3], p[4]) < 300:
            u_d, w_d = U_BACK, 0.0
        else:
            u_d, w_d = 0.0, unjam_side * 1.0
""", """    elif state == 'unjam':
        k = state_steps
        if k <= 60 and dock_dist < UNJAM_BACK and max(p[3], p[4]) < 300:
            u_d, w_d = U_BACK, 0.0                          # 1) reverse (at most 2 s)
        elif k <= 150:
            u_d, w_d = 0.0, unjam_side * 1.0                # 2) turn away
        elif k <= 210:
            u_d, w_d = (0.04 if front < FRONT_TH else 0.0), 0.0   # 3) nudge forward
        else:
            u_d, w_d = 0.0, -unjam_side * 1.0               # 4) turn the other way
""")
sub("    prev_w_d = w_d\n", "    prev_w_d = w_d\n    prev_u_d = u_d\n")
open(sys.argv[2], 'w').write(src)
print('written', sys.argv[2])
