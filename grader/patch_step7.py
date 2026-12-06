import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("    if state in ('scan', 'approach_tunnel', 'dock_turn2', 'dock_in'):\n        red_n, red_cx = red_stats()",
    "    if state in ('scan', 'approach_tunnel', 'curve_+90', 'dock_turn2', 'dock_in'):\n        red_n, red_cx = red_stats()")
sub("        cam_states = ('scan', 'approach_tunnel', 'dock_turn2', 'dock_in')\n",
    "        cam_states = ('scan', 'approach_tunnel', 'curve_+90', 'dock_turn2', 'dock_in')\n")
sub("bright_n, dark_n = 0, 0\n", "bright_n, dark_n = 0, 0\ncurve_phi0, curve_steady, curve_rim = 0.0, False, 0.0\ncurve_fwd, curve_lat = 0.0, 0.0\n")
sub("    if state in DOCK_STATES or state == 'unjam':\n        dock_dist += abs(u) * dt",
    "    if state == 'curve_+90':                # where we are relative to the line we were hugging along (odometry, short range)\n        curve_fwd += u * dt * math.cos(phi - curve_phi0)\n        curve_lat += u * dt * math.sin(phi - curve_phi0)    # + = toward the wall\n    if state in DOCK_STATES or state == 'unjam':\n        dock_dist += abs(u) * dt")
i = src.index("            hug = phi_hist[:HUG_STEPS]\n")
endmark = "                new_state = 'curve_+90'\n"
j = src.index(endmark, i) + len(endmark)
src = src[:i] + """            hug = phi_hist[:HUG_STEPS]              # heading while we were still hugging the wall
            curve_steady = len(phi_hist) >= LOST_STEPS + HUG_STEPS and max(hug) - min(hug) < HUG_STEADY_TOL
            curve_phi0 = sum(hug) / len(hug)
            curve_rim = lost_dist                   # how far past the wall's end we already are
            curve_fwd, curve_lat = 0.0, 0.0
            new_state = 'curve_+90'
""" + src[j:]
sub("    elif state == 'curve_+90':\n        if front_blocked:\n            new_state = 'turn_-90'\n",
    """    elif state == 'curve_+90':
        if curve_steady and state_steps > ADVANCE_STEPS + 3 and red_n >= CONTACT_RED_PX:
            new_state = 'dock_turn1'                        # the tunnel shell is right beside us: dock from its rim
            dock_phi0 = curve_phi0                          # = the tunnel axis direction
            dock_v = TUNNEL_HALF_WIDTH + BODY_R + gap_good / 100.0 - curve_lat   # what is left to the axis
            dock_rim = curve_rim + curve_fwd                # how far past the rim we are, along the axis
        elif front_blocked:
            new_state = 'turn_-90'
""")
sub("        if new_state == 'dock_adv':\n            print(f'dock plan: sideways {dock_v:.3f} m, then {dock_rim + DOCK_ADV + TUNNEL_LENGTH / 2.0:.3f} m into the tunnel')\n",
    "        if new_state in ('dock_adv', 'dock_turn1') and state not in DOCK_STATES:\n            print(f'dock plan: sideways {dock_v:.3f} m, then {dock_rim + (DOCK_ADV if new_state == \"dock_adv\" else 0.0) + TUNNEL_LENGTH / 2.0:.3f} m into the tunnel')\n")
open(sys.argv[2], 'w').write(src)
print('written', sys.argv[2])
