import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("blocked_steps = 0\nprev_u_d = 0.0\n", "blocked_steps = 0\nprev_u_d = 0.0\nyaw = 0.0                   # heading from the gyro, NOT wrapped (phi wraps at +-pi; docking needs a continuous angle)\n")
sub("    phi_hist.append(phi)\n", "    yaw += w_gyro * dt\n    phi_hist.append(yaw)\n")
sub("elif state == 'dock_turn1' and phi >= dock_phi0 + math.pi / 2 - 0.03:", "elif state == 'dock_turn1' and yaw >= dock_phi0 + math.pi / 2 - 0.03:")
sub("elif state == 'dock_turn2' and phi >= dock_phi0 + math.pi - 0.03:", "elif state == 'dock_turn2' and yaw >= dock_phi0 + math.pi - 0.03:")
sub("w_d = clamp(K_DOCK_HOLD * (hold - phi), -0.8, 0.8)", "w_d = clamp(K_DOCK_HOLD * (hold - yaw), -0.8, 0.8)")
sub("clamp(K_DOCK_TURN * (goal - phi), 0.3, W_DOCK_TURN)", "clamp(K_DOCK_TURN * (goal - yaw), 0.3, W_DOCK_TURN)")
sub("curve_fwd += u * dt * math.cos(phi - curve_phi0)", "curve_fwd += u * dt * math.cos(yaw - curve_phi0)")
sub("curve_lat += u * dt * math.sin(phi - curve_phi0)", "curve_lat += u * dt * math.sin(yaw - curve_phi0)")
open(sys.argv[2], 'w').write(src)
print('written', sys.argv[2])
