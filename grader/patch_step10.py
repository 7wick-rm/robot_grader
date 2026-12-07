import sys
src = open(sys.argv[1]).read()

def sub(old, new):
    global src
    assert src.count(old) == 1, 'anchor not found (%d): %s' % (src.count(old), old[:60])
    src = src.replace(old, new)

sub("            hug = phi_hist[:HUG_STEPS]              # heading while we were still hugging the wall\n"
    "            curve_steady = len(phi_hist) >= LOST_STEPS + HUG_STEPS and max(hug) - min(hug) < HUG_STEADY_TOL\n"
    "            curve_phi0 = sum(hug) / len(hug)\n",
    "            hug = phi_hist[max(0, HUG_STEPS - 10):HUG_STEPS]   # heading just before the wall ended\n"
    "            curve_phi0 = sum(hug) / len(hug)\n")
sub("        if curve_steady and state_steps > ADVANCE_STEPS + 3 and red_n >= CONTACT_RED_PX:",
    "        if state_steps > ADVANCE_STEPS + 3 and red_n >= CONTACT_RED_PX:")
open(sys.argv[2], 'w').write(src)
print('written', sys.argv[2])
