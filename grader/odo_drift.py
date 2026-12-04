import json, re, math, sys
run = sys.argv[1]
res = json.load(open(f'{run}/results.json'))['poses']
log = open(f'{run}/webots_output.txt').read()
odo = [tuple(map(float, m.groups())) for m in
       re.finditer(r'pose: x=(\S+) y=(\S+) phi=(\S+)', log)]
def truth(t):
    return min(res, key=lambda p: abs(p[0] - t))
rows = []
for k, (ox, oy, oph) in enumerate(odo, 1):
    t = k * 10 * 0.032            # assumes 32 ms time step
    tr = truth(t)
    rows.append((t, math.hypot(ox - tr[1], oy - tr[2]), ox, oy, tr[1], tr[2]))
for t, err, ox, oy, tx, ty in rows[::max(1, len(rows) // 12)]:
    print(f't={t:6.1f}s  odo=({ox:5.2f},{oy:5.2f})  true=({tx:5.2f},{ty:5.2f})  err={err*100:5.1f} cm')
first = next((r for r in rows if r[4] > 0.9), None)
print('first time true x > 0.9:', first)
print('final:', rows[-1])
