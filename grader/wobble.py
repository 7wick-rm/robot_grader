"""How wobbly is wall following? Usage: python grader/wobble.py <run folder>"""
import collections, math, re, sys
log = open(sys.argv[1] + '/webots_output.txt').read()
rows = []
pat = r'state: (\S+) (?:t=(\S+) )?pose: x=\S+ y=\S+ phi=(\S+)'
for k, m in enumerate(re.finditer(pat, log), 1):
    t = float(m.group(2)) if m.group(2) else k * 0.32
    rows.append((m.group(1), t, float(m.group(3))))
rates, time_in = [], collections.Counter()
for (s0, t0, p0), (s1, t1, p1) in zip(rows, rows[1:]):
    time_in[s0] += t1 - t0
    if s0 == s1 == 'follow_wall':
        d = math.atan2(math.sin(p1 - p0), math.cos(p1 - p0))
        rates.append(abs(d) / (t1 - t0))
total = sum(time_in.values())
print('mean |yaw rate| while following walls: %.3f rad/s' % (sum(rates) / max(1, len(rates))))
print('time in states:', {k: f'{100 * v / total:.0f}%' for k, v in time_in.items()})
print('state changes:', len(re.findall('state change', log)))
