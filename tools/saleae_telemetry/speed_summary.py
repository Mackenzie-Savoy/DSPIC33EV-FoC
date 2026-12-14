"""Speed-loop capture: speed from hall edges vs the reference, per 50 ms window.

python -I speed_summary.py capture.csv [window_s]
"""
import csv
import sys

POLE_PAIRS = 15
win = float(sys.argv[2]) if len(sys.argv) > 2 else 0.05

rows = []
with open(sys.argv[1], newline='') as f:
    for d in csv.DictReader(f):
        if d.get('type') != 'sample' or not d.get('spd_ref'):
            continue
        h = lambda k: (lambda v: v - (1 << 64) if v >= 1 << 63 else v)(int(d[k], 16)) if d[k].startswith('0x') else int(d[k])
        rows.append((float(d['start_time']), h('spd_ref'), float(d['iq_A']), float(d['id_A']), h('vq'), h('hall'),
                     h('fault')))
if not rows:
    sys.exit('no speed-loop frames (flag bit 5) in this capture')

# hall edge times -> speed per edge (an edge is 1/6 electrical turn)
edges = [rows[i][0] for i in range(1, len(rows)) if rows[i][5] != rows[i - 1][5]]
print(f"{len(rows)} frames over {rows[-1][0] - rows[0][0]:.2f} s, {len(edges)} hall edges, "
      f"{'FAULT' if any(r[6] for r in rows) else 'no fault'}")
print("   t(s)   ref   rpm    iq(A)  id(A)   vq")
t, i, e = rows[0][0], 0, 0
while t < rows[-1][0]:
    sel = []
    while i < len(rows) and rows[i][0] < t + win:
        sel.append(rows[i])
        i += 1
    ne = 0
    while e < len(edges) and edges[e] < t + win:
        ne += 1
        e += 1
    if sel:
        rpm = ne / 6 / win / POLE_PAIRS * 60
        n = len(sel)
        print(f"{t - rows[0][0]:7.2f} {sel[-1][1]:5d} {rpm:5.0f} {sum(r[2] for r in sel) / n:+7.2f} "
              f"{sum(r[3] for r in sel) / n:+6.2f} {sum(r[4] for r in sel) / n:5.0f}")
    t += win
