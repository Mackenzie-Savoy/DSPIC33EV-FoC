"""Summarise a Logic 2 CSV export of the Apple FOC Telemetry analyzer.

usage: python telemetry_summary.py export.csv
"""
import csv
import statistics as st
import sys


def num(s):
    if s in ('', None):
        return None
    if s.startswith('0x'):
        v = int(s, 16)  # Logic 2 exports signed values as 64-bit two's complement
        return v - (1 << 64) if v >= 1 << 63 else v
    return float(s)


rows = []
bad = 0
with open(sys.argv[1], newline='') as f:
    for d in csv.DictReader(f):
        if d.get('type') == 'bad_checksum':
            bad += 1
        elif d.get('type') == 'sample':
            rows.append({k: num(d.get(k, '')) for k in ('dropped', 'tick', 'hall', 'locked', 'cal', 'fault', 'foc',
                                                         'ia_A', 'ic_A', 'id_A', 'iq_A', 'theta_q_deg', 'amp',
                                                         'vd', 'vq', 'spd_ref')}
                        | {'t': float(d['start_time'])})
if not rows:
    sys.exit('no sample frames in the export')
span = rows[-1]['t'] - rows[0]['t']
print(f"{len(rows)} frames over {span:.3f} s ({len(rows) / span:.0f}/s), "
      f"{int(sum(r['dropped'] for r in rows[1:]))} dropped, {bad} bad checksums")
if any(r['fault'] for r in rows):
    first = next(r for r in rows if r['fault'])
    print(f"OVERCURRENT FAULT latched at {first['t']:.4f} s")
run = [r for r in rows if r['cal'] and r['locked'] and not r['fault']]
print(f"{len(run)} frames calibrated, locked forward, no fault")
if not run:
    sys.exit()

# Speed from hall transitions
edges = sum(1 for a, b in zip(run, run[1:]) if a['hall'] != b['hall'])
f_el = edges / 6 / (run[-1]['t'] - run[0]['t'])
print(f"electrical {f_el:.1f} Hz, {f_el / 15 * 60:.0f} rpm")
if run[0]['foc']:
    for k in ('vd', 'vq'):
        v = [r[k] for r in run if r[k] is not None]
        if not v:
            continue
        print(f"{k}: mean {st.mean(v):+7.1f} counts ({st.mean(v) / 6000 * 20:+.3f} V at 20 V)  min {min(v):+.0f}  max {max(v):+.0f}")
else:
    print(f"amp {int(min(r['amp'] for r in run))}-{int(max(r['amp'] for r in run))}")

for k in ('id_A', 'iq_A'):
    v = [r[k] for r in run]
    print(f"{k[:2]}: mean {st.mean(v):+7.2f} A  sd {st.pstdev(v):5.2f} A  min {min(v):+7.2f}  max {max(v):+7.2f}")
ia = [r['ia_A'] for r in run]
print(f"ia: rms {st.mean(x * x for x in ia) ** 0.5:.2f} A, mean {st.mean(ia):+.2f} A")

# id/iq by position in the hall sector: shows the step the extrapolated angle takes at each edge
print("by q-axis angle (30 deg bins):")
for b in range(12):
    sel = [r for r in run if int(r['theta_q_deg'] // 30) == b]
    if sel:
        print(f"  {b * 30:3d}-{b * 30 + 30:3d}: id {st.mean(r['id_A'] for r in sel):+6.2f}  iq {st.mean(r['iq_A'] for r in sel):+6.2f}  (n={len(sel)})")
