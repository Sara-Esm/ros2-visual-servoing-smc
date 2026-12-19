#!/usr/bin/env python3
"""What the extracted 2026-05-31 log can and cannot say about timing.

    python3 tools/analyze_historical_log.py results/historical/final_session_2026-05-31.csv

The log has wall-clock times only, about two samples per second, and no image stamps,
simulation time, odometry or record of who published /cmd_vel.
"""

import csv
import math
import statistics as st
import sys

TAN = math.tan(1.085595 / 2)
LIMIT = 0.6     # command limit of the original controller [rad/s]

with open(sys.argv[1]) as f:
    rows = [{k: r[k] if k in ('record', 'state') else float(r[k] or 'nan') for k in r}
            for r in csv.DictReader(f) if r['record'] == 'sample']
t = [r['wall_time'] for r in rows]
print(f'{len(rows)} samples, median spacing {st.median(b - a for a, b in zip(t, t[1:])):.2f} s')

# Runs of samples that all show the same saturated command. The command between samples is not
# logged, so this is an indication, not a measurement.
runs, run = [], []
for r in rows + [None]:
    same = (r and r['area'] > 0 and abs(r['cmd_angular']) == LIMIT
            and (not run or r['cmd_angular'] == run[-1]['cmd_angular']))
    if same:
        run.append(r)
        continue
    if len(run) >= 4:
        runs.append(run)
    run = [r] if r and r['area'] > 0 and abs(r['cmd_angular']) == LIMIT else []
for run in runs:
    seconds = run[-1]['wall_time'] - run[0]['wall_time']
    turned = math.atan(run[-1]['error'] * TAN) - math.atan(run[0]['error'] * TAN)
    print(f"from {run[0]['wall_time']:5.1f} s: {len(run)} samples at {run[0]['cmd_angular']:+.1f} rad/s for "
          f"{seconds:.1f} s; target bearing changed at {turned / seconds:+.3f} rad/s, "
          f"{turned / seconds / run[0]['cmd_angular']:.0%} of the command")
