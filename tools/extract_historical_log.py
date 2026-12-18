#!/usr/bin/env python3
"""Convert a ROS log of the original controller into CSV and print its key figures.

Input: the rclcpp/rclpy log file of smc_motion_controller_node, e.g.
~/.ros/log/python3_5759_1780271344440.log (2026-05-31 16:49, the last session).
The node logged a sample at most every 0.5 s, plus every state transition.
"""

import csv
import math
import re
import sys

SAMPLE = re.compile(r'\[INFO\] \[([\d.]+)\] \[smc_motion_controller_node\]: '
                    r'\[(\w+) *\] err=([-+\d.]+) area=([\d.]+) w=([-+\d.]+) v=([-\d.]+)')
TRANSITION = re.compile(r'\[INFO\] \[([\d.]+)\] \[smc_motion_controller_node\]: State: (\w+) -> (\w+)')

source, out = sys.argv[1:3]
rows, transitions = [], []
with open(source, errors='ignore') as f:
    for line in f:
        if m := SAMPLE.match(line):
            rows.append([float(m[1]), 'sample', m[2], *m.groups()[2:]])
        elif m := TRANSITION.match(line):
            transitions.append((m[2], m[3]))
            rows.append([float(m[1]), 'transition', m[3], '', '', '', ''])
t0 = rows[0][0]
with open(out, 'x', newline='') as f:
    w = csv.writer(f)
    w.writerow(['wall_time', 'record', 'state', 'error', 'area', 'cmd_angular', 'cmd_linear'])
    w.writerows([f'{r[0] - t0:.3f}', *r[1:]] for r in rows)
e = [float(r[3]) for r in rows if r[1] == 'sample' and float(r[4]) > 0]
print(f'{rows[-1][0] - t0:.0f} s, {len(e)} samples with a target')
print('ALIGNING -> APPROACHING:', transitions.count(('ALIGNING', 'APPROACHING')))
print('reached HOLDING:', any(b == 'HOLDING' for _, b in transitions))
print(f'RMS normalized error: {math.sqrt(sum(x * x for x in e) / len(e)):.2f}')
