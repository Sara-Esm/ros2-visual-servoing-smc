#!/usr/bin/env python3
"""Regenerate every table and figure from recorded data:

    python3 tools/analyze_results.py results/2026-12-16 docs/figures

Writes PNG figures and <results>/summary.md; never changes recorded data. Needs trials.jsonl and
samples/*.csv.gz in latency/, alignment/, scenarios/ and detector_recovery/, and
baseline/headless.csv.gz (the original controller, from tools/record_baseline.py).
The tuning/ and exploratory/ recordings are not used.

The recordings of 2026-12-16 were made before two timing definitions were corrected: their
stop_after_sim_wall and realign_time fields in trials.jsonl are superseded. Both are recomputed here.
"""

import csv
import gzip
import json
import math
import os
import statistics as st
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'src', 'turtlebot3_color_follower'))
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from turtlebot3_color_follower import metrics  # noqa: E402

RUN, FIG = sys.argv[1:3]
NAMES = {'p': 'P', 'pd': 'PD', 'smc': 'SMC'}
COLORS = {'p': '#257de0', 'pd': '#f47230', 'smc': '#00b894'}
INK, MUTED, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
TAN = math.tan(1.085595 / 2)
plt.rcParams.update({
    'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.edgecolor': AXIS, 'axes.labelcolor': MUTED,
    'xtick.color': MUTED, 'ytick.color': MUTED, 'text.color': INK, 'axes.grid': True,
    'grid.color': GRID, 'grid.linewidth': 0.6, 'axes.axisbelow': True, 'axes.spines.top': False,
    'axes.spines.right': False, 'axes.titlesize': 10, 'axes.titlelocation': 'left',
    'lines.linewidth': 1.8, 'legend.frameon': False, 'savefig.dpi': 150, 'figure.facecolor': 'white'})


def trials(part):
    with open(os.path.join(RUN, part, 'trials.jsonl')) as f:
        return [json.loads(line) for line in f]


def load(path):
    opener = gzip.open if path.endswith('.gz') else open
    with opener(path, 'rt') as f:
        return list(csv.DictReader(f))


def samples(part, name):
    rows = load(os.path.join(RUN, part, 'samples', name + '.csv.gz'))
    for r in rows:
        for k, v in r.items():
            if k not in ('state', 'controller', 'reason'):
                r[k] = float(v) if v else math.nan
    return rows


def images(rows, states=('ALIGNING', 'APPROACHING')):
    seen, t, e = set(), [], []
    for r in rows:
        if r['state'] in states and r['detected'] and r['source_stamp'] not in seen:
            seen.add(r['source_stamp'])
            t.append(r['source_stamp'])
            e.append(r['error'])
    return t, e


def commanded(row):
    return bool(row['cmd_linear'] or row['cmd_angular'])


def stopping(part, trial, window=2.0):
    """Stopping times recomputed from raw samples, or None if the robot was never approaching.

    Recordings without event_sim_wall: the old field held the time from the event to the last
    nonzero command, so the event is that sample's time minus the field (rounded to 1 ms).
    """
    if not trial['checks'].get('approaching', trial['checks'].get('driving')):
        return None
    rows = samples(part, trial['trial'])
    if 'event_sim_wall' in trial:
        event = trial['event_sim_wall']
    else:
        lost = next((i for i, r in enumerate(rows) if r['state'] == 'LOST'), len(rows))
        last = [r for r in rows[:lost] if commanded(r)][-1]
        old = trial['stop_after_sim_wall']['command_zero']
        event = last['sim_time'] - old[0], last['wall_time'] - old[1]
    return metrics.stop_times([r for r in rows if r['wall_time'] <= event[1] + window], event)


def realign(trial):
    """Time from the request to move the target until the error is back in the band."""
    if 'event_sim' in trial or trial['realign_time'] is None:
        return trial['realign_time']
    return trial['realign_time'] + 0.2      # was counted from 0.2 s after the event


def stopping_distance(trial):
    """Displacement in the first second of HOLDING [m]."""
    rows = samples('scenarios', trial['trial'])
    a = next(r for r in rows if r['state'] == 'HOLDING')
    b = next(r for r in rows if r['sim_time'] >= a['sim_time'] + 1.0)
    return math.hypot(b['true_x'] - a['true_x'], b['true_y'] - a['true_y'])


def save(fig, name):
    fig.savefig(os.path.join(FIG, name), bbox_inches='tight')
    plt.close(fig)


def legend(fig, y=1.0):
    handles = [plt.Line2D([], [], color=COLORS[c], lw=2, label=NAMES[c]) for c in NAMES]
    fig.legend(handles=handles, loc='upper right', ncol=3, bbox_to_anchor=(0.99, y), fontsize=9)


# --- figures -----------------------------------------------------------------

def figure_alignment(data):
    offsets = sorted({d['initial_offset_rad'] for d in data})
    fig, ax = plt.subplots(2, 2, figsize=(10, 5.6), sharex=True, sharey='row')
    for col, offset in enumerate((offsets[0], offsets[-1])):
        for d in data:
            if d['initial_offset_rad'] != offset or d['disturbance']['rad_s']:
                continue
            rows = [r for r in samples('alignment', d['trial']) if r['state'] == 'ALIGNING']
            t, e = images(rows)
            ax[0][col].plot([x - t[0] for x in t], e, color=COLORS[d['controller']])
            ax[1][col].plot([r['sim_time'] - t[0] for r in rows], [r['feedback'] for r in rows],
                            color=COLORS[d['controller']], drawstyle='steps-post')
        ax[0][col].axhspan(-0.05, 0.05, color=GRID, zorder=0)
        ax[0][col].set_title(f'Initial heading offset {offset:+.2f} rad')
        ax[1][col].set_xlabel('time since takeover [s, simulation]')
        ax[1][col].set_xlim(0, 4)
    ax[0][0].set_ylabel('normalized image error')
    ax[1][0].set_ylabel('angular command [rad/s]')
    ax[0][1].text(3.95, 0.065, '±0.05 band', ha='right', color=MUTED, fontsize=8)
    fig.suptitle('Nominal alignment: one Gazebo trial per controller and offset', x=0.01, ha='left', fontsize=11)
    legend(fig)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    save(fig, 'alignment_response.png')


def figure_disturbance(data):
    fig, ax = plt.subplots(2, 1, figsize=(10, 5.6), sharex=True)
    ends = {}
    for d in data:
        if not d['disturbance']['rad_s']:
            continue
        rows = [r for r in samples('alignment', d['trial']) if r['state'] == 'ALIGNING']
        t, e = images(rows)
        x = [a - t[0] for a in t]
        ax[0].plot(x, e, color=COLORS[d['controller']], lw=1.1, alpha=0.8)
        ends.setdefault(d['controller'], []).append(st.mean(b for a, b in zip(x, e) if 13 < a < 14))
        ax[1].plot([r['sim_time'] - t[0] for r in rows], [r['feedback'] for r in rows],
                   color=COLORS[d['controller']], lw=1.1, alpha=0.8, drawstyle='steps-post')
        start, length = d['disturbance']['start'], d['disturbance']['duration']
    for a in ax:
        a.axvspan(start, start + length, color='#f4f4f4', zorder=0)
        a.set_xlim(6, 19)
    ax[0].set_ylim(-0.12, 0.12)
    ax[1].set_ylim(-0.25, 0.25)
    ax[0].text(start + 0.1, 0.103, '+0.15 rad/s added to the command', color=MUTED, fontsize=8)
    ax[0].annotate('P and PD: constant offset', (12.5, st.mean(ends['p'])), (12.0, 0.085),
                   fontsize=8.5, ha='center')
    ax[0].annotate('SMC: offset removed', (12.5, 0), (12.0, -0.035), fontsize=8.5, ha='center')
    ax[0].set_ylabel('normalized image error')
    ax[1].set_ylabel('controller output [rad/s]')
    ax[1].set_xlabel('time since takeover [s, simulation]')
    fig.suptitle('Constant disturbance, one size: all five trials per controller', x=0.01, ha='left', fontsize=11)
    legend(fig)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    save(fig, 'disturbance_response.png')


def figure_comparison(data):
    panels = [('settling_time', 'Nominal settling time [s]', False), ('rms_error', 'Nominal RMS error', False),
              ('dist_final_error', 'Mean |error|, last 1 s of disturbance', True),
              ('effort', 'Nominal command effort [rad²/s]', False)]
    fig, ax = plt.subplots(1, 4, figsize=(11, 3.1))
    for a, (key, title, disturbed) in zip(ax, panels):
        ticks = []
        for i, c in enumerate(NAMES):
            v = [d[key] for d in data if d['controller'] == c and bool(d['disturbance']['rad_s']) == disturbed
                 and d.get(key) is not None]
            spread = [i + (k - (len(v) - 1) / 2) * 0.09 for k in range(len(v))]
            a.scatter(spread, v, s=34, color=COLORS[c], edgecolor='white', linewidth=1, zorder=3)
            m = st.median(v)
            a.plot([i - 0.3, i + 0.3], [m, m], color=INK, lw=1.2, zorder=2)
            digits = {'settling_time': 3, 'dist_final_error': 5}.get(key, 4)
            ticks.append(f'{NAMES[c]}\n{m:.{digits}f}')
        a.set_xticks(range(3), ticks)
        a.set_xlim(-0.5, 2.5)
        a.set_ylim(0, None)
        a.grid(axis='x', visible=False)
        a.set_title(title, fontsize=8.5)
    fig.suptitle('Controller comparison: every trial as a dot, line and number = median (lower is better)',
                 x=0.01, ha='left', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    save(fig, 'controller_comparison.png')


def figure_sequence(name):
    rows = samples('scenarios', name)
    t0 = rows[0]['sim_time']
    t = [r['sim_time'] - t0 for r in rows]
    fig, ax = plt.subplots(4, 1, figsize=(10, 7), sharex=True, gridspec_kw={'height_ratios': (1.2, 2, 2, 2)})
    order = ['MANUAL', 'LOST', 'HOLDING', 'APPROACHING', 'ALIGNING', 'WAITING']
    level = {s: i for i, s in enumerate(s for s in order if any(r['state'] == s for r in rows))}
    ax[0].plot(t, [level[r['state']] for r in rows], color=INK, drawstyle='steps-post', lw=1.6)
    ax[0].set_yticks(list(level.values()), list(level), fontsize=7.5)
    ax[1].plot(t, [r['error'] if r['detected'] else math.nan for r in rows], color=COLORS['p'])
    ax[1].set_ylabel('image error')
    ax[2].plot(t, [r['area'] if r['detected'] else math.nan for r in rows], color=COLORS['p'])
    ax[2].axhline(0.035, color=MUTED, lw=1)
    ax[2].text(t[-1], 0.0358, 'hold threshold', ha='right', color=MUTED, fontsize=8)
    ax[2].set_ylabel('target area / image')
    ax[3].plot(t, [r['cmd_linear'] for r in rows], color='#84b9f3', lw=3.5, label='commanded')
    ax[3].plot(t, [r['true_v'] for r in rows], color=INK, lw=1, label='measured (Gazebo)')
    ax[3].set_ylabel('forward speed [m/s]')
    ax[3].set_xlabel('time [s, simulation]')
    ax[3].legend(loc='lower left', fontsize=8, ncol=2)
    previous = None
    for x, r in zip(t, rows):
        if r['state'] != previous:
            for a in ax[1:]:
                a.axvline(x, color=AXIS, lw=0.8)
            previous = r['state']
    ax[0].set_title('Shared autonomy: drive, takeover, align, approach, hold, override, reverse away, re-arm')
    fig.tight_layout()
    save(fig, 'shared_autonomy_sequence.png')


def figure_baseline():
    old = load(os.path.join(RUN, 'baseline', 'headless.csv.gz'))
    t0 = float(old[0]['sim_time'])
    new_rows = samples('alignment', 'nominal_smc_4')
    t1 = next(r['source_stamp'] for r in new_rows if r['state'] == 'ALIGNING')
    fig, ax = plt.subplots(1, 3, figsize=(11, 3.1))
    for a, x, y, title in (
            (ax[0], [float(r['sim_time']) - t0 for r in old], [float(r['cmd_angular']) for r in old],
             'Original: angular command'),
            (ax[1], [r['sim_time'] - t1 for r in new_rows], [r['cmd_angular'] for r in new_rows],
             'Redesigned SMC: angular command')):
        a.plot(x, y, color=COLORS['p'], lw=1.2, drawstyle='steps-post')
        a.set_xlim(0, 5)
        a.set_ylim(-0.7, 0.7)
        a.set_ylabel('[rad/s]')
        a.set_title(title, fontsize=9)
        a.set_xlabel('time since takeover [s, simulation]')
    ax[2].plot([float(r['sim_time']) - t0 for r in old], [float(r['true_y']) for r in old],
               color=COLORS['p'], lw=1.5)
    ax[2].set_title("Original: position while 'holding'", fontsize=9)
    ax[2].set_ylabel('y [m], target at 5.0')
    ax[2].set_xlabel('time since takeover [s, simulation]')
    fig.suptitle('Illustrative only: the recordings start from different heading offsets',
                 x=0.01, ha='left', fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    save(fig, 'before_after.png')


# --- tables ------------------------------------------------------------------

def med(values, digits=3, none='never'):
    v = [x for x in values if x is not None]
    if not v:
        return none
    text = f'{st.median(v):.{digits}f} [{min(v):.{digits}f}, {max(v):.{digits}f}]'
    return text if len(v) == len(values) else f'{text} ({len(v)}/{len(values)})'


def model_check(data):
    """Change of the camera-measured error per radian of ground-truth rotation, over b(e).

    Uses the image error, not true_error, which is computed from the same geometry.
    """
    ratio = []
    for d in data:
        rows = [r for r in samples('alignment', d['trial']) if r['state'] == 'ALIGNING']
        for a, b in zip(rows, rows[6:]):
            turn = b['true_yaw'] - a['true_yaw']
            if abs(turn) > 0.03:
                e = (a['true_error'] + b['true_error']) / 2
                lever = 0.076 / 2.42
                predicted = (1 + (e * TAN) ** 2 + lever) / TAN
                ratio.append((b['error'] - a['error']) / turn / predicted)
    return st.median(ratio), len(ratio)


def summary(lat, data, scen):
    out = ['# Summary (generated by tools/analyze_results.py)', '',
           'Values are median [min, max]. Time is simulation time unless noted.', '', '## Controller comparison', '']
    for title, disturbed, rows in (
            ('Nominal', False, [('converged', 'Initial alignment achieved'),
                                ('settling_time', 'Settling time, 2 s dwell [s]'),
                                ('rms_error', 'RMS error'), ('overshoot', 'Overshoot (fraction)'),
                                ('effort', 'Command effort [rad²/s]'), ('variation', 'Command variation [rad/s]'),
                                ('sign_changes', 'Command sign changes')]),
            ('Disturbed (+0.15 rad/s, 8-14 s)', True,
             [('converged', 'Initial alignment achieved (before the disturbance)'),
              ('dist_peak_error', 'Peak error, from disturbance start to end of trial'),
              ('dist_rms_error', 'RMS error during disturbance'),
              ('dist_final_error', 'Remaining error: mean abs. error, last second of disturbance'),
              ('rejected', 'Back in band during the disturbance'),
              ('dist_rejection_time', 'Time to return during the disturbance, 1 s dwell [s]'),
              ('dist_recovery_time', 'Time to return after removal, 1 s dwell [s]')])):
        sub = [d for d in data if bool(d['disturbance']['rad_s']) == disturbed]
        out += [f'### {title}', '', '| Metric | P | PD | SMC |', '|---|---|---|---|']
        for key, label in rows:
            cells = []
            for c in NAMES:
                v = [d.get(key) for d in sub if d['controller'] == c]
                if key == 'rejected':
                    v = [d['dist_rejection_time'] is not None for d in sub if d['controller'] == c]
                digits = {'rms_error': 4, 'effort': 4, 'dist_rms_error': 4, 'dist_final_error': 5}.get(key, 3)
                cells.append(f'{sum(map(bool, v))}/{len(v)}' if key in ('converged', 'rejected')
                             else med(v, digits))
            out.append(f'| {label} | ' + ' | '.join(cells) + ' |')
        out.append('')
    out += ['Paired difference SMC - P over matched offsets, median [min, max]:', '']
    for key, disturbed in (('settling_time', False), ('rms_error', False), ('dist_final_error', True),
                           ('dist_peak_error', True)):
        v = {(d['controller'], d['initial_offset_rad']): d.get(key) for d in data
             if bool(d['disturbance']['rad_s']) == disturbed}
        diff = [v['smc', o] - v['p', o] for o in sorted({k[1] for k in v})
                if v['smc', o] is not None and v['p', o] is not None]
        out.append(f'- {key}: {med(diff, 4)}')
    failed = [d for d in data if not d['success']]
    out += ['', f'Trials without initial alignment: {len(failed)} of {len(data)}'
            + ''.join(f"\n- {d['trial']}: {d['failure']}" for d in failed), '']
    ratio, n = model_check(data)
    out += [f'Model check: measured d(error)/d(yaw) is {ratio:.3f} x the model prediction b(e) ({n} intervals).', '']

    out += ['## Feedback latency (0.3 rad/s open-loop steps)', '', '| Quantity | Value [ms] |', '|---|---|']
    for key, label in (('lag_body', 'Command to robot rotation (ground truth)'),
                       ('lag_image_stamp', 'Command to image change, by acquisition stamp'),
                       ('lag_controller_input', 'Command to image change, at the controller'),
                       ('median_observation_age', 'Observation age when used, median'),
                       ('p95_observation_age', 'Observation age when used, 95th percentile'),
                       ('median_processing_wall', 'Image processing (wall clock)')):
        out.append(f'| {label} | {med([1000 * d[key] for d in lat], 1)} |')
    out += ['', f"Images per simulated second: {med([d['images_per_sim_second'] for d in lat], 1)}. "
            f"Real-time factor over all trials: {med([d['real_time_factor'] for d in lat + data + scen], 2)}.", '']

    out += ['## Application scenarios', '', '| Scenario | P | PD | SMC |', '|---|---|---|---|']
    for s in dict.fromkeys(d['experiment'] for d in scen):
        cells = []
        for c in NAMES:
            v = [d['success'] for d in scen if d['experiment'] == s and d['controller'] == c]
            cells.append(f'{sum(v)}/{len(v)}')
        if s == 'teleop_silence':           # manual driving: no controller is involved
            v = [d['success'] for d in scen if d['experiment'] == s]
            cells = [f'{sum(v)}/{len(v)}, controller not involved', '', '']
        out.append(f'| {s} | ' + ' | '.join(cells) + ' |')
    out.append('')
    for d in scen:
        if not d['success']:
            out.append(f"- failed: {d['trial']}: {d['failure']}")
    hold = [d for d in scen if d['experiment'] == 'shared_autonomy' and 'hold_distance' in d]
    out += [f"- Distance to target centre in HOLDING: {med([d['hold_distance'] for d in hold])} m",
            f"- Drift during 5 s of HOLDING: at most {max(d['hold_drift_m'] for d in hold) * 1000:.3f} mm",
            f"- APPROACHING to ALIGNING fallbacks: {sum(d['approach_fallbacks'] for d in hold)} in {len(hold)} runs"]
    out += [f"- Displacement in the first second of HOLDING, before that window: "
            f"{med([1000 * stopping_distance(d) for d in hold], 1)} mm", '',
            '### Stopping', '',
            'Wall-clock seconds from the event. First zero command, first stationary ground-truth sample',
            '(at most 0.01 m/s and 0.02 rad/s) after it, and start of the rest that lasts to the end of the',
            '2 s window. Recomputed from raw samples; supersedes stop_after_sim_wall in trials.jsonl.', '',
            '| Event | Valid trials | First zero command | First at rest | Stays at rest '
            '| Zero command after > 0.5 s | after > 0.6 s |',
            '|---|---|---|---|---|---|---|']
    again = trials('detector_recovery')
    for label, part, group in (
            ('Detector killed (45-run set)', 'scenarios', 'detector_silence'),
            ('Detector killed (recovery set)', 'detector_recovery', 'detector_silence'),
            ('Target occluded', 'scenarios', 'occlusion'), ('Teleop silent', 'scenarios', 'teleop_silence')):
        sub = [d for d in (again if part == 'detector_recovery' else scen) if d['experiment'] == group]
        v = [x for x in (stopping(part, d) for d in sub) if x is not None]
        col = {k: [x[k] and x[k][1] for x in v] for k in ('command_zero', 'body_still', 'body_stays_still')}
        z = [x for x in col['command_zero'] if x is not None]
        out.append(f"| {label} | {len(v)}/{len(sub)} | " + ' | '.join(med(c, none='not observed') for c in col.values())
                   + f" | {sum(x > 0.5 for x in z)} | {sum(x > 0.6 for x in z)} |")
    out += ['', 'Not valid: a trial in which the robot was not driving at the event has no stopping time.', '',
            f"- Detector killed, repeated after the recovery changes: {sum(d['success'] for d in again)}/{len(again)}, "
            f"reacquired after {med([d['reacquired_after_wall'] for d in again], 2)} s (wall clock)"]
    moves = [d for d in scen if d['experiment'] == 'target_moves']
    for c in NAMES:
        out.append(f"- Target moved 0.6 m, {NAMES[c]}: back in band "
                   f"{med([realign(d) for d in moves if d['controller'] == c], 2)} s after the movement")
    with open(os.path.join(RUN, 'summary.md'), 'w') as f:
        f.write('\n'.join(out) + '\n')
    print('\n'.join(out))


os.makedirs(FIG, exist_ok=True)
latency, alignment, scenarios = trials('latency'), trials('alignment'), trials('scenarios')
figure_alignment(alignment)
figure_disturbance(alignment)
figure_comparison(alignment)
figure_sequence('shared_autonomy_smc_1')
figure_baseline()
summary(latency, alignment, scenarios)
