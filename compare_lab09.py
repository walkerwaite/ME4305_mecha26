"""PC only. Supply three selected-motor CSVs for the SAME setpoint.
python compare_lab09.py steps34_left.csv step5_left.csv step6_left.csv --output comparison.png
Repeat for the other setpoint. Raw finite-difference speed is not ground truth.
"""
import argparse
import csv
from pathlib import Path
from math import isclose
from matplotlib import pyplot as plt


def read_file(path):
    meta = {}
    with open(path, encoding='utf-8') as f:
        lines = f.readlines()
    for line in lines:
        if line.startswith('#') and ':' in line:
            k, v = line[1:].split(':', 1)
            meta[k.strip()] = v.strip()
    data = list(csv.DictReader(line for line in lines if not line.startswith('#') and line.strip()))
    if not data or meta.get('status') != 'complete':
        raise ValueError('Need a completed selected-motor CSV: '+str(path))
    return meta, {k: [float(row[k]) for row in data] for k in data[0]}


def compare(paths, output):
    runs = [read_file(p) for p in paths]
    for (m, d), stage in zip(runs, ('steps34', 'step5', 'step6')):
        if m.get('lab_stage') != stage or 'estimated_velocity_rad_per_s' not in d:
            raise ValueError('Use selected-motor files in steps34, step5, step6 order')
    first = runs[0][0]
    for m, _ in runs[1:]:
        for key in ('selected_motor', 'motor_period_ms', 'duration_s', 'base_rad_per_s',
                    'voltage_min_V', 'voltage_max_V', 'battery_voltage_V', 'test_surface', 'test_loading'):
            if m.get(key) != first.get(key):
                raise ValueError('Comparison conditions differ: '+key)
    # Step 5 must preserve BOTH original controllers, including feedforward.
    for side in ('left', 'right'):
        for gain in ('K_P', 'K_I', 'K_FF'):
            k = side+'_'+gain
            if not isclose(float(first[k]), float(runs[1][0][k]), rel_tol=1e-5, abs_tol=1e-6):
                raise ValueError('Step 5 baseline gains differ: '+k)
    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(11, 8))
    labels = ('Original feedback / original PI-FF', 'Observer feedback / original PI-FF', 'Observer feedback / discrete PI')
    for (meta, d), label, color in zip(runs, labels, ('C0', 'C1', 'C2')):
        t = [v/1000 for v in d['time_ms']]
        ax[0].plot(t, d['velocity_rad_per_s'], ':', color=color, label=label+' (encoder)')
        ax[0].plot(t, d['estimated_velocity_rad_per_s'], '-', color=color, label=label+' (estimate)')
        ax[1].plot(t, d['voltage_command_V'], color=color, label=label)
    ax[0].axhline(float(first['base_rad_per_s']), color='k', linestyle='--', label='Setpoint')
    ax[0].set_ylabel('Wheel velocity [rad/s]')
    ax[0].legend(fontsize=8, ncol=2)
    for key in ('voltage_min_V', 'voltage_max_V'):
        ax[1].axhline(float(first[key]), color='k', linestyle='--', linewidth=.8)
    ax[1].set(xlabel='Motor sample time [s]', ylabel='Applied voltage command [V]')
    ax[1].legend(fontsize=8)
    for a in ax:
        a.grid(alpha=.3)
    side = first['selected_motor']
    gains = ['{}: Kp={}, Ki={}, Kff={}'.format(m['lab_stage'], m[side+'_K_P'], m[side+'_K_I'], m[side+'_K_FF']) for m,_ in runs]
    fig.suptitle('{} motor, {} rad/s, Ts={} ms\n{}'.format(side.title(), first['base_rad_per_s'], first['motor_period_ms'], '\n'.join(gains)), fontsize=10)
    fig.tight_layout()
    with open(output, 'xb') as f:
        fig.savefig(f, format='png', dpi=180)
    plt.close(fig)
    print('Saved '+str(output))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('baseline'); p.add_argument('step5'); p.add_argument('step6')
    p.add_argument('--output', required=True)
    a = p.parse_args()
    compare((a.baseline,a.step5,a.step6), Path(a.output))
