#!/usr/bin/env python3
"""
plot_stress.py -- where do the backup links stop helping? (run_campaign.py stress)

Collision rate of every policy over CACC gap x leader braking, one panel per
attack duration (barrage and deceptive pooled, 11 start times each), and the
golden runs as a check that the scenario is safe without an attack.
Collisions (not 'severe') are the measure: at 6-8 m/s^2 the leader itself
brakes harder than the 5 m/s^2 severe threshold.

Usage
  python3 analysis/plot_stress.py [--csv results/stress.csv]
Output: figures/stress_collisions.png/.pdf, results/summary_stress.csv
"""
import argparse
import os

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
ORDER = ['V2V only', 'UAV', 'LEO regen.', 'LEO transp.']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--csv', default=os.path.join(ROOT, 'results', 'stress.csv'))
    args = ap.parse_args()
    df = pd.read_csv(args.csv)
    bad = (df.rc != 0) | (df['error'].notna() if 'error' in df else False)
    if bad.any():
        print(f'ignoring {int(bad.sum())} failed runs')
    df = df[~bad]

    gold = df[df.attack.isna()]
    unsafe = gold[gold.collision]
    print('golden runs with a collision (scenario unsafe even without attack):',
          'none' if unsafe.empty else unsafe[['spacing', 'braking', 'policy']].drop_duplicates().to_string())
    d = df[df.attack.notna()]
    summ = (d.groupby(['policy', 'dur', 'spacing', 'braking'])
             .agg(runs=('collision', 'size'), collision_pct=('collision', lambda c: 100 * c.mean()),
                  min_gap_median=('min_gap', 'median'), peak_aoi_median=('peak_aoi_leader', 'median'))
             .reset_index())
    out_csv = os.path.join(ROOT, 'results', 'summary_stress.csv')
    summ.to_csv(out_csv, index=False, float_format='%.3f')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ink, ink2 = '#1f1f1f', '#5f6368'
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9, 'axes.edgecolor': ink2,
                         'axes.labelcolor': ink, 'xtick.color': ink2, 'ytick.color': ink2})
    pols = [p for p in ORDER if p in set(d.policy)]
    durs = sorted(d.dur.unique())
    spacings = sorted(d.spacing.unique(), reverse=True)
    brakings = sorted(d.braking.unique())
    fig, axes = plt.subplots(len(pols), len(durs), figsize=(2.6 * len(durs) + 1.2, 2.3 * len(pols) + 0.8),
                             squeeze=False)
    for i, pol in enumerate(pols):
        for j, dur in enumerate(durs):
            ax = axes[i, j]
            g = summ[(summ.policy == pol) & (summ.dur == dur)]
            grid = np.full((len(spacings), len(brakings)), np.nan)
            for _, r in g.iterrows():
                grid[spacings.index(r.spacing), brakings.index(r.braking)] = r.collision_pct
            im = ax.imshow(grid, cmap='Reds', vmin=0, vmax=100, aspect='auto')
            for a in range(len(spacings)):
                for b in range(len(brakings)):
                    v = grid[a, b]
                    if np.isfinite(v):
                        ax.text(b, a, f'{v:.0f}', ha='center', va='center', fontsize=9,
                                color='white' if v > 55 else ink)
            ax.set_xticks(range(len(brakings)), [f'{b:g}' for b in brakings])
            ax.set_yticks(range(len(spacings)), [f'{s:g}' for s in spacings])
            if i == 0:
                ax.set_title(f'attack {dur:g} s', fontsize=10, fontweight='bold', color=ink)
            if j == 0:
                ax.set_ylabel(f'{pol}\ngap [m]', fontsize=10)
            if i == len(pols) - 1:
                ax.set_xlabel('leader braking [m/s²]')
    fig.suptitle('Collision rate [%] under jamming (barrage + deceptive, 11 start times each)',
                 x=0.01, ha='left', fontsize=12, color=ink)
    fig.colorbar(im, ax=axes, shrink=0.6, label='collisions [%]')
    out = os.path.join(ROOT, 'figures', 'stress_collisions')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    for ext in ('png', 'pdf'):
        fig.savefig(f'{out}.{ext}', dpi=200 if ext == 'png' else None, bbox_inches='tight')

    # where does each backup policy fail?
    fail = summ[(summ.policy != 'V2V only') & (summ.collision_pct > 0)]
    print('\nbackup policies with collisions:' + (' none' if fail.empty else ''))
    if not fail.empty:
        print(fail.sort_values(['policy', 'spacing', 'braking', 'dur']).to_string(index=False))
    print(f'wrote {out}.png/.pdf and {out_csv}')


if __name__ == '__main__':
    main()
