#!/usr/bin/env python3
"""
plot_delay.py -- outcome classes of the delay campaign (ComFASE paper, Figs. 5-7).

Reads the CSV(s) written by `run_campaign.py delay` and counts negligible /
benign / severe experiments of the propagation-delay attack, one panel per
policy, against
  --by duration : how long the attack is active      (Fig. 5, stacked bars)
  --by pd       : the propagation delay value         (Fig. 6, lines)
  --by start    : the attack start time               (Fig. 7, lines)
Also prints the totals next to the paper's (V2V only = unmodified ComFASE).

Usage
  python3 analysis/plot_delay.py                     # results/delay*.csv, Fig. 5
  python3 analysis/plot_delay.py --by pd
  python3 analysis/plot_delay.py --csv results/delay_v2v-only.csv --by start
Output: figures/delay_by_<by>.png and .pdf
"""
import argparse
import glob
import os

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CLASSES = ['negligible', 'benign', 'severe']
COLORS = {'negligible': '#2a78d6', 'benign': '#1e8e3e', 'severe': '#d93025'}
ORDER = ['V2V only', 'ACC fallback', 'UAV (in-band)', 'UAV', 'LEO regen.', 'LEO transp.', 'UAV+LEO',
         'LEO always-dup']
PAPER = {'severe': 5923, 'benign': 4941, 'negligible': 386}           # Sec. IV-C, 11,250 experiments
BY = {'duration': ('dur', 'attack duration [s]', 'Fig. 5'),
      'pd': ('pd', 'propagation delay [s]', 'Fig. 6'),
      'start': ('start', 'attack start time [s]', 'Fig. 7')}


def load(paths):
    df = pd.concat([pd.read_csv(p) for p in paths], ignore_index=True)
    df = df.drop_duplicates(subset=['run_id', 'policy'])
    bad = (df.rc != 0) | (df['error'].notna() if 'error' in df else False)
    if bad.any():
        print(f'ignoring {int(bad.sum())} failed runs')
    return df[~bad]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--csv', action='append', help='campaign CSV (repeatable; default results/delay*.csv)')
    ap.add_argument('--by', choices=list(BY), default='duration')
    ap.add_argument('--out', help='output path without extension')
    args = ap.parse_args()
    paths = args.csv or sorted(glob.glob(os.path.join(ROOT, 'results', 'delay*.csv')))
    if not paths:
        raise SystemExit('no results/delay*.csv: run  python3 run_campaign.py delay --policy "V2V only"')
    df = load(paths)
    d = df[df.attack == 'delay']
    col, xlabel, fig_no = BY[args.by]
    policies = [p for p in ORDER if p in set(d.policy)] + sorted(set(d.policy) - set(ORDER))

    print(f'{"policy":15s} {"runs":>6s} ' + ' '.join(f'{c:>11s}' for c in CLASSES) + '   DoS severe')
    for pol in policies:
        g = d[d.policy == pol]
        n = g.outcome.value_counts()
        dos = df[(df.attack == 'dos') & (df.policy == pol)]
        print(f'{pol:15s} {len(g):6d} ' + ' '.join(f'{n.get(c, 0):11d}' for c in CLASSES)
              + (f'   {int((dos.outcome == "severe").sum())}/{len(dos)}' if len(dos) else ''))
    print(f'{"ComFASE paper":15s} {11250:6d} ' + ' '.join(f'{PAPER[c]:11d}' for c in CLASSES) + '   25/25')

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ink, ink2, grid = '#1f1f1f', '#5f6368', '#e6e6e6'
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.edgecolor': ink2,
                         'axes.labelcolor': ink, 'xtick.color': ink2, 'ytick.color': ink2})
    n = len(policies)
    cols = min(n, 2)
    rows = int(np.ceil(n / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(6.4 * cols, 3.6 * rows + 0.6), sharey=True, squeeze=False)
    for i, pol in enumerate(policies):
        ax = axes.flat[i]
        g = d[d.policy == pol]
        tab = (g.groupby([col, 'outcome']).size().unstack(fill_value=0)
               .reindex(columns=CLASSES, fill_value=0).sort_index())
        x = tab.index.values
        if args.by == 'duration':
            bottom = np.zeros(len(x))
            for c in CLASSES:
                ax.bar(x, tab[c].values, bottom=bottom, width=0.8, color=COLORS[c], label=c.capitalize())
                bottom += tab[c].values
        else:
            for c in CLASSES:
                ax.plot(x, tab[c].values, color=COLORS[c], marker='o', ms=3.5, lw=1.6, label=c.capitalize())
        ax.set_title(f'{pol}  ({len(g)} runs, {100 * (g.outcome == "severe").mean():.1f}% severe)',
                     loc='left', fontsize=11, fontweight='bold', color=ink)
        ax.set_xlabel(xlabel)
        ax.grid(axis='y', color=grid, lw=0.6)
        ax.set_axisbelow(True)
        for sp in ('top', 'right'):
            ax.spines[sp].set_visible(False)
    for ax in axes[:, 0]:
        ax.set_ylabel('number of experiments')
    for ax in axes.flat[n:]:
        ax.set_visible(False)
    handles, labels = axes.flat[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=3, frameon=False)
    fig.suptitle(f'Propagation-delay attack on vehicle 2, sinusoidal scenario — outcome vs. {xlabel.split(" [")[0]}'
                 f' (cf. ComFASE paper {fig_no})', x=0.01, ha='left', fontsize=12, color=ink)
    fig.tight_layout(rect=(0, 0.05, 1, 0.97))
    out = args.out or os.path.join(ROOT, 'figures', f'delay_by_{args.by}')
    os.makedirs(os.path.dirname(out), exist_ok=True)
    for ext in ('png', 'pdf'):
        fig.savefig(f'{out}.{ext}', dpi=200 if ext == 'png' else None)
    print(f'wrote {out}.png and .pdf')


if __name__ == '__main__':
    main()
