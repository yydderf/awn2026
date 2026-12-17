#!/usr/bin/env python3
"""
make_figures.py -- figures and summary tables from the campaign CSVs.

Inputs : results/main.csv, results/latency.csv, results/detect.csv,
         leo/leo_trace.csv
Outputs: figures/*.png (+ .pdf) and figures/summary_*.csv

Usage  : python3 analysis/make_figures.py
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
RES = os.path.join(ROOT, 'results')
FIG = os.path.join(ROOT, 'figures')
os.makedirs(FIG, exist_ok=True)

# Policies in a fixed order; each keeps its color in every figure.
ORDER = ['V2V only', 'ACC fallback', 'UAV (in-band)', 'UAV', 'LEO regen.',
         'LEO transp.', 'UAV+LEO', 'LEO always-dup']
PALETTE = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac',
           '#008a17', '#6a4ce2', '#ec4647']
COLOR = dict(zip(ORDER, PALETTE))
INK, INK2, GRID = '#1f1f1f', '#6b6b6b', '#e6e6e6'

plt.rcParams.update({
    'font.size': 9, 'axes.edgecolor': INK2, 'axes.labelcolor': INK,
    'xtick.color': INK2, 'ytick.color': INK2, 'axes.grid': True,
    'grid.color': GRID, 'grid.linewidth': 0.6, 'axes.axisbelow': True,
    'axes.spines.top': False, 'axes.spines.right': False,
    'legend.frameon': False, 'savefig.dpi': 200, 'savefig.bbox': 'tight',
})


def save(fig, name):
    fig.savefig(os.path.join(FIG, name + '.png'))
    fig.savefig(os.path.join(FIG, name + '.pdf'))
    plt.close(fig)


def wilson(k, n, z=1.96):
    """95% Wilson interval for a proportion k/n (returns lo, hi)."""
    if n == 0:
        return np.nan, np.nan
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * np.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


# ------------------------------------------------------------------ main ----
def fig_main(df):
    att = df[df.attack.notna()].copy()
    gold = df[df.attack.isna()]

    # ---- summary table per attack x policy
    rows = []
    for (a, p), g in att.groupby(['attack', 'policy']):
        n = len(g)
        sev = (g.outcome == 'severe').sum()
        col = g.collision.sum()
        # repetitions are nearly deterministic (the seeds mostly move the LEO
        # geometry), so the interval uses the number of distinct attack
        # configurations (start x duration) as the sample size - conservative
        n_cfg = g.groupby(['start', 'dur']).ngroups
        lo, hi = wilson(round(sev / n * n_cfg), n_cfg)
        # backup traffic: fraction of all beacons that were also sent over LEO/UAV
        beacons = 4 * 10 * 29.0                   # 4 cars, 10 Hz, ~29 s
        rows.append(dict(
            attack=a, policy=p, runs=n, configurations=n_cfg,
            severe_pct=100 * sev / n, severe_ci=f'[{max(0, 100*lo):.1f}, {100*hi:.1f}]',
            collision_pct=100 * col / n,
            benign_pct=100 * (g.outcome == 'benign').mean(),
            min_gap_median_m=g.min_gap.median(),
            peak_aoi_median_s=g.peak_aoi_leader.median(),
            peak_aoi_p95_s=g.peak_aoi_leader.quantile(.95),
            detect_delay_median_s=g.detect_delay.median(),
            leo_delay_mean_ms=1e3 * g.leo_delay_mean.mean(),
            leo_delay_p95_ms=1e3 * g.leo_delay_p95.mean(),
            uav_delay_mean_ms=1e3 * g.uav_delay_mean.mean(),
            backup_load_pct=100 * (g.leoSent.fillna(0) + g.uavSent.fillna(0)).mean() / beacons,
        ))
    summ = pd.DataFrame(rows)
    summ['policy'] = pd.Categorical(summ.policy, ORDER, ordered=True)
    summ = summ.sort_values(['attack', 'policy'])
    summ.to_csv(os.path.join(FIG, 'summary_main.csv'), index=False, float_format='%.3f')

    gsum = gold.groupby('policy').agg(runs=('run_id', 'size'),
                                      severe=('outcome', lambda s: (s == 'severe').sum()),
                                      backup_requests=('backupRequests', 'sum'),
                                      max_decel=('max_decel', 'max'))
    gsum.to_csv(os.path.join(FIG, 'summary_golden.csv'))

    # ---- Fig 1: share of severe outcomes per policy, barrage vs deceptive
    fig, ax = plt.subplots(figsize=(6.6, 2.9))
    x = np.arange(len(ORDER))
    w = 0.38
    for i, (a, col) in enumerate([('barrage', '#257de0'), ('deceptive', '#f47230')]):
        s = summ[summ.attack == a].set_index('policy').reindex(ORDER)
        ax.bar(x + (i - 0.5) * w, s.severe_pct, w - 0.04, color=col, label=f'{a} jamming',
               edgecolor='white', linewidth=1)
        for xi, v in zip(x + (i - 0.5) * w, s.severe_pct):
            ax.text(xi, v + 1.5, f'{v:.0f}', ha='center', va='bottom', fontsize=7, color=INK)
    ax.set_xticks(x)
    ax.set_xticklabels([o.replace(' ', '\n', 1) for o in ORDER], fontsize=8)
    ax.set_ylabel('Severe outcomes [% of runs]')
    ax.set_ylim(0, 108)
    ax.legend(loc='upper right', ncol=2, fontsize=8)
    ax.grid(axis='x', visible=False)
    save(fig, 'fig1_severe_by_policy')

    # ---- Fig 2: collision probability vs attack start (barrage, 5 s attacks)
    sub = att[(att.attack == 'barrage') & (att.dur == 5.0)]
    show = ['ACC fallback', 'V2V only', 'LEO regen.', 'UAV']
    fig, ax = plt.subplots(figsize=(6.6, 2.7))
    for p in show:
        g = sub[sub.policy == p].groupby('start').outcome.apply(lambda s: (s == 'severe').mean() * 100)
        # UAV and LEO coincide at 0 %: draw UAV dashed on top so both stay visible
        # ACC fallback is drawn wide underneath so V2V only stays visible where they coincide
        style = {'UAV': dict(ls='--', marker='s', ms=3, lw=2),
                 'ACC fallback': dict(ls='-', marker='o', ms=6, lw=4)}.get(p, dict(ls='-', marker='o', ms=3.5, lw=1.8))
        ax.plot(g.index, g.values, color=COLOR[p], label=p, **style)
    ax.axvline(9.0, color=INK2, lw=1, ls=':')
    ax.text(8.95, 75, 'leader starts\nbraking (9 s)', fontsize=7, color=INK2, va='center', ha='right')
    ax.text(6.0, 8, 'UAV and LEO regen. overlap at 0 %', fontsize=7, color=INK2, ha='left', va='bottom')
    ax.text(6.0, 92, 'V2V only and ACC fallback overlap at 100 % until 9.2 s', fontsize=7, color=INK2, ha='left', va='top')
    ax.set_xlabel('Attack start time [s]  (attack lasts 5 s)')
    ax.set_ylabel('Severe outcomes [%]')
    ax.set_ylim(-5, 105)
    ax.legend(loc='center left', fontsize=8, ncol=1, bbox_to_anchor=(1.0, 0.5))
    save(fig, 'fig2_severe_vs_start')

    # ---- Fig 3: CDF of peak age of the leader's information during the attack
    fig, ax = plt.subplots(figsize=(6.6, 2.7))
    for p in ['V2V only', 'UAV', 'LEO regen.', 'LEO transp.', 'LEO always-dup']:
        v = np.sort(att[(att.policy == p)].peak_aoi_leader.dropna().values)
        ax.step(v, np.arange(1, len(v) + 1) / len(v), where='post', color=COLOR[p], lw=2, label=p)
    ax.set_xscale('log')
    ax.set_xlabel("Peak age of the leader's information at followers [s] (log)")
    ax.set_ylabel('CDF over runs')
    ax.legend(loc='center left', fontsize=8, bbox_to_anchor=(1.0, 0.5))
    save(fig, 'fig3_peak_aoi_cdf')
    return summ, gsum


# --------------------------------------------------------------- latency ----
def fig_latency(df):
    base = df.leo_delay_mean.mean() * 1e3 - 0      # includes extra; recomputed per group
    g = df.groupby('extra_ms').agg(
        severe=('outcome', lambda s: (s == 'severe').mean() * 100),
        coll=('collision', 'mean'),
        n=('run_id', 'size'),
        delay=('leo_delay_mean', 'mean'),
        min_gap=('min_gap', 'median'),
        decel=('max_decel', 'median'))
    g['delay_ms'] = g.delay * 1e3
    g.to_csv(os.path.join(FIG, 'summary_latency.csv'), float_format='%.3f')
    geo = 2 * 35786 / 299792.458 * 1e3          # GEO up+down propagation at nadir [ms]
    fig, axes = plt.subplots(1, 2, figsize=(6.6, 2.5))
    ax = axes[0]
    ax.plot(g.delay_ms, g.severe, '-o', color=COLOR['LEO regen.'], lw=2, ms=4)
    ax.set_xlabel('Mean one-way backup delay [ms]')
    ax.set_ylabel('Severe outcomes [%]')
    ax.set_ylim(-5, 105)
    ax = axes[1]
    ax.plot(g.delay_ms, g.min_gap, '-o', color=COLOR['LEO regen.'], lw=2, ms=4)
    ax.set_xlabel('Mean one-way backup delay [ms]')
    ax.set_ylabel('Median minimum gap [m]')
    ax.set_ylim(0, 5)
    for a in axes:
        a.axvline(geo, color=INK2, lw=1, ls=':')
    axes[0].text(geo + 10, 90, f'GEO propagation\nalone ({geo:.0f} ms)', fontsize=7, color=INK2, va='top')
    fig.tight_layout()
    save(fig, 'fig4_latency_tolerance')
    return g


# ---------------------------------------------------------------- detect ----
def fig_detect(df):
    g = df.groupby('threshold').agg(
        severe=('outcome', lambda s: (s == 'severe').mean() * 100),
        paoi=('peak_aoi_leader', 'median'),
        n=('run_id', 'size'))
    g.to_csv(os.path.join(FIG, 'summary_detect.csv'), float_format='%.3f')
    fig, axes = plt.subplots(1, 2, figsize=(6.6, 2.5))
    axes[0].plot(g.index, g.severe, '-o', color=COLOR['LEO regen.'], lw=2, ms=4)
    axes[0].set_xlabel('Detection threshold [s]')
    axes[0].set_ylabel('Severe outcomes [%]')
    axes[0].set_ylim(-5, 105)
    axes[1].plot(g.index, g.paoi, '-o', color=COLOR['LEO regen.'], lw=2, ms=4)
    axes[1].set_xlabel('Detection threshold [s]')
    axes[1].set_ylabel('Median peak AoI of leader [s]')
    fig.tight_layout()
    save(fig, 'fig5_detection_threshold')
    return g


# ------------------------------------------------------------------- LEO ----
def fig_leo_trace():
    tr = pd.read_csv(os.path.join(ROOT, 'leo', 'leo_trace.csv'), comment='#')
    w = tr[(tr.t_s >= 3600) & (tr.t_s < 3600 + 600)]
    t = (w.t_s - 3600) / 60.0
    fig, axes = plt.subplots(2, 1, figsize=(6.6, 3.2), sharex=True)
    axes[0].plot(t, w.elev_deg, color='#257de0', lw=1.5)
    axes[0].set_ylabel('Elevation [°]')
    axes[0].axhline(25, color=INK2, lw=1, ls='--')
    axes[0].text(0.1, 27, '25° mask', fontsize=7, color=INK2)
    prop = w.slant_km / 299792.458 * 1e3
    axes[1].plot(t, 2 * prop, color='#257de0', lw=1.5, label='regenerative (2× slant)')
    axes[1].plot(t, 4 * prop, color='#f47230', lw=1.5, label='transparent (4× slant)')
    axes[1].set_ylabel('Propagation [ms]')
    axes[1].set_xlabel('Time [min]  (10-minute excerpt of the 24 h trace)')
    axes[1].legend(loc='upper right', fontsize=7, ncol=2)
    for ax in axes:
        for th in w.t_s[w.ho == 1]:
            ax.axvline((th - 3600) / 60.0, color=GRID, lw=1, zorder=0)
    fig.tight_layout()
    save(fig, 'fig6_leo_trace')
    full = tr.dropna()
    stats = dict(handovers_per_hour=tr.ho.sum() / 24.0,
                 elev_median=full.elev_deg.median(), elev_min=full.elev_deg.min(),
                 slant_median_km=full.slant_km.median(), slant_max_km=full.slant_km.max(),
                 coverage_pct=100 * tr.elev_deg.notna().mean())
    pd.Series(stats).to_csv(os.path.join(FIG, 'summary_leo_trace.csv'), header=['value'])
    return stats


def main():
    out = {}
    if os.path.exists(os.path.join(RES, 'main.csv')):
        out['main'] = fig_main(pd.read_csv(os.path.join(RES, 'main.csv')))
    if os.path.exists(os.path.join(RES, 'latency.csv')):
        out['latency'] = fig_latency(pd.read_csv(os.path.join(RES, 'latency.csv')))
    if os.path.exists(os.path.join(RES, 'detect.csv')):
        out['detect'] = fig_detect(pd.read_csv(os.path.join(RES, 'detect.csv')))
    out['leo'] = fig_leo_trace()
    print('figures written to', FIG)
    return out


if __name__ == '__main__':
    main()
