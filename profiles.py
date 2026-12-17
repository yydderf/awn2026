#!/usr/bin/env python3
"""
profiles.py -- speed and acceleration profiles of the four vehicles (ComFASE
paper, Fig. 4) for any scenario, attack and policy.

Runs one simulation per policy and plots, from SUMO's trajectories (10 ms),
the speed (top) and acceleration (bottom) of vehicles 1-4, one column per
policy, with the attack window shaded and collisions marked.

Usage
  python3 profiles.py --attack none                        # golden run (Fig. 4 itself)
  python3 profiles.py                                      # delay attack 1 s on vehicle 2, 17-22 s
  python3 profiles.py --attack delay --start 19.6 --dur 10 --pd 2.0 \\
      --policy "V2V only" --policy "ACC fallback" --policy "LEO regen."
  python3 profiles.py --scenario braking --attack barrage --start 8 --dur 5
Output: figures/profiles_<scenario>_<attack>[...].png and .pdf
"""
import argparse
import os
import shutil
import tempfile

import numpy as np

import animate
import run_campaign as rc

VEHICLE_COLORS = ['#1f1f1f', '#2a78d6', '#e8710a', '#1e8e3e']   # vehicle 1 (leader) .. 4
ATTACK_COLOR = '#d93025'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scenario', choices=list(rc.SCENARIOS), default='sinusoidal')
    ap.add_argument('--attack', choices=list(rc.ALL_ATTACKS) + ['none'], default='delay')
    ap.add_argument('--start', type=float, default=17.0, help='attack start [s]')
    ap.add_argument('--dur', type=float, default=5.0, help='attack duration [s] (dos: until the end)')
    ap.add_argument('--pd', type=float, default=1.0,
                    help='delay attack: propagation delay [s] (dos always uses 60 s)')
    ap.add_argument('--target', type=int, action='append', metavar='VEHICLE',
                    help='delay/dos target vehicle, 1 = leader (repeatable; default 2)')
    ap.add_argument('--policy', action='append', choices=list(rc.POLICIES), metavar='NAME',
                    help='policy (repeatable; default "V2V only" and "LEO regen."). Choices: '
                         + ', '.join(f'"{p}"' for p in rc.POLICIES))
    ap.add_argument('--rep', type=int, default=0, help='seed (repetition)')
    ap.add_argument('--t0', type=float, default=0.0, help='first second shown')
    ap.add_argument('--t1', type=float, help='last second shown (default: end of the run)')
    ap.add_argument('--out', help='output path without extension')
    args = ap.parse_args()

    attack = None if args.attack == 'none' else args.attack
    policies = args.policy or (['V2V only'] if not attack else ['V2V only', 'LEO regen.'])
    targets = tuple(args.target or [2])
    sim_end = 60.0 if args.scenario == 'sinusoidal' else 30.0
    dur = sim_end - args.start if attack == 'dos' else args.dur
    pd = 60.0 if attack == 'dos' else args.pd

    sims = []
    for pol in policies:
        tmp = tempfile.mkdtemp(prefix='prof_')
        try:
            print(f'simulating {pol} ...', flush=True)
            sims.append(animate.simulate(pol, attack, args.start, dur, args.rep, tmp,
                                         scenario=args.scenario, pd=pd, targets=targets))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)

    if attack in rc.PD_ATTACKS:
        on = ', '.join(f'vehicle {v}' for v in targets)
        what = (f'delay attack ({pd:g} s) on {on}, {args.start:g}-{args.start + dur:g} s' if attack == 'delay'
                else f'DoS on {on} from {args.start:g} s')
    elif attack:
        what = f'{attack} jamming (all vehicles), {args.start:g}-{args.start + dur:g} s'
    else:
        what = 'no attack (golden run)'
    title = f'{args.scenario.capitalize()} scenario · {what} · seed {args.rep}'

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    ink, ink2, grid = '#1f1f1f', '#5f6368', '#e6e6e6'
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'axes.edgecolor': ink2,
                         'axes.labelcolor': ink, 'xtick.color': ink2, 'ytick.color': ink2})
    n = len(sims)
    fig, axes = plt.subplots(2, n, figsize=(5.2 * n + 0.8, 6.2), sharex=True, sharey='row', squeeze=False)
    t1 = args.t1 or sim_end
    for c, sim in enumerate(sims):
        ids = sorted(sim['traj'], key=lambda v: int(v.split('.')[-1]))
        for k, vid in enumerate(ids):
            tr = sim['traj'][vid]
            t = np.array(sorted(tr))
            w = (t >= args.t0) & (t <= t1)
            spd = np.array([tr[x][1] for x in t])
            acc = np.array([tr[x][2] for x in t])
            for r, y in enumerate((spd, acc)):
                axes[r, c].plot(t[w], y[w], color=VEHICLE_COLORS[k % 4], lw=1.3,
                                label=f'Vehicle {k + 1}' + (' (leader)' if k == 0 else '')
                                + (' (target)' if attack in rc.PD_ATTACKS and k + 1 in targets else ''))
        status = f'collision at {sim["t_coll"]:.2f} s' if sim['t_coll'] is not None else 'no collision'
        axes[0, c].set_title(f'{sim["policy"]}  —  {status}', fontsize=11, fontweight='bold',
                             color=ATTACK_COLOR if sim['t_coll'] is not None else ink, loc='left')
        for r in range(2):
            ax = axes[r, c]
            if attack:
                ax.axvspan(args.start, min(args.start + dur, t1), color=ATTACK_COLOR, alpha=0.08, lw=0)
            if sim['t_coll'] is not None:
                ax.axvline(sim['t_coll'], color=ATTACK_COLOR, lw=1, ls='--')
            ax.grid(color=grid, lw=0.6)
            for sp in ('top', 'right'):
                ax.spines[sp].set_visible(False)
        axes[1, c].set_xlabel('simulation time [s]')
        axes[1, c].axhline(-5, color=ink2, lw=0.8, ls=':')        # severe threshold
        axes[1, c].set_xlim(args.t0, t1)
    axes[0, 0].set_ylabel('speed [m/s]')
    axes[1, 0].set_ylabel('acceleration [m/s²]')
    axes[1, 0].text(args.t0, -5, ' -5 m/s² (severe)', fontsize=8, color=ink2, va='bottom')
    if attack:
        axes[0, 0].text(args.start, 1.0, ' attack', transform=axes[0, 0].get_xaxis_transform(),
                        fontsize=9, color=ATTACK_COLOR, va='top')
    handles, labels = axes[0, 0].get_legend_handles_labels()
    fig.legend(handles, labels, loc='lower center', ncol=4, frameon=False, bbox_to_anchor=(0.5, 0.0))
    fig.suptitle(title, fontsize=12, x=0.01, ha='left', color=ink)
    fig.tight_layout(rect=(0, 0.05, 1, 0.96))

    os.makedirs(animate.FIG, exist_ok=True)
    tag = args.attack if not attack else (
        f'{args.attack}_{args.start:g}s_{dur:g}s' + (f'_pd{pd:g}s' if attack == 'delay' else ''))
    out = args.out or os.path.join(animate.FIG, f'profiles_{args.scenario}_{tag}')
    for ext in ('png', 'pdf'):
        fig.savefig(f'{out}.{ext}', dpi=200 if ext == 'png' else None)
    for sim in sims:
        print(f'  {sim["policy"]:15s} collision: {sim["t_coll"]}')
    print(f'wrote {out}.png and .pdf')


if __name__ == '__main__':
    main()
