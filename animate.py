#!/usr/bin/env python3
"""
animate.py -- side-by-side animation of one attack under several policies.

Runs one simulation per policy (same attack, timing and seed), keeping SUMO's
trajectories (fcd output, every 10 ms) and the OMNeT++ reception vectors, and
renders a video for slides:

  * one road strip per policy: the 4 cars (positions relative to the leader),
    the gaps, and above each follower how its latest leader beacon arrived
    (V2V / UAV / LEO) and how old that information is;
  * below: smallest gap in the platoon and oldest leader information over
    time, with the attack window shaded and the braking onset marked.

Usage
  python3 animate.py                                   # barrage 8-13 s, V2V only vs LEO regen.
  python3 animate.py --attack deceptive --start 8.6 --dur 2 \\
      --policy "V2V only" --policy "ACC fallback" --policy "UAV"
Output: figures/anim_<attack>_<start>s_<dur>s.mp4 (.gif without ffmpeg) and a
        .png keyframe at the first collision (or at the end).
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'analysis'))
import run_campaign as rc          # noqa: E402
from omnetvec import read_vec      # noqa: E402

FIG = os.path.join(HERE, 'figures')
DT = 0.01                          # SUMO step
PATH_NAME = {0: 'V2V', 1: 'UAV', 2: 'LEO'}
PATH_COLOR = {0: '#1e8e3e', 1: '#7b3fe4', 2: '#1240e0'}
STALE = '#d93025'
# policy colours: same as analysis/make_figures.py
POLICY_COLOR = dict(zip(
    ['V2V only', 'ACC fallback', 'UAV (in-band)', 'UAV', 'LEO regen.', 'LEO transp.', 'UAV+LEO', 'LEO always-dup'],
    ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']))


# --------------------------------------------------------------------------- simulation
def simulate(policy, attack, start, dur, rep, tmp, **scenario):
    """Run one simulation; return trajectories, collisions and leader rx events.
    scenario: extra omnet_cmd arguments (scenario, pd, targets)."""
    cmd = rc.omnet_cmd('anim', attack, start, dur, rc.POLICIES[policy], rep, **scenario)
    cmd = [c for c in cmd if not c.startswith(('--output-vector-file', '--output-scalar-file'))]
    cmd += [f'--output-vector-file={tmp}/run.vec', f'--output-scalar-file={tmp}/run.sca',
            f'--*.manager.command="sumo --precision 6 --output-prefix run_ --fcd-output {tmp}/fcd.xml '
            f'--fcd-output.acceleration true --collision-output {tmp}/coll.xml"']
    with open(f'{tmp}/opp.log', 'w') as log:
        rcode = subprocess.call(cmd, cwd=rc.EXP_DIR, stdout=log, stderr=subprocess.STDOUT)
    if rcode != 0:
        raise SystemExit(f'{policy}: opp_run failed (rc {rcode}), see {tmp}/opp.log')

    traj = {}                                           # vehicle -> {t: (x, speed, accel)}
    for _, el in ET.iterparse(f'{tmp}/run_fcd.xml'):
        if el.tag == 'timestep':
            t = round(float(el.get('time')), 2)
            for v in el.findall('vehicle'):
                traj.setdefault(v.get('id'), {})[t] = (float(v.get('x')), float(v.get('speed')),
                                                       float(v.get('acceleration')))
            el.clear()
    coll = [float(c.get('time')) for c in ET.parse(f'{tmp}/run_coll.xml').getroot().iter('collision')]

    vec = read_vec(f'{tmp}/run.vec')
    rx = {}                                             # follower -> (t, path, age) of leader beacons
    for n in range(1, rc.N_CARS if hasattr(rc, 'N_CARS') else 4):
        prot = f'Highway.node[{n}].prot'
        if (prot, 'rxSender') not in vec:
            continue
        t, snd = vec[(prot, 'rxSender')]
        _, path = vec[(prot, 'rxPath')]
        _, age = vec[(prot, 'rxAge')]
        k = snd == 0
        rx[n] = (t[k], path[k].astype(int), age[k])
    return dict(policy=policy, traj=traj, t_coll=min(coll) if coll else None, rx=rx)


def vehicle_length():
    """vtypeauto length from the SUMO route file (default 4 m)."""
    for root, _, files in os.walk(os.path.join(rc.EXP_DIR, 'sumocfg')):
        for f in files:
            if f.endswith('.rou.xml'):
                for vt in ET.parse(os.path.join(root, f)).getroot().iter('vType'):
                    if vt.get('id') == 'vtypeauto' and vt.get('length'):
                        return float(vt.get('length'))
    return 4.0


def prepare(sim, times, length):
    """Sample everything the animation needs on the frame time grid."""
    ids = sorted(sim['traj'], key=lambda v: int(v.split('.')[-1]))      # vtypeauto.0 = leader
    grid = np.round(times / DT) * DT
    x = np.array([[sim['traj'][v].get(round(t, 2), (np.nan,) * 3)[0] for t in grid] for v in ids])
    spd = np.array([[sim['traj'][v].get(round(t, 2), (np.nan,) * 3)[1] for t in grid] for v in ids])
    direction = np.sign(np.nanmean(np.diff(x[0])))   # road may run towards -x
    rel = (x - x[0]) * direction                     # metres relative to the leader's front
    gaps = rel[:-1] - length - rel[1:]               # gap in front of car 1..3
    age = np.full((len(ids) - 1, len(times)), np.nan)
    path = np.full((len(ids) - 1, len(times)), -1)
    for n, (t, p, a) in sim['rx'].items():
        gen = t - a                                  # generation time of each accepted beacon
        idx = np.searchsorted(t, times, side='right') - 1
        ok = idx >= 0
        age[n - 1, ok] = times[ok] - gen[idx[ok]]
        path[n - 1, ok] = p[idx[ok]]
    return dict(rel=rel, speed=spd, gaps=gaps, age=age, path=path)


# --------------------------------------------------------------------------- rendering
def render(sims, data, times, args, length, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import animation
    from matplotlib.patches import Rectangle

    ink, ink2, grid = '#1f1f1f', '#5f6368', '#e6e6e6'
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 11, 'axes.edgecolor': ink2,
                         'axes.labelcolor': ink, 'xtick.color': ink2, 'ytick.color': ink2})
    n = len(sims)
    fig = plt.figure(figsize=(12.8, 7.2), dpi=100)
    gs = fig.add_gridspec(n + 1, 2, height_ratios=[1.15] * n + [1.9], hspace=0.55, wspace=0.18,
                          left=0.06, right=0.98, top=0.88, bottom=0.08)
    end = args.start + args.dur
    title = (f'{args.attack.capitalize()} jamming {args.start:.1f}–{end:.1f} s  ·  '
             f'leader brakes at 4 m/s² from t = 9 s  ·  seed {args.rep}')
    fig.text(0.06, 0.955, title, fontsize=14, fontweight='bold', color=ink, va='center')
    fig.text(0.06, 0.915, 'Above each follower: path of its newest beacon from the leader · age of that '
             'information (red: older than the 0.3 s detector threshold)', fontsize=10, color=ink2, va='center')
    clock = fig.text(0.98, 0.955, '', fontsize=16, fontweight='bold', color=ink, ha='right', va='center')
    badge = fig.text(0.80, 0.955, '', fontsize=12, fontweight='bold', color='white', ha='right', va='center',
                     bbox=dict(boxstyle='round,pad=0.3', fc=STALE, ec='none'))

    lo = -(3 * (length + 5) + length + 6)
    strips = []
    for i, (sim, d) in enumerate(zip(sims, data)):
        ax = fig.add_subplot(gs[i, :])
        ax.set_xlim(lo, 7)
        ax.set_ylim(-1.6, 3.4)
        ax.axis('off')
        ax.add_patch(Rectangle((lo, -1.3), 7 - lo, 2.6, fc='#f1f3f4', ec='none', zorder=0))
        marks = [ax.plot([], [], color='white', lw=3, zorder=1)[0] for _ in range(8)]
        cars = []
        for k in range(4):
            fc = ink if k == 0 else POLICY_COLOR.get(sim['policy'], '#257de0')
            r = Rectangle((0, -0.75), length, 1.5, fc=fc, ec='none', zorder=3)
            ax.add_patch(r)
            cars.append(r)
        gap_txt = [ax.text(0, 0, '', ha='center', va='center', fontsize=10, color=ink, zorder=4) for _ in range(3)]
        info_txt = [ax.text(0, 2.35, '', ha='center', va='center', fontsize=10, fontweight='bold', zorder=4)
                    for _ in range(3)]
        ax.text(lo, 3.2, sim['policy'], fontsize=13, fontweight='bold', color=ink, va='top')
        status = ax.text(7, 3.2, '', fontsize=12, fontweight='bold', ha='right', va='top')
        strips.append(dict(ax=ax, marks=marks, cars=cars, gap_txt=gap_txt, info_txt=info_txt, status=status))

    def series_ax(col, ylabel):
        ax = fig.add_subplot(gs[n, col])
        ax.set_xlim(times[0], times[-1])
        ax.axvspan(args.start, end, color=STALE, alpha=0.08, lw=0)
        ax.axvline(9.0, color=ink2, ls='--', lw=1)
        ax.text(9.05, 0.84, 'braking', transform=ax.get_xaxis_transform(), fontsize=9, color=ink2, va='top')
        ax.text(args.start + 0.05, 0.97, 'jamming', transform=ax.get_xaxis_transform(), fontsize=9,
                color=STALE, va='top')
        ax.set_xlabel('time [s]')
        ax.set_ylabel(ylabel)
        ax.grid(color=grid, lw=0.6)
        for s in ('top', 'right'):
            ax.spines[s].set_visible(False)
        return ax

    ax_gap = series_ax(0, 'smallest gap [m]')
    ax_age = series_ax(1, 'oldest leader info [s]')
    min_gap = [np.clip(np.nanmin(d['gaps'], axis=0), 0, None) for d in data]
    max_age = [np.nanmax(d['age'], axis=0) for d in data]
    ax_gap.set_ylim(0, max(6, np.nanmax([g.max() for g in min_gap]) + 0.5))
    ax_age.set_ylim(0, max(0.6, np.nanmax([a.max() for a in max_age]) * 1.1))
    ax_age.axhline(0.3, color=ink2, lw=0.8, ls=':')
    ax_age.text(times[0] + 0.05, 0.32, 'detector threshold 0.3 s', fontsize=9, color=ink2, va='bottom')
    lines = []
    for sim in sims:
        c = POLICY_COLOR.get(sim['policy'], '#257de0')
        lines.append((ax_gap.plot([], [], color=c, lw=2.2, label=sim['policy'])[0],
                      ax_age.plot([], [], color=c, lw=2.2)[0]))
    ax_gap.legend(loc='lower left', frameon=False, fontsize=10)
    cursors = [ax.axvline(times[0], color=ink, lw=1) for ax in (ax_gap, ax_age)]

    def draw(f):
        t = times[f]
        clock.set_text(f't = {t:5.2f} s')
        jam = args.start <= t <= end
        badge.set_text('JAMMING' if jam else '')
        badge.set_visible(jam)
        for sim, d, s in zip(sims, data, strips):
            rel = d['rel'][:, f]
            crashed = sim['t_coll'] is not None and t >= sim['t_coll']
            for k, car in enumerate(s['cars']):
                car.set_x(rel[k] - length)
                if crashed and k > 0:
                    car.set_facecolor(STALE)
            lead_x = (d['speed'][0, :f + 1].sum() * (times[1] - times[0])) if f else 0.0
            for j, m in enumerate(s['marks']):           # lane markings scroll with the leader
                x0 = lo + ((j * 6 - lead_x) % (7 - lo))
                m.set_data([x0, x0 + 2.5], [0, 0])
            for k in range(3):
                g = d['gaps'][k, f]
                mid = rel[k + 1] + max(g, 0) / 2
                s['gap_txt'][k].set_position((mid, -1.05 if g < 2.5 else 0))
                s['gap_txt'][k].set_text(f'{g:.1f} m' if g > 0 else '')
                a, p = d['age'][k, f], d['path'][k, f]
                txt = s['info_txt'][k]
                txt.set_position((rel[k + 1] - length / 2, 2.35 if k % 2 == 0 else 1.6))
                if np.isnan(a):
                    txt.set_text('')
                    continue
                stale = a > 0.3
                txt.set_text(f'{PATH_NAME.get(p, "?")} · {a:.2f} s')
                txt.set_color(STALE if stale else PATH_COLOR.get(p, ink))
            if crashed:
                s['status'].set_text(f'COLLISION at {sim["t_coll"]:.2f} s')
                s['status'].set_color(STALE)
            else:
                s['status'].set_text(f'{d["speed"][0, f] * 3.6:5.1f} km/h')
                s['status'].set_color(ink2)
        for (lg, la), mg, ma in zip(lines, min_gap, max_age):
            lg.set_data(times[:f + 1], mg[:f + 1])
            la.set_data(times[:f + 1], ma[:f + 1])
        for c in cursors:
            c.set_xdata([t, t])
        return []

    fps = args.fps
    anim = animation.FuncAnimation(fig, draw, frames=len(times), interval=1000 / fps, blit=False)
    try:
        import imageio_ffmpeg
        plt.rcParams['animation.ffmpeg_path'] = imageio_ffmpeg.get_ffmpeg_exe()
        writer = animation.FFMpegWriter(fps=fps, bitrate=4000, extra_args=['-pix_fmt', 'yuv420p'])
        video = out + '.mp4'
    except ImportError:
        writer = animation.PillowWriter(fps=fps)
        video = out + '.gif'
    from tqdm import tqdm
    with tqdm(total=len(times), unit='frame', dynamic_ncols=True) as bar:
        anim.save(video, writer=writer, progress_callback=lambda i, n: bar.update(1))
    # keyframe: first collision, else the last frame
    tc = [s['t_coll'] for s in sims if s['t_coll'] is not None]
    key = int(np.searchsorted(times, min(tc) + 0.05)) if tc else len(times) - 1
    draw(min(key, len(times) - 1))
    fig.savefig(out + '.png')
    return video, out + '.png'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--attack', choices=list(rc.ATTACKS), default='barrage')
    ap.add_argument('--start', type=float, default=8.0, help='attack start [s]')
    ap.add_argument('--dur', type=float, default=5.0, help='attack duration [s]')
    ap.add_argument('--policy', action='append', choices=list(rc.POLICIES), metavar='NAME',
                    help='policy to show (repeatable; default "V2V only" and "LEO regen.")')
    ap.add_argument('--rep', type=int, default=0, help='seed (repetition)')
    ap.add_argument('--t0', type=float, default=6.0, help='first simulated second shown')
    ap.add_argument('--t1', type=float, default=16.0, help='last simulated second shown')
    ap.add_argument('--speed', type=float, default=0.5, help='playback speed (0.5 = half real time)')
    ap.add_argument('--fps', type=int, default=25)
    ap.add_argument('--out', help='output path without extension')
    args = ap.parse_args()
    policies = args.policy or ['V2V only', 'LEO regen.']

    os.makedirs(FIG, exist_ok=True)
    out = args.out or os.path.join(FIG, f'anim_{args.attack}_{args.start:g}s_{args.dur:g}s')
    length = vehicle_length()
    step = max(DT, round(args.speed / args.fps / DT) * DT)
    times = np.round(np.arange(args.t0, args.t1 + 1e-9, step), 2)

    sims = []
    for pol in policies:
        tmp = tempfile.mkdtemp(prefix='anim_')
        try:
            print(f'simulating {pol} ...', flush=True)
            sims.append(simulate(pol, args.attack, args.start, args.dur, args.rep, tmp))
        finally:
            shutil.rmtree(tmp, ignore_errors=True)
    data = [prepare(s, times, length) for s in sims]
    for s, d in zip(sims, data):
        print(f'  {s["policy"]:15s} collision: {s["t_coll"]}  smallest gap {np.nanmin(d["gaps"]):.2f} m  '
              f'oldest leader info {np.nanmax(d["age"]):.2f} s')
    video, key = render(sims, data, times, args, length, out)
    print(f'wrote {video} and {key}')


if __name__ == '__main__':
    main()
