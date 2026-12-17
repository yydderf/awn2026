#!/usr/bin/env python3
"""
compare_comfase.py -- check that this project reproduces ComFASE under attack.

ComFASE's repository has a reference only for the no-attack braking run. This
script generates the attack case: every configuration of the V2V-only baseline
(campaign "main", seed 0, plus the no-attack run) is simulated twice,

  ref  : ComFASE's own example (plexe_ref/examples/platooning_comfase,
         config Braking, run 2 = CACC) on an unmodified Plexe build
         (built by `setup.sh reference`; part of the Docker image)
  ours : this project's experiment (plexe/examples/ntn_failover) on the
         NTN-patched Plexe, policy v2v_only

with the same ComFASE attack, seed and SUMO scenario. Both runs log SUMO's
trajectories (fcd output) and collisions. The script compares speed,
acceleration and position of every car at every 10 ms step, and the outcome
class (as in analysis/metrics.py: severe = collision or a follower braking
harder than 5 m/s^2; benign = 4.2-5 m/s^2; negligible otherwise).

Both runs stop at 30 s (ComFASE's ini says 60 s; the platoon has stopped long
before 30 s), and the reference ignores sumo-gui-only commands (its ini assumes
sumo-gui; this project's ini sets the same switch). Only seed 0 is compared: ComFASE uses 6 RNGs and this project 7
(one for the NTN module), so their seeds coincide for seed-set 0 only.

Output: results/comfase_comparison.csv (one row per configuration)
Usage : python3 compare_comfase.py [--jobs N] [--limit N]
"""
import argparse
import os
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_campaign as rc   # noqa: E402  (campaign grid, attack names, paths)

REF_DIR = os.path.join(rc.COMFASE, 'plexe_ref', 'examples', 'platooning_comfase')
OUR_DIR = rc.EXP_DIR
NED = '.:../../src/plexe:../../../veins/src/veins:../../../comfase/src'
LIBS = ['../../../comfase/src/comfase', '../../../veins/src/veins', '../../src/plexe']


def opp_cmd(which, params, tmp):
    """opp_run command line for the reference or our build."""
    run = '2' if which == 'ref' else '0'          # ComFASE: run 2 selects CACC
    cmd = ['opp_run', '-u', 'Cmdenv', '-c', 'Braking', '-r', run, '-n', NED]
    for lib in LIBS:
        cmd += ['-l', lib]
    cmd += ['--seed-set=0', '--sim-time-limit=30s',
            f'--output-vector-file={tmp}/{which}.vec', f'--output-scalar-file={tmp}/{which}.sca']
    if params['attack']:
        start, end = params['start'], params['start'] + params['dur']
        cmd += [f'--*.comfase.{rc.ATTACKS[params["attack"]]}=true',
                f'--*.comfase.attackStartTime={start}s', f'--*.comfase.attackEndTime={end}s']
    if which == 'ours':
        cmd += ['--*.ntn.policy="v2v_only"']
    else:
        # headless: skip ComFASE's sumo-gui-only commands (camera tracking), as
        # this project's ini does; they do not affect the simulation
        cmd += ['--*.manager.ignoreGuiCommands=true']
    sumo = (f'sumo --precision 6 --output-prefix {which}_ --fcd-output {tmp}/fcd.xml '
            f'--fcd-output.acceleration true --collision-output {tmp}/coll.xml')
    cmd += [f'--*.manager.command="{sumo}"']
    return cmd


def load_fcd(path):
    """{(time, vehicle): (speed, acceleration, x)} from a SUMO fcd file."""
    d = {}
    for _, el in ET.iterparse(path):
        if el.tag == 'timestep':
            t = round(float(el.get('time')), 2)
            for v in el.findall('vehicle'):
                d[(t, v.get('id'))] = (float(v.get('speed')), float(v.get('acceleration')), float(v.get('x')))
            el.clear()
    return d


def outcome(fcd, coll_path):
    """(collision, max follower deceleration before it, outcome class)."""
    times = [float(c.get('time')) for c in ET.parse(coll_path).getroot().iter('collision')]
    t_col = min(times) if times else float('inf')
    leader = min(v for _, v in fcd)                # vtypeauto.0 is the leader
    decel = max((-a for (t, v), (_, a, _) in fcd.items() if v != leader and t < t_col), default=0.0)
    collision = bool(times)
    cls = 'severe' if collision or decel > 5.0 else 'benign' if decel > 4.2 else 'negligible'
    return collision, decel, cls


def run_pair(job):
    run_id, params = job
    tmp = tempfile.mkdtemp(prefix=run_id + '_')
    row = {k: params[k] for k in ('attack', 'start', 'dur')}
    row['run_id'] = run_id
    try:
        res = {}
        for which, cwd in (('ref', REF_DIR), ('ours', OUR_DIR)):
            d = os.path.join(tmp, which)
            os.makedirs(d)
            with open(os.path.join(d, 'opp.log'), 'w') as log:
                row[f'rc_{which}'] = subprocess.call(opp_cmd(which, params, d), cwd=cwd,
                                                     stdout=log, stderr=subprocess.STDOUT)
            fcd = load_fcd(os.path.join(d, f'{which}_fcd.xml'))
            res[which] = fcd
            row[f'{which}_collision'], row[f'{which}_max_decel'], row[f'{which}_outcome'] = \
                outcome(fcd, os.path.join(d, f'{which}_coll.xml'))
        ref, ours = res['ref'], res['ours']
        row['n_ref'], row['n_ours'] = len(ref), len(ours)
        common = ref.keys() & ours.keys()
        for i, name in enumerate(('speed', 'accel', 'x')):
            row[f'max_diff_{name}'] = max((abs(ref[k][i] - ours[k][i]) for k in common), default=float('nan'))
        row['identical'] = ref.keys() == ours.keys() and all(ref[k] == ours[k] for k in common)
    except Exception as e:                       # keep going, report the run as failed
        row['error'] = repr(e)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--jobs', type=int, default=os.cpu_count())
    ap.add_argument('--limit', type=int, help='only the first N configurations (quick check)')
    args = ap.parse_args()
    if not os.path.isdir(REF_DIR):
        raise SystemExit(f'{REF_DIR} not found: build it with `./setup.sh reference`')

    import pandas as pd
    from tqdm import tqdm
    jobs = [(f'main_{i:05d}', p) for i, p in enumerate(rc.campaign_jobs('main'))
            if p['policy'] == 'V2V only' and p['rep'] == 0]
    jobs = jobs[:args.limit] if args.limit else jobs
    print(f'{len(jobs)} configurations x 2 builds on {args.jobs} workers', flush=True)
    rows = []
    with Pool(args.jobs) as pool, tqdm(total=len(jobs), unit='pair', dynamic_ncols=True) as bar:
        for row in pool.imap_unordered(run_pair, jobs):
            rows.append(row)
            bar.update()
    df = pd.DataFrame(rows).sort_values('run_id')
    os.makedirs(rc.OUT_DIR, exist_ok=True)
    out = os.path.join(rc.OUT_DIR, 'comfase_comparison.csv')
    df.to_csv(out, index=False)

    ok = df[df['error'].isna()] if 'error' in df else df
    print(f'\nwrote {out}')
    print(f'failed pairs              : {len(df) - len(ok)}')
    if ok.empty:
        raise SystemExit('no pair completed: see the error column')
    print(f'identical trajectories    : {int(ok.identical.sum())}/{len(ok)}')
    print(f'same outcome class        : {int((ok.ref_outcome == ok.ours_outcome).sum())}/{len(ok)}')
    print(f'max |diff| speed/accel/x  : {ok.max_diff_speed.max():.3g} / {ok.max_diff_accel.max():.3g} / {ok.max_diff_x.max():.3g}')
    att = ok[ok.attack.notna()]
    for name, g in att.groupby('attack'):
        print(f'{name:9s} severe: ComFASE {100 * (g.ref_outcome == "severe").mean():.1f}%  '
              f'ours {100 * (g.ours_outcome == "severe").mean():.1f}%  ({len(g)} configurations)')


if __name__ == '__main__':
    main()
