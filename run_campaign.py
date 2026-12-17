#!/usr/bin/env python3
"""
run_campaign.py -- run the simulation campaigns and collect per-run metrics.

Each run = one OMNeT++ (Veins/Plexe/ComFASE + NtnLinkManager) simulation of a
4-car CACC platoon whose leader brakes at t = 9 s while a jamming attack is
injected on the 802.11p link. Metrics (see analysis/metrics.py) are appended
to results/<campaign>.csv; raw OMNeT++ files are deleted unless --keep.

Campaigns
  main     : attack type x attack start x duration x policy x repetitions
  latency  : extra one-way delay on the LEO path (how much latency CACC tolerates)
  detect   : detection threshold sensitivity
  stress   : where do the backup links stop helping? braking scenario with a
             smaller gap (5/3/2/1 m), harder braking (4/6/8 m/s^2) and longer
             attacks (2/5/10/20 s), V2V only vs UAV vs LEO (4,272 runs)
  delay    : the ComFASE paper's campaign (DSN 2022, Table II) on its sinusoidal
             scenario: propagation-delay attack on vehicle 2, 25 start times x
             15 delay values x 30 durations (11,250 runs) + 25 DoS runs, per
             policy (use --policy "V2V only" for the reproduction alone)
  smoke    : a handful of runs to check the installation

Usage
  python3 run_campaign.py smoke
  python3 run_campaign.py main --jobs 2
  python3 run_campaign.py main --policy "V2V only"   # ComFASE baseline only
                                                   # -> results/main_v2v-only.csv
  python3 run_campaign.py delay --policy "V2V only"    # ComFASE paper, Figs. 5-7
  python3 run_campaign.py main --policy "LEO regen." --leo-trace real.csv
                                                   # -> results/main_leo-regen_trace-real.csv
"""
import argparse
import itertools
import os
import re
import subprocess
import sys
from multiprocessing import Pool

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, 'analysis'))
from metrics import run_metrics   # noqa: E402

# Location of the built simulation stack (see README.md, "Setup")
SIM_ROOT = os.environ.get('SIM_ROOT', '/opt/sim')
COMFASE = os.path.join(SIM_ROOT, 'ComFASE')
EXP_DIR = os.path.join(COMFASE, 'plexe', 'examples', 'ntn_failover')
OUT_DIR = os.path.join(HERE, 'results')

# Failover policies compared in the study -> OMNeT++ overrides
POLICIES = {
    'V2V only':        {'policy': '"v2v_only"'},
    'ACC fallback':   {'policy': '"acc_fallback"'},
    'UAV (in-band)':  {'policy': '"uav"', 'uavInBand': 'true'},
    'UAV':            {'policy': '"uav"'},
    'LEO regen.':     {'policy': '"leo"', 'leoArch': '"regenerative"'},
    'LEO transp.':    {'policy': '"leo"', 'leoArch': '"transparent"'},
    'UAV+LEO':        {'policy': '"uav_leo"'},
    'LEO always-dup': {'policy': '"leo_dup"'},
}
# jamming attacks (all receivers): used by the main campaign
ATTACKS = {'barrage': 'barrageJammingAttack', 'deceptive': 'deceptiveJammingAttack'}
# propagation-delay attacks of the ComFASE paper (only messages sent or received
# by the target vehicles): delay = messages arrive `pd` seconds late while the
# attack is active; dos = pd = 60 s from the attack start to the end of the run
PD_ATTACKS = {'delay': 'delayAttack', 'dos': 'DoSAttack'}
ALL_ATTACKS = {**ATTACKS, **PD_ATTACKS}
# OMNeT++ config, and the strongest deceleration of its golden run (upper bound
# of 'negligible', see analysis/metrics.py; the sinusoidal golden run peaks at
# 1.5321 m/s^2, which the paper rounds to 1.53)
SCENARIOS = {'braking': ('Braking', 4.2), 'sinusoidal': ('Sinusoidal', 1.535)}
# policies in the delay campaign
DELAY_POLICIES = ('V2V only', 'ACC fallback', 'UAV', 'LEO regen.')


def phy_id(vehicle):
    """OMNeT++ module id of a vehicle's 802.11p PHY, which ComFASE's targetNodes
    expects; vehicle 1 = leader. Found by injecting a delay attack on each id:
    17 + 10 k in ComFASE's own example, + 1 here for the extra ntn module."""
    return 18 + 10 * (vehicle - 1)


def omnet_cmd(run_id, attack, start, dur, ntn_over, rep, scenario='braking', pd=1.0, targets=(2,),
              spacing=None, braking=None):
    """Build the opp_run command line for one simulation.
    pd and targets (vehicle numbers, 1 = leader) apply to the delay/dos attacks;
    spacing [m] = CACC gap (platoon inserted at that gap), braking [m/s^2] =
    leader deceleration in the braking scenario (defaults: 5 m, 4 m/s^2)."""
    libs = ['../../../comfase/src/comfase', '../../../veins/src/veins', '../../src/plexe']
    cmd = ['opp_run', '-u', 'Cmdenv', '-c', SCENARIOS[scenario][0], '-r', '0',
           '-n', '.:../../src/plexe:../../../veins/src/veins:../../../comfase/src']
    for l in libs:
        cmd += ['-l', l]
    cmd += [f'--seed-set={rep}',
            f'--output-vector-file=results/{run_id}.vec',
            f'--output-scalar-file=results/{run_id}.sca']
    if attack:
        cmd += [f'--*.comfase.{ALL_ATTACKS[attack]}=true',
                f'--*.comfase.attackStartTime={start}s',
                f'--*.comfase.attackEndTime={start + dur}s']
    if attack in PD_ATTACKS:
        ids = ' '.join(str(phy_id(v)) for v in targets)
        cmd += ['--*.comfase.attackOnSender=true', '--*.comfase.attackOnReceiver=true',
                f'--*.comfase.targetNodes="{ids} -1"',          # ComFASE reads >= 2 entries
                f'--*.comfase.injectedPDValue={pd}s' if attack == 'delay'
                else f'--*.comfase.injectedPDforDoS={pd}s']
    if spacing is not None:
        cmd += [f'--*.node[*].scenario.caccSpacing={spacing}m',
                f'--**.traffic.platoonInsertDistance={spacing}m']
    if braking is not None:
        cmd += [f'--*.node[*].scenario.brakingDeceleration={braking}mpsps']
    for k, val in ntn_over.items():
        cmd += [f'--*.ntn.{k}={val}']
    return cmd


def run_one(job):
    """Run one simulation and return its metrics row (dict)."""
    run_id, params, keep = job
    scenario = params.get('scenario', 'braking')
    cmd = omnet_cmd(run_id, params['attack'], params['start'], params['dur'],
                    params['ntn'], params['rep'], scenario=scenario,
                    pd=params.get('pd', 1.0), targets=params.get('targets', (2,)),
                    spacing=params.get('spacing'), braking=params.get('braking'))
    log = os.path.join(EXP_DIR, 'results', run_id + '.log')
    with open(log, 'w') as f:
        rc = subprocess.call(cmd, cwd=EXP_DIR, stdout=f, stderr=subprocess.STDOUT)
    row = {k: v for k, v in params.items() if k not in ('ntn', 'targets')}
    row['run_id'] = run_id
    row['rc'] = rc
    base = os.path.join(EXP_DIR, 'results', run_id)
    try:
        t0 = params['start'] if params['attack'] else 8.0
        row.update(run_metrics(base + '.vec', base + '.sca', base + '.log',
                               t0, t0 + params['dur'], benign_above=SCENARIOS[scenario][1]))
    except Exception as e:                       # keep the campaign going
        row['error'] = repr(e)
    if not keep:
        for ext in ('.vec', '.vci', '.sca', '.log'):
            try:
                os.remove(base + ext)
            except FileNotFoundError:
                pass
    return row


def campaign_jobs(name):
    """Yield (run_id, params) for a campaign."""
    if name == 'smoke':
        for pol in ('V2V only', 'LEO regen.'):
            yield dict(attack='barrage', start=8.0, dur=4.0, policy=pol,
                       ntn=POLICIES[pol], rep=0)
    elif name == 'main':
        starts = np.round(np.arange(6.0, 10.01, 0.2), 1)      # braking starts at 9 s
        for attack, start, dur, pol, rep in itertools.product(
                ATTACKS, starts, (2.0, 5.0), POLICIES, range(3)):
            yield dict(attack=attack, start=float(start), dur=dur, policy=pol,
                       ntn=POLICIES[pol], rep=rep)
        for pol, rep in itertools.product(POLICIES, range(3)):   # golden runs
            yield dict(attack=None, start=8.0, dur=5.0, policy=pol,
                       ntn=POLICIES[pol], rep=rep)
    elif name == 'latency':
        # reactive LEO failover with extra one-way delay added to the path
        for extra, start, rep in itertools.product(
                (0, 25, 50, 100, 150, 200, 300, 400, 600, 800),
                (7.0, 8.0, 8.6, 9.0), range(5)):
            ntn = dict(POLICIES['LEO regen.'], leoExtraDelay=f'{extra}ms')
            yield dict(attack='barrage', start=start, dur=5.0,
                       policy=f'LEO +{extra} ms', extra_ms=extra, ntn=ntn, rep=rep)
    elif name == 'detect':
        for th, start, rep in itertools.product(
                (0.15, 0.3, 0.5, 1.0, 2.0), np.round(np.arange(6.0, 10.01, 0.4), 1), range(3)):
            ntn = dict(POLICIES['LEO regen.'], detectThreshold=f'{th}s')
            yield dict(attack='barrage', start=float(start), dur=5.0,
                       policy=f'detect {th}s', threshold=th, ntn=ntn, rep=rep)
    elif name == 'stress':
        # severe (> 5 m/s^2) is unavoidable when the leader itself brakes at
        # 6-8 m/s^2: judge these runs by collision and min_gap
        starts = np.round(np.arange(6.0, 10.01, 0.4), 1)
        pols = ('V2V only', 'UAV', 'LEO regen.', 'LEO transp.')
        for spacing, braking in itertools.product((5, 3, 2, 1), (4, 6, 8)):
            for attack, start, dur, pol in itertools.product(ATTACKS, starts, (2.0, 5.0, 10.0, 20.0), pols):
                yield dict(attack=attack, start=float(start), dur=dur, spacing=spacing, braking=braking,
                           policy=pol, ntn=POLICIES[pol], rep=0)
            for pol in pols:                                         # golden runs
                yield dict(attack=None, start=8.0, dur=5.0, spacing=spacing, braking=braking,
                           policy=pol, ntn=POLICIES[pol], rep=0)
    elif name == 'delay':
        # ComFASE paper, Table II: one platooning cycle of start times, 15 delay
        # values, durations 1-30 s; DoS from each start time to the end (60 s)
        starts = np.round(np.arange(17.0, 21.81, 0.2), 1)
        pds = np.round(np.arange(0.2, 3.01, 0.2), 1)
        for pol in DELAY_POLICIES:
            for start, pd, dur in itertools.product(starts, pds, range(1, 31)):
                yield dict(scenario='sinusoidal', attack='delay', start=float(start), dur=float(dur),
                           pd=float(pd), policy=pol, ntn=POLICIES[pol], rep=0)
            for start in starts:
                yield dict(scenario='sinusoidal', attack='dos', start=float(start), dur=60 - float(start),
                           pd=60.0, policy=pol, ntn=POLICIES[pol], rep=0)
            yield dict(scenario='sinusoidal', attack=None, start=17.0, dur=1.0,
                       policy=pol, ntn=POLICIES[pol], rep=0)     # golden run
    else:
        raise SystemExit(f'unknown campaign {name}')


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('campaign', choices=['smoke', 'main', 'latency', 'detect', 'stress', 'delay'])
    ap.add_argument('--jobs', type=int, default=os.cpu_count())
    ap.add_argument('--keep', action='store_true', help='keep raw OMNeT++ files')
    ap.add_argument('--policy', action='append', choices=list(POLICIES), metavar='NAME',
                    help='run only this policy (repeatable), e.g. "V2V only" for the '
                         'ComFASE baseline; writes results/<campaign>_<policy>.csv. '
                         f'Choices: {", ".join(POLICIES)}')
    ap.add_argument('--leo-trace', metavar='CSV',
                    help='use this LEO trace (from leo/gen_leo_trace.py) instead of the '
                         'one built into the experiment, e.g. one made from real TLEs; '
                         'writes results/<campaign>[_<policy>]_trace-<name>.csv')
    args = ap.parse_args()
    if args.leo_trace:
        args.leo_trace = os.path.abspath(args.leo_trace)
        if not os.path.isfile(args.leo_trace):
            raise SystemExit(f'LEO trace not found: {args.leo_trace}')

    import pandas as pd
    from tqdm import tqdm
    os.makedirs(OUT_DIR, exist_ok=True)
    os.makedirs(os.path.join(EXP_DIR, 'results'), exist_ok=True)
    # run ids are numbered over the whole campaign, so a filtered run keeps the
    # same ids (and seeds) as the matching rows of the full campaign CSV
    jobs = [(f'{args.campaign}_{i:05d}', p, args.keep)
            for i, p in enumerate(campaign_jobs(args.campaign))
            if not args.policy or p['policy'] in args.policy]
    if not jobs:
        raise SystemExit(f'no runs of {args.policy} in campaign {args.campaign}')
    if args.leo_trace:
        for _, p, _ in jobs:
            p['ntn'] = dict(p['ntn'], leoTraceFile=f'"{args.leo_trace}"')
    print(f'{args.campaign}: {len(jobs)} runs on {args.jobs} workers', flush=True)
    rows, failed = [], 0
    with Pool(args.jobs) as pool, \
            tqdm(total=len(jobs), desc=args.campaign, unit='run', dynamic_ncols=True) as bar:
        for row in pool.imap_unordered(run_one, jobs):
            rows.append(row)
            failed += row['rc'] != 0 or 'error' in row
            bar.set_postfix(failed=failed, refresh=False)
            bar.update()
    df = pd.DataFrame(rows).sort_values('run_id')
    name = args.campaign
    if args.policy:      # never overwrite the full campaign CSV with a subset
        name += '_' + '_'.join(sorted(re.sub(r'[^a-z0-9]+', '-', p.lower()).strip('-')
                                      for p in args.policy))
    if args.leo_trace:
        name += '_trace-' + re.sub(r'[^A-Za-z0-9]+', '-', os.path.splitext(os.path.basename(args.leo_trace))[0])
    out = os.path.join(OUT_DIR, f'{name}.csv')
    df.to_csv(out, index=False)
    bad = df[(df.rc != 0) | df.get('error', pd.Series(dtype=str)).notna()] \
        if 'error' in df else df[df.rc != 0]
    print(f'wrote {out}; failed runs: {len(bad)}')


if __name__ == '__main__':
    main()
