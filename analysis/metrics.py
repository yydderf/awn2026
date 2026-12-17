"""
metrics.py -- per-run safety and network metrics from OMNeT++/SUMO outputs.

Safety (follows the ComFASE result classifier):
    collision    : SUMO reported a collision between platoon members
    max_decel    : strongest deceleration of any follower [m/s^2]
    min_gap      : smallest radar gap of any follower [m] (before a collision)
    outcome      : 'severe'     collision, or max_decel > 5.0 m/s^2
                   'benign'     B < max_decel <= 5.0
                   'negligible' max_decel <= B
                 B = strongest deceleration of the golden run: 4.2 m/s^2 in the
                 braking scenario (leader brakes at 4 m/s^2), 1.535 m/s^2 (golden 1.5321, paper: 1.53) in the
                 sinusoidal scenario (ComFASE paper, Sec. IV-B)
Network:
    peak_aoi_leader : worst age of the leader's information at any follower
                      during the attack window [s]
    detect_delay    : time from attack start until the first follower
                      switched to the backup path [s] (NaN if never)
    rx_v2v/rx_uav/rx_leo : beacons accepted per path (summed over vehicles)
"""
import re

import numpy as np

from omnetvec import read_sca, read_vec

N_CARS = 4


def peak_aoi(rx_t, gen_t, t0, t1):
    """Peak age of information over [t0, t1] given reception times and the
    generation times of the received updates (sorted by reception)."""
    if len(rx_t) == 0:
        return t1 - t0
    # age just before each reception = rx time - generation time of the
    # previously received update; also check the window end
    order = np.argsort(rx_t)
    rx_t, gen_t = rx_t[order], gen_t[order]
    newest = np.maximum.accumulate(gen_t)       # freshest info held so far
    peaks = []
    for i in range(len(rx_t)):
        if rx_t[i] < t0:
            continue
        prev = newest[i - 1] if i > 0 else -np.inf
        if rx_t[i] > t1:
            peaks.append(t1 - prev)
            break
        peaks.append(rx_t[i] - prev)
    else:
        peaks.append(t1 - newest[-1])
    peaks = [p for p in peaks if np.isfinite(p)]
    return max(peaks) if peaks else t1 - t0


def run_metrics(vec_path, sca_path, log_path, attack_start, attack_end, benign_above=4.2):
    v = read_vec(vec_path)
    s = read_sca(sca_path)
    log = open(log_path, errors='ignore').read()

    m = {}
    col = re.findall(r"collision with vehicle .*?time=([0-9.]+)", log)
    m['collision'] = len(col) > 0
    m['t_collision'] = float(col[0]) if col else np.nan

    max_dec, min_gap = 0.0, np.inf
    for n in range(1, N_CARS):
        app = f'Highway.node[{n}].appl'
        t, a = v.get((app, 'acceleration'), (np.zeros(0), np.zeros(0)))
        w = t > 5
        if w.any():
            max_dec = max(max_dec, -a[w].min())
        t, d = v.get((app, 'distance'), (np.zeros(0), np.zeros(0)))
        w = (t > 5) & (d >= 0)
        if m['collision']:
            w &= t < m['t_collision']
        if w.any():
            min_gap = min(min_gap, d[w].min())
    m['max_decel'] = max_dec
    m['min_gap'] = min_gap if np.isfinite(min_gap) else np.nan
    if m['collision'] or max_dec > 5.0:
        m['outcome'] = 'severe'
    elif max_dec > benign_above:
        m['outcome'] = 'benign'
    else:
        m['outcome'] = 'negligible'

    # leader (node 0) information age at each follower during the attack
    paoi = 0.0
    for n in range(1, N_CARS):
        prot = f'Highway.node[{n}].prot'
        if (prot, 'rxSender') not in v:
            continue
        t, snd = v[(prot, 'rxSender')]
        _, age = v[(prot, 'rxAge')]
        k = snd == 0
        paoi = max(paoi, peak_aoi(t[k], t[k] - age[k], attack_start, attack_end))
    m['peak_aoi_leader'] = paoi

    first = np.inf
    for n in range(1, N_CARS):
        key = (f'Highway.node[{n}].prot', 'backupActive')
        if key in v:
            t, on = v[key]
            t = t[on > 0.5]
            if len(t):
                first = min(first, t[0])
    m['detect_delay'] = first - attack_start if np.isfinite(first) else np.nan

    for k in ('rxV2v', 'rxUav', 'rxLeo', 'rxDuplicate'):
        m[k] = sum(s.get((f'Highway.node[{n}].prot', k), 0) for n in range(N_CARS))
    for k in ('uavSent', 'uavDelivered', 'leoSent', 'leoDelivered', 'backupRequests', 'leoTimeOffset'):
        m[k] = s.get(('Highway.ntn', k), np.nan)
    t, d = v.get(('Highway.ntn', 'leoDelay'), (np.zeros(0), np.zeros(0)))
    m['leo_delay_mean'] = d.mean() if len(d) else np.nan
    m['leo_delay_p95'] = np.percentile(d, 95) if len(d) else np.nan
    t, d = v.get(('Highway.ntn', 'uavDelay'), (np.zeros(0), np.zeros(0)))
    m['uav_delay_mean'] = d.mean() if len(d) else np.nan
    return m
