#!/usr/bin/env python3
"""
view.py -- watch one simulation live in SUMO's GUI.

Same scenario, attack and policies as run_campaign.py, but OMNeT++ starts
sumo-gui instead of sumo, and ComFASE's "follow the platoon" camera commands
are enabled. SUMO shows the vehicles only: when the jamming window is active,
and which path each beacon takes, are printed here and drawn by animate.py.

Runs at half speed by default (--speed), paced by OMNeT++'s real-time
scheduler. Needs an X display. From the host, use ./view.sh (runs this in Docker with
your display); inside an environment with a display, run it directly:

  python3 view.py                                     # barrage 8-13 s, V2V only
  python3 view.py --attack deceptive --start 9.4 --dur 2 --policy "ACC fallback"
  python3 view.py --attack none                       # golden run, no attack
"""
import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, 'analysis'))
import run_campaign as rc          # noqa: E402
from metrics import run_metrics    # noqa: E402

STATUS = re.compile(r'^\*\* Event #\d+\s+t=([0-9.e+-]+)')


def phase(t, attack, start, end):
    words = []
    if attack and start <= t <= end:
        words.append(f'{attack.upper()} JAMMING')
    if t >= 9.0:
        words.append('leader braking')
    return ', '.join(words)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--attack', choices=list(rc.ATTACKS) + ['none'], default='barrage')
    ap.add_argument('--start', type=float, default=8.0, help='attack start [s]')
    ap.add_argument('--dur', type=float, default=5.0, help='attack duration [s]')
    ap.add_argument('--policy', choices=list(rc.POLICIES), default='V2V only', metavar='NAME',
                    help='one of: ' + ', '.join(f'"{p}"' for p in rc.POLICIES))
    ap.add_argument('--rep', type=int, default=0, help='seed (repetition)')
    ap.add_argument('--speed', type=float, default=0.5,
                    help='playback speed relative to real time (default 0.5 = half speed)')
    ap.add_argument('--no-track', action='store_true', help='do not let the camera follow the platoon')
    ap.add_argument('--keep-open', action='store_true', help='leave the SUMO window open at the end')
    args = ap.parse_args()

    if not os.environ.get('DISPLAY'):
        sys.exit('No DISPLAY: run ./view.sh on the host (Docker), or run this from a desktop session.')
    if not shutil.which('sumo-gui'):
        sys.exit('sumo-gui not found on PATH (source scripts/env.sh).')

    attack = None if args.attack == 'none' else args.attack
    end = args.start + args.dur
    tmp = tempfile.mkdtemp(prefix='view_')
    try:
        # SUMO is stepped by OMNeT++ over TraCI, so the pace is set by OMNeT++'s
        # real-time scheduler (sumo-gui's own delay setting has no effect here)
        sumo = (f'sumo-gui --start --delay 0 --window-size 1400,500 '
                f'--output-prefix view_ --collision-output {tmp}/coll.xml'
                + ('' if args.keep_open else ' --quit-on-end'))
        cmd = rc.omnet_cmd('view', attack, args.start, args.dur, rc.POLICIES[args.policy], args.rep)
        cmd = [c for c in cmd if not c.startswith(('--output-vector-file', '--output-scalar-file'))]
        cmd += [f'--output-vector-file={tmp}/run.vec', f'--output-scalar-file={tmp}/run.sca',
                '--scheduler-class=omnetpp::cRealTimeScheduler',
                f'--realtimescheduler-scaling={args.speed}',
                '--cmdenv-express-mode=true', '--cmdenv-status-frequency=0.1s',
                f'--*.manager.command="{sumo}"',
                f'--*.manager.ignoreGuiCommands={"true" if args.no_track else "false"}']

        what = f'{attack} jamming {args.start:g}-{end:g} s' if attack else 'no attack'
        print(f'{what}, policy "{args.policy}", seed {args.rep}; leader brakes at 4 m/s^2 from t = 9 s')
        print('Scroll to zoom in SUMO; closing the window ends the run.', flush=True)
        log = os.path.join(tmp, 'opp.log')
        with open(log, 'w') as f:
            proc = subprocess.Popen(cmd, cwd=rc.EXP_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True, errors='replace')
            for line in proc.stdout:
                f.write(line)
                st = STATUS.match(line)
                if st:
                    t = float(st.group(1))
                    print(f'\r  t = {t:5.2f} s   {phase(t, attack, args.start, end):40s}', end='', flush=True)
            code = proc.wait()
        print()
        if code != 0:
            print(open(log, errors='ignore').read()[-3000:])
            sys.exit(f'opp_run exited with code {code} (SUMO window closed early?)')

        t0 = args.start if attack else 8.0
        m = run_metrics(f'{tmp}/run.vec', f'{tmp}/run.sca', log, t0, t0 + args.dur)
        # sumo-gui reports collisions in its window, not on stdout: use SUMO's collision file
        cf = f'{tmp}/view_coll.xml'
        coll = [float(c.get('time')) for c in ET.parse(cf).getroot().iter('collision')] if os.path.exists(cf) else []
        if coll:
            m['collision'], m['t_collision'], m['outcome'] = True, min(coll), 'severe'
        reacts = args.policy != 'V2V only' and attack and m['detect_delay'] == m['detect_delay']
        print(f'outcome: {m["outcome"]}'
              + (f' (collision at {m["t_collision"]:.2f} s)' if m['collision'] else '')
              + f'; strongest follower braking {m["max_decel"]:.2f} m/s^2'
              + (f'; policy reacted {m["detect_delay"]:.2f} s after the attack started' if reacts else ''))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)


if __name__ == '__main__':
    main()
