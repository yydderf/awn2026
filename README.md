# Advanced Wireless Networking 2026 Final Project

### Requirements

> tested under Ubuntu 26.04

- gcc 13
- Python 3.13
- OMNeT++ 5.6.2
- SUMO 1.9.2
- ComFASE (commit `d450671`), including Veins 5.2 and Plexe 3.0a2
- Python packages (`requirements.txt`): `sgp4`, `numpy`, `pandas`, `matplotlib`, `tqdm`

### Quick Start

```bash
SIM_ROOT=/opt/awn_sim ./setup.sh # everything is built under $SIM_ROOT
source scripts/env.sh        # written by setup.sh: PATH, SUMO_HOME, LD_LIBRARY_PATH
python3 run_campaign.py smoke   # 2 runs: "V2V only" should be severe, "LEO regen." negligible
```

Or with Docker (Ubuntu 24.04 image, Python tools in a venv at `/opt/venv`):

```bash
docker build -t awn-ntn .                       # runs setup.sh inside the image
mkdir -p results figures
docker run --rm --user "$(id -u):$(id -g)" \
  -v "$PWD/results:/work/src/results" \
  -v "$PWD/figures:/work/src/figures" \
  awn-ntn python3 run_campaign.py smoke         # any command below works the same way
```

Reproduce the results and the figures:

```bash
python3 run_campaign.py main    --jobs 2   # 2,040 runs (~80 min on 2 cores) -> results/main.csv
python3 run_campaign.py latency --jobs 2   #   200 runs -> results/latency.csv
python3 run_campaign.py detect  --jobs 2   #   165 runs -> results/detect.csv
python3 analysis/make_figures.py           # -> figures/*.png, *.pdf, summary_*.csv
```

`--jobs` defaults to the number of CPU cores. Add `--keep` to keep the raw
OMNeT++ `.vec`/`.sca` files of every run.

Baseline only (ComFASE barrage/deceptive jamming, no failover; 255 runs, ~40 s on 16 cores):

```bash
python3 run_campaign.py main --policy "V2V only"   # -> results/main_v2v-only.csv
```

This applies ComFASE's attack models to the braking scenario above. It is not
ComFASE's own campaign (`configure_campaign.xml`: sinusoidal scenario, other
attack times and noise sweep), so its numbers are not those of the ComFASE paper.

Check the reproduction against unmodified ComFASE (85 pairs, ~30 s on 16 cores):

```bash
python3 compare_comfase.py   # -> results/comfase_comparison.csv
```

It runs every baseline configuration (seed 0, plus the no-attack run) both on
ComFASE's own `platooning_comfase` example with an unpatched Plexe
(`setup.sh reference`, included in the Docker image) and on this project's
setup, then compares SUMO's trajectories of all cars at every 10 ms step and
the outcome classes.

The ComFASE paper's own campaign (Malik et al., DSN 2022, Table II): its
sinusoidal scenario (leader speed 100 ± 10 km/h at 0.2 Hz, 60 s), a
propagation-delay attack on the messages sent and received by vehicle 2
(25 start times × 15 delay values × 30 durations = 11,250 runs, plus 25 DoS
runs), classified with the paper's thresholds (negligible ≤ 1.53 m/s², the
golden run's strongest deceleration):

```bash
python3 run_campaign.py delay --policy "V2V only"   # ~45 min on 16 cores -> results/delay_v2v-only.csv
python3 analysis/plot_delay.py              # Fig. 5: outcome vs attack duration -> figures/delay_by_duration.png
python3 analysis/plot_delay.py --by pd      # Fig. 6: vs propagation delay
python3 analysis/plot_delay.py --by start   # Fig. 7: vs attack start time
```

Without `--policy` the campaign runs "V2V only", "ACC fallback", "UAV" and
"LEO regen." (45,104 runs); `plot_delay.py` draws one panel per policy.

Speed and acceleration of the four vehicles over one run (the paper's Fig. 4),
for any scenario, attack and policies:

```bash
python3 profiles.py --attack none                 # golden run = Fig. 4
python3 profiles.py --attack delay --start 19.6 --dur 10 --pd 2 \
    --policy "V2V only" --policy "LEO regen."     # -> figures/profiles_sinusoidal_delay_19.6s_10s_pd2s.png
python3 profiles.py --scenario braking --attack barrage --start 8 --dur 5
```

Real Starlink orbits instead of the synthetic constellation: `setup.sh` (stage
`tle`) builds `leo/leo_trace_real.csv` from the newest TLE snapshot in
`leo/tle/` (downloaded from CelesTrak if there is none; `leo/fetch_tle.sh
--refresh` gets a new one). Use it with any campaign:

```bash
python3 run_campaign.py main --policy "LEO regen." --leo-trace leo/leo_trace_real.csv
#   -> results/main_leo-regen_trace-leo-trace-real.csv
```

Visualise one attack. `animate.py` renders a video (no display needed): road
strips of the platoon under each policy, the path and age of the newest leader
beacon at every follower, and gap / information-age plots.

```bash
python3 animate.py   # barrage 8-13 s, "V2V only" vs "LEO regen." -> figures/anim_barrage_8s_5s.mp4
python3 animate.py --attack deceptive --start 9.4 --dur 2 \
    --policy "V2V only" --policy "ACC fallback" --policy "LEO regen."
```

`view.py` runs one simulation live in SUMO's GUI (sumo-gui, camera following
the platoon, half speed by default; jamming phase and outcome in the terminal).
With Docker, run `view.sh` on the host from a terminal in your desktop session.
It passes your X display into the container:

```bash
./view.sh                                          # barrage 8-13 s, "V2V only"
./view.sh --policy "LEO regen." --speed 1          # same attack with LEO failover, real time
./view.sh --attack deceptive --start 9.4 --dur 2 --policy "ACC fallback"
python3 view.py ...                                # without Docker: same arguments
```

SUMO shows vehicles only: the jamming and the backup links are not drawn there
(use `animate.py` for those).

Figures only, if you already have the campaign CSVs in `results/` (they are not
in git; no simulator needed):

```bash
pip install -r requirements.txt
python3 leo/gen_leo_trace.py --out leo/leo_trace.csv   # needed for fig6 (~1 min)
python3 analysis/make_figures.py
```
